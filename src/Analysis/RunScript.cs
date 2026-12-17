// EastDynamics - run scripts and imported channels for the 15-DOF transient runs (attached by Simulator.ForRun).
//
// Script language (one statement per line; # comments; expressions use the run variables below and the user's names):
//   PARAM  name = expr                 a user parameter (evaluated once at the start)
//   OUTPUT name [unit] = expr          an extra output channel, recorded with the run
//   STATE  name = initial              a user state ...
//   DERIV  name = expr                 ... and its time derivative (integrated every step)
//   EVENT  condition : action ; action ...    when the condition becomes true (once; EVENT* repeats every time it becomes true):
//          throttle = expr | brake = expr | steer = expr (steering wheel, deg) | steer_torque = expr (N m)   hold a control from now on
//          throttle += expr | brake += expr | steer += expr                                                add to the native control
//          release throttle | release brake | release steer | release all                                 back to the native control
//          name = expr (a PARAM or STATE)   STOP   MESSAGE "text"   WRITE ON | WRITE OFF
//   WRITE  condition                   samples are kept only while the condition is true
// Run variables: time (s), distance (m), speed (m/s), speed_kmh, lateral_velocity, yaw_rate, roll, pitch, roll_rate, pitch_rate
// (deg, deg/s), heave (mm), x, y, heading (deg), steering_wheel (deg), rack (mm), throttle, brake, wheel_speed_FL.. (km/h),
// travel_FL.. (mm), disc_temp_FL.. (deg C), ax, ay (g; updated every 10 ms from the model outputs), and the user's names.
//
// Imported channels (SimSettings.Imports): a time or distance series replaces, adds to or multiplies the steering wheel angle,
// steering torque, throttle, brake or wind speed of the run.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.Model;

namespace EastLap.Analysis
{
    public sealed class RunScript : IRunHooks
    {
        sealed class Ev { public Expr Cond; public bool Repeat, Was, Fired; public List<(string kind, string target, Expr e, string text)> Actions = new List<(string, string, Expr, string)>(); public string Source; }
        readonly Dictionary<string, double> vars = new Dictionary<string, double>();
        readonly List<(string name, string unit, Expr e)> outputs = new List<(string, string, Expr)>();
        readonly List<(string name, Expr d)> states = new List<(string, Expr)>();
        readonly List<Ev> events = new List<Ev>(); Expr writeCond; public readonly List<string> Errors = new List<string>(), Messages = new List<string>();
        readonly List<ImportChannel> imports; readonly VehicleModel m;
        // control overrides (NaN = native)
        double setThr = double.NaN, setBrk = double.NaN, setSteer = double.NaN, setTorque = double.NaN, addThr, addBrk, addSteer; bool writeOn = true;
        int stepCount; ModelOut lastOut; readonly Recorder rec = new Recorder(); public bool HasScript, HasImports;
        /// <summary>The script last attached on this thread (merged into the run's result by the runner).</summary>
        [ThreadStatic] public static RunScript Last;
        [ThreadStatic] public static Simulator LastSim;

        public static RunScript For(VehicleModel m)
        {
            var s = m.Sim; if (s == null) return null;
            bool scr = !string.IsNullOrWhiteSpace(s.Script), imp = s.Imports != null && s.Imports.Any(q => q.Enabled && q.X != null && q.X.Length >= 2 && q.Y != null && q.Y.Length == q.X.Length);
            if (!scr && !imp) return null;
            return new RunScript(m, scr ? s.Script : "", imp ? s.Imports.Where(q => q.Enabled && q.X.Length >= 2).ToList() : null);
        }

        public RunScript(VehicleModel model, string text, List<ImportChannel> imports)
        {
            m = model; this.imports = imports; HasImports = imports != null && imports.Count > 0; HasScript = !string.IsNullOrWhiteSpace(text);
            Parse(text ?? "");
        }

        static Expr P(string t, List<string> errs, string line) { if (Expr.TryParse(t.Trim(), out var e, out var err)) return e; errs.Add($"{line}: {err}"); return null; }
        void Parse(string text)
        {
            int ln = 0;
            foreach (var raw in text.Replace("\r", "").Split('\n'))
            {
                ln++; var line = raw; int h = line.IndexOf('#'); if (h >= 0 && line.Substring(0, h).Count(c => c == '"') % 2 == 0) line = line.Substring(0, h); line = line.Trim(); if (line.Length == 0) continue;
                string where = "line " + ln, kw = line.Split(' ')[0].ToUpperInvariant(), rest = line.Substring(Math.Min(line.Length, kw.Length)).Trim();
                try
                {
                    switch (kw)
                    {
                        case "PARAM": { var (n, e) = Assign(rest, where); if (e != null) vars[n] = e.Eval(Var); break; }
                        case "STATE": { var (n, e) = Assign(rest, where); if (e != null) vars[n] = e.Eval(Var); break; }
                        case "DERIV": { var (n, e) = Assign(rest, where); if (e != null) states.Add((n, e)); if (!vars.ContainsKey(n)) vars[n] = 0; break; }
                        case "OUTPUT":
                            {
                                int eq = rest.IndexOf('='); if (eq < 0) { Errors.Add(where + ": OUTPUT name [unit] = expression"); break; }
                                var head = rest.Substring(0, eq).Trim().Split(new[] { ' ' }, 2); var e = P(rest.Substring(eq + 1), Errors, where);
                                if (e != null) outputs.Add((head[0], head.Length > 1 ? head[1].Trim('[', ']', ' ') : "", e)); break;
                            }
                        case "EVENT": case "EVENT*":
                            {
                                int c = rest.IndexOf(':'); if (c < 0) { Errors.Add(where + ": EVENT condition : action"); break; }
                                var ev = new Ev { Cond = P(rest.Substring(0, c), Errors, where), Repeat = kw == "EVENT*", Source = line };
                                foreach (var a in Split(rest.Substring(c + 1))) ev.Actions.Add(Action(a.Trim(), where));
                                if (ev.Cond != null) events.Add(ev); break;
                            }
                        case "WRITE": writeCond = P(rest, Errors, where); break;
                        default: Errors.Add($"{where}: unknown statement '{kw}' (PARAM, OUTPUT, STATE, DERIV, EVENT, WRITE)"); break;
                    }
                }
                catch (Exception ex) { Errors.Add($"{where}: {ex.Message}"); }
            }
        }
        static IEnumerable<string> Split(string s) { bool q = false; int st = 0; for (int i = 0; i < s.Length; i++) { if (s[i] == '"') q = !q; else if (!q && s[i] == ';') { yield return s.Substring(st, i - st); st = i + 1; } } yield return s.Substring(st); }
        (string, Expr) Assign(string rest, string where) { int eq = rest.IndexOf('='); if (eq < 0) { Errors.Add(where + ": name = expression"); return ("", null); } return (rest.Substring(0, eq).Trim(), P(rest.Substring(eq + 1), Errors, where)); }
        (string, string, Expr, string) Action(string a, string where)
        {
            var up = a.ToUpperInvariant();
            if (up == "STOP") return ("stop", "", null, "");
            if (up.StartsWith("MESSAGE")) return ("msg", "", null, a.Substring(7).Trim().Trim('"'));
            if (up == "WRITE ON" || up == "WRITE OFF") return ("write", up.EndsWith("ON") ? "on" : "off", null, "");
            if (up.StartsWith("RELEASE")) return ("release", a.Substring(7).Trim().ToLowerInvariant(), null, "");
            int pe = a.IndexOf("+="); if (pe > 0) return ("add", a.Substring(0, pe).Trim().ToLowerInvariant(), P(a.Substring(pe + 2), Errors, where), "");
            int eq = a.IndexOf('='); if (eq > 0) return ("set", a.Substring(0, eq).Trim(), P(a.Substring(eq + 1), Errors, where), "");
            Errors.Add($"{where}: action '{a}' not understood"); return ("", "", null, "");
        }

        double Var(string k) => vars.TryGetValue(k, out var v) ? v : double.NaN;

        void Update(Simulator sim, double[] x, Controls c)
        {
            vars["time"] = sim.Time; vars["distance"] = sim.Distance; vars["speed"] = x[S.U]; vars["speed_kmh"] = x[S.U] * 3.6; vars["lateral_velocity"] = x[S.V];
            vars["yaw_rate"] = x[S.R] * Geo.Rad; vars["roll"] = x[S.Phi] * Geo.Rad; vars["pitch"] = x[S.Theta] * Geo.Rad; vars["roll_rate"] = x[S.P] * Geo.Rad; vars["pitch_rate"] = x[S.Q] * Geo.Rad;
            vars["heave"] = x[S.Z] * 1000; vars["x"] = x[S.X]; vars["y"] = x[S.Y]; vars["heading"] = x[S.Psi] * Geo.Rad; vars["rack"] = x[S.Rack];
            var st = m.Veh.Steering; vars["steering_wheel"] = st.RackMmPerRev > 0 ? c.Rack / st.RackMmPerRev * 360 : 0; vars["throttle"] = c.Throttle; vars["brake"] = c.Brake;
            for (int i = 0; i < 4; i++) { string cn = Simulator.Corners[i]; vars["wheel_speed_" + cn] = x[S.Om + i] * m.Rw[i] * 3.6; vars["disc_temp_" + cn] = x[S.Tb + i]; }
            if (lastOut != null) { vars["ax"] = lastOut.Ax / Geo.G; vars["ay"] = lastOut.Ay / Geo.G; for (int i = 0; i < 4; i++) vars["travel_" + Simulator.Corners[i]] = lastOut.Travel[i] * 1000; }
        }

        public bool Before(Simulator sim, double[] x, ref Controls c)
        {
            if (stepCount == 0) { Last = this; LastSim = sim; }
            if (HasScript && stepCount % 10 == 0) { var save = sim.Hooks; sim.Hooks = null; lastOut = sim.Outputs(x, c); sim.Hooks = save; }
            stepCount++;
            double perRev = m.Veh.Steering.RackMmPerRev > 0 ? m.Veh.Steering.RackMmPerRev : 87.9;
            // imported channels
            if (HasImports)
            {
                foreach (var im in imports)
                {
                    double key = im.ByDistance ? sim.Distance : sim.Time, val = Interp.Lin(key, im.X, im.Y) * im.Gain + im.Offset;
                    double Combine(double native) => im.Mode == ImportMode.Replace ? val : im.Mode == ImportMode.Add ? native + val : native * val;
                    switch (im.Target)
                    {
                        case ImportTarget.SteeringWheelDeg: { double sw = c.Rack / perRev * 360; c.Rack = Combine(sw) / 360 * perRev; break; }
                        case ImportTarget.SteeringTorque: c.SteerTorque = Combine(c.SteerTorque); c.SteerByTorque = 1; break;
                        case ImportTarget.Throttle: c.Throttle = Stats.Clamp(Combine(c.Throttle), 0, 1); break;
                        case ImportTarget.Brake: c.Brake = Stats.Clamp(Combine(c.Brake), 0, 1); break;
                        case ImportTarget.WindKmh: if (sim.Course == null) sim.Course = new Course { Cond = Json(m.Sim.Cond) }; sim.Course.Cond.WindSpeedSource.Mode = SourceMode.Value; sim.Course.Cond.WindKmh = Combine(m.Sim.Cond.WindKmh); break;
                    }
                }
            }
            if (!HasScript) return true;
            Update(sim, x, c);
            foreach (var ev in events)
            {
                double cv = ev.Cond.Eval(Var); bool now = !double.IsNaN(cv) && cv != 0;
                if (now && !ev.Was && (ev.Repeat || !ev.Fired))
                {
                    ev.Fired = true;
                    foreach (var (kind, target, e, text) in ev.Actions)
                    {
                        double v = e != null ? e.Eval(Var) : double.NaN;
                        switch (kind)
                        {
                            case "stop": sim.StopRequested = true; sim.StopReason = "script event: " + ev.Source; Messages.Add($"t = {sim.Time:F3} s: STOP ({ev.Source})"); break;
                            case "msg": Messages.Add($"t = {sim.Time:F3} s: {text}"); break;
                            case "write": writeOn = target == "on"; break;
                            case "release": if (target == "throttle" || target == "all") { setThr = double.NaN; addThr = 0; } if (target == "brake" || target == "all") { setBrk = double.NaN; addBrk = 0; } if (target == "steer" || target == "all") { setSteer = setTorque = double.NaN; addSteer = 0; } break;
                            case "add": if (target == "throttle") addThr = v; else if (target == "brake") addBrk = v; else if (target == "steer") addSteer = v; break;
                            case "set":
                                {
                                    var tl = target.ToLowerInvariant();
                                    if (tl == "throttle") setThr = v; else if (tl == "brake") setBrk = v; else if (tl == "steer") setSteer = v; else if (tl == "steer_torque") setTorque = v;
                                    else vars[target] = v;
                                    break;
                                }
                        }
                    }
                }
                ev.Was = now;
            }
            if (!double.IsNaN(setThr)) c.Throttle = setThr; c.Throttle = Stats.Clamp(c.Throttle + addThr, 0, 1);
            if (!double.IsNaN(setBrk)) c.Brake = setBrk; c.Brake = Stats.Clamp(c.Brake + addBrk, 0, 1);
            if (!double.IsNaN(setSteer)) { c.Rack = setSteer / 360 * perRev; c.RackRate = 0; }
            if (addSteer != 0) c.Rack += addSteer / 360 * perRev;
            if (!double.IsNaN(setTorque)) { c.SteerByTorque = 1; c.SteerTorque = setTorque; }
            return !sim.StopRequested;
        }

        public void After(Simulator sim, double[] x, Controls c)
        {
            if (!HasScript) return;
            if (states.Count > 0) { var d = states.Select(q => q.d.Eval(Var)).ToArray(); for (int k = 0; k < states.Count; k++) if (!double.IsNaN(d[k])) vars[states[k].name] = Var(states[k].name) + d[k] * sim.Dt; }
            if (stepCount % 10 == 0 && (outputs.Count > 0 || states.Count > 0 || writeCond != null))
            {
                Update(sim, x, c); rec.Add("time", sim.Time, "s");
                foreach (var (name, unit, e) in outputs) rec.Add(name, e.Eval(Var), unit);
                foreach (var (name, d) in states) rec.Add(name, Var(name), "");
                double w = writeCond != null ? writeCond.Eval(Var) : 1; rec.Add("__write", writeOn && !double.IsNaN(w) && w != 0 ? 1 : 0, "");
            }
        }
        static Conditions Json(Conditions c) => IO.Json.Clone(c);

        /// <summary>Adds the script's output channels and states to the run (by time), drops the samples outside the write condition,
        /// and notes the script's messages.</summary>
        public void MergeInto(SimResult r)
        {
            foreach (var e in Errors) r.Notes.Add("Script: " + e);
            foreach (var msg in Messages) r.Notes.Add("Script: " + msg);
            var t = r["time"]; var sr = rec.ToResult("script"); var st = sr["time"];
            if (t == null || st == null || st.Length < 2) return;
            foreach (var k in sr.Names.Where(n => n != "time" && n != "__write")) { var y = sr[k]; r.Ch[k] = t.Select(tt => Interp.Lin(tt, st, y)).ToArray(); r.Units[k] = sr.Units[k]; }
            var w = sr["__write"];
            if (w != null && w.Any(q => q < 0.5) && (writeCond != null || events.Any(e => e.Actions.Any(a => a.kind == "write"))))
            {
                var keep = t.Select(tt => w[Math.Max(0, Math.Min(w.Length - 1, Interp.Bracket(st, tt)))] > 0.5).ToArray();
                if (keep.Any(q => q)) foreach (var k in r.Names.ToList()) { var a = r.Ch[k]; r.Ch[k] = a.Where((v, i) => i < keep.Length && keep[i]).ToArray(); }
                r.Notes.Add($"Script: write condition kept {keep.Count(q => q)} of {keep.Length} samples.");
            }
        }

        /// <summary>The final state of the last run on this thread, saved into its result (Simulate dialogs can start from it).</summary>
        public static void SaveFinalState(SimResult r, Simulator sim, double[] x)
        {
            if (r == null || sim == null || x == null || x.Length < S.N) return;
            for (int k = 0; k < S.N; k++) r.Scalars["state:" + k] = x[k];
            r.Scalars["state:time"] = sim.Time; r.Scalars["state:distance"] = sim.Distance;
        }
        /// <summary>A run's saved final state (null when it has none).</summary>
        public static double[] StateOf(SimResult r)
        {
            if (r == null || !r.Scalars.ContainsKey("state:0")) return null;
            var x = new double[S.N]; for (int k = 0; k < S.N; k++) x[k] = r.Scalars.TryGetValue("state:" + k, out var v) ? v : 0; return x;
        }
    }
}
