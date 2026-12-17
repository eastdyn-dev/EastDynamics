// EastDynamics - the analysis catalogue (the Simulate menu): every analysis with its inputs (shown in its dialog), the
// engines it runs on, and how it runs. Suspension analyses run on the kinematic rig (Kernel A with the 15-DOF model's
// suspension forces) or the multibody K&C rig; full-vehicle analyses on the 15-DOF model or the multibody car (which
// streams its samples to the postprocessor's animation while it computes). Every result is tagged with its analysis
// and engine and goes to the results library.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using EastLap.Analysis;
using EastLap.Chrono;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.IO;
using EastLap.Model;

namespace EastLap.UI
{
    public sealed class AnalysisField
    {
        public string Key, Label, Unit = "", Help = ""; public object Value; public string[] Choices; public double Min = -1e6, Max = 1e6; public int Decimals = 1;
        public bool IsInt, IsBool, IsText; public bool IsChoice => Choices != null;
        public static AnalysisField Text(string key, string label, string v, string help = "") => new AnalysisField { Key = key, Label = label, Value = v ?? "", IsText = true, Help = help };
        public static AnalysisField Num(string key, string label, double v, string unit, double min, double max, int dec = 1, string help = "") => new AnalysisField { Key = key, Label = label, Value = v, Unit = unit, Min = min, Max = max, Decimals = dec, Help = help };
        public static AnalysisField Int(string key, string label, int v, int min, int max, string help = "") => new AnalysisField { Key = key, Label = label, Value = (double)v, Min = min, Max = max, Decimals = 0, IsInt = true, Help = help };
        public static AnalysisField Pick(string key, string label, int idx, string help, params string[] choices) => new AnalysisField { Key = key, Label = label, Value = Math.Max(0, Math.Min(choices.Length - 1, idx)), Choices = choices, Help = help };
    }

    public sealed class AnalysisInputs
    {
        readonly Dictionary<string, object> v = new Dictionary<string, object>(); readonly Dictionary<string, string[]> choices = new Dictionary<string, string[]>();
        public void Set(string k, object o) => v[k] = o;
        public object Get(string k) => v.TryGetValue(k, out var o) ? o : null;
        public void Choices(string k, string[] c) => choices[k] = c;
        public double D(string k) { var o = Get(k); return o is double d ? d : o is int i ? i : o is decimal m ? (double)m : double.NaN; }
        public int I(string k) => (int)Math.Round(D(k));
        public string Text(string k) => Get(k) as string ?? "";
        public int Idx(string k) { var o = Get(k); return o is int i ? i : o is double d ? (int)d : 0; }
        public string Pick(string k) => choices.TryGetValue(k, out var c) && Idx(k) >= 0 && Idx(k) < c.Length ? c[Idx(k)] : "";
        public string Describe(IEnumerable<AnalysisField> fields) => string.Join(", ", fields.Select(f => f.IsText ? $"{f.Label.ToLowerInvariant()} {Text(f.Key)}" : f.IsChoice ? $"{f.Label.ToLowerInvariant()} {Pick(f.Key).ToLowerInvariant()}" : $"{f.Label.ToLowerInvariant()} {D(f.Key).ToString(f.IsInt ? "F0" : "0.###")}{(f.Unit != "" ? " " + f.Unit : "")}"));
    }

    public sealed class AnalysisRun
    {
        public AppState S; public VehicleModel M; public AnalysisInputs In; public string Engine = "", Output = ""; public Action<string, double> P; public CancellationToken Ct;
        /// <summary>Set by the runner for multibody full-vehicle runs: the samples stream into it as the engine computes.</summary>
        public LiveRun Live;
        public bool Multibody => Engine.StartsWith("Multibody");
        public LapResult Lap;   // a 15-DOF lap computed on the way (course events)
    }

    public sealed class AnalysisDef
    {
        public string Key, Menu, Sub, Title, About, Category; public string[] Engines = new string[0];
        /// <summary>Suspension rig result (the 3-D view shows the K&amp;C rig) / vehicle time history (the car driving) / a table or report only.</summary>
        public bool Rig, Vehicle;
        public Func<AppState, List<AnalysisField>> Fields = s => new List<AnalysisField>();
        public Func<AnalysisRun, SimResult> Run;
        /// <summary>Default name for the result.</summary>
        public string Prefix = "test";
    }

    public static class Catalogue
    {
        public const string Kin = "Kinematic rig (Kernel A)", MbRig = "Multibody K&C rig", Dof = "15-DOF model", Mb = "Multibody car (Project Chrono)", PartSolver = "Part-load solver (rigid bodies, least squares)";
        static readonly HashSet<string> PartLoadKinds = new HashSet<string> { "fv.lap", "fv.step_steer", "fv.ramp_steer", "fv.sine_steer", "fv.sine_dwell", "fv.swept_sine", "fv.constant_radius", "fv.acceleration", "fv.braking", "fv.iso_road", "fv.kerb", "fv.kerbed_lap" };
        /// <summary>15-DOF runs in the results library that the part-load solver can read (newest first).</summary>
        public static List<(string id, string label)> PartLoadSources(AppState s)
        {
            var l = new List<(string, string)>();
            try { foreach (var m in s.Store.Runs.Where(q => PartLoadKinds.Contains(q.Kind) && (q.Tags ?? "").IndexOf("Multibody", StringComparison.OrdinalIgnoreCase) < 0).OrderByDescending(q => q.Created).Take(40)) l.Add((m.Id, $"{m.Name}  ({m.Created})")); } catch { }
            return l;
        }
        /// <summary>Time-history runs in the results library (newest first).</summary>
        public static List<(string id, string label)> SpectrumSources(AppState s)
        {
            var l = new List<(string, string)>();
            try { foreach (var m in s.Store.Runs.Where(q => q.Kind != null && q.Kind.StartsWith("fv.") && q.Kind != "fv.linear" && q.Kind != "fv.spectrum" && q.Kind != "fv.static" && q.Kind != "fv.part_loads").OrderByDescending(q => q.Created).Take(60)) l.Add((m.Id, $"{m.Name}  ({m.Created})")); } catch { }
            return l;
        }
        static string Safe(string n) => string.Concat((n ?? "run").Select(ch => char.IsLetterOrDigit(ch) || ch == '_' || ch == '-' || ch == ' ' ? ch : '_')).Trim();
        public static readonly List<AnalysisDef> All = Build();
        public static AnalysisDef Find(string key) => All.FirstOrDefault(a => a.Key == key);
        public static readonly string[] Tracks = { "Project track", "Calder Park (built in)", "FSAE-A 2026 course (The Bend)", "Theoretical course" };
        public static readonly string[] CategoryOrder = { "Suspension", "Handling", "Cornering", "Straight line", "Course", "Ride & kerbs", "Quasi-static", "Frequency", "Other" };

        public static Track TrackOf(AppState S, int i)
        {
            switch (i)
            {
                case 1: return Track.FromCsv(Examples.DefaultTrack(), S.Sim, "Calder Park");
                case 2: { var t = TrackBuilder.Build(TrackBuilder.Bend2026()).Track; t.Name = "FSAE-A 2026 (The Bend)"; return t; }
                case 3: { var t = TrackBuilder.Build(TrackBuilder.Blank()).Track; t.Name = "Theoretical course"; return t; }
                default: return S.Track();
            }
        }

        // ------------------------------------------------------------------ helpers
        static double RackFromSteeringWheel(AnalysisRun r, double swDeg)
        {
            double perRev = r.S.Vehicle.Steering.RackMmPerRev > 0 ? r.S.Vehicle.Steering.RackMmPerRev : 87.9;
            double sg = Math.Sign(r.M.RackFor(0.02) - r.M.RackFor(0)); if (sg == 0) sg = 1;
            return sg * swDeg / 360 * perRev;
        }
        static ChronoResult MbRaw(AnalysisRun r, string spec, string what)
        {
            bool set = false; ChronoResult res;
            using (var car = new ChronoCar(r.M))
                res = car.Run(spec, fr => { r.P?.Invoke(what, fr); return !r.Ct.IsCancellationRequested; }, r.Output,
                    r.Live == null ? null : (Func<string[], double[], bool>)((names, row) => { if (!set) { r.Live.SetNames(names); set = true; } r.Live.AddRaw(row); return !r.Ct.IsCancellationRequested; }));
            if (res.Cancelled || r.Ct.IsCancellationRequested) throw new OperationCanceledException();
            return res;
        }
        static SimResult RunMb(AnalysisRun r, string spec, string what)
        {
            var res = MbRaw(r, spec, what); var c = res.Channels;
            foreach (var kv in res.Numbers) if (!c.Scalars.ContainsKey(kv.Key)) c.Scalars[kv.Key] = kv.Value;
            c.Notes.Add($"Multibody car (Project Chrono): {res.WallSeconds:F0} s to compute.");
            return c;
        }
        /// <summary>When the steering input starts (the first sample where the road-wheel steer has moved).</summary>
        static double SteerStart(SimResult r)
        {
            var t = r["time"]; var st = r["steer"]; if (t == null || st == null || t.Length == 0) return 1;
            double s0 = st[0], amp = st.Max(v => Math.Abs(v - s0)); for (int i = 0; i < t.Length; i++) if (Math.Abs(st[i] - s0) > 0.02 * amp) return t[i];
            return t[0];
        }
        static SimResult Finish(SimResult r, AnalysisDef d, AnalysisRun run, string x)
        {
            AnalysisTags.Tag(r, d.Key, run.Engine, x, null, d.Title); r.Name = run.Output;
            r.Notes.Add($"{d.Title} on the {run.Engine.ToLowerInvariant()}.");
            return r;
        }
        /// <summary>Where the lower wishbone chassis pickups sit, for measuring the ride height on the chassis.</summary>
        static string Pickups(AppState s)
        {
            try
            {
                var v = s.Vehicle; double f = Alignment.PickupHeight(v, "front") - v.FrontSprings.RideHeightOffset, r = Alignment.PickupHeight(v, "rear") - v.RearSprings.RideHeightOffset;
                return Stats.Finite(f) && Stats.Finite(r) ? $"In the design position the lower wishbone chassis pickups are {f:F1} mm (front) and {r:F1} mm (rear) above the ground: measured there, the ride height does not depend on the floor. The result gives them for every setup." : "";
            }
            catch { return ""; }
        }
        static AnalysisField SpeedF(double v) => AnalysisField.Num("speed", "Speed", v, "km/h", 5, 200, 0, "Held by a speed controller through the manoeuvre.");
        static AnalysisField SwF(string key, string label, double v) => AnalysisField.Num(key, label, v, "deg", -720, 720, 0, "Steering-wheel angle (+ = to the left), turned into rack travel with the rack's mm per revolution.");

        static List<AnalysisDef> Build()
        {
            var L = new List<AnalysisDef>();
            // ================================================================ suspension analyses (the K&C rig)
            Func<AppState, AnalysisField> axleF = s => AnalysisField.Pick("axle", "Axle", 0, "The axle on the rig (the multibody rig measures both; the results are for this one).", "Front", "Rear");
            SimResult Susp(AnalysisRun run, AnalysisDef d, SuspensionTest? kin)
            {
                string axle = run.In.Idx("axle") == 1 ? "rear" : "front";
                if (!run.Multibody && kin != null)
                {
                    run.P?.Invoke(d.Title, 0.1);
                    var setup = new SuspensionSetup { Axle = axle, BumpMm = run.In.D("bump"), ReboundMm = run.In.D("rebound"), Steps = run.In.I("steps"), RackMm = run.In.D("rack") };
                    if (kin == SuspensionTest.OppositeTravel) setup.BumpMm = setup.ReboundMm = run.In.D("travel");
                    if (kin == SuspensionTest.Steering) { setup.RackRangeMm = run.In.D("range"); setup.WheelTravelMm = run.In.D("height"); }
                    if (double.IsNaN(setup.BumpMm)) setup.BumpMm = 40; if (double.IsNaN(setup.ReboundMm)) setup.ReboundMm = 40; if (double.IsNaN(setup.RackMm)) setup.RackMm = 0;
                    var r = SuspensionAnalysis.Run(run.M, kin.Value, setup, run.Ct); r.Name = run.Output; AnalysisTags.Tag(r, d.Key, Kin, AnalysisTags.X(r), axle, d.Title); return r;
                }
                var tests = RigAnalysis.TestsFor(d.Key); int pts = Math.Max(5, Math.Min(41, run.In.I("steps"))); if (pts % 2 == 0) pts++;
                double heave = Math.Max(Math.Abs(run.In.D("bump")), Math.Abs(run.In.D("rebound"))); if (!Stats.Finite(heave) || heave <= 0) heave = 40;
                double track = Math.Abs(run.M.T.Axles[axle == "rear" ? 1 : 0].L.D.WC.Y) * 2, trv = run.In.D("travel"); double roll = Stats.Finite(trv) ? Math.Atan2(2 * trv, track) * Geo.Rad : 2.5;
                double f = Stats.Finite(run.In.D("force")) ? run.In.D("force") : 1000, mz = Stats.Finite(run.In.D("moment")) ? run.In.D("moment") : 100;
                var rr = MbRaw(run, ChronoSpecs.KandC(run.S.Sim, tests, pts, heave, roll, f, mz, Stats.Finite(run.In.D("rack")) ? run.In.D("rack") : double.NaN), "Multibody K&C rig");
                var res = RigAnalysis.Convert(rr, run.M, d.Key, axle, d.Title); res.Name = run.Output; return res;
            }
            {
                var d = new AnalysisDef { Key = "susp.parallel", Menu = "Suspension Analysis", Title = "Parallel Wheel Travel", Category = "Suspension", Rig = true, Prefix = "parallel", Engines = new[] { Kin, MbRig },
                    About = "Both wheels of the axle move together through bump and rebound, the body held. Measures camber and toe (bump steer), caster, kingpin, scrub and trail, track and wheelbase change, roll centre, swing arms, anti-dive / lift / squat, wheel and ride rates and motion ratios." };
                d.Fields = s => new List<AnalysisField> { axleF(s), AnalysisField.Num("bump", "Bump travel", 40, "mm", 1, 120, 0), AnalysisField.Num("rebound", "Rebound travel", 40, "mm", 1, 120, 0), AnalysisField.Int("steps", "Number of steps", 41, 5, 201, "The multibody rig uses at most 41."), AnalysisField.Num("rack", "Rack position", 0, "mm", -60, 60, 1, "Held during the travel (steered axle).") };
                d.Run = r => Susp(r, d, SuspensionTest.ParallelTravel); L.Add(d);
            }
            {
                var d = new AnalysisDef { Key = "susp.opposite", Menu = "Suspension Analysis", Title = "Opposite Wheel Travel", Category = "Suspension", Rig = true, Prefix = "opposite", Engines = new[] { Kin, MbRig },
                    About = "The wheels move equal and opposite (body roll), the body held. Measures the roll stiffness of the axle (springs, rockers and anti-roll bar), roll camber and roll steer, and the roll centre's height and lateral movement." };
                d.Fields = s => new List<AnalysisField> { axleF(s), AnalysisField.Num("travel", "Wheel travel each side", 30, "mm", 1, 100, 0, "The multibody rig rolls the pads by the matching angle."), AnalysisField.Int("steps", "Number of steps", 41, 5, 201) };
                d.Run = r => Susp(r, d, SuspensionTest.OppositeTravel); L.Add(d);
            }
            {
                var d = new AnalysisDef { Key = "susp.single", Menu = "Suspension Analysis", Title = "Single Wheel Travel", Category = "Suspension", Rig = true, Prefix = "single", Engines = new[] { Kin },
                    About = "One wheel moves, the other stays at design height. The wheel rate includes the anti-roll bar; the load change on the other wheel shows the coupling between the sides." };
                d.Fields = s => new List<AnalysisField> { axleF(s), AnalysisField.Num("bump", "Bump travel", 40, "mm", 1, 120, 0), AnalysisField.Num("rebound", "Rebound travel", 40, "mm", 1, 120, 0), AnalysisField.Int("steps", "Number of steps", 41, 5, 201), AnalysisField.Num("rack", "Rack position", 0, "mm", -60, 60, 1) };
                d.Run = r => Susp(r, d, SuspensionTest.SingleTravel); L.Add(d);
            }
            {
                var d = new AnalysisDef { Key = "susp.steering", Menu = "Suspension Analysis", Title = "Steering", Category = "Suspension", Rig = true, Prefix = "steering", Engines = new[] { Kin, MbRig },
                    About = "The rack is swept lock to lock with the wheels at a fixed height. Measures the wheel angles, Ackermann, the steering ratio, the turning circle, and camber, caster and scrub with steer." };
                d.Fields = s => new List<AnalysisField> { AnalysisField.Num("range", "Rack travel either side", Math.Max(1, s.Vehicle.Steering.MaxRackTravel), "mm", 1, 80, 1), AnalysisField.Num("height", "Wheel height (travel)", 0, "mm", -60, 60, 0, "Kinematic rig only."), AnalysisField.Int("steps", "Number of steps", 41, 5, 201) };
                d.Run = r => Susp(r, d, SuspensionTest.Steering); L.Add(d);
            }
            {
                var d = new AnalysisDef { Key = "susp.compliance", Menu = "Suspension Analysis", Title = "Compliance (Static Loads)", Category = "Suspension", Rig = true, Prefix = "compliance", Engines = new[] { MbRig },
                    About = "Lateral force, longitudinal (braking) force, aligning moment and traction force applied at the contact patches of the multibody car on the rig. Measures toe and camber compliance, contact-patch and wheel-centre compliance and brake / traction jacking, with the link loads." };
                d.Fields = s => new List<AnalysisField> { axleF(s), AnalysisField.Num("force", "Force at each contact patch", 1000, "N", 50, 5000, 0), AnalysisField.Num("moment", "Aligning moment", 100, "N m", 5, 1000, 0), AnalysisField.Int("steps", "Number of steps per sweep", 11, 5, 41) };
                d.Run = r => Susp(r, d, null); L.Add(d);
            }

            // ================================================================ full-vehicle: open-loop steering
            SimResult Steer(AnalysisRun run, AnalysisDef d, string type, double rackMm, double duration, double ramp, double freq = 0.5, double f0 = 0.2, double f1 = 4, bool dwell = false)
            {
                double v = run.In.D("speed");
                SimResult r = run.Multibody
                    ? RunMb(run, ChronoSpecs.Steer(type, run.S.Sim, v, rackMm, duration, freq, f0, f1, dwell, ramp), "Multibody " + d.Title.ToLowerInvariant())
                    : EngineCompare.Run15Dof(run.M, type, v, rackMm, duration, 1.0, ramp, freq, f0, f1, dwell, 100, fr => { run.P?.Invoke(d.Title, fr); return !run.Ct.IsCancellationRequested; });
                if (run.Ct.IsCancellationRequested) throw new OperationCanceledException();
                return r;
            }
            {
                var d = new AnalysisDef { Key = "fv.torque_steer", Menu = "Full-Vehicle Analysis", Sub = "Open-Loop Steering Events", Title = "Steering by Torque (Step or Hands Off)", Category = "Handling", Vehicle = true, Prefix = "torque_steer", Engines = new[] { Dof },
                    About = "The driver holds the steering wheel by torque instead of angle: the wheel, column, assist and rack are free and move with the tyres' aligning moments. A torque step from straight running gives the steering sensitivity (g per N m) and torque per g; a release from a steady turn (hands off) gives the return time, overshoot and damping of the steering." };
                d.Fields = s => new List<AnalysisField>
                {
                    SpeedF(60), AnalysisField.Pick("mode", "Test", 0, "", "Torque step from straight running", "Release (hands off) from a steady turn"),
                    AnalysisField.Num("torque", "Hand torque (step)", 4, "N m", -40, 40, 1, "+ = turning the wheel to the left."),
                    SwF("sw", "Steering wheel before release", 60),
                    AnalysisField.Num("rise", "Torque rise time", 0.1, "s", 0.01, 2, 2), AnalysisField.Num("duration", "Duration after the step / release", 4, "s", 0.5, 20, 1)
                };
                d.Run = run =>
                {
                    double perDeg = RackFromSteeringWheel(run, 1);
                    var r = EastLap.Analysis.TorqueSteer.Run(run.M, run.In.Idx("mode"), run.In.D("speed"), run.In.D("torque"), run.In.D("sw"), run.In.D("rise"), run.In.D("duration"), perDeg, 2,
                        f => { run.P?.Invoke("15-DOF steering by torque", f); return !run.Ct.IsCancellationRequested; });
                    return Finish(r, d, run, "time");
                };
                L.Add(d);
            }
            {
                var d = new AnalysisDef { Key = "fv.step_steer", Menu = "Full-Vehicle Analysis", Sub = "Open-Loop Steering Events", Title = "Step Steer", Category = "Handling", Vehicle = true, Prefix = "step_steer", Engines = new[] { Dof, Mb },
                    About = "A quick steering step at a held speed (ISO 7401). Measures the steady yaw-rate and lateral-acceleration gains, the response and peak times, overshoot, and the roll, sideslip and understeer gradients." };
                d.Fields = s => new List<AnalysisField> { SpeedF(50), SwF("sw", "Steering wheel step", 40), AnalysisField.Num("rise", "Rise time", 0.15, "s", 0.02, 2, 2), AnalysisField.Num("duration", "Duration after the step", 4, "s", 1, 20, 1) };
                d.Run = run => { var r = Steer(run, d, "step_steer", RackFromSteeringWheel(run, run.In.D("sw")), run.In.D("duration"), run.In.D("rise")); EventMetrics.StepSteer(r); return Finish(r, d, run, "time"); }; L.Add(d);
            }
            {
                var d = new AnalysisDef { Key = "fv.ramp_steer", Menu = "Full-Vehicle Analysis", Sub = "Open-Loop Steering Events", Title = "Ramp Steer", Category = "Handling", Vehicle = true, Prefix = "ramp_steer", Engines = new[] { Dof, Mb },
                    About = "The steering wheel turns at a steady rate at a held speed, through the linear range towards the limit. Measures the understeer, roll and sideslip gradients against lateral acceleration and the maximum lateral acceleration." };
                d.Fields = s => new List<AnalysisField> { SpeedF(60), AnalysisField.Num("rate", "Steering wheel rate", 30, "deg/s", 1, 500, 0), SwF("sw", "Final steering wheel angle", 150) };
                d.Run = run => { double ramp = Math.Abs(run.In.D("sw")) / Math.Max(1, run.In.D("rate")); var r = Steer(run, d, "step_steer", RackFromSteeringWheel(run, run.In.D("sw")), ramp + 1.5, ramp); EventMetrics.ConstantRadius(r); return Finish(r, d, run, "time"); }; L.Add(d);
            }
            {
                var d = new AnalysisDef { Key = "fv.sine_steer", Menu = "Full-Vehicle Analysis", Sub = "Open-Loop Steering Events", Title = "Sine Steer", Category = "Handling", Vehicle = true, Prefix = "sine_steer", Engines = new[] { Dof, Mb },
                    About = "One period of sinusoidal steering at a held speed (a single lane change). Measures the peak yaw rate and lateral acceleration and how far the yaw rate lags the steering." };
                d.Fields = s => new List<AnalysisField> { SpeedF(60), SwF("sw", "Steering wheel amplitude", 40), AnalysisField.Num("freq", "Frequency", 0.5, "Hz", 0.1, 5, 2) };
                d.Run = run =>
                {
                    double fq = run.In.D("freq"); var r = Steer(run, d, "sine_steer", RackFromSteeringWheel(run, run.In.D("sw")), 1 / fq + 2.5, 0.15, fq);
                    var t = r["time"]; var st = r["steer"]; var yr = r["yaw_rate"]; var ay = r["ay"];
                    if (t != null && st != null && yr != null)
                    {
                        int ist = Array.IndexOf(st, st.Max()), iyr = Array.IndexOf(yr, yr.Max()); r.Scalars["yaw_rate_peak"] = yr.Max(v => Math.Abs(v)); r.Scalars["yaw_rate_lag"] = (t[iyr] - t[ist]) * 1000;
                        if (ay != null) { r.Scalars["ay_peak"] = ay.Max(v => Math.Abs(v)); r.Scalars["ay_lag"] = (t[Array.IndexOf(ay, ay.Max())] - t[ist]) * 1000; }
                    }
                    return Finish(r, d, run, "time");
                };
                L.Add(d);
            }
            {
                var d = new AnalysisDef { Key = "fv.sine_dwell", Menu = "Full-Vehicle Analysis", Sub = "Open-Loop Steering Events", Title = "Sine with Dwell", Category = "Handling", Vehicle = true, Prefix = "sine_dwell", Engines = new[] { Dof, Mb },
                    About = "The FMVSS 126 / UN R13-H stability manoeuvre: three quarters of a sine with a 0.5 s dwell at the second peak. Measures the yaw-rate ratios 1.00 s and 1.75 s after the steering ends and the lateral displacement." };
                d.Fields = s => new List<AnalysisField> { SpeedF(80), SwF("sw", "Steering wheel amplitude", 60), AnalysisField.Num("freq", "Frequency", 0.7, "Hz", 0.2, 2, 2) };
                d.Run = run => { double fq = run.In.D("freq"); var r = Steer(run, d, "sine_steer", RackFromSteeringWheel(run, run.In.D("sw")), 1 / fq + 3.5, 0.15, fq, dwell: true); EventMetrics.SineDwell(r, SteerStart(r), fq); return Finish(r, d, run, "time"); }; L.Add(d);
            }
            {
                var d = new AnalysisDef { Key = "fv.swept_sine", Menu = "Full-Vehicle Analysis", Sub = "Open-Loop Steering Events", Title = "Swept-Sine Steer", Category = "Handling", Vehicle = true, Prefix = "swept_sine", Engines = new[] { Dof, Mb },
                    About = "A steering sweep from low to high frequency at a held speed (ISO 7401 frequency response). Measures the gain and phase of yaw rate, lateral acceleration, roll and sideslip to the steer, the yaw bandwidth and the delay at 1 Hz." };
                d.Fields = s => new List<AnalysisField> { SpeedF(60), SwF("sw", "Steering wheel amplitude", 20), AnalysisField.Num("f0", "Start frequency", 0.2, "Hz", 0.05, 5, 2), AnalysisField.Num("f1", "End frequency", 4, "Hz", 0.5, 10, 2), AnalysisField.Num("duration", "Sweep duration", 20, "s", 5, 60, 0) };
                d.Run = run =>
                {
                    double f0 = run.In.D("f0"), f1 = run.In.D("f1"), dur = run.In.D("duration");
                    var r = Steer(run, d, "freq_sweep", RackFromSteeringWheel(run, run.In.D("sw")), dur, 0.15, 0.5, f0, f1);
                    double t0 = SteerStart(r); r.Scalars["sweep_start"] = t0; r.Scalars["sweep_end"] = t0 + dur; r.Scalars["sweep_f0"] = f0; r.Scalars["sweep_f1"] = f1;
                    EventMetrics.FrequencyResponse(r, f0, f1, t0, t0 + dur);
                    return Finish(r, d, run, "time");
                };
                L.Add(d);
            }
            // ================================================================ cornering, straight line
            {
                var d = new AnalysisDef { Key = "fv.constant_radius", Menu = "Full-Vehicle Analysis", Sub = "Cornering Events", Title = "Constant-Radius Cornering", Category = "Cornering", Vehicle = true, Prefix = "constant_radius", Engines = new[] { Dof, Mb },
                    About = "The driver holds a circle while the speed ramps slowly up (steady-state cornering, ISO 4138). Measures the understeer, roll, sideslip and steer gradients against lateral acceleration, the front load transfer distribution and the limit." };
                d.Fields = s => new List<AnalysisField> { AnalysisField.Num("radius", "Radius", 9.125, "m", 3, 200, 3), AnalysisField.Num("v0", "Start speed", 20, "km/h", 5, 150, 0), AnalysisField.Num("v1", "End speed", 60, "km/h", 10, 250, 0), AnalysisField.Num("laps", "Laps", 3, "", 0.5, 20, 1), AnalysisField.Pick("dir", "Direction", 0, "", "Left", "Right") };
                d.Run = run =>
                {
                    bool left = run.In.Idx("dir") == 0; SimResult r;
                    if (run.Multibody) r = RunMb(run, ChronoSpecs.ConstantRadius(run.S.Sim, run.In.D("radius"), run.In.D("v0"), run.In.D("v1"), run.In.D("laps"), left), "Multibody constant radius");
                    else { run.P?.Invoke("15-DOF on the circle", 0.2); r = Events15Dof.ConstantRadius(run.M, run.S.Sim, run.In.D("radius"), run.In.D("v0"), run.In.D("v1"), run.In.D("laps"), left, run.Ct); }
                    EventMetrics.ConstantRadius(r); r.Scalars["radius"] = run.In.D("radius"); return Finish(r, d, run, "time");
                };
                L.Add(d);
            }
            {
                var d = new AnalysisDef { Key = "fv.acceleration", Menu = "Full-Vehicle Analysis", Sub = "Straight-Line Events", Title = "Acceleration", Category = "Straight line", Vehicle = true, Prefix = "acceleration", Engines = new[] { Dof, Mb },
                    About = "Full throttle from rest in a straight line (the FSAE acceleration event over 75 m by default). Measures the time over the distance, 0-100 km/h, peak and mean acceleration and the pitch gradient." };
                d.Fields = s => new List<AnalysisField> { AnalysisField.Num("distance", "Distance", 75, "m", 10, 1000, 0) };
                d.Run = run =>
                {
                    double dist = run.In.D("distance"); SimResult r;
                    if (run.Multibody) r = RunMb(run, ChronoSpecs.Straight(run.S.Sim, "accel", 0.5, dist), "Multibody acceleration");
                    else { run.P?.Invoke("15-DOF acceleration", 0.3); var res = LapSim.Acceleration(run.M, run.S.Sim, dist, run.Ct); r = res.run; r.Scalars["event_time"] = res.time; }
                    EventMetrics.Straight(r, false); return Finish(r, d, run, "time");
                };
                L.Add(d);
            }
            {
                var d = new AnalysisDef { Key = "fv.braking", Menu = "Full-Vehicle Analysis", Sub = "Straight-Line Events", Title = "Braking", Category = "Straight line", Vehicle = true, Prefix = "braking", Engines = new[] { Dof, Mb },
                    About = "Full braking from a speed to rest in a straight line (ABS as set on the car). Measures the stopping distance and time, mean and peak deceleration and the pitch gradient." };
                d.Fields = s => new List<AnalysisField> { AnalysisField.Num("v0", "Initial speed", 80, "km/h", 10, 250, 0) };
                d.Run = run =>
                {
                    double v0 = run.In.D("v0"); SimResult r;
                    if (run.Multibody) r = RunMb(run, ChronoSpecs.Straight(run.S.Sim, "brake", v0, Math.Max(40, v0 * v0 / 3.6 / 3.6 / 9.81)), "Multibody braking");
                    else { var res = Calculations.StraightLine(run.M, run.S.Sim, v0, run.P, run.Ct); r = res.Brake ?? throw new InvalidOperationException("The 15-DOF braking run did not complete."); }
                    EventMetrics.Straight(r, true); return Finish(r, d, run, "time");
                };
                L.Add(d);
            }
            // ================================================================ course events
            {
                var d = new AnalysisDef { Key = "fv.lap", Menu = "Full-Vehicle Analysis", Sub = "Course Events", Title = "Lap", Category = "Course", Vehicle = true, Prefix = "lap", Engines = new[] { Dof, Mb },
                    About = "A lap of a track. The 15-DOF model builds the g-g-v envelope, plans the line and speed and drives the lap (path-following driver or NMPC). The multibody car drives the 15-DOF lap's line and speed plan, shown live while it computes." };
                d.Fields = s => new List<AnalysisField> { AnalysisField.Pick("track", "Track", 0, "", Tracks), AnalysisField.Pick("driver", "15-DOF driver", 0, "NMPC plans the controls over a horizon on the same model (slower, usually quicker).", "Path-following driver", "NMPC") };
                d.Run = run =>
                {
                    var tr = TrackOf(run.S, run.In.Idx("track")); var sim = Json.Clone(run.S.Sim);
                    var env = run.S.Envelope((m, f) => run.P?.Invoke(m, 0.3 * f), run.Ct);
                    var lap = LapSim.Run(run.M, tr, sim, new LapOptions { Name = run.Output, Controller = run.In.Idx("driver") == 1, Envelope = env }, (m, f) => run.P?.Invoke(m, 0.3 + 0.5 * f), run.Ct);
                    run.Lap = lap; if (lap?.Transient == null) throw new InvalidOperationException("The 15-DOF lap did not finish.");
                    SimResult r;
                    if (run.Multibody) { r = RunMb(run, ChronoSpecs.Lap(sim, lap.Plan.Line, lap.Plan.LineV, lap.Plan.LineAx), "Multibody lap"); EventMetrics.Lap(r, r.Scalars.TryGetValue("lap_time", out var lt) ? lt : double.NaN); }
                    else { r = lap.Transient; EventMetrics.Lap(r, lap.TransientLapTime); }
                    r.Scalars["plan_lap_time"] = lap.PlanLapTime; r.Notes.Add($"Track: {tr.Name} ({tr.Length:F0} m). 15-DOF driver: {lap.Controller}."); r.Notes.Add("track=" + run.In.Idx("track"));
                    if (run.Multibody && r["x"] != null && r["y"] != null && r["heading"] != null && tr.Cones.Count > 0)
                    {
                        // the multibody car's own path against the cones
                        var cr = ConeCheck.Run(tr, r["x"], r["y"], r["heading"].Select(q => q * Geo.Deg).ToArray(), r["time"], lap.Env?.Lock);
                        r.Scalars["cones_struck"] = cr.Hits.Count; r.Scalars["cone_penalty"] = cr.PenaltyS;
                        if (r.Scalars.TryGetValue("lap_time", out var mlt) && Stats.Finite(mlt)) r.Scalars["lap_time_penalised"] = mlt + cr.PenaltyS;
                        r.Notes.Add($"Multibody lap: {cr.Describe()}.");
                    }
                    foreach (var n in lap.Notes) r.Notes.Add(n);
                    return Finish(r, d, run, "distance");
                };
                L.Add(d);
            }
            {
                var d = new AnalysisDef { Key = "fv.fsae", Menu = "Full-Vehicle Analysis", Sub = "Course Events", Title = "FSAE Dynamic Events", Category = "Course", Prefix = "fsae_events", Engines = new[] { Dof },
                    About = "The FSAE dynamic events on the 15-DOF model: acceleration, skidpad, autocross on the chosen course and endurance (laps to the endurance distance, with the energy). For points, open Tools > FSAE points estimator." };
                d.Fields = s => new List<AnalysisField> { AnalysisField.Pick("track", "Autocross / endurance course", 2, "", Tracks), AnalysisField.Pick("method", "Method", 0, "", "Transient laps (driver)", "Envelope and speed plan (faster)") };
                d.Run = run =>
                {
                    var tr = TrackOf(run.S, run.In.Idx("track")); run.P?.Invoke("FSAE events", 0.1);
                    var ev = TransientEventSim.Events(run.S.Vehicle, run.S.Sim, tr, null, run.In.Idx("method") == 0 ? EventEngine.FullTransient : EventEngine.Envelope14Dof, run.Output, run.S.Tables(), run.Ct);
                    var r = new SimResult { Name = run.Output };
                    r.Scalars["accel_time"] = ev.Acc; r.Scalars["skidpad_time"] = ev.Skid; r.Scalars["autocross_time"] = ev.Auto; r.Scalars["endurance_time"] = ev.End; r.Scalars["endurance_energy"] = ev.E;
                    r.Notes.Add($"Course: {tr.Name} ({tr.Length:F0} m); {ev.Source}. Endurance: {run.S.Sim.EnduranceDistance / 1000:F1} km.");
                    return Finish(r, d, run, "");
                };
                L.Add(d);
            }
            // ================================================================ setup optimisation
            {
                var d = new AnalysisDef { Key = "opt.setup", Menu = "Full-Vehicle Analysis", Sub = "Optimisation", Title = "Setup Optimisation", Category = "Course", Prefix = "setup_opt", Engines = new[] { Dof },
                    About = "Finds the ride heights, spring rates and static toe (camber is left alone) that give the quickest lap of a course with the 15-DOF model. Each setup is made the way the car is adjusted (spring platforms for ride height, the upright turned about its kingpin for toe), its envelope built and the lap planned in it (or driven), scored on lap time plus 2 s per cone. The ride heights stay inside their window (roll centres), and the roll gradient of every setup is worked out (and can be limited). The baseline and the best setup are then driven as transient laps." };
                d.Fields = s => new List<AnalysisField>
                {
                    AnalysisField.Pick("track", "Course", 2, "", Tracks),
                    AnalysisField.Pick("vary", "Optimise", 0, "Camber is never changed.", "Ride heights, springs and toe", "Ride heights and springs", "Springs and toe", "Springs only", "Toe only", "Ride heights only"),
                    AnalysisField.Pick("method", "Score each setup on", 0, "The planned lap is smooth and quick to compute; the transient lap is what the 15-DOF driver does (slower, a little noisy).", "Planned lap in the envelope (faster)", "Transient lap (path-following driver)"),
                    AnalysisField.Num("rh_f", "Front ride height of the model now", 35, "mm", 5, 150, 1, "Bottom of the chassis to the ground with the car at its design position (the hardpoints as drawn) and no ride height offset. " + Pickups(s)),
                    AnalysisField.Num("rh_r", "Rear ride height of the model now", 35, "mm", 5, 150, 1, "As above, at the rear."),
                    AnalysisField.Num("rh_min", "Lowest ride height", 35, "mm", 5, 150, 1, "Window for both axles (roll centre heights)."),
                    AnalysisField.Num("rh_max", "Highest ride height", 40, "mm", 5, 150, 1),
                    AnalysisField.Num("heave", "Heave (or corner) spring range, either way", 50, "%", 5, 90, 0),
                    AnalysisField.Num("roll_down", "Roll spring range, softer", 30, "%", 0, 90, 0),
                    AnalysisField.Num("roll_up", "Roll spring range, stiffer", 150, "%", 5, 400, 0, "Stiffer in roll is allowed further: a lower roll gradient."),
                    AnalysisField.Num("toe", "Toe range, either way", 0.5, "deg", 0.05, 3, 2),
                    AnalysisField.Pick("rear_toe", "Rear toe", 0, "A lap simulation likes rear toe out in tight hairpins (the loaded outside rear wheel steers against the fronts); a driver usually does not like the car it gives.", "Toe in or zero only", "Toe out allowed"),
                    AnalysisField.Num("max_rg", "Highest roll gradient allowed", 0, "deg/g", 0, 5, 2, "0 = no limit. Over the limit each setup is penalised 20 s per deg/g, so the search stays under it."),
                    AnalysisField.Int("evals", "Most setups to try", 160, 10, 2000, "Each setup is one envelope and one lap: about 1-3 s each per core."),
                    AnalysisField.Pick("cones", "Cone penalty", 0, "", "2 s per cone (FSAE)", "None"),
                };
                d.Run = run =>
                {
                    var tr = TrackOf(run.S, run.In.Idx("track")); int vary = run.In.Idx("vary");
                    double D(string k, double def) { var x = run.In.D(k); return Stats.Finite(x) ? x : def; }
                    var o = new SetupOptions
                    {
                        RideHeights = vary == 0 || vary == 1 || vary == 5, Springs = vary <= 3, Toe = vary == 0 || vary == 2 || vary == 4, Transient = run.In.Idx("method") == 1,
                        RideNowF = D("rh_f", 37.5), RideNowR = D("rh_r", 37.5), RideMin = D("rh_min", 35), RideMax = D("rh_max", 40),
                        HeaveRangePct = D("heave", 50), RollDownPct = D("roll_down", 30), RollUpPct = D("roll_up", 150), ToeRangeDeg = D("toe", 0.5),
                        MaxRollGradient = D("max_rg", 0), MaxEvaluations = (int)D("evals", 160), ConePenalty = run.In.Idx("cones") == 0, RearToeOut = run.In.Idx("rear_toe") == 1,
                    };
                    var res = SetupOptimiser.Run(run.S.Vehicle, Json.Clone(run.S.Sim), tr, o, run.P, run.Ct);
                    var r = SetupOptimiser.ToResult(res, run.S.Vehicle); r.Notes.Add("track=" + run.In.Idx("track"));
                    return Finish(r, d, run, "evaluation");
                };
                L.Add(d);
            }
            // ================================================================ ride and kerbs
            {
                var d = new AnalysisDef { Key = "fv.kerb", Menu = "Full-Vehicle Analysis", Sub = "Ride and Kerb Events", Title = "Kerb Strike", Category = "Ride & kerbs", Vehicle = true, Prefix = "kerb", Engines = new[] { Mb },
                    About = "The multibody car runs over a kerb at a held speed. Measures the peak tension and compression of every link, the wheel-load range, wheel lift and travel (load cases for the FEA)." };
                d.Fields = s => new List<AnalysisField> { SpeedF(40), AnalysisField.Num("height", "Kerb height", 30, "mm", 5, 150, 0), AnalysisField.Num("length", "Kerb length", 2, "m", 0.3, 20, 1), AnalysisField.Pick("profile", "Profile", 1, "", "Trapezoid", "Sawtooth", "Sine bumps", "Step"), AnalysisField.Pick("side", "Side", 0, "", "Left", "Right", "Both") };
                d.Run = run =>
                {
                    var k = new KerbSpec { HeightMm = run.In.D("height"), Length = run.In.D("length"), Profile = (KerbProfile)run.In.Idx("profile") };
                    var r = RunMb(run, ChronoSpecs.Kerb(run.S.Sim, run.In.D("speed"), k, run.In.Pick("side").ToLowerInvariant(), 0, 30), "Multibody kerb strike");
                    EventMetrics.Ride(r); return Finish(r, d, run, "time");
                };
                L.Add(d);
            }
            {
                var d = new AnalysisDef { Key = "fv.iso_road", Menu = "Full-Vehicle Analysis", Sub = "Ride and Kerb Events", Title = "Rough Road (ISO 8608)", Category = "Ride & kerbs", Vehicle = true, Prefix = "iso_road", Engines = new[] { Dof, Mb },
                    About = "Straight ahead at a held speed over an ISO 8608 random road (separate left and right tracks). Measures the dynamic load coefficient of each wheel, wheel lift, travel and, on the multibody car, the peak link loads." };
                d.Fields = s => new List<AnalysisField> { SpeedF(60), AnalysisField.Pick("class", "Road class", 1, "", "A (very good)", "B (good)", "C (average)"), AnalysisField.Num("distance", "Distance", 100, "m", 20, 2000, 0), AnalysisField.Int("seed", "Random seed", 1, 1, 9999) };
                d.Run = run =>
                {
                    int cls = run.In.Idx("class") + 1; double dist = run.In.D("distance"), v = run.In.D("speed"); var prof = new RoadProfile(cls, dist + 80, run.In.I("seed")); SimResult r;
                    if (run.Multibody) r = RunMb(run, ChronoSpecs.Road(run.S.Sim, v, dist, cls, run.In.I("seed"), prof), "Multibody rough road");
                    else
                    {
                        double dt = 0.001, vv = v / 3.6; var sim = new Simulator(run.M, dt) { Road = prof }; var x = run.M.InitialState(vv); var c = new Controls(); var rec = new Recorder();
                        double integ = 0, t = 0; int n = (int)Math.Ceiling(dist / Math.Max(1, vv) / dt);
                        for (int k = 0; k < n; k++)
                        {
                            if (k % 5000 == 0) { run.Ct.ThrowIfCancellationRequested(); run.P?.Invoke("15-DOF rough road", (double)k / n); }
                            double e = vv - x[S.U]; integ = Math.Max(-1.5, Math.Min(1.5, integ + e * dt)); double cmd = 0.6 * e + 0.8 * integ;
                            c.Throttle = Math.Max(0, Math.Min(1, cmd)); c.Brake = Math.Max(0, Math.Min(1, -0.3 * cmd)); sim.Step(x, c); t += dt;
                            if (k % 10 == 0) Simulator.Record(rec, t, x, sim.Effective(c), sim.Outputs(x, c), run.M);
                        }
                        r = rec.ToResult(run.Output);
                    }
                    EventMetrics.Ride(r); return Finish(r, d, run, "time");
                };
                L.Add(d);
            }
            {
                var d = new AnalysisDef { Key = "fv.kerbed_lap", Menu = "Full-Vehicle Analysis", Sub = "Ride and Kerb Events", Title = "Lap over Apex Kerbs", Category = "Ride & kerbs", Vehicle = true, Prefix = "kerbed_lap", Engines = new[] { Mb },
                    About = "The multibody car drives the 15-DOF lap's line and speed plan with a kerb inside every corner tighter than a radius. Measures the peak link loads over the lap (the worst-case load cases)." };
                d.Fields = s => new List<AnalysisField> { AnalysisField.Pick("track", "Track", 0, "", Tracks), AnalysisField.Num("radius", "Kerb in corners tighter than", 25, "m", 5, 200, 0), AnalysisField.Num("height", "Kerb height", 30, "mm", 5, 150, 0), AnalysisField.Pick("profile", "Profile", 1, "", "Trapezoid", "Sawtooth", "Sine bumps", "Step") };
                d.Run = run =>
                {
                    var tr = TrackOf(run.S, run.In.Idx("track")); var sim = Json.Clone(run.S.Sim);
                    var lap = LapSim.Run(run.M, tr, sim, new LapOptions { Name = run.Output, Controller = false, Envelope = run.S.Envelope((m, f) => run.P?.Invoke(m, 0.2 * f), run.Ct) }, (m, f) => run.P?.Invoke(m, 0.2 + 0.2 * f), run.Ct);
                    if (lap?.Plan == null) throw new InvalidOperationException("The 15-DOF lap (line and speed plan) did not finish.");
                    var kerbs = ChronoSpecs.ApexKerbs(lap.Plan.Line, run.In.D("radius"), new KerbSpec { HeightMm = run.In.D("height"), Profile = (KerbProfile)run.In.Idx("profile") }, 0.15);
                    var r = RunMb(run, ChronoSpecs.Lap(sim, lap.Plan.Line, lap.Plan.LineV, lap.Plan.LineAx, kerbs), "Multibody lap over the kerbs");
                    EventMetrics.Ride(r); r.Scalars["kerbs"] = kerbs.Count; r.Notes.Add($"{kerbs.Count} kerbs on {tr.Name}."); r.Notes.Add("track=" + run.In.Idx("track"));
                    return Finish(r, d, run, "distance");
                };
                L.Add(d);
            }
            {
                var d = new AnalysisDef { Key = "fv.ride", Menu = "Full-Vehicle Analysis", Sub = "Ride and Kerb Events", Title = "Ride Modes and Frequency Response", Category = "Ride & kerbs", Prefix = "ride", Engines = new[] { Dof },
                    About = "The 15-DOF model linearised at a speed: the natural frequency and damping of each ride mode (heave, pitch, roll, wheel hop) and the frequency response of body motion and wheel load to road input." };
                d.Fields = s => new List<AnalysisField> { SpeedF(60), AnalysisField.Pick("input", "Road input", 0, "", "Heave (both tracks in phase)", "Roll (tracks out of phase)", "Front left wheel only", "Rear left wheel only") };
                d.Run = run =>
                {
                    var lm = RideAnalysis.Linearise(run.M, run.In.D("speed") / 3.6); var modes = RideAnalysis.Modes(lm);
                    var ic = new[] { RoadInput.Heave, RoadInput.Roll, RoadInput.FrontLeftOnly, RoadInput.RearLeftOnly }[Math.Max(0, Math.Min(3, run.In.Idx("input")))];
                    var frf = RideAnalysis.Frf(lm, ic, 0.3, 40, 240);
                    var r = new SimResult { Name = run.Output }; r.Ch["frequency"] = frf.F; r.Units["frequency"] = "Hz";
                    foreach (var kv in frf.Mag) { r.Ch[kv.Key] = kv.Value; r.Units[kv.Key] = frf.Units.TryGetValue(kv.Key, out var u) ? u : ""; }
                    foreach (var mo in modes) { var k = "mode_" + new string(mo.Name.ToLowerInvariant().Select(ch => char.IsLetterOrDigit(ch) ? ch : '_').ToArray()); r.Scalars[k + "_frequency"] = mo.FreqHz; r.Scalars[k + "_damping"] = mo.Zeta; }
                    return Finish(r, d, run, "frequency");
                };
                L.Add(d);
            }
            // ================================================================ quasi-static
            {
                var d = new AnalysisDef { Key = "fv.envelope", Menu = "Full-Vehicle Analysis", Sub = "Quasi-Static Events", Title = "g-g-v Envelope", Category = "Quasi-static", Prefix = "envelope", Engines = new[] { Dof },
                    About = "The performance envelope of the 15-DOF model: the maximum lateral acceleration, acceleration and braking at each speed (the lap planner works inside it)." };
                d.Run = run =>
                {
                    var env = run.S.Envelope(run.P, run.Ct); var r = new SimResult { Name = run.Output };
                    r.Ch["speed"] = env.V.Select(v => v * 3.6).ToArray(); r.Units["speed"] = "km/h";
                    r.Ch["lateral"] = env.Lat.Select(a => a / Geo.G).ToArray(); r.Ch["acceleration"] = env.Acc.Select(a => a / Geo.G).ToArray(); r.Ch["braking"] = env.Brk.Select(a => a / Geo.G).ToArray();
                    foreach (var k in new[] { "lateral", "acceleration", "braking" }) r.Units[k] = "g";
                    r.Scalars["lateral_max"] = r["lateral"].Max(); r.Scalars["acceleration_max"] = r["acceleration"].Max(); r.Scalars["braking_max"] = r["braking"].Max(); r.Scalars["top_speed"] = env.VTop * 3.6;
                    return Finish(r, d, run, "speed");
                };
                L.Add(d);
            }
            {
                var d = new AnalysisDef { Key = "fv.ymd", Menu = "Full-Vehicle Analysis", Sub = "Quasi-Static Events", Title = "Yaw Moment Diagram", Category = "Quasi-static", Prefix = "ymd", Engines = new[] { Dof },
                    About = "Constant-speed yaw moment diagram (milliken moment method): the 15-DOF model settled at a grid of body slip and steer angles. Measures the limit lateral acceleration, trim, and the stability and control yaw moments." };
                d.Fields = s => new List<AnalysisField> { SpeedF(54), AnalysisField.Num("beta", "Body slip range", 8, "deg", 1, 20, 1), AnalysisField.Num("steer", "Road-wheel steer range", 15, "deg", 1, 35, 1), AnalysisField.Int("n", "Grid points per axis", 13, 5, 31) };
                d.Run = run =>
                {
                    var st = new MmmSettings { Speed = run.In.D("speed") / 3.6, BetaMax = run.In.D("beta"), SteerMax = run.In.D("steer"), NBeta = run.In.I("n"), NSteer = run.In.I("n") };
                    var res = Mmm.Run(run.M, st, f => run.P?.Invoke("Yaw moment diagram", f), run.Ct);
                    var rec = new Recorder();
                    // the road-wheel steer at a fixed rack setting moves a little with roll and heave, so lines of constant steer group on the column's mean
                    var line = new double[res.Steers.Length];
                    for (int j = 0; j < res.Steers.Length; j++) { double sum = 0; int cnt = 0; for (int i = 0; i < res.Betas.Length; i++) if (res.P[i, j] != null && Stats.Finite(res.P[i, j].SteerDeg)) { sum += res.P[i, j].SteerDeg; cnt++; } line[j] = cnt > 0 ? Math.Round(sum / cnt, 1) : double.NaN; }
                    for (int i = 0; i < res.Betas.Length; i++) for (int j = 0; j < res.Steers.Length; j++)
                        {
                            var p = res.P[i, j]; if (p == null) continue;
                            rec.Add("body_slip", Math.Round(p.BetaDeg, 2), "deg"); rec.Add("steer", p.SteerDeg, "deg"); rec.Add("steer_line", line[j], "deg"); rec.Add("ay", p.Ay, "g"); rec.Add("yaw_moment_coefficient", p.Cn, "-"); rec.Add("yaw_moment", p.N, "N m"); rec.Add("lltd_front", p.Lltd, "-"); rec.Add("converged", p.Converged ? 1 : 0, "-");
                        }
                    var r = rec.ToResult(run.Output);
                    r.Scalars["ay_max"] = res.AyMax; r.Scalars["ay_trim"] = res.AyTrim; r.Scalars["cn_at_trim_max"] = res.CnAtTrimMax; r.Scalars["control_cn"] = res.ControlCn; r.Scalars["stability_cn"] = res.StabilityCn; r.Scalars["understeer_gradient"] = res.UndersteerDegPerG;
                    foreach (var n in res.Notes) r.Notes.Add(n);
                    return Finish(r, d, run, "ay");
                };
                L.Add(d);
            }
            {
                // ============================================================ part loads (the DaveLap3D force capability)
                var d = new AnalysisDef { Key = "fv.part_loads", Menu = "Full-Vehicle Analysis", Sub = "Loads", Title = "Part Loads", Category = "Other", Vehicle = false, Prefix = "part_loads", Engines = new[] { PartSolver },
                    About = "Every part of the car as a rigid body (wheel and hub, brake rotor, calliper, motor, upright, wishbones, toe link, rod, rocker, rack, chassis) through a 15-DOF run: the forces and moments at every node in each part's own frame, its inertia and gravity load, hub and rocker bearings with thrust, the brake pad, calliper and motor mounts, spring end forces, chassis pickups, the rod spin stabilisers and every part's equilibrium check, as DaveLap3D does. Writes DaveLap3D's force files and an FEA load history per part. Review > Part loads viewer shows the parts and their forces in 3D." };
                d.Fields = s =>
                {
                    var src = new List<string> { "A new 15-DOF lap of the project track" }; src.AddRange(PartLoadSources(s).Select(q => q.label));
                    return new List<AnalysisField>
                    {
                        AnalysisField.Pick("source", "Run to analyse", 0, "A 15-DOF lap or manoeuvre from the results library, or a new lap of the project track.", src.ToArray()),
                        AnalysisField.Int("step", "Solve every n-th sample", 2, 1, 50, "1 = every recorded sample (100 Hz for laps); 2 halves the time and the file sizes."),
                        AnalysisField.Pick("springs", "Spring forces", 0, "From equilibrium: the springs carry what the linkage needs (DaveLap3D), and the run's element forces are listed beside them. From the run: the 15-DOF element forces are applied and the difference shows as each part's residual.", "From equilibrium (DaveLap3D)", "From the run"),
                        AnalysisField.Pick("files", "Files", 1, "Written to Documents\\EastDynamics\\Part loads\\<output name>.", "None", "DaveLap3D force files (Results Viewer)", "DaveLap3D files and every part's FEA load history")
                    };
                };
                d.Run = run =>
                {
                    SimResult src; string pick = run.In.Pick("source");
                    if (run.In.Idx("source") == 0)
                    {
                        var lapDef = Find("fv.lap"); var li = new AnalysisInputs(); foreach (var f in lapDef.Fields(run.S)) { li.Set(f.Key, f.Value); if (f.Choices != null) li.Choices(f.Key, f.Choices); }
                        var lr = new AnalysisRun { S = run.S, M = run.M, In = li, Engine = Dof, Output = run.Output + " lap", P = (m, f) => run.P?.Invoke(m, 0.6 * f), Ct = run.Ct };
                        src = lapDef.Run(lr); src.Name = run.Output + " lap";
                    }
                    else
                    {
                        var hit = PartLoadSources(run.S).FirstOrDefault(q => q.label == pick); if (hit.id == null) throw new InvalidOperationException("the chosen run is no longer in the results library");
                        src = run.S.Store.Load(hit.id) ?? throw new InvalidOperationException("the chosen run could not be loaded");
                    }
                    run.Ct.ThrowIfCancellationRequested();
                    var pm = new EastLap.Forces.PartLoadModel(run.M, run.In.Idx("springs") == 0);
                    var r = EastLap.Forces.PartLoadAnalysis.Analyse(pm, src, Math.Max(1, run.In.I("step")), (m, f) => run.P?.Invoke("Part loads", 0.6 + 0.35 * f), run.Ct);
                    int files = run.In.Idx("files");
                    if (files > 0)
                    {
                        var dir = System.IO.Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.MyDocuments), "EastDynamics", "Part loads", Safe(run.Output));
                        var written = EastLap.Forces.PartLoadAnalysis.ExportDaveLap(pm, r, dir, Safe(run.Output), 1, null, run.Ct);
                        if (files > 1) written.AddRange(EastLap.Forces.PartLoadAnalysis.ExportAllFea(pm, r, System.IO.Path.Combine(dir, "FEA load history"), 1, null, run.Ct));
                        r.Notes.Add($"Files: {written.Count} written to {dir} (open the _Force.csv, _Force_equilibrium.csv, _Results.csv and the .vehicledef.xml together in DaveLap3D's Results Viewer).");
                        r.Notes.Add("files_dir=" + dir);
                    }
                    return Finish(r, d, run, r["distance"] != null ? "distance" : "time");
                };
                L.Add(d);
            }
            {
                var d = new AnalysisDef { Key = "fv.linear", Menu = "Full-Vehicle Analysis", Sub = "Linear and Frequency", Title = "Linear Model and Modes", Category = "Frequency", Vehicle = false, Prefix = "linear", Engines = new[] { Dof },
                    About = "Trims the 15-DOF car at a speed and a steady lateral acceleration, then linearises it there: the A, B, C and D matrices (steering wheel, throttle and brake in; yaw rate, lateral acceleration, body slip, roll, pitch, speed, steer and the wheel loads out), every mode's frequency and damping named by the states it moves, and the steering frequency responses. A, B, C, D can be written as a MATLAB script and CSV files." };
                d.Fields = s => new List<AnalysisField>
                {
                    AnalysisField.Num("speed", "Speed", 60, "km/h", 5, 200, 0, "The car is trimmed at this speed."),
                    AnalysisField.Num("ay", "Lateral acceleration", 0, "g", -2.5, 2.5, 2, "0 = straight running; otherwise a steady turn (+ left)."),
                    AnalysisField.Pick("files", "Files", 1, "Written to Documents\\EastDynamics\\Linear\\<output name>.", "None", "A, B, C, D as a MATLAB script and CSV files")
                };
                d.Run = run =>
                {
                    var lm = EastLap.Analysis.LinearAnalysis.Linearise(run.M, run.In.D("speed"), run.In.D("ay"), f => { run.P?.Invoke("Trim and linearise", f); return !run.Ct.IsCancellationRequested; });
                    var r = EastLap.Analysis.LinearAnalysis.Result(lm, run.Output);
                    if (run.In.Idx("files") > 0)
                    {
                        var dir = System.IO.Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.MyDocuments), "EastDynamics", "Linear", Safe(run.Output));
                        var files = EastLap.Analysis.LinearAnalysis.Export(lm, dir, Safe(run.Output)); r.Notes.Add($"Files: {files.Count} written to {dir}."); r.Notes.Add("files_dir=" + dir);
                    }
                    return Finish(r, d, run, "frequency");
                };
                L.Add(d);
            }
            {
                var d = new AnalysisDef { Key = "fv.spectrum", Menu = "Full-Vehicle Analysis", Sub = "Linear and Frequency", Title = "Spectrum of a Run", Category = "Frequency", Vehicle = false, Prefix = "spectrum", Engines = new[] { "Signal processing (Welch)" },
                    About = "The power spectral density of a run's channels (Welch's method, Hann windows, 50 % overlap) and, with an input channel, the transfer function from it to each channel (gain, phase) with the coherence: for swept-sine and random-steer runs, ISO road runs and logged data." };
                d.Fields = s =>
                {
                    var src = SpectrumSources(s).Select(q => q.label).ToArray(); if (src.Length == 0) src = new[] { "(no time-history runs in the results library)" };
                    return new List<AnalysisField>
                    {
                        AnalysisField.Pick("source", "Run", 0, "Any time-history run in the results library.", src),
                        AnalysisField.Text("outputs", "Channels", "yaw_rate, ay, roll", "Comma separated channel names of the run."),
                        AnalysisField.Text("input", "Input channel (for transfer functions)", "steering_wheel", "Leave empty for the spectra only."),
                        AnalysisField.Pick("seg", "Window", 1, "Longer windows resolve finer frequencies but average fewer segments.", "512 samples", "1024 samples", "2048 samples", "4096 samples")
                    };
                };
                d.Run = run =>
                {
                    var hit = SpectrumSources(run.S).FirstOrDefault(q => q.label == run.In.Pick("source")); if (hit.id == null) throw new InvalidOperationException("choose a run from the results library");
                    var src = run.S.Store.Load(hit.id) ?? throw new InvalidOperationException("the chosen run could not be loaded");
                    var outs = (run.In.Text("outputs") ?? "").Split(',').Select(q => q.Trim()).Where(q => q.Length > 0).ToList();
                    var r = EastLap.Analysis.Spectrum.Analyse(src, outs, (run.In.Text("input") ?? "").Trim(), 512 << run.In.Idx("seg"));
                    r.Notes.Add("source_run=" + hit.id);
                    return Finish(r, d, run, "frequency");
                };
                L.Add(d);
            }
            {
                var d = new AnalysisDef { Key = "fv.static", Menu = "Full-Vehicle Analysis", Sub = "Quasi-Static Events", Title = "Static Vehicle Characteristics", Category = "Quasi-static", Prefix = "static", Engines = new[] { Dof },
                    About = "The car at rest and against speed: masses and balance, rates and natural frequencies, kinematics, aero and ride heights over speed, from the 15-DOF model." };
                d.Run = run =>
                {
                    var snap = Calculations.Compute(run.M, run.Output); var r = new SimResult { Name = run.Output };
                    if (snap.Speeds != null && snap.Speeds.Length > 1)
                    {
                        r.Ch["speed"] = snap.Speeds.ToArray(); r.Units["speed"] = "km/h";
                        foreach (var row in snap.Rows.Where(q => q.Curve != null && q.Curve.Length == snap.Speeds.Length)) { var k = Slug(row.Group + " " + row.Name); r.Ch[k] = row.Curve; r.Units[k] = row.Unit; }
                    }
                    foreach (var row in snap.Rows.Where(q => Stats.Finite(q.Value))) r.Scalars[$"{row.Group}|{row.Name}|{row.Unit}"] = row.Value;
                    foreach (var n in snap.Notes) r.Notes.Add(n);
                    return Finish(r, d, run, "speed");
                };
                L.Add(d);
            }
            return L;
        }

        public static string Slug(string s) => new string(s.ToLowerInvariant().Select(ch => char.IsLetterOrDigit(ch) ? ch : '_').ToArray()).Trim('_').Replace("__", "_");

        /// <summary>Readable name, unit and format of a key result.</summary>
        public static (string label, string unit, string fmt) MetricInfo(string key)
        {
            if (SuspensionAnalysis.MetricInfo.TryGetValue(key, out var a)) return a;
            if (RigAnalysis.MetricInfo.TryGetValue(key, out var b)) return b;
            if (EventMetrics.Info.TryGetValue(key, out var c)) return c;
            var parts = key.Split('|'); if (parts.Length == 3) return ($"{parts[0]}: {parts[1]}", parts[2], "G4");
            switch (key)
            {
                case "accel_time": return ("Acceleration event", "s", "F3"); case "skidpad_time": return ("Skidpad", "s", "F3"); case "autocross_time": return ("Autocross", "s", "F3");
                case "endurance_time": return ("Endurance", "s", "F1"); case "endurance_energy": return ("Endurance energy", "kWh", "F2"); case "event_time": return ("Event time", "s", "F3");
                case "lateral_max": return ("Maximum lateral", "g", "F3"); case "acceleration_max": return ("Maximum acceleration", "g", "F3"); case "braking_max": return ("Maximum braking", "g", "F3"); case "top_speed": return ("Top speed", "km/h", "F1");
                case "ay_trim": return ("Trim lateral acceleration", "g", "F3"); case "cn_at_trim_max": return ("Yaw moment at trim limit", "-", "F4"); case "control_cn": return ("Control (dCn/dsteer)", "1/deg", "F4"); case "stability_cn": return ("Stability (dCn/dslip)", "1/deg", "F4");
                case "plan_lap_time": return ("Planned lap time (speed plan)", "s", "F3"); case "radius": return ("Radius", "m", "F2"); case "kerbs": return ("Kerbs on the lap", "", "F0");
                case "yaw_rate_lag": return ("Yaw rate lag behind the steer", "ms", "F0"); case "ay_lag": return ("Lateral acceleration lag", "ms", "F0");
                case "setup_base_score": return ("Baseline score (lap + cone penalties)", "s", "F3"); case "setup_best_score": return ("Best setup score", "s", "F3");
                case "setup_gain": return ("Gain", "s", "F3"); case "setup_evaluations": return ("Setups tried", "", "F0");
                case "setup_base_transient": return ("Baseline transient lap", "s", "F3"); case "setup_best_transient": return ("Best setup transient lap", "s", "F3");
                case "setup_base_cones": return ("Baseline cones (transient lap)", "", "F0"); case "setup_best_cones": return ("Best setup cones (transient lap)", "", "F0");
                case "setup_base_roll_gradient": return ("Baseline roll gradient", "deg/g", "F2"); case "setup_best_roll_gradient": return ("Best setup roll gradient", "deg/g", "F2");
                case "setup_base_lltd": return ("Baseline front lateral load transfer", "-", "F3"); case "setup_best_lltd": return ("Best setup front lateral load transfer", "-", "F3");
                case "setup_base_rch_front": return ("Baseline front roll centre height", "mm", "F1"); case "setup_best_rch_front": return ("Best setup front roll centre height", "mm", "F1");
                case "setup_base_pickup_front": return ("Baseline front lower wishbone pickup height", "mm", "F1"); case "setup_best_pickup_front": return ("Best setup front lower wishbone pickup height", "mm", "F1");
                case "setup_base_pickup_rear": return ("Baseline rear lower wishbone pickup height", "mm", "F1"); case "setup_best_pickup_rear": return ("Best setup rear lower wishbone pickup height", "mm", "F1");
                case "setup_base_rch_rear": return ("Baseline rear roll centre height", "mm", "F1"); case "setup_best_rch_rear": return ("Best setup rear roll centre height", "mm", "F1");
            }
            if (key.StartsWith("mode_")) { var nm = key.Substring(5); bool fq = nm.EndsWith("_frequency"); nm = nm.Substring(0, nm.LastIndexOf('_')).Replace('_', ' '); return (char.ToUpper(nm[0]) + nm.Substring(1) + (fq ? " frequency" : " damping ratio"), fq ? "Hz" : "-", fq ? "F2" : "F3"); }
            if (key.StartsWith("dlc_")) return ("Dynamic load coefficient " + key.Substring(4), "-", "F3");
            if (key.StartsWith("fz_max_")) return ("Maximum wheel load " + key.Substring(7), "N", "F0"); if (key.StartsWith("fz_min_")) return ("Minimum wheel load " + key.Substring(7), "N", "F0");
            if (key.StartsWith("lift_time_")) return ("Wheel lift time " + key.Substring(10), "s", "F3");
            if (key.StartsWith("travel_max_")) return ("Maximum travel " + key.Substring(11), "mm", "F1"); if (key.StartsWith("travel_min_")) return ("Minimum travel " + key.Substring(11), "mm", "F1");
            if (key.StartsWith("peak_load_")) return ("Peak load " + key.Substring(10).Replace('_', ' '), "N", "F0");
            return (key.Replace('_', ' '), "", "G4");
        }
        /// <summary>The shown key results in reading order: the event's own measures first, then wheel-load and travel
        /// statistics, then the peak member loads (stable within each group).</summary>
        public static IEnumerable<KeyValuePair<string, double>> ShownMetrics(string kind, IDictionary<string, double> scalars)
        {
            int Rank(string k) => k.StartsWith("peak_load_") ? 2 : k.StartsWith("dlc_") || k.StartsWith("fz_") || k.StartsWith("lift_time_") || k.StartsWith("travel_") ? 1 : 0;
            return scalars.Where(kv => IsShownMetric(kind, kv.Key) && Stats.Finite(kv.Value)).Select((kv, i) => (kv, i)).OrderBy(q => Rank(q.kv.Key)).ThenBy(q => q.i).Select(q => q.kv);
        }
        /// <summary>Key results shown for an analysis (the engine's own extra numbers stay in the run but are not listed).</summary>
        public static bool IsShownMetric(string kind, string key)
        {
            if (kind == "opt.setup") return key.StartsWith("setup_") && !key.StartsWith("setup_ride_now");
            if (kind.StartsWith("susp.") || kind == "fv.static" || kind == "fv.fsae" || kind == "fv.ride" || kind == "fv.envelope" || kind == "fv.ymd") return true;
            if ((key == "lap_time" || key == "plan_lap_time") && kind != "fv.lap" && kind != "fv.kerbed_lap") return false;
            return EventMetrics.Info.ContainsKey(key) || key.StartsWith("dlc_") || key.StartsWith("fz_") || key.StartsWith("lift_time_") || key.StartsWith("travel_") || key.StartsWith("peak_load_")
                || key == "plan_lap_time" || key == "event_time" || key == "radius" || key == "kerbs" || key == "yaw_rate_lag" || key == "ay_lag";
        }
    }
}
