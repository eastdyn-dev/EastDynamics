// EastDynamics - setup optimiser: the ride heights, spring rates and static toe (camber is left alone) that give the quickest lap
// of a track with the 15-DOF model. Each candidate setup is a copy of the vehicle with the changes made the way the car would be
// adjusted (ride height on the spring platforms, toe by turning the upright about the kingpin), its g-g envelope built and the
// lap planned in it (or driven, with the transient option), scored on lap time plus FSAE cone penalties. The search is a
// bounded pattern search (Hooke-Jeeves): every variable is tried up and down by its step, all at once on the processor's
// cores; the best move is taken and repeated while it keeps paying, and the steps halve when nothing improves. The baseline
// and the best setup are then driven as 15-DOF transient laps to confirm.
using System;
using System.Collections.Concurrent;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.IO;
using EastLap.Model;

namespace EastLap.Analysis
{
    public sealed class SetupOptions
    {
        public bool RideHeights = true, Springs = true, Toe = true;
        /// <summary>Ride height (ground clearance, mm) of the car at its design position, front and rear, and the window the static ride
        /// heights must stay in (35-40 mm keeps the roll centres where the kinematics were designed for).</summary>
        public double RideNowF = 35, RideNowR = 35, RideMin = 35, RideMax = 40;
        /// <summary>Spring rate ranges (% of now): heave either way, roll down / up (stiffer in roll allowed further: a lower roll gradient).</summary>
        public double HeaveRangePct = 50, RollDownPct = 30, RollUpPct = 150, ToeRangeDeg = 0.5;
        /// <summary>Let the rear go to toe out. Off: the rear stays at toe in or zero (a lap simulation rewards rear toe out in the
        /// lock-limited hairpins, where the loaded outside rear wheel then steers against the fronts, but the car is less stable).</summary>
        public bool RearToeOut = false;
        /// <summary>Highest roll gradient allowed (deg/g; 0 = no limit): 20 s of penalty per deg/g over.</summary>
        public double MaxRollGradient = 0;
        public int MaxEvaluations = 160;
        /// <summary>Setups spread over the whole box (a Halton sequence, the same every run) tried before the local search, which
        /// starts from the best of them and the baseline: the lap time has more than one valley (e.g. soft rear roll, or stiff roll
        /// all round), and a search from the baseline alone finds the nearest.</summary>
        public int StartSamples = 16;
        /// <summary>Score candidates on the 15-DOF transient lap (slower, noisier) instead of the planned lap in the envelope.</summary>
        public bool Transient = false;
        /// <summary>Add 2 s per cone the car strikes.</summary>
        public bool ConePenalty = true;
    }

    public sealed class SetupVar
    {
        public string Key, Label, Unit, Fmt = "F1"; public double Base, Lo, Hi, Step, MinStep;
        /// <summary>Label of the value shown (value + Offset), when there is an offset.</summary>
        public string Shown;
        /// <summary>Added to the value for display (the design ride height for a ride-height change), NaN = none.</summary>
        public double Offset = double.NaN;
        /// <summary>Sets the variable's value on a vehicle (absolute for ride heights and springs; toe is a change from the baseline).</summary>
        public Action<Vehicle, double> Apply;
        public bool Kinematic;
    }

    public sealed class SetupEval { public int N; public double[] X; public double Score, LapTime, RollGradient = double.NaN, Lltd = double.NaN; public int Cones; public string Note = ""; }

    public sealed class SetupResult
    {
        public List<SetupVar> Vars; public double[] BaseX, BestX; public SetupEval Base, Best;
        public List<SetupEval> History = new List<SetupEval>();
        public LapResult BaseLap, BestLap; public string Method = "", Track = "";
        public int Evaluations; public bool Cancelled; public double Seconds;
        /// <summary>The spread-start setup the local search began from (0 = the baseline).</summary>
        public int StartedFrom;
        public SetupOptions Options = new SetupOptions();
        /// <summary>Static roll centre heights (mm) of the baseline and the best setup, front and rear.</summary>
        public Dictionary<string, double> RollCentres = new Dictionary<string, double>();
    }

    public static class SetupOptimiser
    {
        /// <summary>The variables for this vehicle: ride heights, the heave / roll (or corner) spring rates and the toe of each axle.</summary>
        public static List<SetupVar> Variables(Vehicle v, SetupOptions o)
        {
            var L = new List<SetupVar>();
            foreach (var (ax, name) in new[] { ("front", "Front"), ("rear", "Rear") })
            {
                var sp = v.Springs(ax); string a = ax;
                if (o.RideHeights)
                {
                    // the variable is the ride-height change from the design position; its window comes from the ride-height window
                    double now = ax == "front" ? o.RideNowF : o.RideNowR, lo = Math.Min(o.RideMin, o.RideMax) - now, hi = Math.Max(o.RideMin, o.RideMax) - now;
                    L.Add(new SetupVar { Key = "ride_" + ax, Label = name + " ride height change", Shown = name + " ride height", Unit = "mm", Base = sp.RideHeightOffset, Lo = lo, Hi = hi, Step = Math.Max(0.5, (hi - lo) / 4), MinStep = 0.25, Offset = now, Apply = (veh, x) => veh.Springs(a).RideHeightOffset = x });
                }
                if (o.Springs)
                {
                    double hf = Math.Max(0.05, o.HeaveRangePct / 100);
                    if (v.Axle(ax).Layout.Springs == SpringLayout.HeaveRoll)
                    {
                        L.Add(Rate("heave_" + ax, name + " heave spring", sp.HeaveK, hf, hf, (veh, x) => veh.Springs(a).HeaveK = x));
                        L.Add(Rate("roll_" + ax, name + " roll spring", sp.RollK, Math.Max(0, o.RollDownPct / 100), Math.Max(0.05, o.RollUpPct / 100), (veh, x) => veh.Springs(a).RollK = x));
                    }
                    else L.Add(Rate("corner_" + ax, name + " corner spring", sp.CornerK, hf, Math.Max(hf, o.RollUpPct / 100), (veh, x) => veh.Springs(a).CornerK = x));
                }
                if (o.Toe)
                {
                    // the variable is the toe change; shown as the static toe it gives
                    double now = Alignment.ToeDeg(v, ax), lo = -o.ToeRangeDeg;
                    if (ax == "rear" && !o.RearToeOut) lo = Math.Max(lo, Math.Min(0, -now));
                    L.Add(new SetupVar { Key = "toe_" + ax, Label = name + " toe change (+ in)", Shown = name + " static toe (+ in)", Unit = "deg", Fmt = "F2", Base = 0, Lo = lo, Hi = o.ToeRangeDeg, Step = Math.Max(0.05, o.ToeRangeDeg / 3), MinStep = 0.02, Kinematic = true, Offset = now, Apply = (veh, x) => Alignment.ChangeToe(veh, a, x) });
                }
            }
            return L;
        }
        static SetupVar Rate(string key, string label, double k, double down, double up, Action<Vehicle, double> set)
            => new SetupVar { Key = key, Label = label, Unit = "N/mm", Base = k, Lo = Math.Max(1, k * (1 - Math.Min(0.95, down))), Hi = k * (1 + up), Step = Math.Max(1, k * Math.Max(down, up) / 4), MinStep = Math.Max(0.5, k * 0.02), Apply = set };

        /// <summary>A copy of the vehicle with a setup.</summary>
        public static Vehicle Make(Vehicle v, List<SetupVar> vars, double[] x) { var c = Json.Clone(v); for (int i = 0; i < vars.Count; i++) vars[i].Apply(c, x[i]); return c; }

        public static SetupResult Run(Vehicle v, SimSettings sim, Track track, SetupOptions o, Action<string, double> progress = null, CancellationToken ct = default(CancellationToken))
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();
            var vars = Variables(v, o); int n = vars.Count; if (n == 0) throw new InvalidOperationException("Nothing to optimise: tick ride heights, springs or toe.");
            var res = new SetupResult { Vars = vars, BaseX = vars.Select(q => q.Base).ToArray(), Method = o.Transient ? "15-DOF transient lap" : "planned lap in the 15-DOF envelope", Track = track.Name, Options = o };
            // kinematic tables depend only on the toe: share them between candidates with the same toe
            var tables = new ConcurrentDictionary<string, Lazy<VehicleTables>>();
            string TKey(double[] x) => string.Join("|", vars.Select((q, i) => q.Kinematic ? x[i].ToString("F5", CultureInfo.InvariantCulture) : ""));
            var cache = new ConcurrentDictionary<string, SetupEval>(); int count = 0;
            SetupEval Eval(double[] x)
            {
                string key = string.Join("|", x.Select(q => q.ToString("F6", CultureInfo.InvariantCulture)));
                return cache.GetOrAdd(key, _ =>
                {
                    ct.ThrowIfCancellationRequested();
                    var e = new SetupEval { X = (double[])x.Clone(), N = Interlocked.Increment(ref count) };
                    try
                    {
                        var c = Make(v, vars, x);
                        var t = tables.GetOrAdd(TKey(x), __ => new Lazy<VehicleTables>(() => VehicleTables.Build(c))).Value;
                        var m = new VehicleModel(c, t, sim); var env = EnvelopeBuilder.Build(m, sim, null, ct);
                        var lap = LapSim.Run(m, track, sim, new LapOptions { Transient = o.Transient, Envelope = env, Controller = false, Name = "setup" }, null, ct);
                        double lt = o.Transient ? (Stats.Finite(lap.TransientLapTime) ? lap.TransientLapTime : lap.PlanLapTime + 10) : lap.PlanLapTime;
                        int cones = lap.Cones?.Hits.Count ?? 0;
                        RollAt(m, out e.RollGradient, out e.Lltd, ct);
                        e.LapTime = lt; e.Cones = cones; e.Score = lt + (o.ConePenalty ? ConeCheck.PenaltyPerCone * cones : 0);
                        if (o.MaxRollGradient > 0 && Stats.Finite(e.RollGradient) && e.RollGradient > o.MaxRollGradient) e.Score += 20 * (e.RollGradient - o.MaxRollGradient);
                        if (!Stats.Finite(e.Score)) e.Score = 1e9;
                    }
                    catch (OperationCanceledException) { throw; }
                    catch (Exception ex) { e.Score = 1e9; e.LapTime = double.NaN; e.Note = ex.Message; }
                    lock (res.History) res.History.Add(e);
                    return e;
                });
            }
            int cores = Math.Max(1, Math.Min(Environment.ProcessorCount, 2 * n));
            List<SetupEval> EvalAll(List<double[]> xs)
            {
                var outp = new SetupEval[xs.Count];
                Parallel.For(0, xs.Count, new ParallelOptions { MaxDegreeOfParallelism = cores, CancellationToken = ct }, i => outp[i] = Eval(xs[i]));
                return outp.ToList();
            }
            double[] Clamp(double[] x) { var c = (double[])x.Clone(); for (int i = 0; i < n; i++) c[i] = Stats.Clamp(c[i], vars[i].Lo, vars[i].Hi); return c; }

            progress?.Invoke("Baseline setup", 0.02);
            var cur = res.BaseX.ToArray(); var fc = Eval(cur); res.Base = fc;
            // a baseline outside the windows (ride heights): start the search from the nearest setup inside them
            var inside = Clamp(cur); if (!inside.SequenceEqual(cur)) { cur = inside; fc = Eval(cur); }
            int ns = Math.Min(Math.Max(0, o.StartSamples), o.MaxEvaluations / 6);
            if (ns > 0 && !ct.IsCancellationRequested)
            {
                progress?.Invoke($"Spread start: {ns} setups over the ranges", 0.04);
                var xs = new List<double[]>();
                for (int k = 1; k <= ns; k++) { var x = new double[n]; for (int i = 0; i < n; i++) x[i] = vars[i].Lo + Halton(k, Primes[i % Primes.Length]) * (vars[i].Hi - vars[i].Lo); xs.Add(x); }
                var bs = EvalAll(xs).OrderBy(q => q.Score).First(); if (bs.Score < fc.Score) { cur = bs.X; fc = bs; res.StartedFrom = bs.N; }
            }
            var step = vars.Select(q => q.Step).ToArray(); double tol = 0.002; int restarts = 0;
            while (count < o.MaxEvaluations && !ct.IsCancellationRequested)
            {
                if (step.Select((s, i) => s <= vars[i].MinStep + 1e-12).All(b => b))
                {
                    // converged: one restart from the best with half the first steps, while the budget allows a full poll
                    if (restarts++ > 0 || o.MaxEvaluations - count < 2 * n) break;
                    step = vars.Select(q => Math.Max(q.MinStep * 2, q.Step / 2)).ToArray();
                }
                // poll: every variable up and down by its step, together
                var cands = new List<double[]>();
                for (int i = 0; i < n; i++)
                    foreach (int sg in new[] { 1, -1 })
                    {
                        if (step[i] <= vars[i].MinStep + 1e-12) continue;
                        var x = (double[])cur.Clone(); x[i] += sg * step[i]; x = Clamp(x); if (Math.Abs(x[i] - cur[i]) < 1e-9) continue; cands.Add(x);
                    }
                if (cands.Count == 0) break;
                progress?.Invoke($"Setup search: {count} laps, best {fc.Score:F3} s", Math.Min(0.85, 0.05 + 0.8 * count / Math.Max(1, o.MaxEvaluations)));
                var ev = EvalAll(cands); var best = ev.OrderBy(q => q.Score).First();
                if (best.Score < fc.Score - tol)
                {
                    // combine: every variable that improved on its own moves together (then a pattern move along the gain while it pays)
                    var comb = (double[])cur.Clone(); bool many = false;
                    for (int i = 0; i < n; i++)
                    {
                        var own = ev.Where(q => Math.Abs(q.X[i] - cur[i]) > 1e-9 && q.Score < fc.Score - tol).OrderBy(q => q.Score).FirstOrDefault();
                        if (own != null) { if (Math.Abs(comb[i] - cur[i]) < 1e-12) { comb[i] = own.X[i]; if (own != best) many = true; } }
                    }
                    var next = best;
                    if (many && count < o.MaxEvaluations) { var ce = Eval(Clamp(comb)); if (ce.Score < next.Score) next = ce; }
                    var prev = cur; cur = next.X; fc = next;
                    for (int k = 0; k < 4 && count < o.MaxEvaluations && !ct.IsCancellationRequested; k++)
                    {
                        var pm = Clamp(cur.Select((q, i) => q + (q - prev[i])).ToArray()); if (pm.SequenceEqual(cur)) break;
                        var pe = Eval(pm); if (pe.Score < fc.Score - tol) { prev = cur; cur = pe.X; fc = pe; } else break;
                    }
                }
                else for (int i = 0; i < n; i++) step[i] = Math.Max(vars[i].MinStep, step[i] / 2);
            }
            res.Best = fc; res.BestX = fc.X; res.Evaluations = count; res.Cancelled = ct.IsCancellationRequested;
            // confirm with 15-DOF transient laps (the baseline and the best)
            if (!ct.IsCancellationRequested)
            {
                progress?.Invoke("Confirming with transient laps", 0.88);
                LapResult Drive(double[] x)
                {
                    var c = Make(v, vars, x); var t = tables.GetOrAdd(TKey(x), __ => new Lazy<VehicleTables>(() => VehicleTables.Build(c))).Value;
                    var m = new VehicleModel(c, t, sim); return LapSim.Run(m, track, sim, new LapOptions { Transient = true, Controller = false, Name = "setup" }, null, ct);
                }
                var laps = new LapResult[2]; var xs = new[] { res.BaseX, res.BestX };
                Parallel.For(0, 2, new ParallelOptions { CancellationToken = ct }, i => { try { laps[i] = Drive(xs[i]); } catch (OperationCanceledException) { throw; } catch { } });
                res.BaseLap = laps[0]; res.BestLap = laps[1];
                // the static roll centres: each axle's wheels at minus its ride-height change
                foreach (var (tag, x) in new[] { ("base", res.BaseX), ("best", res.BestX) })
                {
                    var c = Make(v, vars, x); var m = new VehicleModel(c, tables.GetOrAdd(TKey(x), __ => new Lazy<VehicleTables>(() => VehicleTables.Build(c))).Value, sim);
                    foreach (var ax in new[] { "front", "rear" }) res.RollCentres[$"setup_{tag}_rch_{ax}"] = RollCentreAt(m, ax, -c.Springs(ax).RideHeightOffset);
                }
            }
            res.Seconds = sw.Elapsed.TotalSeconds;
            return res;
        }

        static readonly int[] Primes = { 2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37 };
        static double Halton(int k, int b) { double f = 1, r = 0; while (k > 0) { f /= b; r += f * (k % b); k /= b; } return r; }

        /// <summary>Roll gradient (deg/g) and front lateral load transfer share in a steady 0.6 g corner at 15 m/s on the 15-DOF model
        /// (as the vehicle summary works them out).</summary>
        public static void RollAt(VehicleModel m, out double rollGradient, out double lltd, CancellationToken ct = default(CancellationToken))
        {
            rollGradient = lltd = double.NaN;
            try
            {
                var st = new MmmSettings { SettleTime = 1.2, Dt = 0.001 };
                double rack = 4; var p = Mmm.Point(m, 15, 0, rack, st);
                if (Stats.Finite(p.Ay) && Math.Abs(p.Ay) > 0.05) { rack = Stats.Clamp(rack * 0.6 / Math.Abs(p.Ay), 0.5, 20); p = Mmm.Point(m, 15, 0, rack, st); }
                if (Stats.Finite(p.Ay) && Math.Abs(p.Ay) > 0.1) { rollGradient = Math.Abs(p.RollDeg / p.Ay); lltd = p.Lltd; }
            }
            catch (OperationCanceledException) { throw; }
            catch { }
        }

        /// <summary>Roll centre height (mm) of an axle with both wheels at a travel (mm, + bump) on the kinematic rig.</summary>
        public static double RollCentreAt(VehicleModel m, string axle, double travel)
        {
            try
            {
                var r = SuspensionAnalysis.Run(m, SuspensionTest.ParallelTravel, new SuspensionSetup { Axle = axle, BumpMm = Math.Max(5, travel + 5), ReboundMm = Math.Max(5, -travel + 5), Steps = 11 });
                var x = r["wheel_travel_left"]; var y = r["roll_centre_height"]; return x == null || y == null ? double.NaN : Interp.Lin(travel, x, y);
            }
            catch { return double.NaN; }
        }

        /// <summary>The run as a result: one row per evaluated setup (in order), the best setup as scalars and notes.</summary>
        public static SimResult ToResult(SetupResult r, Vehicle v)
        {
            var sr = new SimResult(); var h = r.History.OrderBy(q => q.N).ToList(); double best = double.MaxValue;
            sr.Ch["evaluation"] = h.Select(q => (double)q.N).ToArray(); sr.Units["evaluation"] = "-";
            sr.Ch["score"] = h.Select(q => q.Score >= 1e8 ? double.NaN : q.Score).ToArray(); sr.Units["score"] = "s";
            sr.Ch["best_score"] = h.Select(q => { if (q.Score < best) best = q.Score; return best >= 1e8 ? double.NaN : best; }).ToArray(); sr.Units["best_score"] = "s";
            sr.Ch["lap_time"] = h.Select(q => q.LapTime).ToArray(); sr.Units["lap_time"] = "s";
            sr.Ch["cones_struck"] = h.Select(q => (double)q.Cones).ToArray(); sr.Units["cones_struck"] = "-";
            sr.Ch["roll_gradient"] = h.Select(q => q.RollGradient).ToArray(); sr.Units["roll_gradient"] = "deg/g";
            // the lower wishbone chassis pickups' height for every setup (ride height measured on the chassis)
            var pick = new Dictionary<string, double>(); var pickAt = new Dictionary<string, double>();
            foreach (var ax in new[] { "front", "rear" })
            {
                double z0 = Alignment.PickupHeight(v, ax) - v.Springs(ax).RideHeightOffset; int iv = r.Vars.FindIndex(q => q.Key == "ride_" + ax);
                if (!Stats.Finite(z0)) continue; pick[ax] = z0;
                sr.Ch["pickup_height_" + ax] = h.Select(q => z0 + (iv >= 0 ? q.X[iv] : v.Springs(ax).RideHeightOffset)).ToArray(); sr.Units["pickup_height_" + ax] = "mm";
                pickAt["setup_base_pickup_" + ax] = z0 + (iv >= 0 ? r.BaseX[iv] : v.Springs(ax).RideHeightOffset);
                pickAt["setup_best_pickup_" + ax] = z0 + (iv >= 0 ? r.BestX[iv] : v.Springs(ax).RideHeightOffset);
            }
            sr.Ch["lltd_front"] = h.Select(q => q.Lltd).ToArray(); sr.Units["lltd_front"] = "-";
            for (int i = 0; i < r.Vars.Count; i++)
            {
                int ii = i; var q0 = r.Vars[i];
                if (Stats.Finite(q0.Offset)) { string k = q0.Key.Replace("ride_", "ride_height_").Replace("toe_", "static_toe_"); sr.Ch[k] = h.Select(q => q.X[ii] + q0.Offset).ToArray(); sr.Units[k] = q0.Unit; }
                else { sr.Ch[q0.Key] = h.Select(q => q.X[ii]).ToArray(); sr.Units[q0.Key] = q0.Unit; }
            }
            var S = sr.Scalars;
            S["setup_base_score"] = r.Base.Score; S["setup_best_score"] = r.Best.Score; S["setup_gain"] = r.Base.Score - r.Best.Score; S["setup_evaluations"] = r.Evaluations;
            if (r.BaseLap != null) { S["setup_base_transient"] = r.BaseLap.TransientLapTime; S["setup_base_cones"] = r.BaseLap.Cones?.Hits.Count ?? 0; }
            if (r.BestLap != null) { S["setup_best_transient"] = r.BestLap.TransientLapTime; S["setup_best_cones"] = r.BestLap.Cones?.Hits.Count ?? 0; }
            S["setup_base_roll_gradient"] = r.Base.RollGradient; S["setup_best_roll_gradient"] = r.Best.RollGradient; S["setup_base_lltd"] = r.Base.Lltd; S["setup_best_lltd"] = r.Best.Lltd;
            foreach (var kv in r.RollCentres) S[kv.Key] = kv.Value;
            foreach (var kv in pickAt) S[kv.Key] = kv.Value; // key results: the scores first, the measuring heights last
            for (int i = 0; i < r.Vars.Count; i++) { S["set_" + r.Vars[i].Key] = r.BestX[i]; S["was_" + r.Vars[i].Key] = r.BaseX[i]; if (Stats.Finite(r.Vars[i].Offset)) S["off_" + r.Vars[i].Key] = r.Vars[i].Offset; }
            var ci = CultureInfo.InvariantCulture;
            sr.Notes.Add($"Setup optimisation of {v.Name} on {r.Track}: {r.Evaluations} setups scored on the {r.Method}" + (r.Cancelled ? " (stopped early)" : "") + $" in {r.Seconds:F0} s. Camber is not changed.");
            if (r.StartedFrom > 0) sr.Notes.Add($"The local search started from spread-start setup #{r.StartedFrom}, quicker than the baseline.");
            var op = r.Options ?? new SetupOptions();
            if (op.RideHeights) sr.Notes.Add($"Ride heights kept between {Math.Min(op.RideMin, op.RideMax):F1} and {Math.Max(op.RideMin, op.RideMax):F1} mm, from {op.RideNowF:F1} mm front and {op.RideNowR:F1} mm rear at the design position.");
            if (op.MaxRollGradient > 0) sr.Notes.Add($"Roll gradient limited to {op.MaxRollGradient:F2} deg/g: a setup over it scores 20 s per deg/g over.");
            sr.Notes.Add($"Score (lap time{(op.ConePenalty ? " + 2 s per cone" : "")}{(op.MaxRollGradient > 0 ? " + any roll gradient penalty" : "")}): baseline {r.Base.Score:F3} s ({r.Base.Cones} cones) -> best {r.Best.Score:F3} s ({r.Best.Cones} cones), {r.Base.Score - r.Best.Score:F3} s quicker.");
            foreach (var (q, i) in r.Vars.Select((q, i) => (q, i)))
            {
                string lim = Math.Abs(r.BestX[i] - q.Lo) < 1e-6 || Math.Abs(r.BestX[i] - q.Hi) < 1e-6 ? "  (at the limit of its range)" : "";
                if (Stats.Finite(q.Offset))
                {
                    string sg = q.Fmt == "F2" ? "+0.00;-0.00" : "+0.0;-0.0";
                    sr.Notes.Add($"  {q.Shown ?? q.Label}: {(r.BaseX[i] + q.Offset).ToString(q.Fmt, ci)} -> {(r.BestX[i] + q.Offset).ToString(q.Fmt, ci)} {q.Unit} (change {(r.BestX[i] - r.BaseX[i]).ToString(sg, ci)} {q.Unit}){lim}");
                }
                else sr.Notes.Add($"  {q.Label}: {r.BaseX[i].ToString(q.Fmt, ci)} -> {r.BestX[i].ToString(q.Fmt, ci)} {q.Unit}{lim}");
            }
            if (pick.Count == 2)
                sr.Notes.Add($"Measured on the chassis, at the lower wishbone chassis pickups (mean of the two legs): front {Fmt.F(S["setup_base_pickup_front"], 1)} -> {Fmt.F(S["setup_best_pickup_front"], 1)} mm, rear {Fmt.F(S["setup_base_pickup_rear"], 1)} -> {Fmt.F(S["setup_best_pickup_rear"], 1)} mm above the ground"
                    + (op.RideHeights ? $" ({Fmt.F(pick["front"] - op.RideNowF, 1)} and {Fmt.F(pick["rear"] - op.RideNowR, 1)} mm above the bottom of the chassis, from the ride heights of the model given)." : "."));
            sr.Notes.Add($"Roll gradient (steady 0.6 g at 54 km/h): {Fmt.F(r.Base.RollGradient, 2)} -> {Fmt.F(r.Best.RollGradient, 2)} deg/g; front lateral load transfer {Fmt.F(100 * r.Base.Lltd, 1)} -> {Fmt.F(100 * r.Best.Lltd, 1)} %.");
            if (r.RollCentres.Count > 0) sr.Notes.Add($"Static roll centre heights: front {Fmt.F(r.RollCentres.TryGetValue("setup_base_rch_front", out var a1) ? a1 : double.NaN, 1)} -> {Fmt.F(r.RollCentres.TryGetValue("setup_best_rch_front", out var a2) ? a2 : double.NaN, 1)} mm, rear {Fmt.F(r.RollCentres.TryGetValue("setup_base_rch_rear", out var a3) ? a3 : double.NaN, 1)} -> {Fmt.F(r.RollCentres.TryGetValue("setup_best_rch_rear", out var a4) ? a4 : double.NaN, 1)} mm.");
            if (r.BaseLap != null && r.BestLap != null)
            {
                string L(LapResult l) => $"{Fmt.F(l.TransientLapTime, 3)} s, {l.Cones?.Hits.Count ?? 0} cones" + (Stats.Finite(l.PenalisedLapTime) ? $" ({Fmt.F(l.PenalisedLapTime, 3)} s with penalties)" : "");
                sr.Notes.Add($"15-DOF transient laps (path-following driver): baseline {L(r.BaseLap)}; best setup {L(r.BestLap)}.");
            }
            sr.Notes.Add("Ride heights are set on the spring platforms (the car settles that much higher or lower, the wheels at that point of their kinematic curves); toe by turning each upright about its kingpin (the tie rod / toe link length changes).");
            return sr;
        }

        /// <summary>Applies the best setup of a result to a vehicle: ride heights and springs as the values found, toe as the change found.</summary>
        public static List<string> ApplyFromResult(Vehicle v, SimResult r)
        {
            var notes = new List<string>(); var ci = CultureInfo.InvariantCulture;
            foreach (var q in Variables(v, new SetupOptions()))
            {
                if (!r.Scalars.TryGetValue("set_" + q.Key, out var x) || !Stats.Finite(x)) continue;
                double was = r.Scalars.TryGetValue("was_" + q.Key, out var w) ? w : q.Base;
                bool hasOff = r.Scalars.TryGetValue("off_" + q.Key, out var off) && Stats.Finite(off);
                if (q.Kinematic)
                {
                    // toe: turned to the static toe found (or by the change found when the result has no static toe)
                    if (Math.Abs(x - was) < 1e-9) continue;
                    double delta = hasOff ? x + off - Alignment.ToeDeg(v, q.Key.Substring(4)) : x - was; if (Math.Abs(delta) > 1e-6) q.Apply(v, delta);
                    notes.Add(hasOff ? $"{q.Shown ?? q.Label} {(x + off).ToString("+0.00;-0.00", ci)} deg (was {(was + off).ToString("+0.00;-0.00", ci)}; tie rod / toe link adjusted)" : $"{q.Label} {(x - was).ToString("+0.00;-0.00", ci)} deg");
                }
                else if (hasOff)
                { if (Math.Abs(x - was) < 1e-9) continue; q.Apply(v, x); notes.Add($"{q.Shown ?? q.Label} {(x + off).ToString("F1", ci)} mm (was {(was + off).ToString("F1", ci)}; spring platforms {(x - was).ToString("+0.0;-0.0", ci)} mm)"); }
                else { if (Math.Abs(x - was) < 1e-9) continue; q.Apply(v, x); notes.Add($"{q.Label} {x.ToString(q.Fmt, ci)} {q.Unit} (was {was.ToString(q.Fmt, ci)})"); }
            }
            return notes;
        }
    }
}
