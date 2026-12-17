// EastDynamics - lap simulation with one vehicle model, the 15-DOF model:
//   1. g-g-v envelope of the 15-DOF model (quasi-steady limits by speed) -> line and quasi-steady speed plan
//   2. NMPC on the 15-DOF model drives the lap: the model is the car being simulated and the NMPC's prediction model
//   3. all transients recorded -> results, link loads and energy.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using EastLap.Core;
using EastLap.Model;

namespace EastLap.Dynamics
{
    public sealed class LapOptions
    {
        public bool Transient = true; public double SpeedCap = 0; public bool Standing = false; public Envelope Envelope; public string Name = "Lap";
        public double RecordDt = 0.01;
        /// <summary>Plan a line (corridor or minimum curvature) with a quasi-steady speed plan; off = the track line at its quasi-steady speed.</summary>
        public bool PlanLine = true;
        /// <summary>Replay: a logged speed trace (distance m, speed m/s) the 15-DOF car drives instead of the planned speed (capped by the plan).</summary>
        public double[] ReplayS, ReplayV; public string ReplayName = "";
        /// <summary>Cap the replayed speed to the plan on this line (off: the replayed speed is the plan, e.g. the speed limit on the path the car
        /// actually drives while it steers at a target line it cuts inside).</summary>
        public bool ReplayCapped = true;
        /// <summary>Drive the 15-DOF lap with the NMPC (the Lap page; off in correlation and event batches, which use the path-following driver).</summary>
        public bool Controller = false;
    }

    public sealed class LapResult
    {
        public string Name; public Envelope Env;
        /// <summary>The planned line and its quasi-steady speed plan in the 15-DOF envelope.</summary>
        public PlanResult Plan;
        public SimResult Transient; public SimResult Line;
        /// <summary>Cones the car struck on the driven lap (the transient, else the plan) and on the planned line; null on a track without cones.</summary>
        public ConeReport Cones, PlanCones;
        /// <summary>The edge margin the line was planned with (m): car half width + cone radius + clearance, or the fixed setting.</summary>
        public double EdgeMargin = double.NaN;
        /// <summary>Lap time with 2 s per cone down or out.</summary>
        public double PenalisedLapTime => Cones == null ? LapTime : LapTime + Cones.PenaltyS;
        /// <summary>How the 15-DOF lap was driven ("NMPC ..." or "path-following driver") and the number of NMPC solves.</summary>
        public string Controller = "path-following driver"; public int NmpcSolves;
        /// <summary>Degrees of freedom of the vehicle model (15 with the steering rack, 14 with rigid steering).</summary>
        public int Dof = 15;
        public double PlanLapTime = double.NaN, TransientLapTime = double.NaN, QssLapTime = double.NaN, EnergyKWh = double.NaN;
        public int Iterations; public List<string> Notes = new List<string>(); public Track Track;
        public double LapTime => Stats.Finite(TransientLapTime) ? TransientLapTime : Stats.Finite(PlanLapTime) ? PlanLapTime : QssLapTime;
    }

    public static class LapSim
    {
        /// <summary>
        /// Distance kept between the car's centre line and the course edge: half the car's width (half track + tyre half width),
        /// plus the cone base radius when the edges are cone lines, plus the cone clearance; or the fixed EdgeMargin setting.
        /// </summary>
        public static double EdgeMarginFor(SimSettings s, Track tr, SteeringLock lk)
        {
            if (!s.EdgeMarginFromCar || lk == null) return Math.Max(0, s.EdgeMargin);
            double half = Math.Max(lk.HalfTrackF, lk.HalfTrackR) + lk.TyreHalfWidth;
            return half + (tr != null && tr.HasEdges ? Math.Max(0, tr.ConeRadius) : 0) + Math.Max(0, s.ConeClearance);
        }
        public static string DescribeMargin(SimSettings s, Track tr, SteeringLock lk)
        {
            double em = EdgeMarginFor(s, tr, lk);
            if (!s.EdgeMarginFromCar || lk == null) return $"edge margin {em:F2} m (fixed)";
            double half = Math.Max(lk.HalfTrackF, lk.HalfTrackR) + lk.TyreHalfWidth;
            return $"edge margin {em:F2} m = car half width {half:F2} m" + (tr != null && tr.HasEdges && tr.ConeRadius > 0 ? $" + cone radius {tr.ConeRadius:F2} m" : "") + $" + clearance {Math.Max(0, s.ConeClearance):F2} m";
        }

        /// <summary>
        /// Line inside the cone boundaries that the car can steer: turns tighter than full lock less the understeer reserve
        /// (hairpins) are opened up to the tightest drivable radius, and the notes say where and whether the car still fits.
        /// </summary>
        static Track LockedLine(Track track, SimSettings s, Envelope env, LapResult res)
        {
            var lk = env.Lock; double em = EdgeMarginFor(s, track, lk); res.EdgeMargin = em;
            // in a turn the lock cannot make, the line may still use the margin down to the cone line (and strikes cones there)
            var line = CorridorPlanner.WithinEdges(track, em, lk, out var rep, Math.Min(0.2, em));
            if (lk != null)
            {
                // second pass: in the turns, room for the outside front corner swinging out and the inside rear cutting in
                CorridorPlanner.TurnExtras(track, line, lk, out var xl, out var xr);
                if (xl.Concat(xr).Any(e => e > 0.01)) line = CorridorPlanner.WithinEdges(track, em, lk, out rep, Math.Min(0.2, em), 600, xl, xr);
            }
            if (lk != null && rep.Turns.Count > 0)
            {
                res.Notes.Add($"Steering lock: {lk.Describe()}; the line is planned no tighter than R {rep.RPlan:F2} m (the full-lock radius at {lk.PlanReserveG:F1} g) and tight turns are speed-limited by the lock.");
                foreach (var t in rep.Turns)
                {
                    string fit = double.IsPositiveInfinity(t.tyreOver) ? $"that is still tighter than the car holds at full lock (R {lk.RCgMin:F2} m): it cannot make this turn inside the cones"
                        : t.tyreOver > 0.02 ? $"the outside front tyre still sweeps {t.tyreOver:F2} m over the cone line (cones / off course likely)" : "the car fits inside the cones";
                    res.Notes.Add($"  Turn at s = {t.s:F0} m: line R {t.rBefore:F2} m was tighter than the lock allows; opened to R {t.rAfter:F2} m" + (t.intoMargin > 0.02 ? $", using {t.intoMargin:F2} m of the {em:F2} m edge margin" : "") + $"; {fit}.");
                }
            }
            return line;
        }

        public static LapResult Run(VehicleModel m, Track track, SimSettings s, LapOptions opt, Action<string, double> progress = null, CancellationToken ct = default(CancellationToken))
        {
            var res = new LapResult { Name = opt.Name, Track = track, Dof = m.Dof };
            var env = opt.Envelope ?? EnvelopeBuilder.Build(m, s, (msg, f) => progress?.Invoke(msg, 0.3 * f), ct);
            res.Env = env;
            // a non-ideal driver uses only part of the car's g-g envelope (correlation factor); the 15-DOF replay then follows that plan
            double du = Stats.Clamp(s.DriverGripUse, 0.3, 1.0);
            if (du < 0.9995) { env = env.Scaled(du, du, du); res.Notes.Add($"Driver uses {100 * du:F1} % of the car's g-g envelope (Lap settings: driver grip use)."); }
            Track path; double[] vRef, aRef;
            bool corridorMode = s.Line == LineMode.Corridor && !track.HasEdges;
            if (opt.PlanLine)
            {
                progress?.Invoke("Line and speed plan in the 15-DOF envelope", 0.3);
                PlanResult r;
                if (corridorMode)
                {
                    r = CorridorPlanner.Plan(track, env, Math.Max(0, s.CorridorHalfWidth), opt.Standing);
                    res.Notes.Add($"Cone corridor: the line stays within +/- {s.CorridorHalfWidth:F2} m of the track line (minimum curvature inside the corridor, quasi-steady speed plan in the 15-DOF envelope).");
                }
                else
                {
                    r = CorridorPlanner.PlanOn(track, LockedLine(track, s, env, res), env, opt.Standing);
                    res.Notes.Add($"Minimum-curvature line inside the course boundaries ({DescribeMargin(s, track, env.Lock)}) with a quasi-steady speed plan in the 15-DOF envelope" + (s.Line == LineMode.Corridor ? "; the track has cone boundaries, so the corridor setting is not used." : "."));
                }
                res.Plan = r; res.PlanLapTime = r.LapTime;
                path = r.Line; vRef = r.LineV; aRef = r.LineAx;
                if (opt.SpeedCap > 0) { var q = QssProfile.Speed(path, env, opt.SpeedCap); vRef = q; aRef = Accel(path, q); res.PlanLapTime = QssProfile.LapTime(path, q); }
                res.Line = r.ToResult(opt.Name + " plan");
            }
            else
            {
                path = track; vRef = QssProfile.Speed(track, env, opt.SpeedCap); aRef = Accel(track, vRef);
            }
            res.QssLapTime = QssProfile.LapTime(path, QssProfile.Speed(path, env, opt.SpeedCap));
            if (!opt.Transient) Cones(res, track, env.Lock);
            if (opt.ReplayS != null && opt.ReplayV != null && opt.ReplayS.Length > 10)
            {
                // logged distance scaled to this path's length; the car is never asked for more than the plan allows
                var (ls, lv) = (opt.ReplayS, opt.ReplayV); double s0 = ls.Where(Stats.Finite).Min(), s1 = ls.Where(Stats.Finite).Max(); double k = (s1 - s0) > 1 ? path.Length / (s1 - s0) : 1;
                var xs = new List<double>(); var ys = new List<double>(); double last = double.NegativeInfinity;
                for (int i = 0; i < Math.Min(ls.Length, lv.Length); i++) { double d = (ls[i] - s0) * k; if (Stats.Finite(d) && Stats.Finite(lv[i]) && d > last) { xs.Add(d); ys.Add(lv[i]); last = d; } }
                if (xs.Count > 10)
                {
                    var vr = new double[vRef.Length]; int capped = 0;
                    for (int i = 0; i < vRef.Length; i++) { double lvv = Interp.Lin(path.S[i], xs.ToArray(), ys.ToArray()); vr[i] = opt.ReplayCapped ? Math.Min(lvv, vRef[i] * 1.0) : lvv; if (opt.ReplayCapped && lvv > vRef[i] + 0.3) capped++; }
                    vRef = vr; aRef = Accel(path, vRef);
                    res.Notes.Add($"Replay of {opt.ReplayName}: the car drives " + (opt.ReplayCapped ? "the logged speed" : "the given speed plan") + $" (distance scaled by {k:F3})" + (capped > 0 ? $"; capped to the car's own limit at {100.0 * capped / vRef.Length:F0} % of the lap." : "."));
                }
            }
            if (!opt.Transient || ct.IsCancellationRequested) return res;
            // the 15-DOF lap: NMPC on the 15-DOF model (or the path-following driver alone), with local speed relief where the car leaves the line
            Func<NmpcController> mpcFor = null; string room = "";
            if (opt.Controller && s.NmpcEnabled && opt.PlanLine && opt.SpeedCap <= 0 && opt.ReplayS == null)
            {
                double em = EdgeMarginFor(s, track, env.Lock), hw = Math.Max(0, s.CorridorHalfWidth), band = Math.Max(0.05, s.NmpcBand); var pth = path; bool wholeCourse = s.Line == LineMode.OptimiseInWidth;
                // cone corridor: the same corridor the line was planned in (track line +/- half width); whole course: between the boundaries
                // less the edge margin; minimum curvature: a band around the minimum-curvature line
                room = corridorMode ? $"the cone corridor (track line +/- {hw:F2} m)" : wholeCourse ? $"the course boundaries less the {em:F2} m edge margin" : $"+/- {band:F2} m of the minimum-curvature line";
                mpcFor = () =>
                {
                    var c = new NmpcController(m, pth, band, s.NmpcHorizonTime, s.NmpcPredictionDt, s.NmpcMoveBlocks, s.NmpcSolverIterations);
                    if (corridorMode) c.SetBandFromTrack(track, q => (-hw, hw));
                    else if (wholeCourse) c.SetBandFromTrack(track, q => (track.ERAt(q) + em, track.ELAt(q) - em), band);
                    return c;
                };
            }
            var driver = new PathDriver(m, path, vRef, aRef, s);
            // Retry passes. When the car leaves the line, the speed plan is cut by 4 % over the 55 m up to the failure point and the lap
            // is driven again. Each cut is then refined: once the car gets past that spot with 4 % off, passes with half the cut look for
            // the smallest cut that still gets it past (RefineSteps halvings: to 1 % with 2). Without the refinement the cuts came in
            // whole 4 % steps, so two nearly identical cars could end up a whole cut (up to about a second) apart. Passes counts the
            // failures that get a cut; the refinement passes come on top.
            SimResult best = null; double bestT = double.NaN; int passes = Math.Max(1, s.TransientIterations);
            const double Cut = 0.04; const int RefineSteps = 2;
            double[] beforeCut = null; double at = double.NaN, hi = 0, lo = 0, tried = 0; int steps = 0, cuts = 0;
            (SimResult run, double lapT, double failS, string why) hiRun = (null, double.NaN, double.NaN, "");
            void ApplyCut(double cut) { for (int i = 0; i < path.N; i++) { double ds = path.Wrap(at - path.S[i]); if (ds > path.Length / 2) ds -= path.Length; driver.LocalScale[i] = beforeCut[i] * (ds >= -10 && ds <= 45 ? 1 - cut : 1); } }
            string Why(string w) => string.IsNullOrEmpty(w) ? "did not finish" : w;
            string what = mpcFor != null ? "15-DOF lap with NMPC" : "15-DOF transient lap";
            for (int it = 0; !ct.IsCancellationRequested; it++)
            {
                double p0 = 0.35, pw = 0.6;
                progress?.Invoke($"{what}, pass {it + 1}", p0);
                var mpc = mpcFor?.Invoke();
                var run = Replay(m, path, driver, s, opt, out double lapT, out double failS, out string why, ct, mpc, f => progress?.Invoke($"{what}, pass {it + 1}", p0 + pw * f));
                res.Iterations = it + 1;
                if (mpc != null) { res.NmpcSolves += mpc.Solves; res.Controller = "NMPC on the 15-DOF model, " + mpc.Describe(); }
                bool ok = double.IsNaN(failS);
                var outcome = (run, lapT, failS, why);
                if (beforeCut != null)
                {
                    // a cut is being tried at 'at': did the car get past it (finish, or fail further on)?
                    double ahead = ok ? double.PositiveInfinity : path.Wrap(failS - at); bool past = ok || (ahead > 5 && ahead < path.Length / 2);
                    if (past) { hi = tried; hiRun = outcome; } else lo = tried;
                    res.Notes.Add($"Pass {it + 1}: {100 * tried:F1} % off near s = {at:F0} m: " + (ok ? "the car held the line for the whole lap." : past ? $"past it, then the car {Why(why)} near s = {failS:F0} m." : $"not enough, the car {Why(why)} near s = {failS:F0} m."));
                    if (!past && tried >= Cut) { best = run; bestT = lapT; beforeCut = null; } // a full cut was not enough: cut again where it failed, on top
                    else if (steps < RefineSteps) { steps++; tried = 0.5 * (lo + hi); ApplyCut(tried); continue; }
                    else
                    {
                        // refined: keep the smallest cut that got past, and carry on from the lap driven with it
                        ApplyCut(hi); beforeCut = null; (run, lapT, failS, why) = hiRun; ok = double.IsNaN(failS);
                        best = run; bestT = lapT;
                        if (ok) break;
                    }
                }
                else { best = run; bestT = lapT; if (ok) break; }
                // a failure: relieve speed before the failure point and try again
                if (ok || cuts + 1 >= passes) break;
                cuts++; at = failS; beforeCut = (double[])driver.LocalScale.Clone(); hi = Cut; lo = 0; tried = Cut; steps = 0;
                ApplyCut(Cut);
                res.Notes.Add($"Pass {it + 1}: the car {Why(why)} near s = {failS:F0} m; the speed plan is reduced there by {100 * Cut:F0} %.");
            }
            if (mpcFor != null && Stats.Finite(bestT))
                res.Notes.Add($"NMPC on the 15-DOF model ({res.Controller.Substring(res.Controller.IndexOf(',') + 2)}): {bestT:F2} s within {room} (quasi-steady plan {Fmt.F(res.PlanLapTime, 2)} s, {res.NmpcSolves} solves).");
            res.Transient = best; res.TransientLapTime = bestT;
            Cones(res, track, env.Lock);
            if (best != null && best["energy"] != null && best["energy"].Length > 0) res.EnergyKWh = best["energy"].Last();
            if (s.Cond != null && s.Cond.Enabled && s.Cond.EnergyBudgetKwh > 0 && Stats.Finite(res.EnergyKWh))
            {
                double over = res.EnergyKWh - s.Cond.EnergyBudgetKwh;
                res.Notes.Add($"Energy {res.EnergyKWh:F3} kWh against a budget of {s.Cond.EnergyBudgetKwh:F3} kWh per lap: " + (over > 0 ? $"over by {over:F3} kWh ({100 * over / s.Cond.EnergyBudgetKwh:F1} %) - lower the power scale or add power scaling by speed." : $"{-over:F3} kWh to spare."));
            }
            progress?.Invoke("Lap complete", 1);
            return res;
        }

        /// <summary>Cones struck on the planned line and on the driven lap; the results carry the count and the FSAE penalty.</summary>
        static void Cones(LapResult res, Track track, SteeringLock lk)
        {
            if (track?.Cones == null || track.Cones.Count == 0) return;
            try
            {
                var pl = res.Plan?.Line;
                if (pl != null) res.PlanCones = ConeCheck.Run(track, pl.X, pl.Y, pl.Psi, res.Plan.T, lk);
                var tr = res.Transient;
                if (tr != null && tr["x"] != null && tr["y"] != null && tr["heading"] != null)
                    res.Cones = ConeCheck.Run(track, tr["x"], tr["y"], tr["heading"].Select(d => d * Geo.Deg).ToArray(), tr["time"], lk);
                else res.Cones = res.PlanCones;
                var c = res.Cones; if (c == null) return;
                foreach (var sr in new[] { res.Transient, res.Line })
                {
                    if (sr == null) continue; var rep = sr == res.Line ? res.PlanCones ?? c : c;
                    sr.Scalars["cones_struck"] = rep.Hits.Count; sr.Scalars["cone_penalty"] = rep.PenaltyS;
                    if (sr.Scalars.TryGetValue("lap_time", out var lt) && Stats.Finite(lt)) sr.Scalars["lap_time_penalised"] = lt + rep.PenaltyS;
                }
                res.Notes.Add($"Cones (car {2 * c.Half:F2} m wide over the tyres, {c.Front + c.Rear:F2} m long): driven lap {c.Describe()}" + (res.PlanCones != null && res.PlanCones != c ? $"; planned line {res.PlanCones.Describe()}" : "") + (c.Hits.Count > 0 ? $". FSAE: 2 s per cone down or out, so {Fmt.F(res.LapTime, 2)} s + {c.PenaltyS:F0} s = {Fmt.F(res.PenalisedLapTime, 2)} s if every struck cone goes down." : "."));
                if (c.Hits.Count > 0) res.Notes.Add("  Struck at s = " + string.Join(", ", c.Hits.Take(30).Select(h => $"{h.S:F0}")) + (c.Hits.Count > 30 ? ", ..." : "") + " m.");
            }
            catch (Exception ex) { res.Notes.Add("Cone check failed: " + ex.Message); }
        }

        public static double[] Accel(Track path, double[] v)
        {
            int n = v.Length; double ds = path.Length / n; var a = new double[n];
            for (int i = 0; i < n; i++) { double vn = v[(i + 1) % n]; a[i] = (vn * vn - v[i] * v[i]) / (2 * ds); }
            return a;
        }

        public static SimResult Replay(VehicleModel m, Track path, PathDriver driver, SimSettings s, LapOptions opt, out double lapTime, out double failS, CancellationToken ct, NmpcController mpc = null, Action<double> onProgress = null) => Replay(m, path, driver, s, opt, out lapTime, out failS, out _, ct, mpc, onProgress);

        public static SimResult Replay(VehicleModel m, Track path, PathDriver driver, SimSettings s, LapOptions opt, out double lapTime, out double failS, out string failWhy, CancellationToken ct, NmpcController mpc = null, Action<double> onProgress = null)
        {
            double dt = s.TimeStep; var sim = new Simulator(m, dt).ForRun(path);
            if (s.RoadClass > 0) sim.Road = new RoadProfile(s.RoadClass, path.Length * 1.2, s.RoadSeed);
            // flying lap on a closed path: start a run-in distance before the line so the car is settled (yaw rate,
            // slip, load transfer) when the timed lap begins
            bool runIn = !opt.Standing && path.Closed;
            double sStart = runIn ? path.Wrap(-Math.Max(25, 2.0 * driver.VRefAt(0))) : 0;
            double v0 = opt.Standing ? 0.5 : driver.VRefAt(sStart);
            var x = m.InitialState(v0, path.XAt(sStart), path.YAt(sStart), path.PsiAt(sStart));
            // initial yaw rate consistent with the path curvature
            if (runIn) x[S.R] = v0 * path.KAt(sStart);
            driver.Reset(sStart);
            failWhy = "";
            var rec = new Recorder(); double t = 0, sPrev = sStart, dist = runIn ? sStart - path.Length : 0; lapTime = double.NaN; failS = double.NaN;
            int every = Math.Max(1, (int)Math.Round(opt.RecordDt / dt)); int k = 0; var c = new Controls();
            double tMax = Math.Max(30, 3 * path.Length / Math.Max(5, driver.VRefAt(0)));
            double tLap0 = runIn ? double.NaN : 0; double maxDev = s.MaxLineDeviation > 0 ? s.MaxLineDeviation : 0.8;
            while (t < tMax && !ct.IsCancellationRequested)
            {
                if (k % 2 == 0) { c = driver.Update(x, dt * 2); if (mpc != null) c = mpc.Apply(x, driver, c, t); }
                if (onProgress != null && k % 2000 == 0) onProgress(Stats.Clamp(dist / path.Length, 0, 1));
                double distPrev = dist;
                sim.Step(x, c); t += dt; k++;
                if (sim.StopRequested) { failS = double.NaN; break; }
                double sNow = driver.CurS;
                double dsAdv = sNow - sPrev; if (dsAdv < -path.Length / 2) dsAdv += path.Length; if (dsAdv > path.Length / 2) dsAdv -= path.Length;
                dist += Math.Max(0, dsAdv); sPrev = sNow;
                if (double.IsNaN(tLap0))
                {
                    if (dist >= 0) { tLap0 = t - dt * dist / Math.Max(1e-6, dist - distPrev); rec = new Recorder(); x[S.Energy] = 0; }
                    else { if ((mpc != null ? mpc.Outside(sNow, driver.CurN) > maxDev : Math.Abs(driver.CurN) > 2 * maxDev) || double.IsNaN(x[S.U])) { failS = 0; break; } continue; }
                }
                if (k % every == 0)
                {
                    var o = sim.Outputs(x, c);
                    Simulator.Record(rec, t - tLap0, x, sim.Effective(c), o, m, dist, driver.CurN);
                    // with the NMPC the car may use its whole band; it has left the course when it is half the deviation limit outside it
                    bool off = mpc != null ? mpc.Outside(sNow, driver.CurN) > 0.5 * maxDev : Math.Abs(driver.CurN) > maxDev;
                    // a spin: body slip over 12 deg with the rear axle sliding too (in a tight turn at low speed the body slip alone is
                    // large from geometry while the rear tyres barely slip)
                    double rearSlip = Math.Atan2(x[S.V] + m.XRear * x[S.R], Math.Max(0.5, x[S.U]));
                    bool spun = Math.Abs(o.Beta) > 12 * Geo.Deg && Math.Abs(rearSlip) > 8 * Geo.Deg;
                    if (off || spun) failWhy = off ? (mpc != null ? "left the allowed band" : "left the line") : "spun (body slip over 12 deg, rear axle sliding)";
                    if (off || spun || double.IsNaN(x[S.U])) { failS = sNow; break; }
                }
                if (dist >= path.Length - 0.05) { lapTime = t - tLap0 - (dist - path.Length) / Math.Max(1, x[S.U]); break; }
            }
            if (double.IsNaN(lapTime) && double.IsNaN(failS)) failS = driver.CurS;
            var r = rec.ToResult(opt.Name + $" {m.Dof}-DOF" + (mpc != null ? " NMPC" : ""));
            r.Scalars["lap_time"] = lapTime; return r;
        }

        // ------------------------------------------------------------------ events with the 15-DOF model
        /// <summary>Acceleration event: standing start, full throttle, time to cover the distance.</summary>
        public static (double time, SimResult run, double energy) Acceleration(VehicleModel m, SimSettings s, double distance, CancellationToken ct = default(CancellationToken))
        {
            double dt = s.TimeStep; var sim = new Simulator(m, dt).ForRun(); var x = m.InitialState(0.3); var c = new Controls { Throttle = 1 };
            var rec = new Recorder(); double t = 0, d = 0; double sign = Math.Sign(m.RackFor(0.01) - m.RackFor(0)); int k = 0;
            while (d < distance && t < 30 && !ct.IsCancellationRequested)
            {
                c.Rack = -sign * 2.0 * x[S.R] * Geo.Rad;
                double u0 = x[S.U]; sim.Step(x, c); t += dt; d += 0.5 * (u0 + x[S.U]) * dt; k++;
                if (sim.StopRequested) break;
                if (k % 10 == 0) Simulator.Record(rec, t, x, sim.Effective(c), sim.Outputs(x, c), m, d, 0);
            }
            var run = rec.ToResult("Acceleration event"); run.Scalars["time"] = t;
            return (t, run, x[S.Energy] / 3.6e6);
        }

        /// <summary>Skidpad: steady-state circle of the given centre-line radius, time for one lap from the max sustainable speed.</summary>
        public static (double time, double speed, SimResult run) Skidpad(VehicleModel m, SimSettings s, double radius, double gripFactor = 1.0, CancellationToken ct = default(CancellationToken))
        {
            // circle track; QSS speed from the envelope, then confirm with a transient lap of the circle
            int n = 400; var xs = new double[n]; var ys = new double[n]; var ws = new double[n];
            for (int i = 0; i < n; i++) { double a = 2 * Math.PI * i / n; xs[i] = radius * Math.Sin(a); ys[i] = radius * (1 - Math.Cos(a)); ws[i] = 3; }
            var circle = Track.FromPoints(xs, ys, ws, true, 0.25, "Skidpad", 0);
            // find the max steady speed with the full model on the circle (bisection on transient holds)
            double lo = 4, hi = 20; SimResult last = null;
            for (int it = 0; it < 9 && !ct.IsCancellationRequested; it++)
            {
                double v = 0.5 * (lo + hi);
                var vref = Enumerable.Repeat(v, circle.N).ToArray(); var aref = new double[circle.N];
                var drv = new PathDriver(m, circle, vref, aref, s);
                var opt = new LapOptions { Name = "Skidpad", RecordDt = 0.02 };
                var run = Replay(m, circle, drv, s, opt, out double lapT, out double fail, ct);
                double holdErr = run["lateral_offset"]?.Skip(run.Length / 2).Select(Math.Abs).DefaultIfEmpty(9).Max() ?? 9;
                if (double.IsNaN(fail) && holdErr < 0.6) { lo = v; last = run; } else hi = v;
            }
            double time = 2 * Math.PI * radius / lo / Math.Sqrt(Math.Max(0.1, gripFactor));
            return (time, lo, last);
        }
    }
}
