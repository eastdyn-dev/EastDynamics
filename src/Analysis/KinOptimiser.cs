// EastDynamics - suspension hardpoint and rocker optimisers.
// Port of the validated FSAE Suspension Optimiser V1 (v2/optimiser_setup.py, optimiser_runner.py, rocker_optimiser.py,
// rocker_analysis.py): serialisable variable rows (point, axis, bounds), objective rows (Target / Band, Minimise,
// Maximise, legacy kinds) with the same unit-normalised penalty semantics, hard constraints (solver convergence,
// finite responses, hard objective bands, rocker travel limits), differential evolution (best1bin, LHS init) with a
// bounded local refinement. Extended with tyre-derived objectives from the lap (camber utilisation at the lap states,
// Ackermann vs the tyre-desired steering split) and ride targets (motion ratios from Ventura rates).
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using EastLap.Core;
using EastLap.Kinematics;
using EastLap.Model;
using EastLap.IO;

namespace EastLap.Analysis
{
    public sealed class KinVariable
    {
        public string Axle = "front", Role, Side = "Both"; public int Axis; public double Base, Lo, Hi; public bool Free = true;
        public string Label { get { var r = Template.Roles.FirstOrDefault(q => q.Key == Role); string n = r == null ? Role : $"{r.Group} - {r.Label}"; return $"{n} {(Side == "Both" ? "" : "(" + Side + ") ")}{"XYZ"[Axis]}"; } }
    }

    public sealed class KinObjective
    {
        public bool Use = true; public string Metric, Kind = "Target / Band"; public double Target = double.NaN, Min = double.NaN, Max = double.NaN, Weight = 1; public bool Hard; public string Source = "";
        public KinObjective Clone() => (KinObjective)MemberwiseClone();
    }

    public sealed class ObjectiveRow { public string Metric, Status, Band; public bool Active; public double Value, Penalty, Weighted; }

    public sealed class KinCandidate
    {
        public bool Feasible; public double Score; public string Reason = "OK"; public Dictionary<string, double> Metrics = new Dictionary<string, double>();
        public List<ObjectiveRow> Rows = new List<ObjectiveRow>(); public double[] X; public Vehicle Vehicle;
        public Dictionary<string, SweepResult> Curves = new Dictionary<string, SweepResult>();
    }

    public sealed class KinOptSettings
    {
        public double HeaveMin = -10, HeaveMax = 50, RollMin = -2, RollMax = 2, RackMin = -31.75, RackMax = 31.75; public int HeavePts = 15, RollPts = 13, SteerPts = 13;
        public bool EvalSteer = true; public double AckermannRack = 30;
        public int Generations = 8, Population = 4, Seed = 1; public bool LocalRefine = true;
        // rocker constraints (rocker_optimiser defaults)
        public double HeaveTravelLimit = 55, RollTravelLimit = 45, CrossCouplingLimit = 1.5; public bool CrossCouplingHard = false;
    }

    public sealed class KinOptResult
    {
        public KinCandidate Baseline, Best; public List<double> History = new List<double>(); public int Evaluations, Feasible; public double Seconds;
        public List<(string label, double baseV, double best, double lo, double hi, double usagePct, bool atBound)> BoundUsage = new List<(string, double, double, double, double, double, bool)>();
    }

    public static class KinOptimiser
    {
        public const double Infeasible = 1e6;
        public static readonly string[] HardpointRoles = { "uwb_f", "uwb_r", "lwb_f", "lwb_r", "toe_i", "toe_o", "uwb_o", "lwb_o" };
        public static readonly string[] RockerRoles = { "rk_f", "rk_r", "rod_r", "heave", "roll", "spr_r", "spr_c", "rod_w" };

        // ------------------------------------------------------------------ penalty semantics (scalar_penalty)
        public static double? Penalty(double value, string kind, double target, double lower, double upper)
        {
            bool F(double v) => Stats.Finite(v);
            if (!F(value)) return null;
            switch (kind)
            {
                case "Target / Band":
                    {
                        bool ht = F(target), hl = F(lower), hu = F(upper);
                        if (!ht && !hl && !hu) return null; if (hl && hu && lower > upper) return null;
                        double scale = hl && hu ? Math.Max(Math.Abs(upper - lower), 1) : ht ? Math.Max(Math.Abs(target), 1) : 1;
                        double pref = ht ? Math.Abs(value - target) / scale : 0;
                        double outside = Math.Max(Math.Max(hl ? lower - value : 0, hu ? value - upper : 0), 0) / scale;
                        return pref + outside;
                    }
                case "Target value": if (!F(target)) return null; return Math.Abs(value - target) / Math.Max(Math.Abs(target), 1);
                case "Minimise": return value;
                case "Maximise": return -value;
                case "Upper limit": { double rf = F(target) ? target : 0; return Math.Max(value - rf, 0) / Math.Max(Math.Abs(rf), 1); }
                case "Lower limit": { double rf = F(target) ? target : 0; return Math.Max(rf - value, 0) / Math.Max(Math.Abs(rf), 1); }
                case "Band":
                    {
                        bool hl = F(lower), hu = F(upper); if (!hl && !hu) return null;
                        double dist = hl && value < lower ? lower - value : hu && value > upper ? value - upper : 0; if (dist == 0) return 0;
                        double scale = Math.Max(Math.Abs((hu ? upper : lower) - (hl ? lower : upper)), 1); return dist / scale;
                    }
                case "Preferred band":
                    {
                        if (!F(target) || !F(lower) || !F(upper) || lower > upper) return null; double scale = Math.Max(Math.Abs(upper - lower), 1);
                        double pref = Math.Pow((value - target) / scale, 2), outside = Math.Max(Math.Max(lower - value, 0), value - upper); return pref + Math.Pow(outside / scale, 2);
                    }
                case "State-derived": return Math.Max(value, 0);
            }
            return null;
        }

        public static List<KinObjective> DefaultHardpointObjectives(string axle)
        {
            string anti = axle == "front" ? "Anti-dive" : "Anti-squat";
            return new List<KinObjective>
            {
                new KinObjective { Use = false, Metric = "Tyre camber / IA utilisation", Kind = "State-derived", Weight = 0.5, Source = "PAC2002 state-to-tyre workflow (design / lap states)" },
                new KinObjective { Metric = "Bump steer", Min = -0.01, Max = 0.01, Weight = 3, Source = "Provisional engineering target (deg/mm, max |dtoe/dz|)" },
                new KinObjective { Metric = "Roll steer", Min = 0, Max = 0.2, Weight = 2, Source = "Provisional engineering target (deg/deg)" },
                new KinObjective { Metric = "Roll-centre height", Target = axle == "front" ? 15 : double.NaN, Min = 10, Max = axle == "front" ? 50 : 80, Weight = 0.8, Source = "Preferred value inside allowable range (mm)" },
                new KinObjective { Use = false, Metric = "Roll-centre migration", Max = 20, Weight = axle == "front" ? 0.2 : 1.5, Source = "Provisional limit (mm)" },
                new KinObjective { Metric = anti, Min = 25, Max = 35, Weight = 1, Source = "Provisional engineering target (%)" },
                new KinObjective { Use = false, Metric = "Camber gain (heave)", Min = -0.04, Max = -0.01, Weight = 1, Source = "deg/mm at static" },
                new KinObjective { Use = false, Metric = "Camber gain (roll)", Min = -1, Max = -0.4, Weight = 1, Source = "outside-wheel ground camber per degree of roll" },
                new KinObjective { Use = false, Metric = "Scrub radius", Min = 0, Max = 30, Weight = 0.3, Source = "mm" },
                new KinObjective { Use = false, Metric = "KPI", Max = 8, Weight = 0.3, Kind = "Band", Source = "deg" },
                new KinObjective { Use = false, Metric = "Caster", Min = 3, Max = 7, Weight = 0.3, Source = "deg" },
                new KinObjective { Use = false, Metric = "Mechanical trail", Min = 5, Max = 25, Weight = 0.3, Source = "mm" },
                new KinObjective { Use = false, Metric = "Ackermann", Min = -20, Max = 40, Weight = 0.5, Source = "% at the Ackermann rack position (front)" },
                new KinObjective { Use = false, Metric = "Ackermann vs tyre split", Max = 0.5, Kind = "Upper limit", Target = 0, Weight = 1, Source = "deg, RMS error to the tyre-desired steering split (lap)" },
            };
        }

        public static List<KinObjective> DefaultRockerObjectives(string axle) => new List<KinObjective>
        {
            new KinObjective { Metric = "Cross-coupling", Kind = "Minimise", Target = 0, Weight = 1 },
            new KinObjective { Metric = "Static heave MR", Kind = "Band", Target = 1, Min = 0.85, Max = 1.0, Weight = 1 },
            new KinObjective { Metric = "Heave MR variation", Kind = "Minimise", Weight = 0.5 },
            new KinObjective { Metric = "Roll MR variation", Kind = "Minimise", Weight = 0.5 },
            new KinObjective { Use = false, Metric = "Static roll MR", Kind = "Target value", Weight = 0 },
            new KinObjective { Use = false, Metric = "Arm compactness", Kind = "Minimise", Weight = 0 },
        };

        public static List<KinVariable> DefaultHardpointVariables(Vehicle v, string axle, double span = 10)
        {
            var ax = v.Axle(axle); var list = new List<KinVariable>();
            foreach (var role in new[] { "uwb_f", "uwb_r", "lwb_f", "lwb_r", "toe_i", "toe_o" })
            {
                if (!ax.Has(role)) continue; var p = ax.P(role, true);
                for (int a = 0; a < 3; a++)
                {
                    bool free = (role.StartsWith("uwb") || role.StartsWith("lwb")) ? a == 2 : role == "toe_i" ? a != 1 : false; // historical default: pickup Z, tie inboard X/Z
                    double b = a == 0 ? p.X : a == 1 ? p.Y : p.Z;
                    list.Add(new KinVariable { Axle = axle, Role = role, Axis = a, Base = b, Lo = b - span, Hi = b + span, Free = free });
                }
            }
            return list;
        }

        public static List<KinVariable> DefaultRockerVariables(Vehicle v, string axle, double span = 10)
        {
            var ax = v.Axle(axle); var list = new List<KinVariable>(); bool corner = ax.Layout.Springs == SpringLayout.Corner;
            var roles = corner ? new[] { "rk_f", "rk_r", "rod_r", "spr_r", "spr_c" } : new[] { "rk_f", "rk_r", "rod_r", "heave", "roll" };
            var freeDefault = corner ? new[] { "rod_r", "spr_r" } : new[] { "rod_r", "heave", "roll" };
            foreach (var role in roles)
            {
                if (!ax.Has(role)) continue;
                foreach (var side in new[] { "L", "R" })
                {
                    var p = ax.P(role, side == "L");
                    for (int a = 0; a < 3; a++) { double b = a == 0 ? p.X : a == 1 ? p.Y : p.Z; list.Add(new KinVariable { Axle = axle, Role = role, Side = side, Axis = a, Base = b, Lo = b - span, Hi = b + span, Free = freeDefault.Contains(role) }); }
                }
            }
            return list;
        }

        public static Vehicle Apply(Vehicle baseV, List<KinVariable> vars, double[] x)
        {
            var v = Json.Clone(baseV); int i = 0;
            foreach (var r in vars)
            {
                if (!r.Free) continue; double val = x[i++];
                var ax = v.Axle(r.Axle); if (!ax.Points.TryGetValue(r.Role, out var pp)) continue;
                if (r.Side == "Both") { pp.L = Set(pp.L, r.Axis, val); }
                else
                {
                    if (pp.Mirror) { pp.R = pp.L.MirrorY(); pp.Mirror = false; }
                    if (r.Side == "L") pp.L = Set(pp.L, r.Axis, val); else pp.R = Set(pp.R, r.Axis, val);
                }
            }
            return v;
        }
        static Vec3 Set(Vec3 p, int a, double v) => a == 0 ? new Vec3(v, p.Y, p.Z) : a == 1 ? new Vec3(p.X, v, p.Z) : new Vec3(p.X, p.Y, v);

        static double MaxAbsGrad(double[] y, double[] x)
        {
            var g = Interp.Gradient(y, x); double m = 0; foreach (var q in g) if (Stats.Finite(q)) m = Math.Max(m, Math.Abs(q)); return m;
        }

        /// <summary>Hardpoint metrics for one axle (evaluate_baseline_geometry).</summary>
        public static Dictionary<string, double> HardpointMetrics(Vehicle v, string axle, KinOptSettings st, List<StateRow> tyreRows, List<(double steerDeg, double desiredSplit, double pct)> ackTarget,
                                                                  Dictionary<string, SweepResult> curves, out List<string> failures)
        {
            failures = new List<string>(); var met = new Dictionary<string, double>();
            var ak = KinBridge.Axle(v, axle);
            var hv = ak.Heave(st.HeaveMin, st.HeaveMax, st.HeavePts); var rl = ak.Roll(st.RollMin, st.RollMax, st.RollPts);
            curves["heave"] = hv; curves["roll"] = rl;
            foreach (var k in new[] { "camber_deg", "toe_deg" }) if (hv[k] == null || hv[k].Any(q => !Stats.Finite(q))) failures.Add("heave: " + k);
            foreach (var k in new[] { "camber_left_deg", "camber_right_deg", "toe_left_deg", "toe_right_deg" }) if (rl[k] == null || rl[k].Any(q => !Stats.Finite(q))) failures.Add("roll: " + k);
            if (failures.Count > 0) return met;
            int z0 = hv.ZeroIndex(), r0 = rl.ZeroIndex();
            met["Bump steer"] = MaxAbsGrad(hv["toe_deg"], hv.Input);
            met["Roll steer"] = MaxAbsGrad(rl["toe_left_deg"], rl.Input);
            met["Roll-centre height"] = hv["rc_height_mm"][z0];
            met["Roll-centre migration"] = rl["rc_y_mm"].Select(q => Math.Abs(q - rl["rc_y_mm"][r0])).Max();
            if (axle == "front") met["Anti-dive"] = hv["antidive_pct"][z0]; else met["Anti-squat"] = hv["antisquat_pct"][z0];
            met["Anti-lift"] = hv["antilift_pct"]?[z0] ?? double.NaN;
            met["Camber gain (heave)"] = Interp.Gradient(hv["camber_deg"], hv.Input)[z0];
            met["Camber gain (roll)"] = Interp.Gradient(rl["camber_right_deg"], rl.Input)[r0]; // right wheel = outside for + roll
            var sc = ak.Scalars(null, st.AckermannRack);
            met["Scrub radius"] = sc["scrub_mm"]; met["KPI"] = sc["kpi_deg"]; met["Caster"] = sc["caster_deg"]; met["Mechanical trail"] = sc["trail_mm"];
            if (sc.TryGetValue("ackermann_pct", out var ack)) met["Ackermann"] = ack;
            if (st.EvalSteer && ak.L.D.HasRack)
            {
                var sw = ak.Steer(st.RackMin, st.RackMax, st.SteerPts); curves["steer"] = sw;
                if (ackTarget != null && ackTarget.Count > 3 && sw["actual_steering_split_deg"] != null)
                {
                    // compare the geometric split vs the tyre-desired split at the same mean steer
                    var meanSteer = sw.Input.Select((q, i) => 0.5 * (Math.Abs(sw["steer_left_deg"][i]) + Math.Abs(sw["steer_right_deg"][i]))).ToArray();
                    var split = sw["actual_steering_split_deg"]; var pts = meanSteer.Select((s, i) => (s, Math.Abs(split[i]))).Where(t => Stats.Finite(t.Item2)).OrderBy(t => t.s).ToArray();
                    if (pts.Length >= 2)
                    {
                        double e2 = 0; int n = 0; var xs = pts.Select(p => p.s).ToArray(); var ys = pts.Select(p => p.Item2).ToArray();
                        foreach (var t in ackTarget) { if (t.steerDeg > xs.Last()) continue; double g = Interp.Lin(t.steerDeg, xs, ys); e2 += Math.Pow(g - t.desiredSplit, 2); n++; }
                        if (n > 0) met["Ackermann vs tyre split"] = Math.Sqrt(e2 / n);
                    }
                }
            }
            if (tyreRows != null && tyreRows.Count > 0)
            {
                double p = TyreTargets.CamberPenalty(ak, tyreRows.Select(r => r.Clone()).ToList(), out double mv, out int os);
                met["Tyre camber / IA utilisation"] = p; met["Max camber violation"] = mv; met["States outside band"] = os;
            }
            return met;
        }

        /// <summary>Rocker response summary (analyse_rocker_response).</summary>
        public static Dictionary<string, double> RockerMetrics(Vehicle v, string axle, KinOptSettings st, Dictionary<string, SweepResult> curves, out List<string> failures)
        {
            failures = new List<string>(); var met = new Dictionary<string, double>();
            var ak = KinBridge.Axle(v, axle); var rk = KinBridge.Rocker(v, axle, ak);
            if (rk == null) { failures.Add("CLOSURE FAIL: no rocker geometry"); return met; }
            SweepResult hv, rl;
            try { hv = ak.Heave(st.HeaveMin, st.HeaveMax, st.HeavePts, rk); rl = ak.Roll(st.RollMin, st.RollMax, st.RollPts, rk); }
            catch (Exception ex) { failures.Add("CLOSURE FAIL: " + ex.Message); return met; }
            curves["heave"] = hv; curves["roll"] = rl;
            bool corner = rk.Corner; string mrH = corner ? "mr_spring" : "mr_heave", lenH = corner ? "spring_left_mm" : "heave_element_mm", lenR = corner ? "spring_right_mm" : "roll_element_mm";
            var need = new[] { (hv, mrH), (hv, lenH), (hv, lenR), (rl, corner ? "mr_heave_offmode" : "mr_roll"), (rl, lenR), (rl, lenH) };
            foreach (var t in need) if (t.Item1[t.Item2] == null || t.Item1[t.Item2].Any(q => !Stats.Finite(q))) failures.Add($"CLOSURE FAIL ({t.Item1.Mode}: {t.Item2})");
            if (failures.Count > 0) return met;
            int ih = hv.ZeroIndex(), ir = rl.ZeroIndex();
            var hd = hv[lenH].Select(q => q - hv[lenH][ih]).ToArray(); var rd = rl[lenR].Select(q => q - rl[lenR][ir]).ToArray();
            var offR = hv[lenR].Select(q => q - hv[lenR][ih]).ToArray(); var offH = rl[lenH].Select(q => q - rl[lenH][ir]).ToArray();
            met["Static heave MR"] = hv[mrH][ih];
            met["Static roll MR"] = corner ? double.NaN : rl["mr_roll"][ir];
            met["Heave travel required"] = hd.Max() - hd.Min(); met["Roll travel required"] = rd.Max() - rd.Min();
            met["Cross-coupling"] = corner ? 0 : Math.Max(offR.Max(Math.Abs), offH.Max(Math.Abs));
            met["Heave MR variation"] = hv[mrH].Max() - hv[mrH].Min();
            met["Roll MR variation"] = corner ? 0 : rl["mr_roll"].Max() - rl["mr_roll"].Min();
            if (!corner && rl["modal_roll_mr_mm_per_deg"] != null) met["Static modal roll MR (mm/deg)"] = rl["modal_roll_mr_mm_per_deg"][ir];
            var ax = v.Axle(axle); double arm = 0;
            foreach (var side in new[] { true, false }) { var piv = ax.P("rk_f", side); foreach (var r in corner ? new[] { "rod_r", "spr_r" } : new[] { "rod_r", "heave", "roll" }) if (ax.Has(r)) arm += (ax.P(r, side) - piv).Norm; }
            met["Arm compactness"] = arm;
            if (met["Heave travel required"] > st.HeaveTravelLimit) failures.Add("HEAVE TRAVEL OUTSIDE LIMIT");
            if (met["Roll travel required"] > st.RollTravelLimit) failures.Add("ROLL TRAVEL OUTSIDE LIMIT");
            if (st.CrossCouplingHard && met["Cross-coupling"] > st.CrossCouplingLimit) failures.Add("CROSS-COUPLING OUTSIDE LIMIT");
            return met;
        }

        public static KinCandidate Score(Dictionary<string, double> met, List<KinObjective> objs, List<string> failures)
        {
            var c = new KinCandidate { Metrics = met }; double total = 0;
            foreach (var o in objs)
            {
                var row = new ObjectiveRow { Metric = o.Metric, Active = o.Use, Value = met.TryGetValue(o.Metric, out var v) ? v : double.NaN, Band = $"{Fmt.G(o.Min)} .. {Fmt.G(o.Max)}" };
                if (!o.Use) { row.Status = "DISABLED"; c.Rows.Add(row); continue; }
                var p = Penalty(row.Value, o.Kind, o.Target, o.Min, o.Max);
                if (p == null) { row.Status = "OBJECTIVE_DATA_UNAVAILABLE"; failures.Add("OBJECTIVE_DATA_UNAVAILABLE: " + o.Metric); c.Rows.Add(row); continue; }
                if (o.Hard)
                {
                    bool bad = (Stats.Finite(o.Min) && row.Value < o.Min) || (Stats.Finite(o.Max) && row.Value > o.Max) || (!Stats.Finite(o.Min) && !Stats.Finite(o.Max) && Stats.Finite(o.Target) && Math.Abs(row.Value - o.Target) > 1e-9);
                    if (bad) failures.Add("HARD_CONSTRAINT_FAILED: " + o.Metric);
                }
                row.Penalty = p.Value; row.Weighted = p.Value * o.Weight; total += row.Weighted;
                row.Status = (o.Kind == "Minimise" || o.Kind == "Maximise" || o.Kind.Contains("limit")) ? "ACTIVE OBJECTIVE" : p.Value < 1e-4 ? "PASS" : "OUTSIDE TARGET";
                c.Rows.Add(row);
            }
            c.Feasible = failures.Count == 0; c.Score = c.Feasible ? total : Infeasible; c.Reason = c.Feasible ? "OK" : string.Join("; ", failures);
            return c;
        }

        public static KinCandidate Evaluate(Vehicle baseV, string axle, List<KinVariable> vars, List<KinObjective> objs, KinOptSettings st, double[] x, bool rocker,
                                            List<StateRow> tyreRows = null, List<(double, double, double)> ack = null)
        {
            var free = vars.Where(r => r.Free).ToList();
            for (int i = 0; i < free.Count; i++) if (x[i] < free[i].Lo - 1e-9 || x[i] > free[i].Hi + 1e-9) return new KinCandidate { Score = Infeasible, Reason = "BOUND_VIOLATION: " + free[i].Label, X = x };
            Vehicle v; try { v = Apply(baseV, vars, x); } catch (Exception ex) { return new KinCandidate { Score = Infeasible, Reason = "GEOMETRY: " + ex.Message, X = x }; }
            var curves = new Dictionary<string, SweepResult>(); List<string> fails; Dictionary<string, double> met;
            try { met = rocker ? RockerMetrics(v, axle, st, curves, out fails) : HardpointMetrics(v, axle, st, tyreRows, ack, curves, out fails); }
            catch (Exception ex) { return new KinCandidate { Score = Infeasible, Reason = "KINEMATIC_SOLVE_FAILED: " + ex.Message, X = x, Vehicle = v }; }
            var c = Score(met, objs, fails); c.X = x; c.Vehicle = v; c.Curves = curves; return c;
        }

        public static KinOptResult Run(Vehicle baseV, string axle, List<KinVariable> vars, List<KinObjective> objs, KinOptSettings st, bool rocker,
                                       List<StateRow> tyreRows = null, List<(double, double, double)> ack = null, Action<OptProgress> progress = null, CancellationToken ct = default(CancellationToken))
        {
            var sw = System.Diagnostics.Stopwatch.StartNew(); var res = new KinOptResult();
            var free = vars.Where(r => r.Free).ToList(); if (free.Count == 0) throw new InvalidOperationException("No free coordinates configured");
            var lo = free.Select(r => r.Lo).ToArray(); var hi = free.Select(r => r.Hi).ToArray(); var x0 = free.Select(r => Stats.Clamp(r.Base, r.Lo, r.Hi)).ToArray();
            res.Baseline = Evaluate(baseV, axle, vars, objs, st, x0, rocker, tyreRows, ack);
            var memo = new Dictionary<string, KinCandidate>(); object sync = new object(); KinCandidate bestF = null; int evals = 0, feas = 0;
            Func<double[], double> f = x =>
            {
                string key = string.Join(",", x.Select(q => q.ToString("R")));
                lock (sync) if (memo.TryGetValue(key, out var hit)) return hit.Score;
                var c = Evaluate(baseV, axle, vars, objs, st, x, rocker, tyreRows, ack);
                lock (sync) { memo[key] = c; evals++; if (c.Feasible) { feas++; if (bestF == null || c.Score < bestF.Score) bestF = c; } }
                return c.Score;
            };
            var de = DifferentialEvolution.Minimize(f, lo, hi, st.Generations, st.Population, st.Seed, 0.5, 1.0, 0.7, 0.01, true, x0, progress, ct);
            var best = Evaluate(baseV, axle, vars, objs, st, de.X, rocker, tyreRows, ack);
            if (st.LocalRefine && best.Feasible && !ct.IsCancellationRequested)
            {
                var nm = NelderMead.Minimize(f, de.X, lo.Select((l, i) => 0.05 * (hi[i] - l)).ToArray(), lo, hi, 150, 1e-8, null, ct);
                var loc = Evaluate(baseV, axle, vars, objs, st, nm.X, rocker, tyreRows, ack);
                if (loc.Feasible && loc.Score < best.Score) best = loc;
            }
            if (bestF != null && bestF.Score < best.Score) best = Evaluate(baseV, axle, vars, objs, st, bestF.X, rocker, tyreRows, ack);
            res.Best = best; res.History = de.History; res.Evaluations = evals; res.Feasible = feas; res.Seconds = sw.Elapsed.TotalSeconds;
            for (int i = 0; i < free.Count; i++)
            {
                double b = best.X?[i] ?? x0[i]; double span = hi[i] - lo[i];
                res.BoundUsage.Add((free[i].Label, free[i].Base, b, lo[i], hi[i], span > 0 ? 100 * (b - lo[i]) / span : double.NaN, Math.Abs(b - lo[i]) < 1e-6 || Math.Abs(b - hi[i]) < 1e-6));
            }
            return res;
        }
    }
}
