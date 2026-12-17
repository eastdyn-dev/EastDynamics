// EastDynamics - tyre-derived kinematic and rocker targets (from the TIR file, the vehicle and the lap).
// Ports the validated optimiser's workflow (design states -> wheel loads -> PAC2002 optimum IA / 99 % band / peak slip
// -> camber, steering-split and ride/roll targets) and extends it with states and poses taken directly from the
// 15-DOF lap: every state carries the simulated wheel loads (aero, load transfer, anti geometry included) and the
// simulated suspension heave/roll, so the kinematic optimiser works on what the car actually does on track.
using System;
using System.Collections.Generic;
using System.Linq;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.Kinematics;
using EastLap.Model;
using EastLap.Tyres;

namespace EastLap.Analysis
{
    public sealed class DesignState
    {
        public string Name; public double AyG, AxG, Weight = 1; public string Source = "Template";
        // pose (axle mean wheel travel, mm; suspension roll, deg: + = right side in bump; front rack mm) and wheel loads (N, FL FR RL RR)
        public double FrontHeaveMm = double.NaN, RearHeaveMm = double.NaN, RollDeg = double.NaN, RackMm = 0; public double[] Fz;
        public double[] SimCamberDeg; // simulated camber per wheel (lap states)
        public DesignState Clone() { var c = (DesignState)MemberwiseClone(); c.Fz = Fz?.ToArray(); c.SimCamberDeg = SimCamberDeg?.ToArray(); return c; }

        public static List<DesignState> Templates() => new List<DesignState>
        {
            new DesignState { Name = "Static", AyG = 0, AxG = 0, Weight = 0.5 },
            new DesignState { Name = "Moderate corner", AyG = 1.0, Weight = 1.0 },
            new DesignState { Name = "High corner", AyG = 1.6, Weight = 1.0 },
            new DesignState { Name = "Peak / extreme corner", AyG = 1.9, Weight = 0.5 },
            new DesignState { Name = "Heavy braking", AxG = -1.9, Weight = 0.8 },
            new DesignState { Name = "Trail braking / combined", AyG = 1.9, AxG = -0.6, Weight = 1.0 },
            new DesignState { Name = "Max acceleration", AxG = 0.65, Weight = 0.6 },
            new DesignState { Name = "Skidpad", AyG = 1.63, Weight = 0.8 },
        };
    }

    public sealed class RideTargets
    {
        public double FrontRideHz = 4.2, RearRideHz = 3.6, RollGradientDegPerG = 0.7, FrontLltd = 0.5; // inputs
        public double FrontSprungAxleKg, RearSprungAxleKg, TyreRateNmm, FrontHeaveWheelRateNmm, RearHeaveWheelRateNmm, RollStiffnessNmDeg, FrontRollStiffnessNmDeg, RearRollStiffnessNmDeg;
        public double FrontHeaveMrTarget = double.NaN, RearHeaveMrTarget = double.NaN, FrontRollMrTarget = double.NaN, RearRollMrTarget = double.NaN; // element mm / wheel mm (heave), element mm / deg (roll)
        public double BrakingPitchDegPerG, AccelPitchDegPerG;
        public List<string> Notes = new List<string>();
    }

    public sealed class StateRow
    {
        public string State, Wheel, InsideOutside; public double AyG, AxG, Weight, Fz, OptimumIaDeg, IaLoDeg, IaHiDeg, TargetCamberDeg, BandLoDeg, BandHiDeg, PeakAlphaDeg, PeakMu;
        public double HeaveMm, RollDeg, ActualCamberDeg = double.NaN, OutsideBandDeg = double.NaN, Penalty = double.NaN; public string Status = "";
        public StateRow Clone() => (StateRow)MemberwiseClone();
    }

    public sealed class TyreTargetResult
    {
        public List<StateRow> Rows = new List<StateRow>();
        public double[] MapFz, MapOptIa, MapIaLo, MapIaHi, MapPeakAlpha, MapPeakMu;
        public RideTargets Ride;
        public List<(string state, double desiredSplitDeg, double steerDeg)> SteeringSplit = new List<(string, double, double)>();
        public double CamberPenalty = double.NaN, MaxViolationDeg = double.NaN; public int OutsideStates;
        // lap scatter: per wheel (Fz, actual camber, band lo, band hi)
        public Dictionary<string, List<(double fz, double camber, double lo, double hi, double opt)>> LapCamber = new Dictionary<string, List<(double, double, double, double, double)>>();
        public List<(double steerDeg, double desiredSplit, double desiredAckPct)> LapAckermann = new List<(double, double, double)>();
        public List<string> Notes = new List<string>(); public bool UsedFractionCriterion;
    }

    public static class TyreTargets
    {
        public static readonly string[] W = { "FL", "FR", "RL", "RR" };

        /// <summary>Quasi-static wheel loads (simple axle-track model; LLTD splits the roll moment when given).</summary>
        public static double[] QuasiStaticLoads(VehicleModel m, double axG, double ayG, double frontLltd = double.NaN)
        {
            var d = m.D; double M = d.TotalMass, g = Geo.G, h = d.CG.Z / 1000, wb = d.WheelbaseMm / 1000, tf = d.FrontTrackMm / 1000, tr = d.RearTrackMm / 1000;
            double ff = 1 - d.RearWeightFraction; double dLong = M * axG * g * h / wb, roll = M * ayG * g * h;
            double lf = double.IsNaN(frontLltd) ? ff : frontLltd;
            double dlf = lf * roll / tf, dlr = (1 - lf) * roll / tr; double fT = M * g * ff - dLong, rT = M * g * (1 - ff) + dLong;
            return new[] { fT / 2 - dlf, fT / 2 + dlf, rT / 2 - dlr, rT / 2 + dlr };
        }

        /// <summary>Ventura-Lecha ride / pitch estimator and wheel-rate, MR targets (port of pose_dynamics_summary + extensions).</summary>
        public static RideTargets Ride(VehicleModel m, RideTargets inp)
        {
            var r = inp; var d = m.D; double g = Geo.G;
            r.FrontSprungAxleKg = d.TotalMass * (1 - d.RearWeightFraction) - (d.Unsprung[0] + d.Unsprung[1]);
            r.RearSprungAxleKg = d.TotalMass * d.RearWeightFraction - (d.Unsprung[2] + d.Unsprung[3]);
            double kt = m.Kt[0]; r.TyreRateNmm = kt / 1000;
            double Rates(double f, double mass) { double ride = Math.Pow(2 * Math.PI * f, 2) * mass, den = kt - ride / 2; return den <= 0 ? double.NaN : kt * ride / den; }
            double kf = Rates(r.FrontRideHz, r.FrontSprungAxleKg), kr = Rates(r.RearRideHz, r.RearSprungAxleKg);
            r.FrontHeaveWheelRateNmm = kf / 1000; r.RearHeaveWheelRateNmm = kr / 1000;
            // roll stiffness for the roll gradient (sprung mass about the roll axis)
            var akF = m.T.Axles[0]; var akR = m.T.Axles[1];
            double rcF = akF.Scalars().TryGetValue("rc_height_mm", out var a1) ? a1 : 30, rcR = akR.Scalars().TryGetValue("rc_height_mm", out var a2) ? a2 : 30;
            double rcAtCg = rcF + (rcR - rcF) * (d.XFront - d.SprungCG.X) / Math.Max(1, d.XFront - d.XRear);
            double arm = (d.SprungCG.Z - rcAtCg) / 1000; double kphi = d.SprungMass * g * arm / Math.Max(1e-3, r.RollGradientDegPerG); // N m per deg
            r.RollStiffnessNmDeg = kphi; r.FrontRollStiffnessNmDeg = kphi * r.FrontLltd; r.RearRollStiffnessNmDeg = kphi * (1 - r.FrontLltd);
            // pitch gradients (braking / acceleration), anti geometry from the kinematics
            double ad = akF.Scalars().TryGetValue("antidive_pct", out var b1) && Stats.Finite(b1) ? b1 / 100 : 0, al = akR.Scalars().TryGetValue("antilift_pct", out var b2) && Stats.Finite(b2) ? b2 / 100 : 0;
            double asq = akR.Scalars().TryGetValue("antisquat_pct", out var b3) && Stats.Finite(b3) ? b3 / 100 : 0, ar = akF.Scalars().TryGetValue("antilift_pct", out var b4) && Stats.Finite(b4) ? b4 / 100 : 0;
            double M = d.TotalMass, h = d.CG.Z / 1000, wb = d.WheelbaseMm / 1000;
            r.BrakingPitchDegPerG = Math.Atan(M * g * h / (wb * wb) * ((1 - al) / kr + (1 - ad) / kf + 1 / kt)) * Geo.Rad;
            r.AccelPitchDegPerG = Math.Atan(M * g * h / (wb * wb) * ((1 - ar) / kf + (1 - asq) / kr + 1 / kt)) * Geo.Rad;
            // element MR targets with the current spring rates
            for (int a = 0; a < 2; a++)
            {
                var sp = m.Veh.Springs(a == 0 ? "front" : "rear"); var rk = m.T.Rockers[a]; double kw = a == 0 ? kf : kr; double kphiA = a == 0 ? r.FrontRollStiffnessNmDeg : r.RearRollStiffnessNmDeg;
                if (rk == null) continue;
                if (rk.Corner)
                {
                    double mr = Math.Sqrt(kw / 2 / (sp.CornerK * 1000)); if (a == 0) r.FrontHeaveMrTarget = mr; else r.RearHeaveMrTarget = mr;
                    r.Notes.Add($"{(a == 0 ? "Front" : "Rear")}: coil-over MR target {mr:F3} (spring/wheel) for {kw / 2000:F1} N/mm wheel rate with {sp.CornerK:F0} N/mm springs.");
                }
                else
                {
                    double mrH = Math.Sqrt(kw / (sp.HeaveK * 1000)); // element mm per wheel mm, both wheels moving
                    double mrR = Math.Sqrt(kphiA * Geo.Rad / (sp.RollK * 1000)) * 1000 * Geo.Deg; // element mm per degree of roll
                    if (a == 0) { r.FrontHeaveMrTarget = mrH; r.FrontRollMrTarget = mrR; } else { r.RearHeaveMrTarget = mrH; r.RearRollMrTarget = mrR; }
                    r.Notes.Add($"{(a == 0 ? "Front" : "Rear")}: heave MR target {mrH:F3} mm/mm for {kw / 1000:F1} N/mm axle heave wheel rate with {sp.HeaveK:F1} N/mm heave spring; roll MR target {mrR:F2} mm/deg for {kphiA:F0} N m/deg with {sp.RollK:F1} N/mm roll spring (no ARB, no tyre roll compliance).");
                }
            }
            return r;
        }

        /// <summary>Automatic (Ventura) poses for template states: axle heave from the pitch gradient, roll from the roll gradient.</summary>
        public static void AutoPoses(VehicleModel m, List<DesignState> states, RideTargets ride)
        {
            var d = m.D; double wb = d.WheelbaseMm / 1000, rearFrac = d.RearWeightFraction; double af = rearFrac * wb, ar = (1 - rearFrac) * wb;
            foreach (var s in states)
            {
                if (s.Source == "Lap") continue;
                double grad = s.AxG < 0 ? ride.BrakingPitchDegPerG : ride.AccelPitchDegPerG; double theta = -s.AxG * grad * Geo.Deg;
                s.FrontHeaveMm = af * Math.Tan(theta) * 1000; s.RearHeaveMm = -ar * Math.Tan(theta) * 1000;
                s.RollDeg = Math.Sign(s.AyG) * Math.Abs(s.AyG) * ride.RollGradientDegPerG; // + ay (left turn) -> right side in bump
                s.Fz = QuasiStaticLoads(m, s.AxG, s.AyG, ride.FrontLltd);
            }
        }

        /// <summary>Design states clustered from a 15-DOF lap: (ax, ay) bins, time-fraction weights, simulated loads and poses.</summary>
        public static List<DesignState> FromLap(VehicleModel m, SimResult run, double minFraction = 0.01)
        {
            var ax = run["ax"]; var ay = run["ay"]; int n = ax?.Length ?? 0; var list = new List<DesignState>(); if (n == 0) return list;
            double[] ayEdges = { 0, 0.3, 0.8, 1.2, 1.5, 9 }; double[] axEdges = { -9, -0.8, -0.2, 0.2, 9 };
            string[] ayNames = { "straight", "light corner", "moderate corner", "high corner", "peak corner" }; string[] axNames = { "heavy braking", "braking", "steady", "accelerating" };
            var tr = W.Select(w => run["travel_" + w]).ToArray(); var fz = W.Select(w => run["Fz_" + w]).ToArray(); var cam = W.Select(w => run["camber_" + w]).ToArray(); var rack = run["rack"];
            double htF = m.D.FrontTrackMm / 2, htR = m.D.RearTrackMm / 2;
            for (int i = 0; i + 1 < ayEdges.Length; i++)
                for (int j = 0; j + 1 < axEdges.Length; j++)
                {
                    // fold left and right turns together, mapping right turns onto +ay (left turn, right wheels outside)
                    var idx = Enumerable.Range(0, n).Where(k => Math.Abs(ay[k]) >= ayEdges[i] && Math.Abs(ay[k]) < ayEdges[i + 1] && ax[k] >= axEdges[j] && ax[k] < axEdges[j + 1]).ToList();
                    double frac = idx.Count / (double)n; if (frac < minFraction) continue;
                    var s = new DesignState { Name = $"Lap: {ayNames[i]}, {axNames[j]}", Source = "Lap", Weight = frac };
                    double sAy = 0, sAx = 0, fh = 0, rh = 0, rl = 0, rk = 0; var f = new double[4]; var c = new double[4];
                    foreach (var k in idx)
                    {
                        bool flip = ay[k] < 0; sAy += Math.Abs(ay[k]); sAx += ax[k];
                        int[] map = flip ? new[] { 1, 0, 3, 2 } : new[] { 0, 1, 2, 3 }; // mirror so the right wheels are outside
                        for (int w = 0; w < 4; w++) { f[w] += fz[map[w]][k]; c[w] += cam[map[w]][k]; }
                        double tl = tr[map[0]][k], trr = tr[map[1]][k], tlr = tr[map[2]][k], trr2 = tr[map[3]][k];
                        fh += 0.5 * (tl + trr); rh += 0.5 * (tlr + trr2);
                        rl += 0.5 * (Math.Atan((trr - tl) / (2 * htF)) + Math.Atan((trr2 - tlr) / (2 * htR))) * Geo.Rad; rk += (flip ? -1 : 1) * (rack?[k] ?? 0);
                    }
                    int cnt = idx.Count; s.AyG = sAy / cnt; s.AxG = sAx / cnt; s.FrontHeaveMm = fh / cnt; s.RearHeaveMm = rh / cnt; s.RollDeg = rl / cnt; s.RackMm = rk / cnt;
                    s.Fz = f.Select(q => q / cnt).ToArray(); s.SimCamberDeg = c.Select(q => q / cnt).ToArray();
                    list.Add(s);
                }
            return list;
        }

        sealed class ReqCache { public Dictionary<int, TyreAnalysis.Requirement> D = new Dictionary<int, TyreAnalysis.Requirement>(); }
        static TyreAnalysis.Requirement Req(Pac2002 t, double fz, double grip, ReqCache c)
        {
            int key = (int)Math.Round(Math.Max(50, fz) / 10); lock (c) { if (c.D.TryGetValue(key, out var r)) return r; }
            var q = TyreAnalysis.AtLoad(t, key * 10.0, grip, 41, 301); lock (c) c.D[key] = q; return q;
        }
        static readonly ReqCache cache = new ReqCache();

        /// <summary>Slip angle (deg) at which |Fy| first reaches the given fraction of its maximum over the fitted range
        /// (at the optimum IA). Gives a resolvable "working" slip angle when the fitted peak sits at ALPMAX.</summary>
        public static double AlphaAtFraction(Pac2002 t, double fz, double iaDeg, double frac = 0.95)
        {
            int n = 301; double amax = t.ALPMAX, best = 0; var f = new double[n];
            for (int i = 0; i < n; i++) { double a = amax * i / (n - 1); f[i] = Math.Abs(t.Fy0(a, iaDeg * Geo.Deg, fz)); best = Math.Max(best, f[i]); }
            for (int i = 1; i < n; i++) if (f[i] >= frac * best) { double a0 = amax * (i - 1) / (n - 1), a1 = amax * i / (n - 1); double tt = (frac * best - f[i - 1]) / Math.Max(1e-12, f[i] - f[i - 1]); return (a0 + tt * (a1 - a0)) * Geo.Rad; }
            return amax * Geo.Rad;
        }
        public static bool UseFractionCriterion = true; public static double AlphaFraction = 0.95;
        static double WorkingAlpha(Pac2002 t, TyreAnalysis.Requirement q, out bool fromFraction)
        {
            fromFraction = false;
            if (q.PeakAlphaStatus == TyreAnalysis.VALID) return q.PeakAlphaDeg;
            if (!UseFractionCriterion) return double.NaN;
            fromFraction = true; return AlphaAtFraction(t, q.Fz, q.OptimumIaDeg, AlphaFraction);
        }

        /// <summary>Requirement rows for the states (outside wheels for lateral states, both wheels otherwise), per axle.</summary>
        public static List<StateRow> Requirements(VehicleModel m, List<DesignState> states, double gripScale)
        {
            var rows = new List<StateRow>();
            foreach (var s in states)
            {
                var fz = s.Fz ?? QuasiStaticLoads(m, s.AxG, s.AyG);
                for (int w = 0; w < 4; w++)
                {
                    bool lateral = Math.Abs(s.AyG) > 1e-6; bool outside = lateral && (s.AyG > 0 ? w % 2 == 1 : w % 2 == 0);
                    if (lateral && !outside) continue;
                    var t = m.Tyre[w]; var q = Req(t, fz[w], gripScale, cache);
                    rows.Add(new StateRow
                    {
                        State = s.Name, Wheel = W[w], InsideOutside = lateral ? "outside" : "neutral", AyG = s.AyG, AxG = s.AxG, Weight = s.Weight, Fz = fz[w],
                        OptimumIaDeg = q.OptimumIaDeg, IaLoDeg = q.Ia99LowerDeg, IaHiDeg = q.Ia99UpperDeg, TargetCamberDeg = -q.OptimumIaDeg, BandLoDeg = -q.Ia99UpperDeg, BandHiDeg = -q.Ia99LowerDeg,
                        PeakAlphaDeg = q.PeakAlphaDeg, PeakMu = q.PeakMuScaled, HeaveMm = w < 2 ? s.FrontHeaveMm : s.RearHeaveMm, RollDeg = s.RollDeg
                    });
                }
            }
            return rows;
        }

        /// <summary>Camber utilisation of a candidate axle geometry at the state poses (exact combined heave + roll, rack 0).</summary>
        public static double CamberPenalty(AxleKinematics ak, List<StateRow> rows, out double maxViol, out int outside, double preferWeight = 0.1)
        {
            maxViol = 0; outside = 0; var states = new Dictionary<string, (double p, double w, int n)>(); var outStates = new HashSet<string>();
            foreach (var r in rows)
            {
                if ((r.Wheel[0] == 'F') != (ak.Axle == "front")) continue;
                if (!Stats.Finite(r.HeaveMm) || !Stats.Finite(r.RollDeg)) { r.Status = "POSE_UNAVAILABLE"; continue; }
                var corner = r.Wheel[1] == 'L' ? ak.L : ak.R;
                var u = corner.SolveCombined(r.HeaveMm, r.RollDeg); // kernel +phi = RotX(+phi) of the chassis: left side up, right side in bump = vehicle roll convention
                if (!u.Ok) { r.Status = "COMBINED_SOLVE_FAILED"; continue; }
                double cam = corner.CamberDeg(u); r.ActualCamberDeg = cam;
                double outD = Math.Max(0, Math.Max(r.BandLoDeg - cam, cam - r.BandHiDeg)); r.OutsideBandDeg = outD;
                double width = Math.Max(1e-6, r.BandHiDeg - r.BandLoDeg); double nrm = outD / width; double pref = preferWeight * Math.Pow((cam - r.TargetCamberDeg) / width, 2);
                r.Penalty = nrm * nrm + pref; r.Status = outD > 0 ? "OUTSIDE 99% BAND" : "IN BAND";
                maxViol = Math.Max(maxViol, outD); if (outD > 0) outStates.Add(r.State);
                var e = states.TryGetValue(r.State, out var t) ? t : (0, r.Weight, 0); states[r.State] = (e.p + r.Penalty, r.Weight, e.n + 1);
            }
            outside = outStates.Count;
            if (states.Count == 0) return double.NaN;
            double num = 0, den = 0; foreach (var kv in states) { num += kv.Value.w * kv.Value.p / kv.Value.n; den += kv.Value.w; }
            return den > 0 ? num / den : double.NaN;
        }

        public static TyreTargetResult Build(VehicleModel m, List<DesignState> states, RideTargets rideIn, double gripScale, SimResult lap = null)
        {
            var res = new TyreTargetResult(); res.Ride = Ride(m, rideIn);
            AutoPoses(m, states, res.Ride);
            res.Rows = Requirements(m, states, gripScale);
            // load map
            double fmin = 100, fmax = Math.Max(1500, res.Rows.Count > 0 ? res.Rows.Max(r => r.Fz) * 1.1 : 1500);
            var fz = Interp.Linspace(fmin, fmax, 25); res.MapFz = fz; res.MapOptIa = new double[25]; res.MapIaLo = new double[25]; res.MapIaHi = new double[25]; res.MapPeakAlpha = new double[25]; res.MapPeakMu = new double[25];
            for (int i = 0; i < 25; i++) { var q = Req(m.Tyre[0], fz[i], gripScale, cache); res.MapOptIa[i] = q.OptimumIaDeg; res.MapIaLo[i] = q.Ia99LowerDeg; res.MapIaHi[i] = q.Ia99UpperDeg; res.MapPeakAlpha[i] = q.PeakAlphaDeg; res.MapPeakMu[i] = q.PeakMuScaled; }
            // camber utilisation of the current geometry
            double pf = CamberPenalty(m.T.Axles[0], res.Rows, out double vf, out int of), pr = CamberPenalty(m.T.Axles[1], res.Rows, out double vr, out int orr);
            res.CamberPenalty = (Stats.Finite(pf) ? pf : 0) + (Stats.Finite(pr) ? pr : 0); res.MaxViolationDeg = Math.Max(vf, vr); res.OutsideStates = of + orr;
            // desired steering split from the front outer / inner peak slip angles (lateral states)
            foreach (var s in states.Where(q => Math.Abs(q.AyG) > 0.3))
            {
                var f = s.Fz ?? QuasiStaticLoads(m, s.AxG, s.AyG); int outer = s.AyG > 0 ? 1 : 0, inner = 1 - outer;
                var qo = Req(m.Tyre[outer], f[outer], gripScale, cache); var qi = Req(m.Tyre[inner], Math.Max(60, f[inner]), gripScale, cache);
                double ao = WorkingAlpha(m.Tyre[outer], qo, out bool fo), ai = WorkingAlpha(m.Tyre[inner], qi, out bool fi);
                if (Stats.Finite(ao) && Stats.Finite(ai)) { res.SteeringSplit.Add((s.Name, ai - ao, double.NaN)); if (fo || fi) res.UsedFractionCriterion = true; }
            }
            if (lap != null) LapScatter(m, lap, res, gripScale);
            if (res.UsedFractionCriterion) res.Notes.Add($"The fitted Fy peak lies at the TIR slip-angle limit (ALPMAX) for some loads; the steering split uses the slip angle at {AlphaFraction * 100:F0} % of peak Fy instead.");
            return res;
        }

        static void LapScatter(VehicleModel m, SimResult lap, TyreTargetResult res, double grip)
        {
            int n = lap.Length; int step = Math.Max(1, n / 1500);
            for (int w = 0; w < 4; w++)
            {
                var fz = lap["Fz_" + W[w]]; var cam = lap["camber_" + W[w]]; if (fz == null || cam == null) continue;
                var list = new List<(double, double, double, double, double)>();
                for (int k = 0; k < n; k += step) { if (fz[k] < 100) continue; var q = Req(m.Tyre[w], fz[k], grip, cache); list.Add((fz[k], cam[k], -q.Ia99UpperDeg, -q.Ia99LowerDeg, -q.OptimumIaDeg)); }
                res.LapCamber[W[w]] = list;
            }
            // Ackermann: desired inner-minus-outer road-wheel split = geometric (path) split + (alpha_pk,inner - alpha_pk,outer)
            var ay = lap["ay"]; var sl = lap["wheel_steer_FL"]; var sr = lap["wheel_steer_FR"]; var u = lap["speed"]; var fl = lap["Fz_FL"]; var fr = lap["Fz_FR"];
            if (ay == null || sl == null) return;
            double wb = m.D.WheelbaseMm / 1000, tf = m.D.FrontTrackMm / 1000;
            for (int k = 0; k < n; k += step)
            {
                if (Math.Abs(ay[k]) < 0.6) continue; double steer = 0.5 * (sl[k] + sr[k]); if (Math.Abs(steer) < 2) continue;
                bool left = ay[k] > 0; int outer = left ? 1 : 0; double fo = left ? fr[k] : fl[k], fi = left ? fl[k] : fr[k];
                var qo = Req(m.Tyre[outer], fo, grip, cache); var qi = Req(m.Tyre[1 - outer], Math.Max(60, fi), grip, cache);
                double ao = WorkingAlpha(m.Tyre[outer], qo, out bool f1), ai = WorkingAlpha(m.Tyre[1 - outer], qi, out bool f2); if (!Stats.Finite(ao) || !Stats.Finite(ai)) continue; if (f1 || f2) res.UsedFractionCriterion = true;
                double R = u[k] * u[k] / Math.Max(0.5, Math.Abs(ay[k]) * Geo.G); double dOut = Math.Atan(wb / (R + tf / 2)) * Geo.Rad, dIn = Math.Atan(wb / Math.Max(0.5, R - tf / 2)) * Geo.Rad;
                double geomSplit = dIn - dOut; double desired = geomSplit + (ai - ao);
                res.LapAckermann.Add((Math.Abs(steer), desired, geomSplit > 1e-6 ? 100 * desired / geomSplit : double.NaN));
            }
        }
    }
}
