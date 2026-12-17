// EastDynamics - steering lock: the tightest path the car can follow at full rack (kinematic, turn centre on the rear
// axle line), the understeer reserve it needs on top of that, the speed the lock allows in a tight turn, and the radius the
// outside front tyre sweeps - i.e. whether the car fits a 9 m hairpin inside the cones.
using System;
using System.Linq;
using EastLap.Core;

namespace EastLap.Dynamics
{
    public sealed class SteeringLock
    {
        /// <summary>Mean front road-wheel angle at full rack travel (rad).</summary>
        public double MaxSteer = 0.4;
        /// <summary>Wheelbase, rear axle to CG, half tracks and tyre half width (m).</summary>
        public double Wheelbase = 1.53, RearToCg = 0.75, HalfTrackF = 0.6, HalfTrackR = 0.6, TyreHalfWidth = 0.095;
        /// <summary>Understeer gradient (deg of steer per g) from the slowest envelope increasing-steer test.</summary>
        public double UndersteerDegPerG = 1.0;
        /// <summary>Lateral acceleration (g) the planned line keeps in reserve at full lock (sets the tightest planned radius).</summary>
        public double PlanReserveG = 0.9;
        /// <summary>One-line description for notes.</summary>
        public string Describe() => Measured
            ? $"full rack {MaxSteer / Geo.Deg:F1} deg mean road-wheel angle; the 15-DOF holds R {LockR[0]:F2} m (CG) at full lock at {LockV[0] * 3.6:F0} km/h (kinematic {RCgKinematic:F2} m), R {LockRadiusAt(Math.Min(LockV[LockV.Length - 1], 6)):F2} m at {3.6 * Math.Min(LockV[LockV.Length - 1], 6):F0} km/h"
            : $"full rack {MaxSteer / Geo.Deg:F1} deg mean road-wheel angle, understeer {UndersteerDegPerG:F2} deg/g; tightest path R {RCgMin:F2} m at the CG (rear axle R {RRearMin:F2} m)";

        /// <summary>Measured with the 15-DOF (envelope full-lock circles): CG speed (m/s), CG path radius (m) and ay (m/s^2) at full
        /// rack; null = use the kinematic turning circle and the understeer gradient.</summary>
        public double[] LockV, LockR, LockAy;
        public bool Measured => LockR != null && LockR.Length >= 2;

        public double RRearMin => Wheelbase / Math.Tan(MaxSteer);
        /// <summary>Tightest CG path radius: the slowest full-lock circle when measured, else the kinematic one.</summary>
        public double RCgMin => Measured ? LockR[0] : Math.Sqrt(RRearMin * RRearMin + RearToCg * RearToCg);
        public double RCgKinematic => Math.Sqrt(RRearMin * RRearMin + RearToCg * RearToCg);
        /// <summary>Full-lock radius at speed v (measured curve; beyond the last steady circle: infinity - the car is grip-limited).</summary>
        public double LockRadiusAt(double v) => !Measured ? double.NaN : v <= LockV[LockV.Length - 1] ? Interp.Lin(v, LockV, LockR) : double.PositiveInfinity;
        double Kus => UndersteerDegPerG * Geo.Deg / Geo.G; // rad per m/s^2

        /// <summary>Rear-axle radius for a CG path curvature.</summary>
        public double RRearFor(double kCg) { double r = 1 / Math.Max(1e-9, Math.Abs(kCg)); return r <= RearToCg ? 1e-3 : Math.Sqrt(r * r - RearToCg * RearToCg); }
        /// <summary>Kinematic (Ackermann) mean steer for a CG path curvature (rad).</summary>
        public double KinSteer(double kCg) => Math.Abs(kCg) < 1e-9 ? 0 : Math.Atan(Wheelbase / RRearFor(kCg));
        /// <summary>Lateral acceleration the lock left over allows at this curvature (m/s^2); &lt;= 0: the car cannot follow it.</summary>
        public double AyLimit(double kCg) => (MaxSteer - KinSteer(kCg)) / Math.Max(1e-6, Kus);
        /// <summary>Speed the steering lock allows on this curvature (m/s); infinity where the lock is not the limit.</summary>
        public double SpeedLimit(double kCg)
        {
            double k = Math.Abs(kCg); if (k < 1.0 / 25) return double.PositiveInfinity;
            if (Measured)
            {
                // the speed at which the full-lock circle has grown to this radius (1 % reserve)
                double r = 0.99 / k; int n = LockR.Length;
                if (r <= LockR[0]) return 1.5;
                if (r >= LockR[n - 1]) return double.PositiveInfinity;
                for (int i = 1; i < n; i++) if (r <= LockR[i]) return LockV[i - 1] + (LockV[i] - LockV[i - 1]) * (r - LockR[i - 1]) / Math.Max(1e-9, LockR[i] - LockR[i - 1]);
                return double.PositiveInfinity;
            }
            double ay = AyLimit(k); return ay <= 0 ? 1.5 : Math.Max(1.5, Math.Sqrt(ay / k));
        }
        /// <summary>Tightest CG curvature for planning: full lock less the understeer reserve for PlanReserveG.</summary>
        public double KPlan
        {
            get
            {
                if (Measured)
                {
                    // the full-lock radius at which the lock still lets the car pull PlanReserveG (grip-limited beyond the last circle)
                    double a = PlanReserveG * Geo.G; int n = LockAy.Length;
                    if (a <= LockAy[0]) return 1 / LockR[0];
                    for (int i = 1; i < n; i++) if (a <= LockAy[i]) return 1 / (LockR[i - 1] + (LockR[i] - LockR[i - 1]) * (a - LockAy[i - 1]) / Math.Max(1e-9, LockAy[i] - LockAy[i - 1]));
                    return 1 / LockR[n - 1];
                }
                double d = Math.Max(0.02, MaxSteer - UndersteerDegPerG * Geo.Deg * PlanReserveG), rr = Wheelbase / Math.Tan(d);
                return 1 / Math.Sqrt(rr * rr + RearToCg * RearToCg);
            }
        }
        /// <summary>Radius swept by the outer edge of the outside front tyre about the turn centre (rear-axle radius rr).</summary>
        /// <summary>
        /// How far the car reaches beyond half its width (m) on the outside and the inside of a turn of CG path curvature k (1/m),
        /// turning kinematically about a centre on the rear axle line: the outside front tyre's front corner swings out, the inside
        /// rear tyre cuts in. The line planner adds these to the edge margin so the whole car, not just its centre line, clears the cones.
        /// </summary>
        public (double outer, double inner) TurnSweep(double kCg, double tyreRadius = 0.23)
        {
            double k = Math.Abs(kCg); if (k < 1e-4) return (0, 0);
            double rcg = 1 / k, rr = RRearFor(k), half = Math.Max(HalfTrackF, HalfTrackR) + TyreHalfWidth;
            double ro = Math.Sqrt(Math.Pow(rr + HalfTrackF + TyreHalfWidth, 2) + Math.Pow(Wheelbase + tyreRadius, 2)), ri = rr - HalfTrackR - TyreHalfWidth;
            return (Math.Max(0, ro - rcg - half), Math.Max(0, rcg - ri - half));
        }
        public double OuterSweep(double rRear) => Math.Sqrt(Math.Pow(rRear + HalfTrackF, 2) + Wheelbase * Wheelbase) + TyreHalfWidth;
        /// <summary>Radius of the inner edge of the inside rear tyre (rear-axle radius rr).</summary>
        public double InnerSweep(double rRear) => rRear - HalfTrackR - TyreHalfWidth;
        /// <summary>Mean steer the car needs (kinematic) so the outside front tyre stays inside radius ro (rad).</summary>
        public double SteerToFit(double ro)
        {
            double a = ro - TyreHalfWidth, q = a * a - Wheelbase * Wheelbase; if (q <= 0) return Math.PI / 2;
            double rr = Math.Sqrt(q) - HalfTrackF; return rr <= 0 ? Math.PI / 2 : Math.Atan(Wheelbase / rr);
        }

        /// <summary>
        /// A 180 deg hairpin around an apex cone with the outside cone line at radius ro: the tightest the car can go is full lock
        /// less the understeer reserve; returns how far the outside front tyre crosses the cone line there (m, + = over the line),
        /// the turn speed the lock allows and the lock the car would need to stay inside the cones at that speed (rad).
        /// </summary>
        public (double overshoot, double speed, double steerNeeded, double slipLoss) Hairpin(double ro)
        {
            double k = KPlan, rr = RRearFor(k), v = SpeedLimit(k);
            // steer lost to tyre slip / scrub at that speed: measured (full lock vs the kinematic angle for the radius held), or
            // from the understeer gradient
            double loss = Measured ? Math.Max(0, MaxSteer - KinSteer(k)) : UndersteerDegPerG * Geo.Deg * PlanReserveG;
            double need = SteerToFit(ro) + loss;
            return (OuterSweep(rr) - ro, double.IsInfinity(v) ? double.NaN : v, need, loss);
        }

        public static SteeringLock For(VehicleModel m, Envelope env = null)
        {
            var L = new SteeringLock();
            L.Wheelbase = Math.Max(0.5, m.XFront - m.XRear); L.RearToCg = Math.Max(0, -m.XRear);
            L.HalfTrackF = 0.5 * Math.Abs(m.Yc[0] - m.Yc[1]); L.HalfTrackR = 0.5 * Math.Abs(m.Yc[2] - m.Yc[3]);
            var T = m.T;
            if (T?.RackToSteer != null && T.RackGrid != null && T.RackGrid.Length > 1)
            {
                double a = Math.Abs(Interp.Lin(m.MaxRack, T.RackGrid, T.RackToSteer)), b = Math.Abs(Interp.Lin(-m.MaxRack, T.RackGrid, T.RackToSteer));
                double d = Math.Min(a, b); if (d > 0.05 && d < 1.2) L.MaxSteer = d;
            }
            L.TyreHalfWidth = 0.095; // section width is not in the tyre model: LC0 16x7.5-10 is about 0.19 m wide
            // understeer gradient from the slowest increasing-steer test: slope of the understeer angle against ay (0.2 .. 0.7 of peak)
            try
            {
                var run = env?.LateralRuns?.Where(r => r != null && r["ay"] != null && r["understeer_angle"] != null).OrderBy(r => r["speed_kmh"]?.Average() ?? 0).FirstOrDefault();
                if (run != null)
                {
                    var ay = run["ay"]; var us = run["understeer_angle"]; double pk = ay.Max(Math.Abs);
                    var idx = Enumerable.Range(0, Math.Min(ay.Length, us.Length)).Where(i => Math.Abs(ay[i]) > 0.2 * pk && Math.Abs(ay[i]) < 0.7 * pk).ToArray();
                    if (idx.Length > 5)
                    {
                        double mx = idx.Average(i => Math.Abs(ay[i])), my = idx.Average(i => us[i]);
                        double sxy = idx.Sum(i => (Math.Abs(ay[i]) - mx) * (us[i] - my)), sxx = idx.Sum(i => Math.Pow(Math.Abs(ay[i]) - mx, 2));
                        if (sxx > 1e-9) L.UndersteerDegPerG = Stats.Clamp(sxy / sxx, 0.3, 4);
                    }
                }
            }
            catch { }
            return L;
        }
    }
}
