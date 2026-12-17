// EastDynamics - steering linkage checks: how far the rack can travel before a tie rod and its steering arm come into line
// (the linkage toggles, or goes over centre, and the wheel would snap round), and the inner / outer wheel angles and Ackermann
// at a given rack travel. Solved on the kinematic corners by continuation from the design pose.
using System;
using EastLap.Core;
using EastLap.Kinematics;

namespace EastLap.Model
{
    public static class SteeringGeometry
    {
        /// <summary>The steered axle ("front" / "rear"), or null.</summary>
        public static string SteeredAxle(Vehicle v) => v.Front.Layout.Toe == ToeLink.Steering ? "front" : v.Rear.Layout.Toe == ToeLink.Steering ? "rear" : null;

        public sealed class LockPoint { public double Rack, Inner, Outer, IdealInner, AckermannPct; }

        /// <summary>
        /// Rack travel (mm) at which the first wheel's linkage stops solving or its steer rate runs away (more than six times the
        /// on-centre rate: the tie rod is nearly in line with the arm), searched both ways up to limit; NaN when it stays well
        /// behaved. which: "inner" or "outer" wheel of the turn.
        /// </summary>
        public static double OverCentre(Vehicle v, double limit, out string which)
        {
            which = ""; var axle = SteeredAxle(v); if (axle == null) return double.NaN;
            var ak = KinBridge.Axle(v, axle); double first = double.NaN;
            foreach (var dir in new[] { 1, -1 })
            {
                double[] xl = null, xr = null; double hl0 = ak.L.SteerDeg(ak.L.Solve(0, 0, null)), hr0 = ak.R.SteerDeg(ak.R.Solve(0, 0, null)), pl = hl0, pr = hr0, rate0 = double.NaN;
                const double h = 0.05;
                for (int k = 1; k * h <= limit + 1e-9; k++)
                {
                    double rack = dir * k * h; var ul = ak.L.Solve(0, rack, xl); var ur = ak.R.Solve(0, rack, xr);
                    double hl = ak.L.SteerDeg(ul), hr = ak.R.SteerDeg(ur), rl = Math.Abs(hl - pl) / h, rr = Math.Abs(hr - pr) / h;
                    if (k == 1) rate0 = Math.Max(1e-6, 0.5 * (rl + rr));
                    bool badL = !ul.Ok || rl > 6 * rate0, badR = !ur.Ok || rr > 6 * rate0;
                    if (badL || badR)
                    {
                        double at = k * h; if (double.IsNaN(first) || at < first)
                        {
                            first = at;
                            // the inner wheel turns more: the one whose steer has grown faster from centre
                            bool leftInner = Math.Abs(hl - hl0) > Math.Abs(hr - hr0);
                            which = (badL ? leftInner : !leftInner) ? "inner" : "outer";
                        }
                        break;
                    }
                    xl = ul.X; xr = ur.X; pl = hl; pr = hr;
                }
            }
            return first;
        }

        /// <summary>Inner / outer road-wheel angles (deg) at a rack travel (mm, magnitude), with the Ackermann-ideal inner angle for the
        /// outer one (same turn centre on the rear axle line) and the Ackermann % ((inner - outer) / (ideal - outer)).</summary>
        public static LockPoint At(Vehicle v, double rackMm)
        {
            var axle = SteeredAxle(v); if (axle == null) return null;
            var ak = KinBridge.Axle(v, axle); var d = VehicleDerived.Compute(v);
            double wb = Math.Max(500, d.WheelbaseMm), track = Math.Abs(ak.L.D.WC.Y) + Math.Abs(ak.R.D.WC.Y);
            double hl0 = ak.L.SteerDeg(ak.L.Solve(0, 0, null)), hr0 = ak.R.SteerDeg(ak.R.Solve(0, 0, null));
            var ul = ak.L.SolveContinued(0, rackMm); var ur = ak.R.SolveContinued(0, rackMm);
            double dl = Math.Abs(ak.L.SteerDeg(ul) - hl0), dr = Math.Abs(ak.R.SteerDeg(ur) - hr0);
            var p = new LockPoint { Rack = Math.Abs(rackMm), Inner = Math.Max(dl, dr), Outer = Math.Min(dl, dr) };
            double to = Math.Tan(p.Outer * Geo.Deg); p.IdealInner = to > 1e-9 ? Math.Atan(wb / Math.Max(1, wb / to - track)) * Geo.Rad : 0;
            p.AckermannPct = p.IdealInner - p.Outer > 1e-6 ? 100 * (p.Inner - p.Outer) / (p.IdealInner - p.Outer) : double.NaN;
            return p;
        }
    }
}
