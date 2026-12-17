// EastDynamics - static toe: measured from the wheel's spin axis (the bearing line) and changed the way a tie rod or toe link
// adjuster does it, by turning the upright (wheel, hub, brake, steering arm) about the kingpin axis through the two ball joints.
using System;
using System.Linq;
using EastLap.Core;

namespace EastLap.Model
{
    public static class Alignment
    {
        /// <summary>Points that turn with the upright when the toe is adjusted (the rod's wheel end too when it is on the upright).</summary>
        static readonly string[] Upright = { "wheelc", "contact", "brg_o", "brg_i", "rotor", "pad", "cal_b", "motor", "mot_b", "toe_o" };

        /// <summary>
        /// Height above the ground (mm) of the axle's lower wishbone chassis pickups (mean of the front and rear legs, left side) with
        /// the car at its static ride height: the hardpoints' height in the design position plus the ride height offset. A point on
        /// the chassis that is easy to reach and does not depend on the floor, for measuring and setting the ride height.
        /// </summary>
        public static double PickupHeight(Vehicle v, string axle)
        {
            var ax = v.Axle(axle); if (!ax.Has("lwb_f") || !ax.Has("lwb_r")) return double.NaN;
            return 0.5 * (ax.P("lwb_f", true).Z + ax.P("lwb_r", true).Z) + v.Springs(axle).RideHeightOffset;
        }

        /// <summary>Static toe of the axle's left wheel (deg, + = toe in), from the bearing line in the design position.</summary>
        public static double ToeDeg(Vehicle v, string axle) => ToeDeg(v.Axle(axle), true);
        static double ToeDeg(AxleDef ax, bool left)
        {
            var sp = ax.P("brg_o", left) - ax.P("brg_i", left); if (sp.Norm < 1e-9) return 0;
            // the left wheel's spin axis points +y and toe in turns it toward +x; the right one points -y and toe in also turns it toward +x
            return Math.Atan2(sp.X, Math.Abs(sp.Y)) * Geo.Rad;
        }

        /// <summary>
        /// Changes the axle's static toe by delta (deg, + = more toe in) on both sides: each upright is turned about its kingpin axis
        /// (lower to upper ball joint) until the bearing line shows the new toe, which lengthens or shortens the tie rod / toe link as
        /// its adjuster would. A mirrored pair stays mirrored.
        /// </summary>
        public static void ChangeToe(Vehicle v, string axle, double deltaDeg)
        {
            if (Math.Abs(deltaDeg) < 1e-9) return; var ax = v.Axle(axle);
            if (!ax.Has("uwb_o") || !ax.Has("lwb_o") || !ax.Has("brg_o") || !ax.Has("brg_i")) return;
            var roles = Upright.Concat(ax.Layout.RodOn == Kinematics.RodMount.Upright ? new[] { "rod_w" } : new string[0]).Where(ax.Has).ToList();
            foreach (bool left in new[] { true, false })
            {
                if (!left && roles.All(r => ax.Points[r].Mirror)) break; // the right side mirrors the left
                double target = ToeDeg(ax, left) + deltaDeg;
                // turn about the kingpin; the toe the bearing line shows is not quite the turn angle (kingpin inclination, caster), so iterate
                var a = ax.P("lwb_o", left); var k = (ax.P("uwb_o", left) - a).Normalized();
                var orig = roles.ToDictionary(r => r, r => ax.P(r, left));
                double turn = 0, now = ToeDeg(ax, left);
                for (int it = 0; it < 6 && Math.Abs(target - now) > 1e-6; it++)
                {
                    // toe in on the left = clockwise from above (- about +z); on the right, the other way
                    turn += (left ? -1 : 1) * (target - now) * Geo.Deg;
                    foreach (var r in roles)
                    {
                        var p = Rotate(orig[r], a, k, turn);
                        var pp = ax.Points[r];
                        if (left) { pp.L = p; } else { if (pp.Mirror) { pp.R = pp.L.MirrorY(); pp.Mirror = false; } pp.R = p; }
                    }
                    now = ToeDeg(ax, left);
                }
            }
        }

        /// <summary>Rodrigues rotation of p about the axis through a with unit direction k by angle t (rad).</summary>
        static Vec3 Rotate(Vec3 p, Vec3 a, Vec3 k, double t)
        {
            var v = p - a; double c = Math.Cos(t), s = Math.Sin(t);
            return a + v * c + Vec3.Cross(k, v) * s + k * (Vec3.Dot(k, v) * (1 - c));
        }
    }
}
