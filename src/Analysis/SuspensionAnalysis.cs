// EastDynamics - suspension analyses in the Adams Car manner: the suspension test rig moves an axle's wheels through
// parallel, opposite or single wheel travel, or steers it through the rack's travel, and at every step the suspension
// characteristics are measured. Geometry comes from Kernel A (the corner solver behind the 15-DOF model); loads and rates
// from the 15-DOF model's own suspension forces (spring maps and preloads, rockers, anti-roll bar, bump and droop stops),
// so the rig and the vehicle model agree by construction. The multibody rig (compliant joints) is run from the UI and
// converted to the same channels by FromRig.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.Kinematics;

namespace EastLap.Analysis
{
    public enum SuspensionTest { ParallelTravel, OppositeTravel, SingleTravel, Steering }

    public sealed class SuspensionSetup
    {
        public string Axle = "front";
        /// <summary>Wheel travel (mm) above and below the design position.</summary>
        public double BumpMm = 40, ReboundMm = 40;
        public int Steps = 41;
        /// <summary>Rack position (mm) held during the travel tests.</summary>
        public double RackMm = 0;
        /// <summary>Steering test: rack travel either side (mm, NaN = the rack's full travel) and the wheel height it is done at.</summary>
        public double RackRangeMm = double.NaN, WheelTravelMm = 0;
    }

    public static class SuspensionAnalysis
    {
        public static readonly string[] Keys = { "susp.parallel", "susp.opposite", "susp.single", "susp.steering" };
        public static string Key(SuspensionTest t) => Keys[(int)t];
        public static readonly string[] Titles = { "Parallel wheel travel", "Opposite wheel travel", "Single wheel travel", "Steering" };

        static double[] Lin(double a, double b, int n) => Enumerable.Range(0, n).Select(i => a + (b - a) * i / (n - 1)).ToArray();
        static double Hd(UprightPose u, bool left) { var n = u.SP.Normalized(); return VehicleTables.Heading(n.X, n.Y, left) * Geo.Rad; }

        public static SimResult Run(VehicleModel m, SuspensionTest test, SuspensionSetup s, CancellationToken ct = default(CancellationToken))
        {
            int a = s.Axle == "rear" ? 1 : 0; var ak = m.T.Axles[a]; var L = ak.L; var R = ak.R; var veh = m.Veh;
            int iL = 2 * a, iR = iL + 1; bool steered = L.D.HasRack; int n = Math.Max(5, s.Steps);
            if (test == SuspensionTest.Steering && !steered) throw new InvalidOperationException($"The {s.Axle} axle is not steered, so there is nothing to sweep. Run the steering analysis on the steered axle.");
            double range = test == SuspensionTest.Steering ? (Stats.Finite(s.RackRangeMm) && s.RackRangeMm > 0 ? s.RackRangeMm : Math.Max(1, m.MaxRack)) : 0;
            var input = test == SuspensionTest.Steering ? Lin(-range, range, n) : Lin(-Math.Abs(s.ReboundMm), Math.Abs(s.BumpMm), n);
            double ht0L = Math.Abs(L.D.WC.Y), ht0R = Math.Abs(R.D.WC.Y), x0L = L.D.WC.X, x0R = R.D.WC.X, trackMm = ht0L + ht0R, wbMm = ak.Veh.WheelbaseMm;
            double ktL = m.Kt[iL] / 1000, ktR = m.Kt[iR] / 1000;
            var rk = m.T.Rockers[a]; bool corner = rk == null || rk.Corner;
            string e0 = corner ? "spring_length_left" : "heave_element_length", e1 = corner ? "spring_length_right" : "roll_element_length";
            double swPerRack = veh.Steering.RackMmPerRev > 0 ? 360 / veh.Steering.RackMmPerRev : double.NaN, sgn = 1;
            if (steered) { double hp = Hd(L.Solve(s.WheelTravelMm, 1), true), hm = Hd(L.Solve(s.WheelTravelMm, -1), true); sgn = hp >= hm ? 1 : -1; }
            const double dq = 0.5;
            var el = new double[2];
            Func<double, double, (double qL, double qR, double e0, double e1)> F = (l, r) => { m.SuspensionForces(a, l, r, out var ql, out var qr, el); return (ql, qr, el[0], el[1]); };
            var rec = new Recorder(); double[] xL = null, xR = null;
            {
                // start the sweep on the right branch: continue from the design pose to the first point
                double v0 = input[0], sL0 = test == SuspensionTest.Steering ? s.WheelTravelMm : test == SuspensionTest.SingleTravel ? v0 : v0, sR0 = test == SuspensionTest.Steering ? s.WheelTravelMm : test == SuspensionTest.OppositeTravel ? -v0 : test == SuspensionTest.SingleTravel ? 0 : v0;
                double rk0 = steered ? (test == SuspensionTest.Steering ? v0 : s.RackMm) : 0;
                xL = L.SolveContinued(sL0, rk0).X; xR = R.SolveContinued(sR0, rk0).X;
            }
            for (int i = 0; i < n; i++)
            {
                ct.ThrowIfCancellationRequested();
                double v = input[i], sL, sR, rack = steered ? s.RackMm : 0;
                switch (test)
                {
                    case SuspensionTest.OppositeTravel: sL = v; sR = -v; break;
                    case SuspensionTest.SingleTravel: sL = v; sR = 0; break;
                    case SuspensionTest.Steering: sL = sR = s.WheelTravelMm; rack = v; break;
                    default: sL = sR = v; break;
                }
                var cL = L.Analyse(sL, rack, xL); xL = cL.U.X; var cR = R.Analyse(sR, rack, xR); xR = cR.U.X;
                if (test == SuspensionTest.Steering) { rec.Add("rack_travel", rack, "mm"); rec.Add("steering_wheel_angle", rack * swPerRack * sgn, "deg"); }
                rec.Add("wheel_travel_left", sL, "mm"); rec.Add("wheel_travel_right", sR, "mm");
                if (test == SuspensionTest.OppositeTravel) rec.Add("roll_angle", Math.Atan2(sL - sR, trackMm) * Geo.Rad, "deg");
                double hL = Hd(cL.U, true), hR = Hd(cR.U, false);
                if (test == SuspensionTest.Steering) { rec.Add("steer_angle_left", hL, "deg"); rec.Add("steer_angle_right", hR, "deg"); rec.Add("steer_angle_mean", 0.5 * (hL + hR), "deg"); }
                rec.Add("toe_angle_left", -hL, "deg"); rec.Add("toe_angle_right", hR, "deg");
                rec.Add("camber_angle_left", cL.Camber, "deg"); rec.Add("camber_angle_right", cR.Camber, "deg");
                rec.Add("caster_angle", cL.Caster, "deg"); rec.Add("kingpin_inclination", cL.Kpi, "deg");
                rec.Add("scrub_radius", cL.Scrub, "mm"); rec.Add("caster_trail", L.TrailMm(cL.U), "mm");
                double dhL = Math.Abs(cL.HalfTrack) - ht0L, dhR = Math.Abs(cR.HalfTrack) - ht0R;
                rec.Add("half_track_change_left", dhL, "mm"); rec.Add("half_track_change_right", dhR, "mm"); rec.Add("track_change", dhL + dhR, "mm");
                rec.Add("wheelbase_change_left", cL.U.WC.X - x0L, "mm"); rec.Add("wheelbase_change_right", cR.U.WC.X - x0R, "mm");
                Corner.RollCentre(cL, cR, out var rcy, out _, out var rch);
                rec.Add("roll_centre_height", rch, "mm"); rec.Add("roll_centre_lateral", rcy, "mm");
                double svL = double.NaN, svA = double.NaN, fvL = double.NaN, fvH = double.NaN;
                if (cL.HasIcSv) { double dx = cL.IcSvX - cL.CP.X, dz = cL.IcSvZ - cL.CP.Z; svL = Math.Abs(dx); svA = Math.Atan2(dz, Math.Abs(dx)) * Geo.Rad; }
                if (cL.HasIcFv) { fvL = Math.Abs(cL.IcFvY - cL.CP.Y); fvH = cL.IcFvZ - cL.CP.Z; }
                rec.Add("svsa_length", svL, "mm"); rec.Add("svsa_angle", svA, "deg"); rec.Add("fvsa_length", fvL, "mm"); rec.Add("fvsa_height", fvH, "mm");
                if (a == 0) { rec.Add("anti_dive", cL.AntiDive, "%"); rec.Add("anti_lift", cL.AntiLift, "%"); }
                else { rec.Add("anti_lift", cL.AntiLift, "%"); rec.Add("anti_squat", cL.AntiSquat, "%"); }
                // loads and rates from the vehicle model's suspension (the rate is in this test's own mode of motion)
                var f0 = F(sL, sR); double fzL = -f0.qL + m.Mw[iL] * Geo.G, fzR = -f0.qR + m.Mw[iR] * Geo.G;
                double dL = test == SuspensionTest.Steering ? dq : dq, dR = test == SuspensionTest.OppositeTravel ? -dq : test == SuspensionTest.SingleTravel ? 0 : dq;
                var fp = F(sL + dL, sR + dR); var fm = F(sL - dL, sR - dR);
                double kwL = -(fp.qL - fm.qL) / (2 * dL), kwR = test == SuspensionTest.SingleTravel ? double.NaN : -(fp.qR - fm.qR) / (2 * dR);
                rec.Add("wheel_load_left", fzL, "N"); rec.Add("wheel_load_right", fzR, "N");
                rec.Add("wheel_rate_left", kwL, "N/mm"); rec.Add("wheel_rate_right", kwR, "N/mm");
                rec.Add("ride_rate_left", kwL > 0 ? kwL * ktL / (kwL + ktL) : double.NaN, "N/mm"); rec.Add("ride_rate_right", kwR > 0 ? kwR * ktR / (kwR + ktR) : double.NaN, "N/mm");
                if (test == SuspensionTest.SingleTravel) rec.Add("load_change_opposite_wheel", fzR - (-F(0, 0).qR + m.Mw[iR] * Geo.G), "N");
                rec.Add(e0, f0.e0, "mm"); rec.Add(e1, f0.e1, "mm");
                rec.Add("motion_ratio", Math.Abs((fp.e0 - fm.e0) / (2 * dL)), "-");
                if (!corner) rec.Add("motion_ratio_roll_element", Math.Abs((fp.e1 - fm.e1) / (2 * dL)), "-");
                if (test == SuspensionTest.OppositeTravel) rec.Add("roll_moment", (fzL - fzR) * trackMm / 2000, "N m");
                // the whole car on the rig, for the 3-D view (the other axle stays at its design position and static load)
                string[] cn = { "FL", "FR", "RL", "RR" };
                for (int k = 0; k < 4; k++)
                {
                    bool on = k / 2 == a; double tr = on ? (k % 2 == 0 ? sL : sR) : 0;
                    double fz = on ? (k % 2 == 0 ? fzL : fzR) : m.Fz0[k];
                    rec.Add("rig_travel_" + cn[k], tr, "mm"); rec.Add("rig_pad_" + cn[k], double.NaN, "mm"); rec.Add("rig_defl_" + cn[k], Math.Max(0, fz) / m.Kt[k] * 1000, "mm");
                    rec.Add("rig_Fz_" + cn[k], fz, "N"); rec.Add("rig_Fx_" + cn[k], 0, "N"); rec.Add("rig_Fy_" + cn[k], 0, "N"); rec.Add("rig_Mz_" + cn[k], 0, "N m");
                    rec.Add("rig_steer_delta_" + cn[k], 0, "deg"); rec.Add("rig_camber_delta_" + cn[k], 0, "deg");
                }
                rec.Add("rig_rack", rack, "mm");
                if (test == SuspensionTest.Steering)
                {
                    var ack = AxleKinematics.Ackermann(hL, hR, trackMm / 1000, wbMm / 1000);
                    rec.Add("inner_wheel_angle", ack.innerActual, "deg"); rec.Add("outer_wheel_angle", ack.outerActual, "deg"); rec.Add("ideal_inner_angle", ack.innerIdeal, "deg");
                    // Ackermann and the turning radius are not defined near straight ahead (0 / 0 and infinite): left out below 2 and 3 deg
                    rec.Add("ackermann", 0.5 * (Math.Abs(hL) + Math.Abs(hR)) > 2 ? ack.pct : double.NaN, "%");
                    double outer = Math.Min(Math.Abs(hL), Math.Abs(hR)) * Geo.Deg;
                    rec.Add("turning_radius", outer > 3 * Geo.Deg ? wbMm / 1000 / Math.Sin(outer) : double.NaN, "m");
                }
            }
            var r = rec.ToResult($"{Titles[(int)test]} ({s.Axle})");
            // derived channels and the key results
            var X = test == SuspensionTest.Steering ? r["steering_wheel_angle"] : test == SuspensionTest.OppositeTravel ? r["roll_angle"] : r["wheel_travel_left"];
            void Deriv(string name, string y, string over, string unit) { var yy = r[y]; var xx = r[over]; if (yy == null || xx == null) return; r.Ch[name] = Gradient(xx, yy); r.Units[name] = unit; }
            switch (test)
            {
                case SuspensionTest.Steering: Deriv("steering_ratio", "steering_wheel_angle", "steer_angle_mean", "-"); break;
                case SuspensionTest.OppositeTravel:
                    Deriv("roll_stiffness", "roll_moment", "roll_angle", "N m/deg"); Deriv("roll_camber_coefficient", "camber_angle_left", "roll_angle", "deg/deg");
                    Deriv("roll_steer_coefficient", "toe_angle_left", "roll_angle", "deg/deg"); break;
                default: Deriv("camber_gain", "camber_angle_left", "wheel_travel_left", "deg/mm"); Deriv("bump_steer", "toe_angle_left", "wheel_travel_left", "deg/mm"); break;
            }
            Metrics(r, m, test, a, X, trackMm);
            string xch = test == SuspensionTest.Steering ? "steering_wheel_angle" : test == SuspensionTest.OppositeTravel ? "roll_angle" : "wheel_travel_left";
            AnalysisTags.Tag(r, Key(test), "Kinematic (Kernel A)", xch, s.Axle, Titles[(int)test]);
            r.Notes.Add($"{(a == 0 ? "Front" : "Rear")} axle on the suspension rig, body held. {n} steps. Geometry from Kernel A; loads and rates from the 15-DOF model's springs, rockers, anti-roll bar and stops.");
            r.Notes.Add("Signs: travel + bump; toe + in; camber - top in; steer angle + to the left; caster and KPI + with the top rearward / inboard; scrub + outboard of the kingpin line at the ground.");
            return r;
        }

        /// <summary>dy/dx by central differences (one-sided at the ends).</summary>
        public static double[] Gradient(double[] x, double[] y)
        {
            int n = Math.Min(x.Length, y.Length); var g = new double[n];
            for (int i = 0; i < n; i++)
            {
                int a = Math.Max(0, i - 1), b = Math.Min(n - 1, i + 1); double dx = x[b] - x[a];
                g[i] = Math.Abs(dx) > 1e-12 ? (y[b] - y[a]) / dx : double.NaN;
            }
            return g;
        }

        /// <summary>Least-squares slope of y against x for |x - x0| within w (NaN with fewer than 3 points).</summary>
        public static double Slope(double[] x, double[] y, double x0, double w)
        {
            double sx = 0, sy = 0, sxx = 0, sxy = 0; int k = 0;
            for (int i = 0; i < Math.Min(x.Length, y.Length); i++)
            {
                if (Math.Abs(x[i] - x0) > w || !Stats.Finite(y[i]) || !Stats.Finite(x[i])) continue;
                sx += x[i]; sy += y[i]; sxx += x[i] * x[i]; sxy += x[i] * y[i]; k++;
            }
            if (k < 3) return double.NaN; double d = k * sxx - sx * sx; return Math.Abs(d) < 1e-12 ? double.NaN : (k * sxy - sx * sy) / d;
        }
        static double At(double[] x, double[] y, double x0)
        {
            if (x == null || y == null || x.Length < 2) return double.NaN;
            if (x[0] > x[x.Length - 1]) { x = x.Reverse().ToArray(); y = y.Reverse().ToArray(); }
            return Interp.Lin(x0, x, y);
        }

        static void Metrics(SimResult r, VehicleModel m, SuspensionTest test, int a, double[] X, double trackMm)
        {
            var S = r.Scalars; int iL = 2 * a;
            double w = Math.Max(1e-6, Math.Min(10, 0.25 * (X.Max() - X.Min())));
            double sl(string ch) => r[ch] == null ? double.NaN : Slope(X, r[ch], 0, w);
            double at(string ch) => At(X, r[ch], 0);
            switch (test)
            {
                case SuspensionTest.ParallelTravel:
                case SuspensionTest.SingleTravel:
                    {
                        S["camber_gain"] = sl("camber_angle_left"); S["bump_steer"] = sl("toe_angle_left");
                        var tr = r["wheel_travel_left"]; var toe = r["toe_angle_left"];
                        S["toe_change_25mm_bump"] = At(tr, toe, Math.Min(25, tr.Max())) - at("toe_angle_left");
                        S["toe_change_25mm_rebound"] = At(tr, toe, Math.Max(-25, tr.Min())) - at("toe_angle_left");
                        S["roll_centre_height"] = at("roll_centre_height"); S["roll_centre_migration"] = sl("roll_centre_height");
                        S["wheel_rate"] = at("wheel_rate_left"); S["ride_rate"] = at("ride_rate_left");
                        double mc = Math.Max(1, (m.Fz0[iL] - m.Mw[iL] * Geo.G) / Geo.G);
                        if (Stats.Finite(S["ride_rate"]) && S["ride_rate"] > 0) S["ride_frequency"] = Math.Sqrt(S["ride_rate"] * 1000 / mc) / (2 * Math.PI);
                        S["motion_ratio"] = at("motion_ratio"); S["half_track_change_rate"] = sl("half_track_change_left"); S["wheelbase_change_rate"] = sl("wheelbase_change_left");
                        S["camber_static"] = at("camber_angle_left"); S["toe_static"] = at("toe_angle_left");
                        S["caster_static"] = at("caster_angle"); S["kpi_static"] = at("kingpin_inclination"); S["scrub_radius_static"] = at("scrub_radius"); S["caster_trail_static"] = at("caster_trail");
                        S["svsa_length_static"] = at("svsa_length"); S["fvsa_length_static"] = at("fvsa_length");
                        foreach (var k in new[] { "anti_dive", "anti_lift", "anti_squat" }) if (r[k] != null) S[k + "_static"] = at(k);
                        if (test == SuspensionTest.SingleTravel && r["load_change_opposite_wheel"] != null) S["cross_load_rate"] = sl("load_change_opposite_wheel");
                        break;
                    }
                case SuspensionTest.OppositeTravel:
                    {
                        S["roll_stiffness"] = sl("roll_moment"); S["roll_camber_coefficient"] = sl("camber_angle_left"); S["roll_steer_coefficient"] = sl("toe_angle_left");
                        S["roll_centre_height"] = at("roll_centre_height"); S["roll_centre_lateral_migration"] = sl("roll_centre_lateral"); S["wheel_rate_roll"] = at("wheel_rate_left");
                        // with the tyres in series (what a rig with pads under the tyres measures)
                        double kw = S["wheel_rate_roll"], kt = m.Kt[iL] / 1000, t = trackMm / 1000;
                        if (Stats.Finite(kw) && kw > 0) S["roll_stiffness_with_tyres"] = kw * kt / (kw + kt) * 1000 * t * t / 2 * Geo.Deg;
                        break;
                    }
                case SuspensionTest.Steering:
                    {
                        var ack = r["ackermann"]; var sw = r["steering_wheel_angle"];
                        // at lock: the largest steering-wheel angle with a defined Ackermann (the sweep runs from + to - lock)
                        int last = -1; for (int i = 0; i < ack.Length; i++) if (Stats.Finite(ack[i]) && sw[i] > 0 && (last < 0 || sw[i] > sw[last])) last = i;
                        if (last < 0) for (int i = ack.Length - 1; i >= 0; i--) if (Stats.Finite(ack[i])) { last = i; break; }
                        S["ackermann_at_lock"] = last >= 0 ? ack[last] : double.NaN;
                        S["steering_ratio_centre"] = At(sw, r["steering_ratio"], 0);
                        S["inner_angle_at_lock"] = r["inner_wheel_angle"].Where(Stats.Finite).DefaultIfEmpty(double.NaN).Max();
                        S["outer_angle_at_lock"] = r["outer_wheel_angle"].Where(Stats.Finite).DefaultIfEmpty(double.NaN).Max();
                        var tr = r["turning_radius"].Where(Stats.Finite).DefaultIfEmpty(double.NaN).Min();
                        S["turning_circle_diameter"] = Stats.Finite(tr) ? 2 * tr : double.NaN;
                        S["lock_to_lock"] = sw.Max() - sw.Min();
                        break;
                    }
            }
        }

        /// <summary>Units and readable names of the key results (for the postprocessor's table).</summary>
        public static readonly Dictionary<string, (string label, string unit, string fmt)> MetricInfo = new Dictionary<string, (string, string, string)>
        {
            { "camber_gain", ("Camber gain", "deg/mm", "F4") }, { "bump_steer", ("Bump steer", "deg/mm", "F4") },
            { "toe_change_25mm_bump", ("Toe change, 25 mm bump", "deg", "F3") }, { "toe_change_25mm_rebound", ("Toe change, 25 mm rebound", "deg", "F3") },
            { "roll_centre_height", ("Roll centre height", "mm", "F1") }, { "roll_centre_migration", ("Roll centre migration", "mm/mm", "F2") },
            { "wheel_rate", ("Wheel rate", "N/mm", "F1") }, { "ride_rate", ("Ride rate (with tyre)", "N/mm", "F1") }, { "ride_frequency", ("Ride frequency", "Hz", "F2") },
            { "motion_ratio", ("Motion ratio (element / wheel)", "-", "F3") }, { "half_track_change_rate", ("Half-track change", "mm/mm", "F3") }, { "wheelbase_change_rate", ("Wheelbase change", "mm/mm", "F3") },
            { "camber_static", ("Static camber", "deg", "F2") }, { "toe_static", ("Static toe (+ in)", "deg", "F3") }, { "caster_static", ("Caster", "deg", "F2") },
            { "kpi_static", ("Kingpin inclination", "deg", "F2") }, { "scrub_radius_static", ("Scrub radius", "mm", "F1") }, { "caster_trail_static", ("Mechanical trail", "mm", "F1") },
            { "svsa_length_static", ("Side-view swing arm length", "mm", "F0") }, { "fvsa_length_static", ("Front-view swing arm length", "mm", "F0") },
            { "anti_dive_static", ("Anti-dive", "%", "F1") }, { "anti_lift_static", ("Anti-lift", "%", "F1") }, { "anti_squat_static", ("Anti-squat", "%", "F1") },
            { "cross_load_rate", ("Load on the opposite wheel", "N/mm", "F2") },
            { "roll_stiffness", ("Roll stiffness (axle, at the wheels)", "N m/deg", "F0") }, { "roll_stiffness_with_tyres", ("Roll stiffness with the tyres", "N m/deg", "F0") }, { "roll_camber_coefficient", ("Roll camber (to body)", "deg/deg", "F3") },
            { "roll_steer_coefficient", ("Roll steer", "deg/deg", "F4") }, { "roll_centre_lateral_migration", ("Roll centre lateral migration", "mm/deg", "F1") }, { "wheel_rate_roll", ("Wheel rate in roll", "N/mm", "F1") },
            { "ackermann_at_lock", ("Ackermann at lock", "%", "F1") }, { "steering_ratio_centre", ("Steering ratio on centre", "-", "F2") },
            { "inner_angle_at_lock", ("Inner wheel angle at lock", "deg", "F1") }, { "outer_angle_at_lock", ("Outer wheel angle at lock", "deg", "F1") },
            { "turning_circle_diameter", ("Turning circle (outer front wheel)", "m", "F2") }, { "lock_to_lock", ("Steering wheel lock to lock", "deg", "F0") },
        };
    }
}
