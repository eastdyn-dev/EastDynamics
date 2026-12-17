// EastDynamics - the multibody K&C rig (Project Chrono car on four pads, chassis held) as suspension analyses: one rig run
// becomes the same channels and key results as the kinematic rig (SuspensionAnalysis), plus what only the multibody car
// has: the link and joint loads, the pad heights, the contact-patch forces and, under applied loads, the compliance
// deflection of each wheel beyond its kinematic position (for the 3-D rig view).
using System;
using System.Collections.Generic;
using System.Linq;
using EastLap.Analysis;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.Kinematics;

namespace EastLap.Chrono
{
    public static class RigAnalysis
    {
        /// <summary>The rig's test names in the order of its "test" channel codes.</summary>
        public static readonly string[] Tests = { "heave", "roll", "steer", "lateral", "longitudinal", "aligning", "traction" };
        public static readonly string[] TestTitles = { "Heave (parallel pad travel)", "Roll (opposite pad travel)", "Steer (rack sweep)", "Lateral force at the contact patches", "Longitudinal (braking) force at the contact patches", "Aligning moment at the contact patches", "Traction force at the contact patches" };
        static readonly string[] Corners = { "FL", "FR", "RL", "RR" };

        /// <summary>The rig tests a suspension analysis runs.</summary>
        public static string[] TestsFor(string key)
        {
            switch (key)
            {
                case "susp.parallel": return new[] { "heave" };
                case "susp.opposite": return new[] { "roll" };
                case "susp.steering": return new[] { "steer" };
                case "susp.compliance": return new[] { "lateral", "longitudinal", "aligning", "traction" };
                default: return null;
            }
        }

        /// <summary>Converts a rig run into the analysis' channels for one axle (front / rear) and its key results.</summary>
        public static SimResult Convert(ChronoResult rr, VehicleModel m, string key, string axle, string title)
        {
            var c = rr.Channels; int a = axle == "rear" ? 1 : 0; string cL = Corners[2 * a], cR = Corners[2 * a + 1];
            var tc = c["test"]; int n = c.Length;
            var rec = new Recorder();
            var ak = m.T.Axles[a]; double ht0L = Math.Abs(ak.L.D.WC.Y), ht0R = Math.Abs(ak.R.D.WC.Y), x0L = ak.L.D.WC.X, x0R = ak.R.D.WC.X, trackMm = ht0L + ht0R, wbMm = ak.Veh.WheelbaseMm;
            double swPerRack = m.Veh.Steering.RackMmPerRev > 0 ? 360 / m.Veh.Steering.RackMmPerRev : double.NaN;
            double sgn = Math.Sign(KernelA.At(m, 0, 0, 1).heading - KernelA.At(m, 0, 0, -1).heading); if (sgn == 0) sgn = 1;
            double V(string ch, int i) { var col = c[ch]; return col == null || i >= col.Length ? double.NaN : col[i]; }
            var loadNames = c.Names.Where(k => k.StartsWith("load_") && k.EndsWith("_" + cL)).Select(k => k.Substring(5, k.Length - 5 - 3)).ToList();
            string ax = a == 0 ? "front" : "rear";
            var present = new HashSet<string>(); if (tc != null) foreach (var v in tc) { int k = (int)Math.Round(v); if (k >= 0 && k < Tests.Length) present.Add(Tests[k]); } else present.Add("heave");
            bool any(params string[] t) => t.Any(present.Contains);
            var elem = c.Names.Where(k => k.StartsWith(ax + "_") && k.EndsWith("_length")).ToList();
            // contact patch movement is reported against the rig's static point (the row nearest zero input)
            int i0 = 0; { double best = double.MaxValue; for (int i = 0; i < n; i++) { double v = Math.Abs(V("input_value", i)); if (Stats.Finite(v) && v < best && Stats.Finite(V("contact_y_" + cL, i))) { best = v; i0 = i; } } }
            double cy0 = Math.Abs(V("contact_y_" + cL, i0)), cx0 = V("contact_x_" + cL, i0);
            for (int i = 0; i < n; i++)
            {
                int code = tc == null ? 0 : (int)Math.Round(tc[i]); string test = code >= 0 && code < Tests.Length ? Tests[code] : "heave";
                double inp = V("input_value", i), rack = V("rack", i);
                // every channel on every row (NaN where a channel belongs to another sweep), so mixed sweeps keep one length
                double nan = double.NaN; rec.Add("sweep", code, "-");
                if (any("heave")) rec.Add("pad_travel", test == "heave" ? inp : nan, "mm");
                if (any("roll")) rec.Add("roll_angle", test == "roll" ? inp : nan, "deg");
                if (any("steer")) { rec.Add("rack_travel", test == "steer" ? rack : nan, "mm"); rec.Add("steering_wheel_angle", test == "steer" ? rack * swPerRack * sgn : nan, "deg"); }
                if (any("aligning")) rec.Add("applied_moment", test == "aligning" ? inp : nan, "N m");
                if (any("lateral", "longitudinal", "traction")) rec.Add("applied_force", test == "lateral" || test == "longitudinal" || test == "traction" ? inp : nan, "N");
                double hL = V("wheel_steer_" + cL, i), hR = V("wheel_steer_" + cR, i);
                rec.Add("wheel_travel_left", V("travel_" + cL, i), "mm"); rec.Add("wheel_travel_right", V("travel_" + cR, i), "mm");
                if (any("steer")) { bool st = test == "steer"; rec.Add("steer_angle_left", st ? hL : nan, "deg"); rec.Add("steer_angle_right", st ? hR : nan, "deg"); rec.Add("steer_angle_mean", st ? 0.5 * (hL + hR) : nan, "deg"); }
                rec.Add("toe_angle_left", -hL, "deg"); rec.Add("toe_angle_right", hR, "deg");
                rec.Add("camber_angle_left", V("camber_body_" + cL, i), "deg"); rec.Add("camber_angle_right", V("camber_body_" + cR, i), "deg");
                double dhL = Math.Abs(V("wheel_centre_y_" + cL, i)) - ht0L, dhR = Math.Abs(V("wheel_centre_y_" + cR, i)) - ht0R;
                rec.Add("half_track_change_left", dhL, "mm"); rec.Add("half_track_change_right", dhR, "mm"); rec.Add("track_change", dhL + dhR, "mm");
                rec.Add("wheelbase_change_left", V("wheel_centre_x_" + cL, i) - x0L, "mm"); rec.Add("wheelbase_change_right", V("wheel_centre_x_" + cR, i) - x0R, "mm");
                rec.Add("contact_patch_lateral_change_left", Math.Abs(V("contact_y_" + cL, i)) - cy0, "mm"); rec.Add("contact_patch_longitudinal_change_left", V("contact_x_" + cL, i) - cx0, "mm");
                rec.Add("wheel_load_left", V("Fz_" + cL, i), "N"); rec.Add("wheel_load_right", V("Fz_" + cR, i), "N");
                // the load at the contact patch: the tyre's own force plus the rig's applied load (the pads float in the applied-load
                // tests, so there the tyre carries only the vertical load and the applied load is all of it)
                double aFx = test == "longitudinal" && Stats.Finite(inp) ? inp : 0, aFy = test == "lateral" && Stats.Finite(inp) ? inp : 0, aMz = test == "aligning" && Stats.Finite(inp) ? inp : 0;
                double Z(double v) => Stats.Finite(v) ? v : 0;
                rec.Add("lateral_force_left", Z(V("Fy_" + cL, i)) + aFy, "N"); rec.Add("longitudinal_force_left", Z(V("Fx_" + cL, i)) + aFx, "N"); rec.Add("aligning_moment_left", Z(V("Mz_" + cL, i)) + aMz, "N m");
                foreach (var e in elem) rec.Add(e.Substring(ax.Length + 1), V(e, i), "mm");
                if (any("roll")) rec.Add("roll_moment", test == "roll" ? V("roll_moment_" + ax, i) : nan, "N m");
                if (any("steer"))
                {
                    bool st = test == "steer"; var ack = AxleKinematics.Ackermann(hL, hR, trackMm / 1000, wbMm / 1000);
                    rec.Add("inner_wheel_angle", st ? ack.innerActual : nan, "deg"); rec.Add("outer_wheel_angle", st ? ack.outerActual : nan, "deg"); rec.Add("ideal_inner_angle", st ? ack.innerIdeal : nan, "deg"); rec.Add("ackermann", st && 0.5 * (Math.Abs(hL) + Math.Abs(hR)) > 2 ? ack.pct : nan, "%");
                    double outer = Math.Min(Math.Abs(hL), Math.Abs(hR)) * Geo.Deg; rec.Add("turning_radius", st && outer > 3 * Geo.Deg ? wbMm / 1000 / Math.Sin(outer) : nan, "m");
                }
                foreach (var ln in loadNames) { rec.Add("load_" + ln + "_left", V("load_" + ln + "_" + cL, i), "N"); rec.Add("load_" + ln + "_right", V("load_" + ln + "_" + cR, i), "N"); }
                // the whole car on the rig, for the 3-D view: travel, pads, loads, contact forces and the compliance beyond the kinematics
                for (int k = 0; k < 4; k++)
                {
                    string ck = Corners[k]; double tr = V("travel_" + ck, i);
                    rec.Add("rig_travel_" + ck, tr, "mm"); rec.Add("rig_pad_" + ck, V("pad_z_" + ck, i), "mm"); rec.Add("rig_defl_" + ck, V("tyre_deflection_" + ck, i), "mm");
                    rec.Add("rig_Fz_" + ck, V("Fz_" + ck, i), "N"); rec.Add("rig_Fx_" + ck, Z(V("Fx_" + ck, i)) + aFx, "N"); rec.Add("rig_Fy_" + ck, Z(V("Fy_" + ck, i)) + aFy, "N"); rec.Add("rig_Mz_" + ck, Z(V("Mz_" + ck, i)) + aMz, "N m");
                    var kin = Stats.Finite(tr) ? KernelA.At(m, k, tr, Stats.Finite(rack) ? rack : 0) : (camber: double.NaN, heading: double.NaN);
                    rec.Add("rig_steer_delta_" + ck, V("wheel_steer_" + ck, i) - kin.heading, "deg"); rec.Add("rig_camber_delta_" + ck, V("camber_body_" + ck, i) - kin.camber, "deg");
                }
                rec.Add("rig_rack", Stats.Finite(rack) ? rack : 0, "mm");
            }
            var r = rec.ToResult($"{title} ({axle})");
            if (key == "susp.steering") { r.Ch["steering_ratio"] = SuspensionAnalysis.Gradient(r["steering_wheel_angle"], r["steer_angle_mean"]); r.Units["steering_ratio"] = "-"; }
            // key results measured by the rig (line fits over the middle half of each sweep, as the rig reports them)
            var S = r.Scalars; double N(string k) => rr.Num(k);
            switch (key)
            {
                case "susp.parallel":
                    S["camber_gain"] = N("camber_gain_" + cL); S["bump_steer"] = -N("bump_steer_" + cL); S["wheel_rate"] = N("wheel_rate_" + cL); S["ride_rate"] = N("ride_rate_" + cL);
                    S["half_track_change_rate"] = N("track_change_" + cL); S["wheelbase_change_rate"] = N("wheelbase_change_" + cL);
                    if (a == 0) { S["anti_dive_static"] = N("anti_dive_pct"); S["anti_lift_static"] = N("anti_lift_pct"); } else { S["anti_lift_static"] = N("anti_lift_pct"); S["anti_squat_static"] = N("anti_squat_pct"); }
                    double mc = Math.Max(1, (m.Fz0[2 * a] - m.Mw[2 * a] * Geo.G) / Geo.G);
                    if (Stats.Finite(S["ride_rate"]) && S["ride_rate"] > 0) S["ride_frequency"] = Math.Sqrt(S["ride_rate"] * 1000 / mc) / (2 * Math.PI);
                    break;
                case "susp.opposite":
                    S["roll_stiffness_with_tyres"] = N("roll_stiffness_" + ax); S["roll_stiffness_distribution_front"] = N("roll_stiffness_distribution_front");
                    S["roll_camber_coefficient"] = N("roll_camber_" + cL); S["roll_steer_coefficient"] = -N("roll_steer_" + cL); break;
                case "susp.steering":
                    S["steering_ratio_centre"] = Math.Abs(N("steering_ratio")); S["steer_gain"] = N("steer_gain_" + cL);
                    S["inner_angle_at_lock"] = r["inner_wheel_angle"].Where(Stats.Finite).DefaultIfEmpty(double.NaN).Max(); S["outer_angle_at_lock"] = r["outer_wheel_angle"].Where(Stats.Finite).DefaultIfEmpty(double.NaN).Max();
                    var tr = r["turning_radius"].Where(Stats.Finite).DefaultIfEmpty(double.NaN).Min(); S["turning_circle_diameter"] = Stats.Finite(tr) ? 2 * tr : double.NaN;
                    var ackc = r["ackermann"]; var swc = r["steering_wheel_angle"]; double al = double.NaN; for (int i = 0; i < ackc.Length; i++) if (Stats.Finite(ackc[i]) && swc[i] > 0) al = ackc[i];
                    S["ackermann_at_lock"] = al; S["lock_to_lock"] = swc.Max() - swc.Min(); break;
                case "susp.compliance":
                    foreach (var k in new[] { "camber_compliance_lat", "toe_compliance_lat", "lateral_compliance", "toe_compliance_long", "long_compliance", "toe_compliance_mz", "jacking_brake", "jacking_traction" })
                        S[k] = k.StartsWith("toe_") ? -N(k + "_" + cL) : N(k + "_" + cL);
                    break;
            }
            string xch = key == "susp.parallel" ? "pad_travel" : key == "susp.opposite" ? "roll_angle" : key == "susp.steering" ? "steering_wheel_angle" : "applied_force";
            AnalysisTags.Tag(r, key, "Multibody rig", xch, axle, title);
            r.Notes.Add($"Multibody K&C rig: chassis held at its static ride height, the wheels on pads (the tyres' vertical stiffness in series). {rr.Num("points"):F0} points per sweep; the key results are line fits over the middle half of each sweep. {rr.WallSeconds:F1} s wall time.");
            r.Notes.Add("Signs: toe + in; camber - top in; lateral force + to the left; longitudinal force + forward (braking is -); compliance per kN of load.");
            return r;
        }

        public static readonly Dictionary<string, (string label, string unit, string fmt)> MetricInfo = new Dictionary<string, (string, string, string)>
        {
            { "camber_compliance_lat", ("Lateral camber compliance", "deg/kN", "F4") }, { "toe_compliance_lat", ("Lateral toe compliance (+ in)", "deg/kN", "F4") },
            { "lateral_compliance", ("Lateral compliance at the contact", "mm/kN", "F3") }, { "toe_compliance_long", ("Braking toe compliance (+ in)", "deg/kN", "F4") },
            { "long_compliance", ("Longitudinal compliance (wheel centre)", "mm/kN", "F3") }, { "toe_compliance_mz", ("Aligning-moment toe compliance (+ in)", "deg/100 N m", "F4") },
            { "jacking_brake", ("Brake jacking", "N/N", "F4") }, { "jacking_traction", ("Traction jacking", "N/N", "F4") },
            { "roll_stiffness_distribution_front", ("Roll stiffness distribution, front", "-", "F3") }, { "steer_gain", ("Steer gain", "deg/mm rack", "F4") },
        };
    }
}
