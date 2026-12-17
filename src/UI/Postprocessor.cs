// EastDynamics - the postprocessor (Review > Postprocessor, F8): the results library on the left; the selected result's
// standard plot pages (each analysis has its own, as Adams Car's plot configurations) with other results overlaid; its key
// results; and an animation beside the plots - the K&C rig for suspension analyses (every sweep of every test, the pads
// moving, the wheels steering and cambering, the loads at the contact patches) or the car driving for full-vehicle
// analyses - kept in step with a cursor on every plot. A multibody run animates live while it computes.
using System;
using System.Globalization;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Text;
using System.Windows.Forms;
using EastLap.Analysis;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.IO;

namespace EastLap.UI
{
    public sealed class PlotSpec
    {
        public string Title = "", X, YLabel = ""; public string[] Ys = new string[0]; public bool LogX; public int Sweep = -1; public string GroupBy; public bool Frf;
        /// <summary>Markers only (a scatter of one value against another).</summary>
        public bool Points;
    }

    public static class PlotSets
    {
        static PlotSpec P(string title, string x, string y, params string[] ys) => new PlotSpec { Title = title, X = x, YLabel = y, Ys = ys };
        static PlotSpec F(string title, string y, params string[] ys) => new PlotSpec { Title = title, X = "frequency", YLabel = y, Ys = ys, LogX = true, Frf = true };
        static readonly string[] Corners = { "FL", "FR", "RL", "RR" };

        /// <summary>The standard plot pages of an analysis (channels a result does not have are left out).</summary>
        public static List<(string page, List<PlotSpec> plots)> For(string kind, SimResult r)
        {
            string x = AnalysisTags.X(r); var L = new List<(string, List<PlotSpec>)>();
            void Page(string name, params PlotSpec[] ps) => L.Add((name, ps.ToList()));
            switch (kind)
            {
                case "susp.parallel":
                case "susp.single":
                    Page("Camber and toe", P("Camber angle", x, "deg", "camber_angle_left", "camber_angle_right"), P("Toe angle (bump steer, + in)", x, "deg", "toe_angle_left", "toe_angle_right"), P("Camber gain", x, "deg/mm", "camber_gain"), P("Bump steer", x, "deg/mm", "bump_steer"));
                    Page("Rates and loads", P("Wheel rate", x, "N/mm", "wheel_rate_left", "wheel_rate_right"), P("Ride rate (with tyre)", x, "N/mm", "ride_rate_left", "ride_rate_right"), P("Wheel load", x, "N", "wheel_load_left", "wheel_load_right", "load_change_opposite_wheel"), P("Motion ratio", x, "-", "motion_ratio", "motion_ratio_roll_element"));
                    Page("Track and roll centre", P("Track change", x, "mm", "track_change", "half_track_change_left", "half_track_change_right"), P("Wheelbase change", x, "mm", "wheelbase_change_left", "wheelbase_change_right"), P("Roll centre height", x, "mm", "roll_centre_height"), P("Roll centre lateral position", x, "mm", "roll_centre_lateral"));
                    Page("Steering axis", P("Caster angle", x, "deg", "caster_angle"), P("Kingpin inclination", x, "deg", "kingpin_inclination"), P("Scrub radius", x, "mm", "scrub_radius"), P("Mechanical trail", x, "mm", "caster_trail"));
                    Page("Anti and swing arms", P("Anti-geometry", x, "%", "anti_dive", "anti_lift", "anti_squat"), P("Side-view swing arm length", x, "mm", "svsa_length"), P("Side-view swing arm angle", x, "deg", "svsa_angle"), P("Front-view swing arm length", x, "mm", "fvsa_length"));
                    Page("Elements and links", P("Spring / damper element length", x, "mm", "*_length", "spring_length_*", "heave_element_length", "roll_element_length"), P("Link loads, left", x, "N", "load_*_left"), P("Wheel travel", x, "mm", "wheel_travel_left", "wheel_travel_right"), P("Contact patch movement", x, "mm", "contact_patch_lateral_change_left", "contact_patch_longitudinal_change_left"));
                    break;
                case "susp.opposite":
                    Page("Camber and toe", P("Camber angle", x, "deg", "camber_angle_left", "camber_angle_right"), P("Toe angle (roll steer, + in)", x, "deg", "toe_angle_left", "toe_angle_right"), P("Roll camber coefficient", x, "deg/deg", "roll_camber_coefficient"), P("Roll steer coefficient", x, "deg/deg", "roll_steer_coefficient"));
                    Page("Roll", P("Roll moment", x, "N m", "roll_moment"), P("Roll stiffness", x, "N m/deg", "roll_stiffness"), P("Roll centre height", x, "mm", "roll_centre_height"), P("Roll centre lateral position", x, "mm", "roll_centre_lateral"));
                    Page("Loads and links", P("Wheel load", x, "N", "wheel_load_left", "wheel_load_right"), P("Wheel rate in roll", x, "N/mm", "wheel_rate_left", "wheel_rate_right"), P("Element length", x, "mm", "*_length", "spring_length_*", "heave_element_length", "roll_element_length"), P("Link loads, left", x, "N", "load_*_left"));
                    break;
                case "susp.steering":
                    Page("Wheel angles", P("Road-wheel angle (+ left)", x, "deg", "steer_angle_left", "steer_angle_right"), P("Ackermann", x, "%", "ackermann"), P("Inner and outer wheel", x, "deg", "inner_wheel_angle", "outer_wheel_angle", "ideal_inner_angle"), P("Turning radius (outer front wheel)", x, "m", "turning_radius"));
                    Page("Ratio and axis", P("Steering ratio", x, "-", "steering_ratio"), P("Camber angle", x, "deg", "camber_angle_left", "camber_angle_right"), P("Caster angle", x, "deg", "caster_angle"), P("Scrub radius", x, "mm", "scrub_radius"));
                    Page("Links", P("Link loads, left", x, "N", "load_*_left"), P("Wheel load", x, "N", "wheel_load_left", "wheel_load_right"), P("Track change", x, "mm", "track_change"), P("Wheelbase change", x, "mm", "wheelbase_change_left", "wheelbase_change_right"));
                    break;
                case "susp.compliance":
                    foreach (var (code, name, xc) in new[] { (3, "Lateral force", "applied_force"), (4, "Braking force", "applied_force"), (5, "Aligning moment", "applied_moment"), (6, "Traction force", "applied_force") })
                    {
                        var sw = r["sweep"]; if (sw == null || !sw.Any(v => (int)Math.Round(v) == code)) continue;
                        var ps = new[] { P("Toe angle (+ in)", xc, "deg", "toe_angle_left", "toe_angle_right"), P("Camber angle", xc, "deg", "camber_angle_left", "camber_angle_right"),
                                         P("Wheel centre and contact patch", xc, "mm", "half_track_change_left", "wheelbase_change_left", "contact_patch_lateral_change_left", "contact_patch_longitudinal_change_left"), P("Link loads, left", xc, "N", "load_*_left") };
                        foreach (var p in ps) p.Sweep = code; Page(name, ps);
                    }
                    break;
                case "fv.step_steer": case "fv.sine_steer": case "fv.sine_dwell": case "fv.ramp_steer":
                    Page("Response", P("Steering", "time", "deg", "steer", "steering_wheel"), P("Yaw rate", "time", "deg/s", "yaw_rate"), P("Lateral acceleration", "time", "g", "ay"), P("Body slip", "time", "deg", "body_slip"));
                    if (kind == "fv.ramp_steer") Page("Gradients", P("Understeer angle", "ay", "deg", "understeer_angle"), P("Roll angle", "ay", "deg", "roll"), P("Body slip", "ay", "deg", "body_slip"), P("Road-wheel steer", "ay", "deg", "steer"));
                    Page("Body", P("Roll angle", "time", "deg", "roll"), P("Pitch angle", "time", "deg", "pitch"), P("Speed", "time", "km/h", "speed_kmh"), P("Understeer angle", "time", "deg", "understeer_angle"));
                    Page("Tyres", P("Wheel load", "time", "N", "Fz_*"), P("Slip angle", "time", "deg", "slip_angle_*"), P("Camber to the road", "time", "deg", "camber_*"), P("Lateral force", "time", "N", "Fy_*"));
                    break;
                case "fv.swept_sine":
                    Page("Frequency response", F("Yaw rate gain", "(deg/s)/deg", "yaw_rate_gain"), F("Yaw rate phase", "deg", "yaw_rate_phase"), F("Lateral acceleration gain", "g/deg", "ay_gain"), F("Lateral acceleration phase", "deg", "ay_phase"));
                    Page("Roll and sideslip", F("Roll gain", "deg/deg", "roll_gain"), F("Roll phase", "deg", "roll_phase"), F("Body slip gain", "deg/deg", "body_slip_gain"), F("Body slip phase", "deg", "body_slip_phase"));
                    Page("Time history", P("Steering", "time", "deg", "steer"), P("Yaw rate", "time", "deg/s", "yaw_rate"), P("Lateral acceleration", "time", "g", "ay"), P("Roll angle", "time", "deg", "roll"));
                    break;
                case "fv.constant_radius":
                    Page("Gradients", P("Road-wheel steer", "ay", "deg", "steer"), P("Understeer angle", "ay", "deg", "understeer_angle"), P("Roll angle", "ay", "deg", "roll"), P("Body slip", "ay", "deg", "body_slip"));
                    Page("Loads", P("Wheel load", "ay", "N", "Fz_*"), P("Front load transfer distribution", "ay", "-", "lltd_front"), P("Speed", "time", "km/h", "speed_kmh"), P("Path", "x", "m", "y"));
                    Page("Tyres", P("Slip angle", "ay", "deg", "slip_angle_*"), P("Camber to the road", "ay", "deg", "camber_*"), P("Friction used", "ay", "-", "mu_used_*"), P("Wheel travel", "ay", "mm", "travel_*"));
                    break;
                case "fv.acceleration": case "fv.braking":
                    Page("Straight line", P("Speed", "time", "km/h", "speed_kmh"), P("Longitudinal acceleration", "time", "g", "ax"), P("Pitch angle", "time", "deg", "pitch"), P("Throttle and brake", "time", "-", "throttle", "brake"));
                    Page("Tyres", P("Wheel load", "time", "N", "Fz_*"), P("Slip ratio", "time", "-", "slip_ratio_*"), P("Longitudinal force", "time", "N", "Fx_*"), P("Wheel speed", "time", "km/h", "wheel_speed_*"));
                    Page("Links", P("Push / pull rod", "time", "N", "load_rod_*"), P("Lower wishbone front leg", "time", "N", "load_lwb_front_*"), P("Upper ball joint", "time", "N", "load_upper_ball_joint_*"), P("Wheel travel", "time", "mm", "travel_*"));
                    break;
                case "fv.lap":
                    Page("Lap", P("Speed", "distance", "km/h", "speed_kmh"), P("Lateral acceleration", "distance", "g", "ay"), P("Longitudinal acceleration", "distance", "g", "ax"), P("Throttle and brake", "distance", "-", "throttle", "brake"));
                    Page("Vehicle", P("Roll angle", "distance", "deg", "roll"), P("Pitch angle", "distance", "deg", "pitch"), P("Road-wheel steer", "distance", "deg", "steer"), P("Body slip", "distance", "deg", "body_slip"));
                    Page("Tyres", P("Wheel load", "distance", "N", "Fz_*"), P("Slip angle", "distance", "deg", "slip_angle_*"), P("Slip ratio", "distance", "-", "slip_ratio_*"), P("Friction used", "distance", "-", "mu_used_*"));
                    Page("Suspension", P("Wheel travel", "distance", "mm", "travel_*"), P("Camber to the road", "distance", "deg", "camber_*"), P("Path", "x", "m", "y"), P("Energy", "distance", "kWh", "energy"));
                    break;
                case "fv.kerb": case "fv.iso_road": case "fv.kerbed_lap":
                    { string xx = kind == "fv.kerbed_lap" ? "distance" : "time";
                    Page("Wheel loads", P("Wheel load", xx, "N", "Fz_*"), P("Wheel travel", xx, "mm", "travel_*"), P("Tyre deflection", xx, "mm", "tyre_deflection_*"), P("Bump stop force", xx, "N", "bump_stop_*"));
                    Page("Link loads", P("Push / pull rod", xx, "N", "load_rod_*"), P("Toe link", xx, "N", "load_toe_link_*"), P("Lower wishbone, front leg", xx, "N", "load_lwb_front_*"), P("Upper ball joint", xx, "N", "load_upper_ball_joint_*"));
                    Page("Body", P("Heave", xx, "mm", "heave"), P("Roll angle", xx, "deg", "roll"), P("Pitch angle", xx, "deg", "pitch"), P("Speed", xx, "km/h", "speed_kmh")); }
                    break;
                case "fv.ride":
                    { var ys = r.Names.Where(n => n != "frequency").ToList();
                    for (int i = 0; i < ys.Count; i += 4) Page(i == 0 ? "Frequency response" : "More outputs", ys.Skip(i).Take(4).Select(ch => new PlotSpec { Title = Nice(ch), X = "frequency", YLabel = r.Units.TryGetValue(ch, out var u) ? u : "", Ys = new[] { ch }, LogX = true }).ToArray()); }
                    break;
                case "opt.setup":
                    Page("Search", P("Score (lap time + cone penalties)", "evaluation", "s", "score", "best_score"), P("Lap time", "evaluation", "s", "lap_time"), P("Cones struck", "evaluation", "-", "cones_struck"), P("Roll gradient", "evaluation", "deg/g", "roll_gradient"));
                    Page("Setup", P("Ride heights", "evaluation", "mm", "ride_height_front", "ride_height_rear"), P("Heave / corner springs", "evaluation", "N/mm", "heave_front", "heave_rear", "corner_front", "corner_rear"), P("Roll springs", "evaluation", "N/mm", "roll_front", "roll_rear"), P("Static toe (+ in)", "evaluation", "deg", "static_toe_front", "static_toe_rear", "toe_front", "toe_rear"));
                    Page("Ride height", P("Ride height, bottom of the chassis", "evaluation", "mm", "ride_height_front", "ride_height_rear"), P("Lower wishbone chassis pickup height", "evaluation", "mm", "pickup_height_front", "pickup_height_rear"));
                    { var sc = new[] { new PlotSpec { Title = "Score against roll gradient", X = "roll_gradient", YLabel = "s", Ys = new[] { "score" }, Points = true }, new PlotSpec { Title = "Score against front load transfer share", X = "lltd_front", YLabel = "s", Ys = new[] { "score" }, Points = true },
                                       new PlotSpec { Title = "Score against front ride height", X = "ride_height_front", YLabel = "s", Ys = new[] { "score" }, Points = true }, new PlotSpec { Title = "Score against front roll spring", X = "roll_front", YLabel = "s", Ys = new[] { "score" }, Points = true } };
                      Page("Trade-offs", sc.Where(p => r[p.X] != null).ToArray()); }
                    break;
                case "fv.part_loads":
                    { string xx = r["distance"] != null ? "distance" : "time";
                    Page("Members", P("Upper wishbone legs (+ tension)", xx, "N", "load_uwb_*"), P("Lower wishbone legs (+ tension)", xx, "N", "load_lwb_*"), P("Toe links / tie rods (+ tension)", xx, "N", "load_toe_link_*"), P("Push / pull rods (+ tension)", xx, "N", "load_rod_*"));
                    Page("Joints and bearings", P("Ball joints", xx, "N", "load_upper_ball_joint_*", "load_lower_ball_joint_*"), P("Hub bearings, radial", xx, "N", "bearing_outboard_radial_*", "bearing_inboard_radial_*"), P("Hub bearing thrust", xx, "N", "bearing_thrust_*"), P("Rocker bearings", xx, "N", "rocker_bearing_front_*", "rocker_bearing_rear_*"));
                    Page("Brakes and motors", P("Brake pad torque against the run's brake torque", xx, "N m", "pad_torque_*", "brake_torque_*"), P("Calliper mount", xx, "N", "calliper_mount_force_*"), P("Motor mount force", xx, "N", "motor_mount_force_*"), P("Motor mount moment", xx, "N m", "motor_mount_moment_*"));
                    Page("Springs and steering", P("Spring / damper elements (+ compression)", xx, "N", "front_heave_force", "front_roll_force", "rear_heave_force", "rear_roll_force", "*_spring_force"), P("Element force in the run", xx, "N", "*_force_run"), P("Rack", xx, "N", "rack_actuation_force", "rack_force", "rack_mount_force"), P("Jacking force", xx, "N", "jacking_*"));
                    Page("Chassis pickups (front left)", P("Vertical", xx, "N", "chassis_*_Fz_FL"), P("Lateral", xx, "N", "chassis_*_Fy_FL"), P("Longitudinal", xx, "N", "chassis_*_Fx_FL"), P("Wheel load", xx, "N", "Fz_*"));
                    Page("Equilibrium check", P("Largest part residual force", xx, "N", "residual_F_*"), P("Largest part residual moment", xx, "N m", "residual_M_*"), P("Whole car residual", xx, "N", "vehicle_residual_Fx", "vehicle_residual_Fy", "vehicle_residual_Fz"), P("Rod spin stabiliser moment", xx, "N m", "stabiliser_moment_max")); }
                    break;
                case "fv.torque_steer":
                    Page("Steering", P("Steering wheel angle", "time", "deg", "steering_wheel_angle"), P("Hand torque", "time", "N m", "hand_torque"), P("Rack force", "time", "N", "rack_force"), P("Steering assist", "time", "N m", "steering_assist_torque"));
                    Page("Vehicle", P("Yaw rate", "time", "deg/s", "yaw_rate"), P("Lateral acceleration", "time", "g", "ay"), P("Body slip", "time", "deg", "body_slip"), P("Roll", "time", "deg", "roll"));
                    Page("Tyres", P("Aligning moments", "time", "N m", "Mz_FL", "Mz_FR"), P("Slip angles", "time", "deg", "slip_angle_*"), P("Wheel loads", "time", "N", "Fz_*"), P("Speed", "time", "m/s", "speed"));
                    break;
                case "fv.linear":
                    {
                        PlotSpec Lf(string t, string u, params string[] ys) => new PlotSpec { Title = t, X = "frequency", YLabel = u, Ys = ys, LogX = true };
                        Page("Steering response", Lf("Yaw rate gain", "(deg/s)/deg", "yaw_rate_gain"), Lf("Yaw rate phase", "deg", "yaw_rate_phase"), Lf("Lateral acceleration gain", "g/deg", "ay_gain"), Lf("Lateral acceleration phase", "deg", "ay_phase"));
                        Page("Body response", Lf("Body slip gain", "deg/deg", "body_slip_gain"), Lf("Body slip phase", "deg", "body_slip_phase"), Lf("Roll gain", "deg/deg", "roll_gain"), Lf("Roll phase", "deg", "roll_phase"));
                        Page("Eigenvalues", new PlotSpec { Title = "Eigenvalues (frequency against real part; left half plane is stable)", X = "eigen_real", YLabel = "Hz", Ys = new[] { "eigen_imag" }, Points = true });
                    }
                    break;
                case "fv.spectrum":
                    {
                        PlotSpec Lf(string t, string u, params string[] ys) => new PlotSpec { Title = t, X = "frequency", YLabel = u, Ys = ys, LogX = true };
                        var psd = r.Names.Where(n => n.StartsWith("psd_")).ToList(); for (int i = 0; i < psd.Count; i += 4) Page(i == 0 ? "Power spectral density" : "More spectra", psd.Skip(i).Take(4).Select(ch => Lf(Nice(ch), r.Units.TryGetValue(ch, out var u) ? u : "", ch)).ToArray());
                        var tf = r.Names.Where(n => n.StartsWith("tf_gain_")).Select(n => n.Substring(8)).ToList();
                        foreach (var ch in tf) Page("Transfer to " + ch, Lf("Gain", r.Units.TryGetValue("tf_gain_" + ch, out var u) ? u : "", "tf_gain_" + ch), Lf("Phase", "deg", "tf_phase_" + ch), Lf("Coherence", "-", "coherence_" + ch));
                    }
                    break;
                case "fv.envelope":
                    Page("Envelope", P("Maximum acceleration against speed", "speed", "g", "lateral", "acceleration", "braking"));
                    break;
                case "fv.ymd":
                    Page("Yaw moment diagram", new PlotSpec { Title = "Lines of constant steer (purple - to yellow + steer)", X = "ay", YLabel = "Cn", Ys = new[] { "yaw_moment_coefficient" }, GroupBy = "steer_line" }, new PlotSpec { Title = "Lines of constant body slip (purple - to yellow + slip)", X = "ay", YLabel = "Cn", Ys = new[] { "yaw_moment_coefficient" }, GroupBy = "body_slip" },
                                               new PlotSpec { Title = "Front load transfer distribution (by body slip)", X = "ay", YLabel = "-", Ys = new[] { "lltd_front" }, GroupBy = "body_slip" });
                    break;
                case "fv.static":
                    { var ys = r.Names.Where(n => n != "speed").ToList();
                    for (int i = 0; i < ys.Count; i += 4) Page(i == 0 ? "Against speed" : $"Against speed ({i / 4 + 1})", ys.Skip(i).Take(4).Select(ch => new PlotSpec { Title = Nice(ch), X = "speed", YLabel = r.Units.TryGetValue(ch, out var u) ? u : "", Ys = new[] { ch } }).ToArray()); }
                    break;
                default:
                    {
                        string xx = r["distance"] != null ? "distance" : r["time"] != null ? "time" : r.Names.FirstOrDefault() ?? "time";
                        Page("Overview", P("Speed", xx, "km/h", "speed_kmh"), P("Lateral acceleration", xx, "g", "ay"), P("Longitudinal acceleration", xx, "g", "ax"), P("Wheel load", xx, "N", "Fz_*"));
                        break;
                    }
            }
            return L;
        }

        /// <summary>Channels a plot shows: names, or patterns with * (rig_ animation channels only when asked for).</summary>
        public static List<string> Expand(SimResult r, IEnumerable<string> ys)
        {
            var o = new List<string>();
            foreach (var y in ys)
            {
                if (!y.Contains('*')) { if (r[y] != null && !o.Contains(y)) o.Add(y); continue; }
                var rx = new System.Text.RegularExpressions.Regex("^" + System.Text.RegularExpressions.Regex.Escape(y).Replace("\\*", ".*") + "$");
                var m = r.Names.Where(n => rx.IsMatch(n) && (y.StartsWith("rig_") || !n.StartsWith("rig_")) && !o.Contains(n)).ToList();
                m.Sort((a, b) => Order(a).CompareTo(Order(b)) != 0 ? Order(a).CompareTo(Order(b)) : string.CompareOrdinal(a, b));
                o.AddRange(m);
            }
            return o;
        }
        static int Order(string n) { for (int i = 0; i < 4; i++) if (n.EndsWith("_" + Corners[i])) return i; if (n.EndsWith("_left")) return 0; if (n.EndsWith("_right")) return 1; return 5; }
        public static string Nice(string ch) { if (ch == "steer_line") return "Steer"; var s = ch.Replace('_', ' '); return s.Length == 0 ? s : char.ToUpper(s[0]) + s.Substring(1); }
    }

    public sealed class Postprocessor : UserControl, IPage
    {
        public string Title => "Results";
        readonly MainForm F; AppState S => F.S;
        readonly SlimList list = new SlimList { Dock = DockStyle.Fill, EmptyText = "No results yet. Run an analysis from the Simulate menu." };
        readonly SearchBox filter = new SearchBox("Search results") { Dock = DockStyle.Top };
        readonly HashSet<string> overlayIds = new HashSet<string>(), folded = new HashSet<string> { "Other" }, showAll = new HashSet<string>();
        const int PerGroup = 6;
        readonly Label head = new Label { Dock = DockStyle.Top, Font = Theme.Title, AutoSize = false, Height = Theme.Px(26), Padding = new Padding(Theme.Px(6), Theme.Px(4), 0, 0) };
        readonly Label sub = new Label { Dock = DockStyle.Top, AutoSize = false, Height = Theme.Px(20), Padding = new Padding(Theme.Px(7), 0, 0, 0) };
        readonly SegTabs pages = new SegTabs { Dock = DockStyle.Fill };
        readonly Live3DView anim = new Live3DView { Dock = DockStyle.Fill };
        readonly TrackBar timeline = new TrackBar { Minimum = 0, Maximum = 1000, TickStyle = TickStyle.None, Dock = DockStyle.Fill, Height = Theme.Px(26) };
        readonly DataGridView keys = Theme.Grid(true);
        readonly TextBox notes = Theme.Notes(70);
        readonly ComboBox camera = Theme.Combo(Live3DView.StudioPresets, 0, 130), speedSel = Theme.Combo(new[] { "0.1x", "0.25x", "0.5x", "1x", "2x", "4x" }, 3, 70), magnify = Theme.Combo(new[] { "x1" }, 0, 150);
        ToolStripButton playTool; readonly Label clock = Theme.Lbl("", Theme.Small, Theme.Muted);
        readonly Panel animPanel = new Panel { Dock = DockStyle.Fill };
        readonly System.Windows.Forms.Timer timer = new System.Windows.Forms.Timer { Interval = 33 };
        readonly Stopwatch wall = new Stopwatch();
        SimResult cur; string kind = ""; readonly List<SimResult> overlays = new List<SimResult>(); LiveRun vehRun; bool live; bool playing = true; double lastWall, head_t, step; int dir = 1;
        readonly List<(PlotControl plot, PlotSpec spec)> plots = new List<(PlotControl, PlotSpec)>();
        int[] sweepRows = new int[0]; int sweep = -1; SimResult frf; bool building; SplitContainer rightSplit;
        static readonly double[] Speeds = { 0.1, 0.25, 0.5, 1, 2, 4 };

        public Postprocessor(MainForm f)
        {
            F = f; BackColor = Theme.Bg;
            head.ForeColor = Theme.Heading; sub.ForeColor = Theme.Muted; sub.Font = Theme.Small;
            var left = new Panel { Dock = DockStyle.Fill, BackColor = Theme.Bg, Padding = new Padding(Theme.Px(3), Theme.Px(3), 0, Theme.Px(3)) };
            var gap = new Panel { Dock = DockStyle.Top, Height = Theme.Px(3), BackColor = left.BackColor };
            filter.Margin = new Padding(0); var fbox = new Panel { Dock = DockStyle.Top, Height = filter.PreferredHeight + (Theme.Px(6)), Padding = new Padding(0, Theme.Px(3), 0, Theme.Px(3)) }; filter.Dock = DockStyle.Fill; fbox.Controls.Add(filter);
            left.Controls.Add(list); left.Controls.Add(gap); left.Controls.Add(fbox);
            var cap = new CaptionBar("Results Library", "library") { Dock = DockStyle.Top };
            cap.Action("Overlay none", () => { overlayIds.Clear(); UpdateOverlays(); RefreshList(); });
            left.Controls.Add(cap);
            list.RowClick += r => { if (r.Tag is string id) Open(id); else if (r.Tag is Tuple<string> more) { showAll.Add(more.Item1); RefreshList(); } };
            list.HeaderClick += r => { var cat = (string)r.Tag; if (!folded.Remove(cat)) folded.Add(cat); RefreshList(); };
            list.ToggleClick += r => { if (r.Tag is string id) { if (!overlayIds.Remove(id)) overlayIds.Add(id); UpdateOverlays(); RefreshList(); } };
            list.RowRightClick += (r, pt) => { if (r.Tag is string id) ResultMenu(id).Show(list, pt); };
            filter.TextChanged += (s, e) => { if (!building) RefreshList(); };
            // the animation and its controls: a media tool bar (Adams PostProcessor's animation dashboard)
            var tb = Theme.ToolBar();
            tb.Items.Add(Theme.Tool("first", "Restart", Restart));
            tb.Items.Add(Theme.Tool("stepback", "Step back", () => StepBy(-1)));
            playTool = Theme.Tool("pause", "Pause", () => { playing = !playing; ShowPlay(); }); tb.Items.Add(playTool);
            tb.Items.Add(Theme.Tool("stepfwd", "Step forward", () => StepBy(1)));
            tb.Items.Add(new ToolStripSeparator());
            tb.Items.Add(new ToolStripLabel("Speed")); tb.Items.Add(new ToolStripControlHost(speedSel) { Margin = new Padding(1, 1, 4, 1) });
            tb.Items.Add(new ToolStripLabel("Camera")); tb.Items.Add(new ToolStripControlHost(camera) { Margin = new Padding(1, 1, 4, 1) });
            tb.Items.Add(new ToolStripControlHost(magnify) { Margin = new Padding(1, 1, 4, 1) });
            var disp = new ToolStripDropDownButton("Display") { Image = Icons.Get("eye"), ImageScaling = ToolStripItemImageScaling.None };
            disp.DropDownOpening += (s, e) => { disp.DropDownItems.Clear(); foreach (ToolStripItem it in ShowMenu().Items.Cast<ToolStripItem>().ToList()) disp.DropDownItems.Add(it); };
            disp.DropDownItems.Add("-"); tb.Items.Add(disp);
            tb.Items.Add(Theme.Tool("camera", "Save image of the animation...", () => Export.SavePng(FindForm(), (cur?.Name ?? "animation") + " view", () => Export.ControlImage(anim))));
            Control bar1 = tb;
            var bar2 = new Panel { Dock = DockStyle.Top, Height = Theme.Px(30) }; clock.Dock = DockStyle.Right; clock.AutoSize = true; clock.Padding = new Padding(4, 7, 6, 0); bar2.Controls.Add(timeline); bar2.Controls.Add(clock);
            animPanel.Controls.Add(anim); animPanel.Controls.Add(bar2); animPanel.Controls.Add(bar1);
            keys.Columns.Add(Theme.Col("k", "Key result", 230, true)); keys.Columns.Add(Theme.Col("v", "Value", 90, true)); keys.Columns.Add(Theme.Col("u", "Unit", 70, true));
            var keysBox = new Panel { Dock = DockStyle.Fill }; keysBox.Controls.Add(keys); keysBox.Controls.Add(notes); notes.Dock = DockStyle.Bottom;
            var right = rightSplit = Theme.Split(Orientation.Horizontal, 430, animPanel, keysBox, false);
            var centre = new Panel { Dock = DockStyle.Fill }; centre.Controls.Add(pages); centre.Controls.Add(sub); centre.Controls.Add(head);
            emptyCentre = UiBits.Empty("No result selected.\nPick one in the Results Library, or run an analysis from the Simulate menu or Run Control.", "Run Control", () => F.Go("run"));
            centre.Controls.Add(emptyCentre); emptyCentre.BringToFront(); UpdateEmpty();
            { head.ForeColor = Theme.Accent; head.Height = Theme.Px(22); sub.Height = Theme.Px(18); }
            var mid = midSplit = Theme.Split(Orientation.Vertical, 700, centre, right, false); UpdateEmpty();
            var all = Theme.Split(Orientation.Vertical, 236, left, mid, true);
            Controls.Add(all);
            Resize += (s, e) => { try { if (mid.Width > 900) mid.SplitterDistance = (int)(mid.Width * 0.55); if (right.Height > 400) right.SplitterDistance = (int)(right.Height * 0.62); } catch { } };
            camera.SelectedIndexChanged += (s, e) => { if (anim.Studio != null) anim.SetStudioPreset(camera.SelectedIndex); else anim.SetPreset(camera.SelectedIndex); };
            magnify.SelectedIndexChanged += (s, e) => { if (anim.Studio == null) anim.Exaggerate = new[] { 1.0, 2, 4 }[Math.Max(0, Math.Min(2, magnify.SelectedIndex))]; anim.Invalidate(); };
            timeline.Scroll += (s, e) => { Seek(timeline.Value / 1000.0); };
            timer.Tick += (s, e) => Tick();
            pages.SelectedChanged += i => { var sp = plots.FirstOrDefault(q => q.plot.Parent == pages.Page(i)); if (sp.spec != null && sp.spec.Sweep >= 0 && sp.spec.Sweep != sweep) SetSweep(sp.spec.Sweep); };
            anim.Message = "Select a result, or run an analysis from the Simulate menu.";
            S.RunsChanged += () => { if (Visible) RefreshList(); };
            VisibleChanged += (s, e) => { if (Visible) { RefreshList(); EnsureTimer(); } else timer.Stop(); };
            var tip = new ToolTip(); tip.SetToolTip(magnify, "Suspension rig: magnifies the compliance deflection of the wheels under load. Vehicle: scales body roll, pitch and wheel travel. The view says when motion is scaled.");
        }

        public void OnShown() { RefreshList(); EnsureTimer(); }
        public CarRig Rig { get => anim.Rig; set { anim.Rig = value; LoadBodySetting(); anim.Invalidate(); } }
        /// <summary>Body shape: an OBJ placed on the car (fitted to a length, Y-up or Z-up), remembered between sessions.</summary>
        void PickBody()
        {
            using (var d = new OpenFileDialog { Filter = "Wavefront OBJ|*.obj|All files|*.*", Title = "Body shape (OBJ, your own model)" })
            {
                if (d.ShowDialog(FindForm()) != DialogResult.OK) return;
                double len = anim.Rig != null ? Math.Round(anim.Rig.Wheelbase + 2 * 1000 * anim.Rig.Rw.Max() + 700) : 2900;
                var ans = Dialogs.Prompt(FindForm(), "Body shape", "Length of the body on the car [mm] (0 = use the file's units: metres)", len.ToString("F0", CultureInfo.InvariantCulture));
                if (ans == null) return; double.TryParse(ans, NumberStyles.Float, CultureInfo.InvariantCulture, out len);
                bool yUp = MessageBox.Show(FindForm(), "Is the model Y-up (most OBJ exports from Blender, Fusion and SolidWorks are)?\n\nNo = Z-up.", "Body shape", MessageBoxButtons.YesNo) == DialogResult.Yes;
                SetBody(d.FileName, len, yUp, true);
            }
        }
        void SetBody(string path, double len, bool yUp, bool tell)
        {
            try
            {
                if (anim.Rig == null) return; double cx = 0.5 * (anim.Rig.XFront + anim.Rig.XRear);
                anim.Body = BodyMesh.Load(path, new BodyMesh.Placement { FitLength = Math.Max(0, len), UnitsPerMetre = 1, YUp = yUp }, cx, 30);
                Theme.WriteSetting("anim.body", string.Join("|", path, len.ToString(CultureInfo.InvariantCulture), yUp ? "y" : "z")); anim.Invalidate();
                if (tell) F.Status($"Body shape {anim.Body.Name}: {anim.Body.Tris.Count} triangles");
            }
            catch (Exception ex) { if (tell) MessageBox.Show(FindForm(), "The body shape could not be read: " + ex.Message, "Body shape", MessageBoxButtons.OK, MessageBoxIcon.Warning); }
        }
        string bodyLoaded;
        void LoadBodySetting()
        {
            anim.Hud = Theme.ReadSetting("anim.hud", "0") == "1"; anim.SkidMarks = Theme.ReadSetting("anim.skids", "1") == "1";
            var b = Theme.ReadSetting("anim.body", ""); if (string.IsNullOrEmpty(b) || anim.Rig == null || b + anim.Rig.Name == bodyLoaded) return; bodyLoaded = b + anim.Rig.Name;
            var p = b.Split('|'); if (p.Length < 3 || !System.IO.File.Exists(p[0])) return;
            double.TryParse(p[1], NumberStyles.Float, CultureInfo.InvariantCulture, out var len); SetBody(p[0], len, p[2] == "y", false);
        }
        void EnsureTimer() { if (!timer.Enabled) { wall.Restart(); lastWall = 0; timer.Start(); } }

        ContextMenuStrip ShowMenu()
        {
            var m = new ContextMenuStrip { Font = Theme.UiFont, Renderer = new ToolStripProfessionalRenderer(new Theme.StripColors()), BackColor = Theme.Surface };
            void Item(string text, bool on, Action<bool> set) { var it = new ToolStripMenuItem(text) { Checked = on, CheckOnClick = true, ForeColor = Theme.Text }; it.CheckedChanged += (s, e) => { set(it.Checked); anim.Invalidate(); }; m.Items.Add(it); }
            Item("Load arrows (wheel load, applied loads, tyre force)", anim.Forces, v => anim.Forces = v);
            Item("Tyres coloured by load", anim.LoadColours, v => anim.LoadColours = v);
            Item("Wheel data tags (driving)", anim.WheelData, v => anim.WheelData = v);
            Item("Driver HUD (speed, pedals, steering wheel, g-g)", anim.Hud, v => { anim.Hud = v; Theme.WriteSetting("anim.hud", v ? "1" : "0"); });
            Item("Skid marks", anim.SkidMarks, v => { anim.SkidMarks = v; if (!v) anim.ClearMarks(); Theme.WriteSetting("anim.skids", v ? "1" : "0"); });
            m.Items.Add(new ToolStripSeparator());
            var body = new ToolStripMenuItem(anim.Body == null ? "Body shape from an OBJ file..." : $"Body shape: {anim.Body.Name} ({anim.Body.Tris.Count} triangles)...") { ForeColor = Theme.Text };
            body.Click += (s, e) => PickBody(); m.Items.Add(body);
            if (anim.Body != null) { var rm = new ToolStripMenuItem("Remove the body shape") { ForeColor = Theme.Text }; rm.Click += (s, e) => { anim.Body = null; Theme.WriteSetting("anim.body", ""); anim.Invalidate(); }; m.Items.Add(rm); }
            return m;
        }

        ContextMenuStrip ResultMenu(string id)
        {
            return Export.Menu(("Open", () => Open(id)), ("Rename...", () => { var m = S.Store.Meta(id); var n = Dialogs.Prompt(FindForm(), "Rename result", "Name", m?.Name ?? ""); if (!string.IsNullOrWhiteSpace(n)) { S.Store.Rename(id, n.Trim()); RefreshList(); } }),
                ("Export data (CSV)...", () => ExportCsv(S.Store.Load(id))), ("-", null),
                ("Delete", () => { if (MessageBox.Show(FindForm(), "Delete this result from the results library?", "Delete", MessageBoxButtons.YesNo, MessageBoxIcon.Question) == DialogResult.Yes) { S.Store.Delete(id); if (cur?.RunId == id) Clear(); RefreshList(); } }));
        }

        void ExportCsv(SimResult r)
        {
            if (r == null) return;
            using (var d = new SaveFileDialog { Filter = "CSV|*.csv", FileName = Catalogue.Slug(r.Name) + ".csv" })
            {
                if (d.ShowDialog(FindForm()) != DialogResult.OK) return;
                var names = r.Names.ToList(); var sb = new StringBuilder(); sb.AppendLine(string.Join(",", names.Select(n => $"{n} [{(r.Units.TryGetValue(n, out var u) ? u : "")}]")));
                for (int i = 0; i < r.Length; i++) sb.AppendLine(string.Join(",", names.Select(n => r[n][i].ToString("G7", System.Globalization.CultureInfo.InvariantCulture))));
                File.WriteAllText(d.FileName, sb.ToString()); F.Status("Exported " + d.FileName);
            }
        }

        // ------------------------------------------------------------------ the results list
        public void RefreshList()
        {
            building = true;
            var q = filter.Query.Trim(); var keep = cur?.RunId;
            var runs = S.Store.Runs.OrderByDescending(r => r.Created).Take(400).Where(r => q == "" || (r.Name + " " + r.Kind + " " + (Catalogue.Find(r.Kind)?.Title ?? "")).IndexOf(q, StringComparison.OrdinalIgnoreCase) >= 0).ToList();
            overlayIds.RemoveWhere(id => !runs.Any(r => r.Id == id) && q == "");
            var rows = new List<SlimList.Row>(); SlimList.Row sel = null;
            foreach (var cat in Catalogue.CategoryOrder)
            {
                var mine = runs.Where(r => (Catalogue.Find(r.Kind)?.Category ?? "Other") == cat).ToList(); if (mine.Count == 0) continue;
                // results from before the analysis catalogue (earlier versions, ad-hoc runs) are kept but folded away
                bool fold = q == "" && folded.Contains(cat) && !mine.Any(m => m.Id == keep);
                rows.Add(new SlimList.Row { Kind = SlimList.RowKind.Header, Text = cat == "Other" ? "Earlier results" : cat, Right = mine.Count.ToString(), Folded = fold, Tag = cat });
                if (fold) continue;
                int idx = mine.FindIndex(m => m.Id == keep); bool all = q != "" || showAll.Contains(cat) || idx >= PerGroup;
                foreach (var m in all ? mine : mine.Take(PerGroup))
                {
                    var d = Catalogue.Find(m.Kind);
                    var row = new SlimList.Row { Text = m.Name, Icon = d?.Rig == true ? "rig" : "result", Sub = (string.IsNullOrEmpty(m.Tags) ? "" : m.Tags + "  ") + When(m.Created), Tag = m.Id, Toggle = true, ToggleOn = overlayIds.Contains(m.Id),
                        Selected = m.Id == keep, Tip = $"{d?.Title ?? m.Kind}  ·  {m.Tags}  ·  {m.Created}  ·  {m.Vehicle}\nClick to open; tick the box to overlay it on the open result; right-click for more." };
                    rows.Add(row); if (row.Selected) sel = row;
                }
                if (!all && mine.Count > PerGroup) rows.Add(new SlimList.Row { Kind = SlimList.RowKind.More, Text = $"Show {mine.Count - PerGroup} more", Tag = Tuple.Create(cat) });
            }
            list.SetRows(rows); if (sel != null) list.EnsureVisible(sel);
            building = false;
        }
        /// <summary>"16:55" today, "2 Dec" before.</summary>
        static string When(string created)
        {
            if (!DateTime.TryParse(created, System.Globalization.CultureInfo.InvariantCulture, System.Globalization.DateTimeStyles.None, out var t)) return created;
            return t.Date == DateTime.Today ? t.ToString("HH:mm") : t.ToString("d MMM", System.Globalization.CultureInfo.InvariantCulture);
        }

        void Open(string id) { var r = S.Store.Load(id); if (r != null) Show(r); }

        void UpdateOverlays()
        {
            overlays.Clear();
            foreach (var id in overlayIds) if (id != cur?.RunId) { var r = S.Store.Load(id); if (r != null) overlays.Add(r); }
            DrawPlots(); ShowKeys();
        }

        Panel emptyCentre; SplitContainer midSplit;
        /// <summary>The middle shows a message instead of blank space while no result is open.</summary>
        void UpdateEmpty() { if (emptyCentre == null) return; bool on = cur == null && !live; emptyCentre.Visible = on; if (on) emptyCentre.BringToFront(); if (midSplit != null) try { midSplit.Panel2Collapsed = on; } catch { } }
        void Clear() { cur = null; kind = ""; vehRun = null; anim.Runs.Clear(); anim.Studio = null; plots.Clear(); pages.Clear(); keys.Rows.Clear(); notes.Text = ""; head.Text = ""; sub.Text = ""; anim.Invalidate(); UpdateEmpty(); }

        // ------------------------------------------------------------------ a live multibody run (animation only until it finishes)
        public void ShowLive(LiveRun run, AnalysisDef d, string name, string engine, Track track)
        {
            Clear(); live = true; kind = d.Key; vehRun = run; head.Text = name; sub.Text = $"{d.Title}  ·  {engine}  ·  computing: the animation follows the engine; the plots appear when it finishes";
            anim.Studio = null; anim.SetTrack(track, null); anim.Runs.Add(run); anim.FollowIndex = 0; head_t = 0; playing = true; ShowPlay();
            animPanel.Visible = true; try { rightSplit.Panel1Collapsed = false; } catch { }
            FillCameras(false); EnsureTimer(); anim.Invalidate(); UpdateEmpty();
        }

        // ------------------------------------------------------------------ a result
        /// <summary>The result shown (null when none).</summary>
        public SimResult Current => cur;
        public void Show(SimResult r)
        {
            if (r == null) return; live = false; cur = r; UpdateEmpty(); kind = AnalysisTags.Kind(r); frf = null; overlays.RemoveAll(o => o.RunId == r.RunId); overlayIds.Remove(r.RunId ?? "");
            RefreshList();
            var d = Catalogue.Find(kind);
            head.Text = r.Name; string eng = AnalysisTags.Engine(r);
            var meta = string.IsNullOrEmpty(r.RunId) ? null : S.Store.Meta(r.RunId);
            sub.Text = $"{d?.Title ?? (string.IsNullOrEmpty(kind) ? "Run" : kind)}{(eng != "" ? "  ·  " + eng : "")}{(meta != null ? "  ·  " + meta.Created + "  ·  " + meta.Vehicle : "")}";
            bool rig = kind.StartsWith("susp."), veh = d?.Vehicle == true || (d == null && r["x"] != null && r["time"] != null);
            // animation
            anim.Runs.Clear(); vehRun = null; anim.Studio = null; step = 0; dir = 1; sweep = -1;
            if (rig)
            {
                var sw = r["sweep"]; var codes = sw == null ? new List<int> { -1 } : sw.Select(v => (int)Math.Round(v)).Distinct().ToList(); sweep = codes[0];
                string axs = AnalysisTags.Axle(r); anim.StudioAxle = axs == "rear" ? 1 : axs == "front" ? 0 : 2;
                if (AnalysisTags.Engine(r).StartsWith("Multibody") && (kind == "susp.parallel" || kind == "susp.opposite" || kind == "susp.steering")) anim.StudioAxle = 2;
                SetSweep(sweep); anim.Studio = () => RigFrameAt(step); FillCameras(true);
                magnify.Items.Clear(); magnify.Items.AddRange(new object[] { "Compliance x1", "Compliance x5", "Compliance x10", "Compliance x25" }); magnify.SelectedIndex = kind == "susp.compliance" ? 2 : 0;
            }
            else if (veh)
            {
                var rw = Rig != null ? Rig.Rw : null; var tr = TrackFor(r);
                vehRun = LiveRun.From(r, r.Name, Theme.Primary, tr?.Length ?? double.NaN, rw); anim.SetTrack(tr, null); anim.Runs.Add(vehRun); anim.FollowIndex = 0; head_t = vehRun.MinTime; FillCameras(false);
                // cones this run strikes: they turn red and fall as the car reaches them
                try { if (tr != null && tr.Cones.Count > 0 && r["x"] != null && r["y"] != null && r["heading"] != null) anim.StruckCones = ConeCheck.Run(tr, r["x"], r["y"], r["heading"].Select(q => q * Geo.Deg).ToArray(), r["time"], SteeringLock.For(S.Model())).Hits; } catch { }
                magnify.Items.Clear(); magnify.Items.AddRange(new object[] { "True motion", "Motion x2", "Motion x4" }); magnify.SelectedIndex = 0;
            }
            animPanel.Visible = rig || veh; if (!animPanel.Visible) anim.Message = "This analysis has no animation (a table or report).";
            // a result without an animation gives its column to the key results
            try { rightSplit.Panel1Collapsed = !(rig || veh); } catch { }
            playing = rig || veh; ShowPlay();
            BuildPages(); ShowKeys(); notes.Text = string.Join(Environment.NewLine, AnalysisTags.Text(r));
            EnsureTimer(); anim.Invalidate();
        }

        void FillCameras(bool studio)
        {
            var items = studio ? Live3DView.StudioPresets : Live3DView.Presets; camera.BeginUpdate(); camera.Items.Clear(); camera.Items.AddRange(items.Cast<object>().ToArray()); camera.EndUpdate();
            camera.SelectedIndex = 0; if (studio) anim.SetStudioPreset(0); else anim.SetPreset(0);
        }

        Track TrackFor(SimResult r)
        {
            try
            {
                if (kind == "fv.lap" || kind == "fv.kerbed_lap") { int i = r.Notes.Select(n => n.StartsWith("track=") ? int.Parse(n.Substring(6)) : -1).DefaultIfEmpty(-1).Max(); return Catalogue.TrackOf(S, Math.Max(0, i)); }
                if (kind == "fv.constant_radius")
                {
                    var x = r["x"]; var y = r["y"]; if (x == null || y == null || x.Length < 20) return null;
                    // circle through the path (algebraic fit over the second half)
                    int a = x.Length / 2; double sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0, sxz = 0, syz = 0, sz = 0; int n = 0;
                    for (int i = a; i < x.Length; i++) { double z = x[i] * x[i] + y[i] * y[i]; sx += x[i]; sy += y[i]; sxx += x[i] * x[i]; syy += y[i] * y[i]; sxy += x[i] * y[i]; sxz += x[i] * z; syz += y[i] * z; sz += z; n++; }
                    var A = new double[,] { { sxx, sxy, sx }, { sxy, syy, sy }, { sx, sy, n } }; var sol = LinAlg.Solve(A, new[] { sxz, syz, sz }); if (sol == null) return null;
                    double cx = sol[0] / 2, cy = sol[1] / 2, R = Math.Sqrt(Math.Max(1, sol[2] + cx * cx + cy * cy));
                    int m = 360; var xs = new double[m]; var ys = new double[m]; var ws = new double[m];
                    for (int i = 0; i < m; i++) { double t = 2 * Math.PI * i / m; xs[i] = cx + R * Math.Cos(t); ys[i] = cy + R * Math.Sin(t); ws[i] = 3.5; }
                    return Track.FromPoints(xs, ys, ws, true, 0.5, "Circle", 0);
                }
            }
            catch { }
            return null;
        }

        // ------------------------------------------------------------------ the rig
        void SetSweep(int code)
        {
            sweep = code; var sw = cur?["sweep"]; int n = cur?.Length ?? 0;
            sweepRows = Enumerable.Range(0, n).Where(i => sw == null || code < 0 || (int)Math.Round(sw[i]) == code).ToArray(); step = 0; dir = 1;
        }

        Live3DView.RigFrame RigFrameAt(double st)
        {
            var r = cur; var rig = Rig; if (r == null || rig == null || sweepRows.Length == 0) return null;
            int k = sweepRows[Math.Max(0, Math.Min(sweepRows.Length - 1, (int)Math.Round(st)))];
            double V(string ch) { var c = r[ch]; return c == null || k >= c.Length ? double.NaN : c[k]; }
            string[] cn = { "FL", "FR", "RL", "RR" }; double scale = kind.StartsWith("susp.") ? new[] { 1.0, 5, 10, 25 }[Math.Max(0, Math.Min(3, magnify.SelectedIndex))] : 1;
            var travel = cn.Select(c => V("rig_travel_" + c)).ToArray(); var fz = cn.Select(c => V("rig_Fz_" + c)).ToArray();
            var ds = cn.Select(c => V("rig_steer_delta_" + c)).ToArray(); var dc = cn.Select(c => V("rig_camber_delta_" + c)).ToArray();
            var pose = rig.PosedRig(travel, V("rig_rack"), fz, ds, dc, scale);
            var fr = new Live3DView.RigFrame { Pose = pose, Pads = true };
            string ax = AnalysisTags.Axle(r); fr.ActiveAxle = ax == "rear" ? 1 : ax == "front" ? 0 : 2; if (AnalysisTags.Engine(r).StartsWith("Multibody") && (kind == "susp.parallel" || kind == "susp.opposite" || kind == "susp.steering")) fr.ActiveAxle = 2;
            // the static row of this sweep (zero input) for the pad heights and the applied loads
            string xch = SweepX(); int k0 = sweepRows.OrderBy(i => Math.Abs(r[xch] != null && i < r[xch].Length && Stats.Finite(r[xch][i]) ? r[xch][i] : 1e9)).First();
            double V0(string ch) { var c = r[ch]; return c == null || k0 >= c.Length ? double.NaN : c[k0]; }
            var p0 = rig.PosedRig(cn.Select(c => V0("rig_travel_" + c)).ToArray(), V0("rig_rack"), null);
            for (int i = 0; i < 4; i++)
            {
                double R0 = rig.Rw[i], defl = V("rig_defl_" + cn[i]) / 1000, pad = V("rig_pad_" + cn[i]) / 1000, wc = pose.W(pose.C[i].WC).Z;
                if (Stats.Finite(defl) && defl > 0.0002) fr.PadTop[i] = wc - (R0 - defl);
                else if (Stats.Finite(pad)) { double wc0 = p0.W(p0.C[i].WC).Z, d0 = V0("rig_defl_" + cn[i]) / 1000; fr.PadTop[i] = wc0 - (R0 - (Stats.Finite(d0) ? d0 : 0.008)) + pad; }
                else fr.PadTop[i] = wc - R0;
                if (kind == "susp.compliance")
                {
                    fr.Force[i] = new Vec3(V("rig_Fx_" + cn[i]) - V0("rig_Fx_" + cn[i]), V("rig_Fy_" + cn[i]) - V0("rig_Fy_" + cn[i]), 0);
                    if (!fr.Force[i].IsFinite) fr.Force[i] = Vec3.Zero;
                    double mz = V("rig_Mz_" + cn[i]) - V0("rig_Mz_" + cn[i]); fr.Mz[i] = Stats.Finite(mz) ? mz : 0;
                }
            }
            var d = Catalogue.Find(kind); double xv = V(xch); string xu = r.Units.TryGetValue(xch, out var u) ? u : "";
            string swName = kind == "susp.compliance" && sweep >= 3 && sweep < Chrono.RigAnalysis.TestTitles.Length ? Chrono.RigAnalysis.TestTitles[sweep] : d?.Title ?? "";
            fr.Title = $"{d?.Title ?? kind}  ·  {(ax == "rear" ? "rear" : "front")} axle";
            fr.Sub = $"{swName}   ·   {PlotSets.Nice(xch).ToLowerInvariant()} {xv:0.##} {xu}   ·   step {Array.IndexOf(sweepRows, k) + 1} / {sweepRows.Length}" + (scale > 1 ? $"   ·   compliance shown x{scale:0}" : "") + $"   ·   {AnalysisTags.Engine(r)}";
            return fr;
        }
        string SweepX()
        {
            if (kind == "susp.compliance") return sweep == 5 ? "applied_moment" : "applied_force";
            return AnalysisTags.X(cur);
        }

        // ------------------------------------------------------------------ plots
        void BuildPages()
        {
            plots.Clear(); pages.Clear(); if (cur == null) return;
            var sets = PlotSets.For(kind, cur);
            foreach (var (name, specs) in sets)
            {
                var have = specs.Where(sp => sp.Frf || sp.GroupBy != null || PlotSets.Expand(cur, sp.Ys).Count > 0).ToList(); if (have.Count == 0) continue;
                int cols = have.Count == 1 ? 1 : 2, rows = (have.Count + cols - 1) / cols;
                var grid = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = cols, RowCount = rows, BackColor = Theme.Bg };
                for (int c = 0; c < cols; c++) grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100f / cols));
                for (int q = 0; q < rows; q++) grid.RowStyles.Add(new RowStyle(SizeType.Percent, 100f / rows));
                foreach (var sp in have)
                {
                    var pc = new PlotControl { Dock = DockStyle.Fill, Title = sp.Title, LogX = sp.LogX, Margin = new Padding(2) };
                    pc.ContextMenuStrip = Export.ChartMenu(pc, () => null);
                    if (!sp.Frf && sp.GroupBy == null && !sp.Points) { pc.CursorMode = true; pc.CursorMoved += x => { if (x.HasValue) SeekX(sp, x.Value); }; }
                    grid.Controls.Add(pc); plots.Add((pc, sp));
                }
                int code = specs.FirstOrDefault()?.Sweep ?? -1;
                pages.Add(name, grid);
            }
            if (pages.Count == 0) { var msg = Theme.Lbl("No plots for this result: see the key results.", Theme.UiFont, Theme.Muted); msg.Padding = new Padding(12); pages.Add("Key results", msg); }
            pages.Add("Custom plot", BuildCustom());
            DrawPlots();
        }

        void DrawPlots()
        {
            if (cur == null) return;
            foreach (var (pc, sp) in plots)
            {
                pc.Clear(); string unit = "";
                var sources = new List<SimResult> { cur }; sources.AddRange(overlays);
                for (int si = 0; si < sources.Count; si++)
                {
                    var r = sp.Frf ? FrfOf(sources[si], si == 0) : sources[si]; if (r == null) continue;
                    var xs = r[sp.X]; if (xs == null) continue;
                    var rows = Enumerable.Range(0, Math.Min(xs.Length, r.Length)).Where(i => sp.Sweep < 0 || r["sweep"] == null || (int)Math.Round(r["sweep"][i]) == sp.Sweep).ToArray();
                    var chans = PlotSets.Expand(r, sp.Ys); int ci = 0; string tag = si == 0 ? "" : $"  ({r.Name})";
                    foreach (var ch in chans)
                    {
                        var ys = r[ch]; unit = r.Units.TryGetValue(ch, out var u) ? u : unit;
                        if (sp.GroupBy != null && r[sp.GroupBy] != null)
                        {
                            var g = r[sp.GroupBy]; var levels = rows.Select(i => Math.Round(g[i], 3)).Distinct().OrderBy(v => v).ToList(); int li = 0;
                            foreach (var lv in levels)
                            {
                                var ix = rows.Where(i => Math.Abs(Math.Round(g[i], 3) - lv) < 1e-9).OrderBy(i => xs[i]).ToArray();
                                var s = pc.Add($"{PlotSets.Nice(sp.GroupBy)} {lv:0.#}{tag}", ix.Select(i => xs[i]).ToArray(), ix.Select(i => ys[i]).ToArray(), Theme.Map(levels.Count > 1 ? li / (double)(levels.Count - 1) : 0.5));
                                s.Dashed = si > 0; s.ShowInLegend = levels.Count <= 9; li++;
                            }
                            continue;
                        }
                        var ser = pc.Add(PlotSets.Nice(ch) + tag, rows.Select(i => xs[i]).ToArray(), rows.Select(i => ys[i]).ToArray(), Theme.S(ci++), sp.Points ? SeriesStyle.Points : SeriesStyle.Line);
                        ser.Dashed = si > 0; if (si > 0) ser.Alpha = 210;
                    }
                }
                pc.XLabel = $"{PlotSets.Nice(sp.X)} [{(cur.Units.TryGetValue(sp.X, out var xu) ? xu : sp.Frf ? "Hz" : "")}]"; pc.YLabel = sp.YLabel != "" ? $"[{sp.YLabel}]" : unit;
                pc.Invalidate();
            }
            UpdateCursors();
        }

        SimResult FrfOf(SimResult r, bool current)
        {
            if (current && frf != null) return frf;
            double V(string k, double d) => r.Scalars.TryGetValue(k, out var v) ? v : d;
            var res = EventMetrics.FrequencyResponse(new SimResult { Ch = r.Ch, Units = r.Units }, V("sweep_f0", 0.2), V("sweep_f1", 4), V("sweep_start", 1), V("sweep_end", 21));
            if (current) frf = res; return res;
        }

        // ------------------------------------------------------------------ playback controls
        void ShowPlay()
        {
            if (playTool != null) { playTool.Image = Icons.Get(playing ? "pause" : "play"); playTool.ToolTipText = playTool.Text = playing ? "Pause" : "Play"; }
        }
        void Restart() { head_t = vehRun?.MinTime ?? 0; step = 0; dir = 1; playing = true; ShowPlay(); }
        void StepBy(int n)
        {
            playing = false; ShowPlay();
            if (anim.Studio != null) step = Math.Max(0, Math.Min(Math.Max(0, sweepRows.Length - 1), Math.Round(step) + n));
            else if (vehRun != null) head_t = Math.Max(vehRun.MinTime, Math.Min(vehRun.MaxTime, head_t + n * 0.02));
            anim.Invalidate(); UpdateCursors();
        }

        // ------------------------------------------------------------------ the custom plot (Adams PostProcessor's dashboard: simulation, channels, independent axis, Add Curves)
        PlotControl customPlot;
        Control BuildCustom()
        {
            var host = new Panel { Dock = DockStyle.Fill, BackColor = Theme.Bg };
            customPlot = new PlotControl { Dock = DockStyle.Fill, Title = "Custom plot", EmptyMessage = "Pick a simulation and channels below, then Add Curves." };
            customPlot.ContextMenuStrip = Export.ChartMenu(customPlot, () => null);
            var dash = new TableLayoutPanel { Dock = DockStyle.Bottom, Height = Theme.Px(156), ColumnCount = 4, RowCount = 2, BackColor = Theme.Bg, Padding = new Padding(Theme.Px(4)) };
            dash.Paint += (s, e) => { using (var p = new Pen(Theme.Border)) e.Graphics.DrawLine(p, 0, 0, dash.Width, 0); };
            dash.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 26)); dash.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 40)); dash.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 18)); dash.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, Theme.Px(118)));
            dash.RowStyles.Add(new RowStyle(SizeType.Absolute, Theme.Px(20))); dash.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            Label H(string t) => new Label { Text = t, AutoSize = true, Font = Theme.Bold, ForeColor = Theme.Text, Margin = new Padding(Theme.Px(2), Theme.Px(3), 0, 0) };
            var srcs = new List<SimResult> { cur }; srcs.AddRange(overlays);
            var simList = new ListBox { Dock = DockStyle.Fill, IntegralHeight = false, Font = Theme.UiFont }; foreach (var r in srcs) simList.Items.Add(r.Name); if (simList.Items.Count > 0) simList.SelectedIndex = 0;
            var chFilter = new SearchBox("Filter channels") { Dock = DockStyle.Top };
            var chList = new ListBox { Dock = DockStyle.Fill, IntegralHeight = false, SelectionMode = SelectionMode.MultiExtended, Font = Theme.UiFont };
            var chHost = new Panel { Dock = DockStyle.Fill }; chHost.Controls.Add(chList); chHost.Controls.Add(chFilter);
            var xSel = Theme.Combo(new string[0], 0, 120); xSel.Dock = DockStyle.Top;
            var xHost = new Panel { Dock = DockStyle.Fill }; var xNote = new Label { Text = "The channel on the horizontal axis. Double-click a channel to add it.", Dock = DockStyle.Top, Height = Theme.Px(44), ForeColor = Theme.Muted, Padding = new Padding(0, Theme.Px(4), 0, 0) }; xHost.Controls.Add(xNote); xHost.Controls.Add(xSel);
            SimResult Src() => simList.SelectedIndex >= 0 && simList.SelectedIndex < srcs.Count ? srcs[simList.SelectedIndex] : cur;
            void FillChannels()
            {
                var r = Src(); if (r == null) return; var q = chFilter.Query.Trim();
                var names = r.Names.Where(n => (q.Contains("rig") || !n.StartsWith("rig_")) && (q == "" || n.IndexOf(q, StringComparison.OrdinalIgnoreCase) >= 0)).OrderBy(n => n).ToList();
                chList.BeginUpdate(); chList.Items.Clear(); foreach (var n in names) chList.Items.Add(n); chList.EndUpdate();
                var keepX = xSel.SelectedItem as string; xSel.Items.Clear(); foreach (var n in r.Names.Where(n => !n.StartsWith("rig_")).OrderBy(n => n)) xSel.Items.Add(n);
                var want = keepX ?? AnalysisTags.X(r); int xi = xSel.Items.IndexOf(want); if (xi < 0) xi = xSel.Items.IndexOf("time"); if (xi < 0) xi = xSel.Items.IndexOf("distance");
                if (xSel.Items.Count > 0) xSel.SelectedIndex = Math.Max(0, Math.Min(xSel.Items.Count - 1, xi));
            }
            simList.SelectedIndexChanged += (s, e) => FillChannels(); chFilter.TextChanged += (s, e) => FillChannels();
            void AddCurves()
            {
                var r = Src(); var xch = xSel.SelectedItem as string; if (r == null || xch == null || r[xch] == null) return;
                var xs = r[xch]; string tag = r == cur ? "" : $"  ({r.Name})";
                foreach (var ch in chList.SelectedItems.Cast<string>())
                {
                    var ys = r[ch]; if (ys == null) continue; int n = Math.Min(xs.Length, ys.Length);
                    var ser = customPlot.Add(PlotSets.Nice(ch) + tag, xs.Take(n).ToArray(), ys.Take(n).ToArray(), Theme.S(customPlot.Data.Count)); ser.Dashed = r != cur;
                    if (customPlot.Data.Count == 1) customPlot.YLabel = r.Units.TryGetValue(ch, out var u) ? $"[{u}]" : "";
                }
                customPlot.XLabel = $"{PlotSets.Nice(xch)} [{(r.Units.TryGetValue(xch, out var xu) ? xu : "")}]";
                customPlot.Title = customPlot.Data.Count == 1 ? customPlot.Data[0].Name : "Custom plot"; customPlot.Invalidate();
            }
            chList.DoubleClick += (s, e) => AddCurves();
            var add = Theme.Btn("Add Curves", (s, e) => AddCurves(), true, 108); var clr = Theme.Btn("Clear Plot", (s, e) => { customPlot.Clear(); customPlot.Title = "Custom plot"; customPlot.YLabel = ""; }, false, 108);
            var bcol = new FlowLayoutPanel { Dock = DockStyle.Fill, FlowDirection = FlowDirection.TopDown, Padding = new Padding(0, Theme.Px(2), 0, 0) }; bcol.Controls.Add(add); bcol.Controls.Add(clr);
            dash.Controls.Add(H("Simulation"), 0, 0); dash.Controls.Add(H("Result set components (channels)"), 1, 0); dash.Controls.Add(H("Independent axis"), 2, 0); dash.Controls.Add(new Label(), 3, 0);
            dash.Controls.Add(simList, 0, 1); dash.Controls.Add(chHost, 1, 1); dash.Controls.Add(xHost, 2, 1); dash.Controls.Add(bcol, 3, 1);
            host.Controls.Add(customPlot); host.Controls.Add(dash);
            FillChannels(); Theme.Apply(host); return host;
        }

        // ------------------------------------------------------------------ key results
        void ShowKeys()
        {
            keys.Rows.Clear(); if (cur == null) return;
            while (keys.Columns.Count > 3) keys.Columns.RemoveAt(3);
            foreach (var o in overlays.Take(3)) { var c = Theme.Col("o" + keys.Columns.Count, o.Name, 110, true); keys.Columns.Insert(keys.Columns.Count - 1, c); }
            foreach (var kv in Catalogue.ShownMetrics(kind, cur.Scalars))
            {
                var (label, unit, fmt) = Catalogue.MetricInfo(kv.Key);
                var cells = new List<object> { label, kv.Value.ToString(fmt) };
                foreach (var o in overlays.Take(3)) cells.Add(o.Scalars.TryGetValue(kv.Key, out var ov) && Stats.Finite(ov) ? ov.ToString(fmt) : "");
                cells.Add(unit); keys.Rows.Add(cells.ToArray());
            }
            if (keys.Rows.Count == 0) keys.Rows.Add("(no key results)", "", "");
        }

        // ------------------------------------------------------------------ playback and the cursor
        void Tick()
        {
            double now = wall.Elapsed.TotalSeconds, dt = Math.Min(0.25, now - lastWall); lastWall = now; double sp = Speeds[Math.Max(0, speedSel.SelectedIndex)];
            if (anim.Studio != null)
            {
                if (playing && sweepRows.Length > 1) { step += dir * dt * sp * (sweepRows.Length - 1) / 4.0; if (step >= sweepRows.Length - 1) { step = sweepRows.Length - 1; dir = -1; } if (step <= 0) { step = 0; dir = 1; } }
                if (!timeline.Capture) timeline.Value = sweepRows.Length > 1 ? (int)(1000 * step / (sweepRows.Length - 1)) : 0;
                clock.Text = sweepRows.Length > 0 ? $"step {(int)Math.Round(step) + 1} / {sweepRows.Length}" : "";
            }
            else if (vehRun != null && vehRun.Count > 0)
            {
                double a = vehRun.MinTime, b = vehRun.MaxTime;
                if (playing) { head_t += dt * sp; if (vehRun.Computing && head_t > b) head_t = b; if (head_t > b && !vehRun.Computing) head_t = a; }
                if (live && vehRun.Computing && b - head_t > 2) head_t = b - 0.5;
                anim.Time = head_t; anim.FrameDt = playing ? dt * sp : 0;
                if (!timeline.Capture && b > a) timeline.Value = (int)Math.Max(0, Math.Min(1000, 1000 * (head_t - a) / (b - a)));
                clock.Text = $"{head_t - a:F2} / {b - a:F2} s" + (vehRun.Computing ? "   LIVE" : "");
            }
            if (Visible) { anim.Invalidate(); UpdateCursors(); }
        }

        void Seek(double f)
        {
            if (anim.Studio != null) { step = f * Math.Max(0, sweepRows.Length - 1); }
            else if (vehRun != null) head_t = vehRun.MinTime + f * (vehRun.MaxTime - vehRun.MinTime);
            playing = false; ShowPlay(); anim.Invalidate(); UpdateCursors();
        }

        /// <summary>Row of the current result at the animation's position.</summary>
        int CurrentRow()
        {
            if (cur == null) return -1;
            if (anim.Studio != null) return sweepRows.Length == 0 ? -1 : sweepRows[Math.Max(0, Math.Min(sweepRows.Length - 1, (int)Math.Round(step)))];
            var t = cur["time"]; if (t == null || t.Length == 0 || vehRun == null) return -1;
            double tt = head_t + T0Of(t); int lo = 0, hi = t.Length - 1; while (hi - lo > 1) { int mid = (lo + hi) / 2; if (t[mid] <= tt) lo = mid; else hi = mid; }
            return lo;
        }

        double T0Of(double[] t) => vehRun != null && !double.IsNaN(vehRun.T0) ? vehRun.T0 : t[0];

        void UpdateCursors()
        {
            int k = CurrentRow();
            foreach (var (pc, sp) in plots)
            {
                if (!pc.CursorMode) continue; var xs = cur?[sp.X];
                double? v = k >= 0 && xs != null && k < xs.Length && Stats.Finite(xs[k]) && (sp.Sweep < 0 || cur["sweep"] == null || (int)Math.Round(cur["sweep"][k]) == sp.Sweep) ? xs[k] : (double?)null;
                if (pc.CursorX != v) { pc.CursorX = v; pc.Invalidate(); }
            }
        }

        void SeekX(PlotSpec sp, double x)
        {
            var xs = cur?[sp.X]; if (xs == null) return; playing = false; ShowPlay();
            if (anim.Studio != null)
            {
                if (sp.Sweep >= 0 && sp.Sweep != sweep) SetSweep(sp.Sweep);
                int best = 0; double bd = double.MaxValue; for (int j = 0; j < sweepRows.Length; j++) { double d = Math.Abs(xs[sweepRows[j]] - x); if (Stats.Finite(d) && d < bd) { bd = d; best = j; } }
                step = best;
            }
            else
            {
                var t = cur["time"]; if (t == null || vehRun == null) return; int best = 0; double bd = double.MaxValue;
                for (int i = 0; i < xs.Length; i++) { double d = Math.Abs(xs[i] - x); if (Stats.Finite(d) && d < bd) { bd = d; best = i; } }
                head_t = t[best] - T0Of(t);
            }
            anim.Invalidate(); UpdateCursors();
        }
    }
}
