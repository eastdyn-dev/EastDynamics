// EastDynamics - output variables: the catalogue of every channel the 15-DOF model records (name, unit, category and what it
// is), and the output files written after a run (the chosen channels, at a chosen rate, CSV or binary, only where a condition
// holds).
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.Model;

namespace EastLap.Analysis
{
    public sealed class OutputVariable { public string Name, Unit, Category, Description; }

    public static class OutputCatalog
    {
        static readonly (string pattern, string cat, string desc)[] Rules =
        {
            ("time", "Run", "Time since the start of the run"), ("distance", "Run", "Distance along the track (laps) or travelled"), ("lateral_offset", "Run", "Offset of the car from the track's line, + left"),
            ("x", "Vehicle motion", "Position of the CG, x (track map)"), ("y", "Vehicle motion", "Position of the CG, y (track map)"), ("heading", "Vehicle motion", "Heading of the car"),
            ("speed", "Vehicle motion", "Forward speed of the CG"), ("speed_kmh", "Vehicle motion", "Forward speed of the CG"), ("lateral_velocity", "Vehicle motion", "Lateral velocity of the CG"),
            ("yaw_rate", "Vehicle motion", "Yaw rate"), ("yaw_accel", "Vehicle motion", "Yaw acceleration"), ("ax", "Vehicle motion", "Longitudinal acceleration (tyre and aero forces / mass), as an accelerometer reads it"),
            ("ay", "Vehicle motion", "Lateral acceleration (tyre forces / mass), as an accelerometer reads it"), ("body_slip", "Vehicle motion", "Body slip angle at the CG"),
            ("roll", "Sprung mass", "Roll angle of the sprung mass, + right side down"), ("pitch", "Sprung mass", "Pitch angle, + nose down"), ("heave", "Sprung mass", "Heave of the sprung mass, + up"),
            ("roll_rate", "Sprung mass", "Roll rate"), ("pitch_rate", "Sprung mass", "Pitch rate"), ("chassis_twist", "Sprung mass", "Twist of the chassis between the axles (frame twist)"),
            ("rack", "Steering", "Rack travel"), ("rack_command", "Steering", "Rack travel the steering wheel asks for"), ("rack_compliance", "Steering", "Rack travel lost to the column compliance"),
            ("rack_force", "Steering", "The tyres' force on the rack"), ("steering_torque", "Steering", "Torque at the steering wheel"), ("steer", "Steering", "Mean front road-wheel steer"),
            ("steering_wheel", "Driver", "Steering wheel angle, + left"), ("steering_wheel_free", "Steering", "Steering wheel angle when steering by torque"), ("steering_wheel_torque", "Driver", "Driver's torque on the steering wheel"),
            ("steering_assist_torque", "Steering", "Power-assist torque at the pinion"), ("understeer_angle", "Handling", "Steer beyond the kinematic (Ackermann) angle, + understeer"),
            ("throttle", "Driver", "Throttle 0-1"), ("brake", "Driver", "Brake pedal 0-1"), ("throttle_pos", "Driver", "Throttle position"), ("brake_pos", "Driver", "Brake pedal position"),
            ("brake_pressure", "Brakes", "Brake line pressure"), ("brake_pressure_front", "Brakes", "Front line pressure"), ("brake_pressure_rear", "Brakes", "Rear line pressure (after the proportioning valve)"),
            ("disc_temp_*", "Brakes", "Brake disc temperature (thermal model)"), ("brake_power_*", "Brakes", "Braking power into the disc"), ("brake_torque_*", "Brakes", "Brake torque at the wheel"),
            ("motor_rpm", "Powertrain", "Mean motor speed"), ("drive_torque_*", "Powertrain", "Drive torque at the wheel"), ("power_mech", "Powertrain", "Mechanical drive power"), ("power_elec", "Powertrain", "Electrical power from the pack"),
            ("energy", "Powertrain", "Electrical energy used"), ("state_of_charge", "Powertrain", "Pack state of charge"), ("tv_torque_delta", "Powertrain", "Torque vectoring: left-right torque difference, + more on the right"),
            ("yaw_rate_reference", "Powertrain", "Torque vectoring: reference yaw rate"),
            ("Fz_*", "Tyres", "Wheel load"), ("Fx_*", "Tyres", "Longitudinal tyre force (wheel frame)"), ("Fy_*", "Tyres", "Lateral tyre force (wheel frame)"), ("Mz_*", "Tyres", "Aligning moment"),
            ("FxBody_*", "Tyres", "Longitudinal tyre force (car frame)"), ("FyBody_*", "Tyres", "Lateral tyre force (car frame)"), ("slip_angle_*", "Tyres", "Slip angle"), ("slip_ratio_*", "Tyres", "Slip ratio"),
            ("camber_*", "Tyres", "Camber to the road"), ("mu_used_*", "Tyres", "Friction used: |F| / Fz"), ("wheel_speed_*", "Tyres", "Wheel speed (radius x spin)"), ("road_mu_*", "Road", "Road friction under the wheel"),
            ("wheel_steer_*", "Suspension", "Road-wheel steer angle"), ("travel_*", "Suspension", "Wheel travel, + bump"), ("travel_rate_*", "Suspension", "Wheel travel rate"), ("jacking_*", "Suspension", "Jacking force from the linkage"),
            ("compliance_steer_*", "Suspension", "Compliance steer"), ("compliance_camber_*", "Suspension", "Compliance camber"),
            ("*_length", "Springs and dampers", "Element length"), ("*_velocity", "Springs and dampers", "Element velocity, + extension"), ("*_force", "Springs and dampers", "Element force, + compression"),
            ("*_damper_force", "Springs and dampers", "Damper force"), ("*_position", "Springs and dampers", "Element compression from the design position"),
            ("lltd_front", "Handling", "Front share of the lateral load transfer"), ("yaw_moment", "Handling", "Yaw moment"), ("Cn", "Handling", "Yaw moment coefficient"),
            ("drag", "Aerodynamics", "Drag force"), ("downforce", "Aerodynamics", "Downforce"), ("ride_height_*", "Aerodynamics", "Aero ride height"), ("ClA", "Aerodynamics", "Live downforce coefficient x area"),
            ("CdA", "Aerodynamics", "Live drag coefficient x area"), ("aero_balance_front", "Aerodynamics", "Front share of the downforce"), ("aero_side_force", "Aerodynamics", "Side force, + left"),
            ("aero_yaw_moment", "Aerodynamics", "Aero yaw moment"), ("aero_roll_moment", "Aerodynamics", "Aero roll moment"), ("road_grade", "Road", "Road grade under the car, + uphill"), ("road_bank", "Road", "Road banking, + left up"),
            ("load_*", "Part loads", "Member force, + tension"), ("bearing_*", "Part loads", "Hub bearing load"), ("pad_*", "Part loads", "Brake pad load"), ("chassis_*", "Part loads", "Load on the chassis at a pickup"),
            ("residual_*", "Part loads", "Equilibrium residual"),
        };
        static bool Match(string pattern, string name)
        {
            if (!pattern.Contains('*')) return pattern == name;
            var rx = "^" + System.Text.RegularExpressions.Regex.Escape(pattern).Replace("\\*", ".*") + "$"; return System.Text.RegularExpressions.Regex.IsMatch(name, rx);
        }
        public static OutputVariable Describe(string name, string unit)
        {
            foreach (var (p, c, d) in Rules) if (Match(p, name)) return new OutputVariable { Name = name, Unit = unit, Category = c, Description = d + (name.EndsWith("_FL") ? ", front left" : name.EndsWith("_FR") ? ", front right" : name.EndsWith("_RL") ? ", rear left" : name.EndsWith("_RR") ? ", rear right" : "") };
            return new OutputVariable { Name = name, Unit = unit, Category = "Other", Description = "" };
        }
        /// <summary>Every channel a 15-DOF run of this model records (from a few steps of a run).</summary>
        public static List<OutputVariable> For(VehicleModel m)
        {
            var sim = new Simulator(m, 0.001); var x = m.InitialState(10); var c = new Controls(); var rec = new Recorder();
            sim.Step(x, c); Simulator.Record(rec, 0, x, c, sim.Outputs(x, c), m, 0, 0);
            var r = rec.ToResult("catalogue"); return r.Names.Select(n => Describe(n, r.Units[n])).ToList();
        }
        public static List<OutputVariable> Of(SimResult r) => r.Names.Select(n => Describe(n, r.Units.TryGetValue(n, out var u) ? u : "")).ToList();
    }

    public static class OutputWriter
    {
        static readonly CultureInfo C = CultureInfo.InvariantCulture;
        /// <summary>The rows of a run that pass the output condition, at the output rate.</summary>
        public static int[] Rows(SimResult r, SimSettings s)
        {
            int n = r.Length; var keep = new List<int>(); var t = r["time"]; double next = double.NegativeInfinity, step = s.OutputHz > 0 ? 1 / s.OutputHz : 0;
            Expr cond = null; if (!string.IsNullOrWhiteSpace(s.OutputCondition)) Expr.TryParse(s.OutputCondition, out cond, out _);
            for (int i = 0; i < n; i++)
            {
                if (step > 0 && t != null) { if (t[i] < next - 1e-9) continue; next = t[i] + step; }
                if (cond != null) { int ii = i; double v = cond.Eval(k => { var a = r[k]; return a != null && ii < a.Length ? a[ii] : double.NaN; }); if (double.IsNaN(v) || v == 0) continue; }
                keep.Add(i);
            }
            return keep.ToArray();
        }
        /// <summary>Writes the run's chosen channels into dir (CSV with a units row, or the binary results format); returns the path.</summary>
        public static string Write(SimResult r, SimSettings s, string dir)
        {
            Directory.CreateDirectory(dir);
            var names = (s.OutputChannels != null && s.OutputChannels.Count > 0 ? s.OutputChannels.Where(r.Ch.ContainsKey) : r.Names).ToList();
            if (r["time"] != null && !names.Contains("time")) names.Insert(0, "time");
            var rows = Rows(r, s); string stem = Path.Combine(dir, new string((r.Name ?? "run").Select(ch => char.IsLetterOrDigit(ch) || ch == '-' ? ch : '_').ToArray()));
            if (s.OutputFileFormat == OutputFormat.Binary)
            {
                var o = new SimResult { Name = r.Name }; foreach (var k in names) { o.Ch[k] = rows.Select(i => r[k][i]).ToArray(); o.Units[k] = r.Units.TryGetValue(k, out var u) ? u : ""; }
                foreach (var kv in r.Scalars) o.Scalars[kv.Key] = kv.Value; o.Notes.AddRange(r.Notes);
                RunStore.Write(stem + ".edres", o); return stem + ".edres";
            }
            var sb = new StringBuilder(); sb.Append(string.Join(",", names)).Append("\r\n").Append(string.Join(",", names.Select(k => r.Units.TryGetValue(k, out var u) ? u : ""))).Append("\r\n");
            foreach (var i in rows) sb.Append(string.Join(",", names.Select(k => { var v = r[k][i]; return double.IsNaN(v) ? "" : v.ToString("R", C); }))).Append("\r\n");
            File.WriteAllText(stem + ".csv", sb.ToString()); return stem + ".csv";
        }
    }
}
