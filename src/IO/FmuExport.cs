// EastDynamics - the vehicle as an FMI 2.0 co-simulation FMU (File > Export > FMU, or the CLI's fmu command), for Simulink,
// Dymola, OpenModelica, Python (FMPy), CarMaker-style co-simulation and HIL rigs that load FMUs. The FMU carries the native
// 15-DOF model (binaries for 64-bit Windows and Linux) and this vehicle's data; the inputs are the steering wheel angle (or
// torque), throttle and brake, the outputs the car's motion, wheel loads, slip angles and wheel speeds.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Security;
using System.Text;
using EastLap.Dynamics;

namespace EastLap.IO
{
    public static class FmuExport
    {
        public const string ModelIdentifier = "EastDynamicsVehicle";
        public static readonly (string name, string unit, string desc)[] Outputs =
        {
            ("x", "m", "CG position x (track map)"), ("y", "m", "CG position y"), ("heading", "deg", "Heading"), ("speed", "m/s", "Forward speed"), ("lateral_velocity", "m/s", "Lateral velocity"),
            ("yaw_rate", "deg/s", "Yaw rate, + left"), ("roll", "deg", "Roll"), ("pitch", "deg", "Pitch, + nose down"), ("heave", "mm", "Heave of the sprung mass"), ("ax", "g", "Longitudinal acceleration"),
            ("ay", "g", "Lateral acceleration"), ("body_slip", "deg", "Body slip angle"), ("rack", "mm", "Rack travel"),
            ("Fz_FL", "N", "Wheel load front left"), ("Fz_FR", "N", "Wheel load front right"), ("Fz_RL", "N", "Wheel load rear left"), ("Fz_RR", "N", "Wheel load rear right"),
            ("slip_angle_FL", "deg", "Slip angle front left"), ("slip_angle_FR", "deg", "Slip angle front right"), ("slip_angle_RL", "deg", "Slip angle rear left"), ("slip_angle_RR", "deg", "Slip angle rear right"),
            ("wheel_speed_FL", "km/h", "Wheel speed front left"), ("wheel_speed_FR", "km/h", "Wheel speed front right"), ("wheel_speed_RL", "km/h", "Wheel speed rear left"), ("wheel_speed_RR", "km/h", "Wheel speed rear right"),
            ("steer", "deg", "Mean front road-wheel steer"), ("distance", "m", "Distance travelled"), ("steering_wheel_angle", "deg", "Steering wheel angle (follows the torque when steering by torque)"),
            ("power_elec", "W", "Electrical power from the pack"), ("steering_column_torque", "N m", "Torque the tyres put on the steering column"),
        };

        /// <summary>Where the FMU binaries are: next to the application (fmu\win64, fmu\linux64).</summary>
        public static string BinariesDir(string appDir) => Path.Combine(appDir, "fmu");

        /// <summary>Writes the .fmu; returns the notes (which platforms it carries).</summary>
        public static List<string> Write(VehicleModel m, double speedKmh, string binDir, string path, string modelName = null, double stopTime = 10)
        {
            var notes = new List<string>(); var C = CultureInfo.InvariantCulture;
            var win = Path.Combine(binDir, "win64", ModelIdentifier + ".dll"); var lin = Path.Combine(binDir, "linux64", ModelIdentifier + ".so");
            if (!File.Exists(win) && !File.Exists(lin)) throw new FileNotFoundException("the FMU binaries were not found in " + binDir);
            double v = speedKmh / 3.6, perRev = m.Veh.Steering.RackMmPerRev > 0 ? m.Veh.Steering.RackMmPerRev : 87.9, sg = Math.Sign(m.RackFor(0.02) - m.RackFor(0)); if (sg == 0) sg = 1;
            var x0 = m.InitialState(v); var blob = m.PackNative();
            var data = new List<double> { 4.2, Native.NativeCore.AbiVersion, (int)(m.Sim?.Integrator ?? Model.IntegratorKind.RungeKutta4), m.Sim?.TimeStep > 0 ? m.Sim.TimeStep : 0.001, sg * perRev / 360, v };
            for (int i = 0; i < 4; i++) data.Add(m.Rw[i]); data.Add(x0.Length); data.AddRange(x0); data.Add(blob.Length); data.AddRange(blob);
            string guid = "{" + Guid.NewGuid().ToString() + "}", name = modelName ?? (m.Veh.Name ?? "vehicle");
            var xml = ModelDescription(name, guid, v, data[3], stopTime);
            if (File.Exists(path)) File.Delete(path);
            using (var z = ZipFile.Open(path, ZipArchiveMode.Create))
            {
                void Text(string entry, string text) { using (var w = new StreamWriter(z.CreateEntry(entry).Open(), new UTF8Encoding(false))) w.Write(text); }
                Text("modelDescription.xml", xml);
                using (var s = z.CreateEntry("resources/vehicle.edfmu").Open()) using (var bw = new BinaryWriter(s)) foreach (var d in data) bw.Write(d);
                if (File.Exists(win)) { z.CreateEntryFromFile(win, "binaries/win64/" + ModelIdentifier + ".dll"); notes.Add("64-bit Windows"); }
                if (File.Exists(lin)) { z.CreateEntryFromFile(lin, "binaries/linux64/" + ModelIdentifier + ".so"); notes.Add("64-bit Linux"); }
                Text("documentation/index.html", Documentation(name, speedKmh));
            }
            return notes;
        }

        static string ModelDescription(string name, string guid, double v0, double dt, double stopTime)
        {
            var C = CultureInfo.InvariantCulture; var sb = new StringBuilder();
            string E(string s) => SecurityElement.Escape(s);
            sb.Append("<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n");
            sb.Append($"<fmiModelDescription fmiVersion=\"2.0\" modelName=\"{E(name)}\" guid=\"{guid}\" description=\"EastDynamics 15-DOF vehicle model\" author=\"EastDynamics\" version=\"{E(AppInfo.Version)}\" generationTool=\"EastDynamics {E(AppInfo.Version)}\" generationDateAndTime=\"{DateTime.UtcNow:yyyy-MM-ddTHH:mm:ssZ}\" variableNamingConvention=\"flat\" numberOfEventIndicators=\"0\">\n");
            sb.Append($"  <CoSimulation modelIdentifier=\"{ModelIdentifier}\" canHandleVariableCommunicationStepSize=\"true\" canInterpolateInputs=\"false\" canBeInstantiatedOnlyOncePerProcess=\"false\" canNotUseMemoryManagementFunctions=\"true\" canGetAndSetFMUstate=\"false\" canSerializeFMUstate=\"false\"/>\n");
            sb.Append($"  <DefaultExperiment startTime=\"0\" stopTime=\"{stopTime.ToString(C)}\" stepSize=\"0.01\"/>\n  <ModelVariables>\n");
            var outIdx = new List<int>(); int idx = 0;
            void Var(string n, int vr, string causality, string variability, string initial, double? start, string desc)
            {
                idx++; sb.Append($"    <ScalarVariable name=\"{E(n)}\" valueReference=\"{vr}\" description=\"{E(desc)}\" causality=\"{causality}\" variability=\"{variability}\"{(initial != null ? $" initial=\"{initial}\"" : "")}>");
                sb.Append(start.HasValue ? $"<Real start=\"{start.Value.ToString("R", C)}\"/>" : "<Real/>").Append("</ScalarVariable>\n");
            }
            Var("steering_wheel", 0, "input", "continuous", null, 0, "Steering wheel angle, deg, + = left (used when steer_by_torque = 0)");
            Var("throttle", 1, "input", "continuous", null, 0, "Throttle 0-1");
            Var("brake", 2, "input", "continuous", null, 0, "Brake pedal 0-1");
            Var("steering_torque", 3, "input", "continuous", null, 0, "Driver's torque on the steering wheel, N m, + = left (used when steer_by_torque = 1)");
            Var("steer_by_torque", 4, "input", "continuous", null, 0, "0 = steer by angle, 1 = by torque (the wheel is free)");
            Var("initial_speed", 10, "parameter", "fixed", "exact", v0, "Initial forward speed, m/s");
            Var("step_size", 11, "parameter", "fixed", "exact", dt, "Internal integration step, s");
            for (int i = 0; i < Outputs.Length; i++) { Var(Outputs[i].name, 100 + i, "output", "continuous", null, null, $"{Outputs[i].desc}, {Outputs[i].unit}"); outIdx.Add(idx); }
            sb.Append("  </ModelVariables>\n  <ModelStructure>\n    <Outputs>\n");
            foreach (var i in outIdx) sb.Append($"      <Unknown index=\"{i}\"/>\n");
            sb.Append("    </Outputs>\n    <InitialUnknowns>\n");
            foreach (var i in outIdx) sb.Append($"      <Unknown index=\"{i}\"/>\n");
            sb.Append("    </InitialUnknowns>\n  </ModelStructure>\n</fmiModelDescription>\n");
            return sb.ToString();
        }

        static string Documentation(string name, double speedKmh) =>
            "<!DOCTYPE html><html><head><meta charset=\"utf-8\"><title>" + SecurityElement.Escape(name) + "</title></head><body style=\"font-family:sans-serif;max-width:720px\">" +
            $"<h1>{SecurityElement.Escape(name)}</h1><p>The EastDynamics 15-DOF vehicle model as an FMI 2.0 co-simulation FMU, exported with EastDynamics {SecurityElement.Escape(AppInfo.Version)}. " +
            $"It starts driving straight at the initial_speed parameter ({speedKmh:F0} km/h when exported) on a flat road, and integrates internally with a fixed step (step_size).</p>" +
            "<p><b>Inputs:</b> steering_wheel (deg, + left), throttle and brake (0-1); or steering_torque (N m) with steer_by_torque = 1, when the steering is free and the tyres' aligning moments act on it.</p>" +
            "<p><b>Outputs:</b> position, heading, speeds, yaw rate, roll, pitch, heave, accelerations (g), body slip, rack travel, wheel loads, slip angles, wheel speeds, steer, distance, steering wheel angle and torque, electrical power.</p>" +
            "<p>Binaries for 64-bit Windows and Linux. The vehicle data are in resources/vehicle.edfmu.</p></body></html>";
    }
}
