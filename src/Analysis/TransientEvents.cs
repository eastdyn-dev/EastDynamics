// EastDynamics - competition events with the 15-DOF vehicle for the points estimator.
// The point-mass car parameters are mapped onto the full vehicle as changes relative to the base point-mass car, so
// sensitivities (points per parameter step) can be run with the transient model instead of the point mass:
//   Envelope14Dof : 15-DOF acceleration run, 15-DOF g-g-v envelope -> QSS on a fixed (base NMPC) racing line,
//                   skidpad from the envelope; seconds per car.
//   FullTransient : 15-DOF acceleration, 15-DOF skidpad, 15-DOF laps with the path-following driver for autocross and endurance.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.IO;
using EastLap.Model;
using EastLap.PointMass;

namespace EastLap.Analysis
{
    public enum EventEngine { PointMass, Envelope14Dof, FullTransient }

    public sealed class TransientEventSim
    {
        public Vehicle BaseVehicle; public SimSettings Sim; public Track Autocross; public Track Line; public PmCar BaseCar; public PmOptions Options; public EventEngine Engine = EventEngine.Envelope14Dof;
        public List<string> Unmapped = new List<string>();
        readonly object sync = new object();

        public static readonly string[] Mapped = { "m", "L", "T", "h", "rwb", "muy", "mux", "Tmax", "G", "Pmax", "eta", "vlim", "CLA", "CdA", "aerobias", "drs", "lltd", "awd", "cap" };

        /// <summary>Vehicle for a point-mass car: base vehicle plus the parameter changes from the base point-mass car.</summary>
        public static Vehicle MapCar(Vehicle baseV, PmCar baseCar, PmCar car, SimSettings simIn, out SimSettings sim, List<string> unmapped)
        {
            var v = Json.Clone(baseV); sim = Json.Clone(simIn);
            double R(string k) { double b = baseCar[k]; return Math.Abs(b) > 1e-12 ? car[k] / b : 1; }
            double D(string k) => car[k] - baseCar[k];
            var d0 = VehicleDerived.Compute(baseV);
            foreach (var k in PmData.Keys)
            {
                if (Math.Abs(D(k)) < 1e-12) continue;
                switch (k)
                {
                    case "m": case "cap": break; // handled below (cap -> mass is already in the PM car's m)
                    case "L": ShiftAxle(v.Rear, new Vec3(-D("L") * 1000, 0, 0)); break;
                    case "T": WidenTrack(v, D("T") * 500); break;
                    case "h": { double dz = D("h") * 1000 * d0.TotalMass / Math.Max(1, v.ChassisMass); v.ChassisCoG = v.ChassisCoG + new Vec3(0, 0, dz); break; }
                    case "rwb": { double dx = -D("rwb") * d0.WheelbaseMm * d0.TotalMass / Math.Max(1, v.ChassisMass); v.ChassisCoG = v.ChassisCoG + new Vec3(dx, 0, 0); break; }
                    case "muy": v.Tyres.GripScale *= R("muy"); break;
                    case "mux": { double f = R("mux") / R("muy"); v.Tyres.FrontScaling.LMUX *= f; v.Tyres.RearScaling.LMUX *= f; break; }
                    case "Tmax": v.Powertrain.TorqueNm = v.Powertrain.TorqueNm.Select(t => t * R("Tmax")).ToArray(); break;
                    case "G": { double r = R("G"); v.Powertrain.Ratio *= r; v.Powertrain.TorqueRpm = v.Powertrain.TorqueRpm.ToArray(); break; }
                    case "Pmax": v.Powertrain.PowerLimitKw *= R("Pmax"); break;
                    case "eta": v.Powertrain.Efficiency = Math.Min(0.999, v.Powertrain.Efficiency * R("eta")); break;
                    case "vlim": sim.EnduranceSpeedLimit = car["vlim"]; break;
                    case "CLA": v.Aero.ClAScale *= R("CLA"); break;
                    case "CdA": v.Aero.CdAScale *= R("CdA"); break;
                    case "aerobias": v.Aero.FixAtNominal(1 - d0.AeroRearFraction); v.Aero.BalanceFromCoP = false; v.Aero.FrontShare = Stats.Clamp(1 - car["aerobias"], 0, 1); break;
                    case "drs": v.Aero.DrsCdAReduction = car["drs"]; break;
                    case "lltd": { // point-mass lltd is the REAR share of the lateral load transfer (PmModel.AyMax: dr = tot * lltd)
                            double l0 = baseCar["lltd"], l1 = car["lltd"], fF = (1 - l1) / Math.Max(1e-3, 1 - l0), fR = l1 / Math.Max(1e-3, l0);
                            v.FrontSprings.RollK *= fF; v.RearSprings.RollK *= fR; v.FrontSprings.ArbWheelRate *= fF; v.RearSprings.ArbWheelRate *= fR; break; }
                    case "awd": v.Powertrain.Layout = car["awd"] > 0.5 ? DriveLayout.AllWheelDrive : DriveLayout.RearWheelDrive; if (car["awd"] > 0.5) v.Powertrain.Motors = 4; break;
                    default: lock (unmapped) if (!unmapped.Contains(k)) unmapped.Add(k); break;
                }
            }
            double dm = D("m"); if (Math.Abs(dm) > 1e-9) v.ChassisMass += dm;
            // a different motor / gearing / power: the base car's motor-specific electrical envelope and drag no longer apply
            if (new[] { "Tmax", "G", "Pmax", "eta" }.Any(k => Math.Abs(D(k)) > 1e-9)) { v.Powertrain.EnvelopeInSolve = false; v.Powertrain.MotorDragInSolve = false; }
            return v;
        }

        public static void ShiftAxle(AxleDef ax, Vec3 d) { foreach (var p in ax.Points.Values) { p.L = p.L + d; if (!p.Mirror) p.R = p.R + d; } }
        public static void WidenTrack(Vehicle v, double dyMm) { WidenAxle(v.Front, dyMm); WidenAxle(v.Rear, dyMm); }
        public static void WidenAxle(AxleDef ax0, double dyMm)
        {
            var outboard = new[] { "contact", "wheelc", "brg_o", "brg_i", "rotor", "pad", "cal_b", "motor", "mot_b", "uwb_o", "lwb_o", "toe_o" };
            foreach (var ax in new[] { ax0 })
                foreach (var kv in ax.Points)
                {
                    if (!outboard.Contains(kv.Key) && !(kv.Key == "rod_w" && ax.Layout.RodOn == Kinematics.RodMount.Upright)) continue;
                    var p = kv.Value; p.L = p.L + new Vec3(0, dyMm, 0); if (!p.Mirror) p.R = p.R + new Vec3(0, -dyMm, 0);
                }
        }

        static double SkidpadFromEnvelope(Envelope env, double R)
        {
            double lo = 2, hi = 30;
            for (int i = 0; i < 50; i++) { double m = 0.5 * (lo + hi); if (m * m / R < env.L(m)) lo = m; else hi = m; }
            return 2 * Math.PI * R / lo;
        }

        static double QssEnergy(Track path, double[] v, VehicleModel m)
        {
            int n = v.Length; double ds = path.Length / n, e = 0;
            for (int i = 0; i < n; i++)
            {
                double vn = v[(i + 1) % n], a = (vn * vn - v[i] * v[i]) / (2 * ds), vm = 0.5 * (v[i] + vn);
                double F = m.M * a + 0.5 * m.Veh.Aero.Rho * vm * vm * m.CdANom + m.Veh.Tyres.RollingResistance * m.M * Geo.G;
                if (F > 0) e += F * ds / Math.Max(0.5, m.Veh.Powertrain.Efficiency);
            }
            return e / 3.6e6;
        }

        public EventTimes Run(PmCar car, CancellationToken ct = default(CancellationToken))
        {
            var v = MapCar(BaseVehicle, BaseCar, car, Sim, out var sim, Unmapped);
            return Events(v, sim, Autocross, Line, Engine, car.Name, null, ct);
        }

        /// <summary>Competition event times for a full vehicle with the 15-DOF model (tables may be shared when only non-geometric data differ).</summary>
        public static EventTimes Events(Vehicle v, SimSettings sim, Track autocross, Track line, EventEngine engine, string name, VehicleTables tables = null, CancellationToken ct = default(CancellationToken))
        {
            tables = tables ?? VehicleTables.Build(v); var m = new VehicleModel(v, tables, sim);
            var res = new EventTimes { Source = engine == EventEngine.FullTransient ? "15-DOF lap (driver)" : "15-DOF envelope + speed plan" };
            res.Acc = LapSim.Acceleration(m, sim, sim.AccelDistance, ct).time;
            var env = EnvelopeBuilder.Build(m, sim, null, ct);
            double laps = Math.Max(1, sim.EnduranceDistance / Math.Max(1, autocross.Length));
            double vcap = sim.EnduranceSpeedLimit > 0 ? sim.EnduranceSpeedLimit : 0;
            if (engine == EventEngine.FullTransient)
            {
                res.Skid = LapSim.Skidpad(m, sim, sim.SkidpadRadius, 1, ct).time;
                var auto = LapSim.Run(m, autocross, sim, new LapOptions { Envelope = env, Standing = !sim.FlyingLap, Name = name }, null, ct);
                res.Auto = auto.LapTime;
                var end = LapSim.Run(m, autocross, sim, new LapOptions { Envelope = env, SpeedCap = vcap, Name = name + " endurance" }, null, ct);
                res.End = end.LapTime * laps; res.E = (Stats.Finite(end.EnergyKWh) ? end.EnergyKWh : 0) * laps;
            }
            else
            {
                res.Skid = SkidpadFromEnvelope(env, sim.SkidpadRadius);
                var path = line ?? autocross;
                var qa = QssProfile.Speed(path, env, 0, 3, !sim.FlyingLap); res.Auto = QssProfile.LapTime(path, qa);
                var qe = QssProfile.Speed(path, env, vcap); res.End = QssProfile.LapTime(path, qe) * laps; res.E = QssEnergy(path, qe, m) * laps;
            }
            return res;
        }
    }
}
