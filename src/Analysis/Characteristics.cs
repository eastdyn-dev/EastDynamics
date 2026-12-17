// EastDynamics - the car's key characteristics (for the overview) and the rule / design checks.
// Ride rates and frequencies come from the linearised 15-DOF ride model (wheel DOFs condensed out, so tyre compliance is
// included); roll gradient and LLTD from a settled 15-DOF steady corner at ~0.6 g; the rest from the vehicle data.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.Model;

namespace EastLap.Analysis
{
    public sealed class CarCharacteristics
    {
        public double MassKg, SprungKg, UnsprungKg, FrontWeight, CgHeightMm, WheelbaseMm, FrontTrackMm, RearTrackMm, YawInertia;
        public AeroCoeffs Aero; public string AeroText = ""; public bool AeroMap; public double AeroFrontRH, AeroRearRH;
        public double FrontRideHz = double.NaN, RearRideHz = double.NaN, FrontRideRate = double.NaN, RearRideRate = double.NaN;
        public double HeaveHz = double.NaN, PitchHz = double.NaN, RollHz = double.NaN, HeaveZeta = double.NaN, PitchZeta = double.NaN, RollZeta = double.NaN, FrontHopZeta = double.NaN, RearHopZeta = double.NaN;
        public double RollStiffness = double.NaN, RollGradient = double.NaN, Lltd = double.NaN, AyAtCheck = double.NaN;
        public double PowerKw, Ratio, TopSpeedKmh, PackKwh, BrakeBiasFront, IdealBiasFront, GripScale;
        public string FrontTir = "", RearTir = "";
        public List<string> Issues = new List<string>();

        public static CarCharacteristics Compute(Vehicle v, SimSettings sim, CancellationToken ct = default(CancellationToken))
        {
            var c = new CarCharacteristics(); var d = VehicleDerived.Compute(v); c.Issues.AddRange(d.Issues);
            c.MassKg = d.TotalMass; c.SprungKg = d.SprungMass; c.UnsprungKg = d.Unsprung.Sum(); c.FrontWeight = 1 - d.RearWeightFraction; c.CgHeightMm = d.CG.Z;
            c.WheelbaseMm = d.WheelbaseMm; c.FrontTrackMm = d.FrontTrackMm; c.RearTrackMm = d.RearTrackMm; c.YawInertia = d.TotalIzz;
            double copRear = d.WheelbaseMm > 0 ? (d.XFront - v.CoP.X) / d.WheelbaseMm : 0.5;
            c.Aero = v.Aero.Nominal(1 - copRear); c.AeroText = v.Aero.Describe(); c.AeroMap = v.Aero.Live; c.AeroFrontRH = v.Aero.RefFrontRH; c.AeroRearRH = v.Aero.RefRearRH;
            var pt = v.Powertrain; c.PowerKw = pt.PowerLimitKw; c.Ratio = pt.Ratio; c.PackKwh = pt.PackEnergyKwh(); c.BrakeBiasFront = v.Brakes.BiasFront; c.GripScale = v.Tyres.GripScale;
            c.FrontTir = string.IsNullOrEmpty(v.Tyres.FrontTirName) ? "(no .tir loaded)" : v.Tyres.FrontTirName; c.RearTir = string.IsNullOrEmpty(v.Tyres.RearTirName) ? "(no .tir loaded)" : v.Tyres.RearTirName;
            // ideal front brake share at 1.5 g: static front share plus the load transfer h/L * decel
            c.IdealBiasFront = Stats.Clamp(c.FrontWeight + 1.5 * c.CgHeightMm / Math.Max(1, c.WheelbaseMm), 0, 1);
            if (c.Issues.Count > 0) return c;
            try
            {
                var tables = VehicleTables.Build(v); var m = new VehicleModel(v, tables, sim);
                c.TopSpeedKmh = pt.RpmLimit / Math.Max(0.1, pt.Ratio) * 2 * Math.PI / 60 * m.Rw[2] * 3.6;
                ct.ThrowIfCancellationRequested();
                var lm = RideAnalysis.Linearise(m, 15);
                // body stiffness with the wheel DOFs condensed out (series tyre), then axle ride rates
                var K = new double[7, 7]; double[] M = { lm.Ms, lm.Ixx, lm.Iyy, lm.Mw[0], lm.Mw[1], lm.Mw[2], lm.Mw[3] };
                for (int i = 0; i < 7; i++) for (int j = 0; j < 7; j++) K[i, j] = -M[i] * lm.A[7 + i, j];
                var Kb = Condense(K);
                if (Kb != null)
                {
                    double xf = m.XFront, xr = m.XRear; // z_axle = Z - x * theta
                    // q = [Z, theta] from [zF, zR]
                    double det = -xr + xf; var Ti = new double[2, 2] { { -xr / det, xf / det }, { -1 / det, 1 / det } };
                    var K2 = new double[2, 2] { { Kb[0, 0], Kb[0, 2] }, { Kb[2, 0], Kb[2, 2] } };
                    var Kz = new double[2, 2];
                    for (int a = 0; a < 2; a++) for (int b = 0; b < 2; b++) { double s = 0; for (int i = 0; i < 2; i++) for (int j = 0; j < 2; j++) s += Ti[i, a] * K2[i, j] * Ti[j, b]; Kz[a, b] = s; }
                    double msF = lm.Ms * (-xr) / (xf - xr), msR = lm.Ms - msF;
                    c.FrontRideRate = Kz[0, 0] / 1000; c.RearRideRate = Kz[1, 1] / 1000; // axle N/mm
                    c.FrontRideHz = Math.Sqrt(Math.Max(0, Kz[0, 0]) / msF) / (2 * Math.PI); c.RearRideHz = Math.Sqrt(Math.Max(0, Kz[1, 1]) / msR) / (2 * Math.PI);
                    c.RollStiffness = Kb[1, 1] * Geo.Deg; // N m / deg
                }
                var modes = RideAnalysis.Modes(lm);
                var h = RideAnalysis.ModeOf(modes, "Heave"); var p = RideAnalysis.ModeOf(modes, "Pitch"); var r = RideAnalysis.ModeOf(modes, "Roll");
                var fh = modes.FirstOrDefault(q => q.Name.StartsWith("Front wheel")); var rh = modes.FirstOrDefault(q => q.Name.StartsWith("Rear wheel"));
                if (h != null) { c.HeaveHz = h.FreqHz; c.HeaveZeta = h.Zeta; }
                if (p != null) { c.PitchHz = p.FreqHz; c.PitchZeta = p.Zeta; }
                if (r != null) { c.RollHz = r.FreqHz; c.RollZeta = r.Zeta; }
                if (fh != null) c.FrontHopZeta = fh.Zeta; if (rh != null) c.RearHopZeta = rh.Zeta;
                ct.ThrowIfCancellationRequested();
                // steady corner near 0.6 g for roll gradient and LLTD (rack scaled from a first guess)
                var st = new MmmSettings { SettleTime = 1.2, Dt = 0.001 };
                double rack = 4; MmmPoint pt1 = Mmm.Point(m, 15, 0, rack, st);
                if (Stats.Finite(pt1.Ay) && Math.Abs(pt1.Ay) > 0.05) { rack = Stats.Clamp(rack * 0.6 / Math.Abs(pt1.Ay), 0.5, 20); pt1 = Mmm.Point(m, 15, 0, rack, st); }
                if (Stats.Finite(pt1.Ay) && Math.Abs(pt1.Ay) > 0.1) { c.RollGradient = Math.Abs(pt1.RollDeg / pt1.Ay); c.Lltd = pt1.Lltd; c.AyAtCheck = Math.Abs(pt1.Ay); }
            }
            catch (OperationCanceledException) { throw; }
            catch (Exception ex) { c.Issues.Add("Characteristics: " + ex.Message); }
            return c;
        }

        static double[,] Condense(double[,] K)
        {
            // Kb = Kbb - Kbw Kww^-1 Kwb (3 body, 4 wheel DOFs)
            var Kww = new double[4, 4]; for (int i = 0; i < 4; i++) for (int j = 0; j < 4; j++) Kww[i, j] = K[3 + i, 3 + j];
            var X = new double[4, 3];
            for (int col = 0; col < 3; col++)
            {
                var b = new double[4]; for (int i = 0; i < 4; i++) b[i] = K[3 + i, col];
                var x = Lin.Solve(Kww, b); if (x == null) return null; for (int i = 0; i < 4; i++) X[i, col] = x[i];
            }
            var Kb = new double[3, 3];
            for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) { double s = K[i, j]; for (int k = 0; k < 4; k++) s -= K[i, 3 + k] * X[k, j]; Kb[i, j] = s; }
            return Kb;
        }
    }

    public enum CheckLevel { Ok, Info, Warn, Fail }

    public sealed class DesignCheck
    {
        public CheckLevel Level; public string Area = "", Title = "", Detail = "", Page = "";
    }

    public static class DesignChecks
    {
        /// <param name="lapEnergyKwh">energy per lap of the last lap (NaN if none), lapLengthM its track length, lapMaxKmh its top speed.</param>
        public static List<DesignCheck> Run(Vehicle v, SimSettings sim, CarCharacteristics c, double lapEnergyKwh, double lapLengthM, double lapMaxKmh)
        {
            var l = new List<DesignCheck>();
            void A(CheckLevel lv, string area, string title, string detail, string page) => l.Add(new DesignCheck { Level = lv, Area = area, Title = title, Detail = detail, Page = page });
            foreach (var i in c.Issues) A(CheckLevel.Fail, "Vehicle", "Vehicle data", i, "hardpoints");
            // rules
            A(c.WheelbaseMm >= 1525 ? CheckLevel.Ok : CheckLevel.Fail, "Rules", $"Wheelbase {c.WheelbaseMm:F0} mm", "FSAE requires a wheelbase of at least 1525 mm.", "hardpoints");
            double small = Math.Min(c.FrontTrackMm, c.RearTrackMm), big = Math.Max(c.FrontTrackMm, c.RearTrackMm);
            A(small >= 0.75 * big ? CheckLevel.Ok : CheckLevel.Fail, "Rules", $"Track ratio {100 * small / Math.Max(1, big):F0} %", "The smaller track must be at least 75 % of the larger track.", "hardpoints");
            A(c.PowerKw <= 80.0001 ? CheckLevel.Ok : CheckLevel.Fail, "Rules", $"Power limit {c.PowerKw:F0} kW", "EV tractive power is limited to 80 kW at the accumulator.", "powertrain");
            // mass and CG
            A(c.CgHeightMm <= 300 ? CheckLevel.Ok : CheckLevel.Warn, "Mass", $"CG height {c.CgHeightMm:F0} mm", c.CgHeightMm <= 300 ? "At or below 300 mm (FSAE cars are typically 240-300 mm)." : "High for an FSAE car (typically 240-300 mm): more load transfer and roll.", "masses");
            // aero
            if (c.Aero.ClA > 0.05)
            {
                double fb = c.Aero.FrontShare;
                A(fb >= 0.2 && fb <= 0.8 ? CheckLevel.Ok : CheckLevel.Warn, "Aero", $"Aero balance {100 * fb:F0} % front", fb >= 0.2 && fb <= 0.8 ? "Inside the usual 20-80 % window." : "Outside 20-80 % front: check the CFD balance / centre of pressure.", "aero");
                double diff = fb - c.FrontWeight;
                A(Math.Abs(diff) <= 0.08 ? CheckLevel.Ok : CheckLevel.Warn, "Aero", $"Balance vs weight {100 * diff:+0;-0} %", Math.Abs(diff) <= 0.08 ? "Aero balance is close to the static weight distribution, so handling balance stays similar with speed." :
                    diff < 0 ? "Aero is more rearward than the weight: the car gains understeer as speed rises." : "Aero is more forward than the weight: the car gains oversteer as speed rises.", "aero");
            }
            if (c.Aero.CdA < 0.15 || c.Aero.CdA > 2.5) A(CheckLevel.Warn, "Aero", $"CdA {c.Aero.CdA:F2} m²", "Outside 0.15-2.5 m²: check the aero package.", "aero");
            var pkg = v.Aero.Package;
            if (pkg != null && pkg.Active.Count() == 1) A(CheckLevel.Info, "Aero", "Single CFD case", "The package has one case, so ride-height and pitch sensitivity are not modelled. Import cases at other ride heights for a map.", "aero");
            if (pkg == null) A(CheckLevel.Info, "Aero", "No aero package", "Fixed coefficients are used. Upload AeroSim PDFs on the Aero page to build packages.", "aero");
            // ride
            if (Stats.Finite(c.FrontRideHz))
            {
                bool okF = c.FrontRideHz >= 2.5 && c.FrontRideHz <= 6, okR = c.RearRideHz >= 2.5 && c.RearRideHz <= 6;
                A(okF && okR ? CheckLevel.Ok : CheckLevel.Warn, "Ride", $"Ride frequency F {c.FrontRideHz:F2} / R {c.RearRideHz:F2} Hz", okF && okR ? "Inside the usual 2.5-6 Hz for an FSAE car (aero cars sit at the high end)." : "Outside 2.5-6 Hz: check the spring rates and motion ratios.", "springs");
                double ratio = c.RearRideHz / Math.Max(0.1, c.FrontRideHz);
                A(CheckLevel.Info, "Ride", $"Rear / front frequency {ratio:F2}", ratio >= 1.0 && ratio <= 1.25 ? "Rear slightly stiffer than front: flat ride over bumps (Milliken)." : ratio < 1 ? "Rear softer than front: the car pitches over bumps; fine if chosen for aero platform control." : "Rear much stiffer than front.", "springs");
            }
            if (Stats.Finite(c.HeaveZeta))
                A(c.HeaveZeta >= 0.45 && c.HeaveZeta <= 0.9 ? CheckLevel.Ok : CheckLevel.Warn, "Damping", $"Heave damping ratio {c.HeaveZeta:F2}", c.HeaveZeta >= 0.45 && c.HeaveZeta <= 0.9 ? "Body control is in the usual 0.5-0.8 band." : c.HeaveZeta < 0.45 ? "Under-damped body: set damper targets on the Ride and damping page." : "Heavily damped body: grip over bumps may suffer.", "ride");
            if (Stats.Finite(c.PitchZeta))
                A(c.PitchZeta >= 0.45 && c.PitchZeta <= 0.9 ? CheckLevel.Ok : CheckLevel.Warn, "Damping", $"Pitch damping ratio {c.PitchZeta:F2}", "Target 0.5-0.8 for platform control (aero) without harshness.", "ride");
            if (Stats.Finite(c.RollGradient))
                A(c.RollGradient >= 0.3 && c.RollGradient <= 1.5 ? CheckLevel.Ok : CheckLevel.Warn, "Handling", $"Roll gradient {c.RollGradient:F2} deg/g", c.RollGradient >= 0.3 && c.RollGradient <= 1.5 ? "Typical FSAE range 0.3-1.5 deg/g." : "Outside 0.3-1.5 deg/g: check roll stiffness (springs, ARB).", "springs");
            if (Stats.Finite(c.Lltd))
            {
                double d = c.Lltd - c.FrontWeight;
                A(d >= -0.05 && d <= 0.15 ? CheckLevel.Ok : CheckLevel.Warn, "Handling", $"LLTD front {100 * c.Lltd:F0} % (weight {100 * c.FrontWeight:F0} %)",
                    d < -0.05 ? "Front LLTD well below the front weight: oversteer tendency. Stiffen the front roll or soften the rear." : d > 0.15 ? "Front LLTD far above the front weight: strong understeer. Soften the front roll or stiffen the rear." : "Front LLTD about 0-15 % above the front weight (the classic 'magic number' region).", "ymd");
            }
            // brakes
            A(Math.Abs(c.BrakeBiasFront - c.IdealBiasFront) <= 0.08 ? CheckLevel.Ok : CheckLevel.Warn, "Brakes", $"Brake bias {100 * c.BrakeBiasFront:F0} % front", $"Ideal at 1.5 g braking is about {100 * c.IdealBiasFront:F0} % front from the CG height and weight distribution.", "brakes");
            // powertrain and energy
            if (c.TopSpeedKmh > 0)
            {
                bool lim = Stats.Finite(lapMaxKmh) && lapMaxKmh > 0.97 * c.TopSpeedKmh;
                A(lim ? CheckLevel.Warn : CheckLevel.Ok, "Powertrain", $"Top speed {c.TopSpeedKmh:F0} km/h", lim ? $"The lap reaches {lapMaxKmh:F0} km/h - at the motor speed limit. A shorter ratio than {c.Ratio:F2} costs top speed but check acceleration." : "Motor speed limit is above the lap's top speed.", "powertrain");
            }
            if (Stats.Finite(lapEnergyKwh) && lapLengthM > 0)
            {
                double end = lapEnergyKwh * sim.EnduranceDistance / lapLengthM, frac = end / Math.Max(0.01, c.PackKwh);
                A(frac <= 0.85 ? CheckLevel.Ok : frac <= 1 ? CheckLevel.Warn : CheckLevel.Fail, "Energy", $"Endurance energy {end:F1} kWh ({100 * frac:F0} % of pack)",
                    frac <= 0.85 ? $"Pack {c.PackKwh:F1} kWh covers {sim.EnduranceDistance / 1000:F0} km at this lap's consumption with margin." : frac <= 1 ? "Little margin: set an endurance speed limit or more regen." : "Not enough energy to run endurance at this lap's flat-out pace: set an endurance speed or power limit (Points estimator / simulation settings).", "points");
            }
            return l.OrderByDescending(x => x.Level).ToList();
        }
    }
}
