// EastDynamics - calculations: a snapshot of the car's numbers (mass and balance, rates and frequencies from the
// model's own suspension forces, kinematics, aero and ride heights against speed with the ride-height map iterated to
// equilibrium) that can be compared with a reference snapshot; and the quick straight-line and cornering simulations
// with the 15-DOF model (full-throttle and full-braking runs, the grip-limit state at each speed).
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.Model;

namespace EastLap.Analysis
{
    public sealed class CalcRow
    {
        public string Group = "", Name = "", Unit = "", Help = ""; public double Value = double.NaN; public double[] Curve; public int Decimals = 2;
        public string Key => Group + "|" + Name;
        public double At(double[] speeds, double kmh) => Curve == null ? Value : Interp.Lin(kmh, speeds, Curve);
    }
    public sealed class CalcSnapshot
    {
        public string Label = ""; public double[] Speeds = new double[0]; public List<CalcRow> Rows = new List<CalcRow>(); public List<string> Notes = new List<string>();
        public CalcRow Find(string key) => Rows.FirstOrDefault(r => r.Key == key);
        public double Value(string group, string name) => Rows.FirstOrDefault(r => r.Group == group && r.Name == name)?.Value ?? double.NaN;
    }

    public static class Calculations
    {
        public static readonly string[] Groups = { "Vehicle", "Balance", "Rates", "Ride", "Kinematics", "Aero vs speed", "Ride heights vs speed", "Loads vs speed" };

        /// <summary>The snapshot of the car as modelled (density, grip and power from the conditions when they are on).</summary>
        public static CalcSnapshot Compute(VehicleModel m, string label = "", double[] speedsKmh = null)
        {
            var v = m.Veh; var d = m.D; var s = new CalcSnapshot { Label = label }; double g = Geo.G;
            double topRpm = v.Powertrain.RpmLimit / Math.Max(0.1, v.Powertrain.Ratio) * 2 * Math.PI / 60 * m.Rw[2] * 3.6;
            s.Speeds = speedsKmh ?? Interp.Linspace(0, Math.Ceiling(Math.Max(60, topRpm) / 10) * 10, 13);
            CalcRow Add(string grp, string name, string unit, double val, int dec = 2, string help = "") { var r = new CalcRow { Group = grp, Name = name, Unit = unit, Value = val, Decimals = dec, Help = help }; s.Rows.Add(r); return r; }
            CalcRow Curve(string grp, string name, string unit, Func<double, double> f, int dec = 2, string help = "")
            { var r = new CalcRow { Group = grp, Name = name, Unit = unit, Decimals = dec, Help = help, Curve = s.Speeds.Select(f).ToArray() }; r.Value = r.Curve[0]; s.Rows.Add(r); return r; }

            // ---------------------------------------------------------------- vehicle
            double M = d.TotalMass; var cw = d.StaticCornerN.Select(n => n / g).ToArray();
            Add("Vehicle", "Total mass", "kg", M, 1); Add("Vehicle", "Sprung mass", "kg", d.SprungMass, 1); Add("Vehicle", "Unsprung mass", "kg", d.Unsprung.Sum(), 1);
            Add("Vehicle", "Front weight", "%", 100 * (1 - d.RearWeightFraction), 2);
            Add("Vehicle", "Cross weight (FL + RR)", "%", 100 * (cw[0] + cw[3]) / Math.Max(1e-9, cw.Sum()), 2, "50 % = no diagonal preload.");
            for (int i = 0; i < 4; i++) Add("Vehicle", "Corner weight " + VehicleDerived.CornerNames[i], "kg", cw[i], 1);
            Add("Vehicle", "CG height", "mm", d.CG.Z, 1);
            foreach (var axn in new[] { "front", "rear" }) { double z = Alignment.PickupHeight(v, axn); if (Stats.Finite(z)) Add("Vehicle", (axn == "front" ? "Front" : "Rear") + " lower wishbone pickup height", "mm", z, 1, "Lower wishbone chassis pickups (mean of the two legs) above the ground at the static ride height: a point on the chassis to measure the ride height at."); } Add("Vehicle", "Wheelbase", "mm", d.WheelbaseMm, 1);
            Add("Vehicle", "Front track", "mm", d.FrontTrackMm, 1); Add("Vehicle", "Rear track", "mm", d.RearTrackMm, 1);
            Add("Vehicle", "Yaw inertia", "kg m²", d.TotalIzz, 1);
            double pw = v.Powertrain.PowerLimitKw * (m.Cond?.PowerFactor(0) ?? 1);
            Add("Vehicle", "Power to weight", "kW/kg", pw / Math.Max(1, M), 3);
            Add("Vehicle", "Top speed (motor speed limit)", "km/h", topRpm, 1);
            Add("Vehicle", "Air density", "kg/m³", m.Rho, 3);

            // ---------------------------------------------------------------- rates (from the model's suspension forces)
            var wr = new[] { m.WheelRates(0), m.WheelRates(1) }; double[] kt = { m.Kt[0], m.Kt[2] };
            double[] trk = { d.FrontTrackMm / 1000, d.RearTrackMm / 1000 }; string[] ax = { "front", "rear" }; string[] AX = { "Front", "Rear" };
            var kRide = new double[2]; var kPhi = new double[2]; var kPhiS = new double[2];
            for (int a = 0; a < 2; a++)
            {
                double kw = wr[a].heave, krw = wr[a].roll; kRide[a] = Series(kw, kt[a]);
                kPhiS[a] = krw * trk[a] * trk[a] / 2 * Geo.Deg; kPhi[a] = Series(krw, kt[a]) * trk[a] * trk[a] / 2 * Geo.Deg;
                Add("Rates", AX[a] + " heave wheel rate", "N/mm", kw / 1000, 2, "Per wheel, both wheels moving together (springs, rockers, stops).");
                Add("Rates", AX[a] + " roll wheel rate", "N/mm", krw / 1000, 2, "Per wheel, wheels moving opposite (adds the roll spring / ARB).");
                Add("Rates", AX[a] + " tyre rate", "N/mm", kt[a] / 1000, 1);
                Add("Rates", AX[a] + " ride rate (with tyre)", "N/mm", kRide[a] / 1000, 2);
                Add("Rates", AX[a] + " roll stiffness (suspension)", "N m/deg", kPhiS[a], 1);
                Add("Rates", AX[a] + " roll stiffness (with tyres)", "N m/deg", kPhi[a], 1);
                var rk = m.T.Rockers[a];
                if (rk != null) { try { rk.MotionRatios(0, 0, out var mh, out var mr); Add("Rates", AX[a] + (rk.Corner ? " motion ratio" : " motion ratio heave"), "", mh, 3, "Element travel per wheel travel."); if (!rk.Corner) Add("Rates", AX[a] + " motion ratio roll", "", mr, 3); } catch { } }
            }
            // ---------------------------------------------------------------- ride
            double[] axleLoad = { d.StaticCornerN[0] + d.StaticCornerN[1], d.StaticCornerN[2] + d.StaticCornerN[3] };
            var fRide = new double[2];
            for (int a = 0; a < 2; a++)
            {
                double mus = d.Unsprung[2 * a], msC = Math.Max(1, axleLoad[a] / g / 2 - mus);
                fRide[a] = Math.Sqrt(kRide[a] / msC) / (2 * Math.PI);
                Add("Ride", AX[a] + " ride frequency", "Hz", fRide[a], 2, "Per corner: ride rate with the tyre, sprung corner mass.");
                Add("Ride", AX[a] + " wheel hop frequency", "Hz", Math.Sqrt((wr[a].heave + kt[a]) / Math.Max(0.5, mus)) / (2 * Math.PI), 1);
                Add("Ride", AX[a] + " heave damping ratio", "", wr[a].cHeave / (2 * Math.Sqrt(Math.Max(1, kRide[a]) * msC)), 3, "Low-speed damper slope at the wheel over critical damping.");
                Add("Ride", AX[a] + " roll damping ratio", "", wr[a].cRoll / (2 * Math.Sqrt(Math.Max(1, Series(wr[a].roll, kt[a])) * msC)), 3);
            }
            Add("Ride", "Rear / front frequency", "%", 100 * fRide[1] / Math.Max(1e-9, fRide[0]), 1, "Typically 100-120 % so the rear catches up over a bump.");

            // ---------------------------------------------------------------- kinematics
            var ks = new Dictionary<string, double>[2];
            for (int a = 0; a < 2; a++) { try { ks[a] = m.T.Axles[a].Scalars(m.T.Rockers[a]); } catch { ks[a] = new Dictionary<string, double>(); } }
            void K(int a, string key, string name, string unit, int dec = 1) { if (ks[a].TryGetValue(key, out var val) && Stats.Finite(val)) Add("Kinematics", AX[a] + " " + name, unit, val, dec); }
            for (int a = 0; a < 2; a++)
            {
                K(a, "rc_height_mm", "roll centre height", "mm"); K(a, "static_camber_deg", "static camber", "deg", 2); K(a, "static_toe_deg", "static toe", "deg", 2);
                K(a, "caster_deg", "caster", "deg"); K(a, "kpi_deg", "KPI", "deg"); K(a, "scrub_mm", "scrub radius", "mm"); K(a, "trail_mm", "mechanical trail", "mm");
                K(a, "antidive_pct", "anti-dive", "%"); K(a, "antisquat_pct", "anti-squat", "%"); K(a, "antilift_pct", "anti-lift", "%"); K(a, "ackermann_pct", "Ackermann", "%");
            }

            // ---------------------------------------------------------------- balance
            double rsdF = kPhi[0] / Math.Max(1e-9, kPhi[0] + kPhi[1]);
            Add("Balance", "Roll stiffness distribution front", "%", 100 * rsdF, 1, "Front share of the total roll stiffness (with tyres).");
            Add("Balance", "Front weight", "%", 100 * (1 - d.RearWeightFraction), 1);
            Add("Balance", "Mechanical balance (RSD - front weight)", "%", 100 * (rsdF - (1 - d.RearWeightFraction)), 1, "Positive = more front roll stiffness than front weight (understeer tendency).");
            double hrcF = ks[0].TryGetValue("rc_height_mm", out var rf) ? rf / 1000 : 0.03, hrcR = ks[1].TryGetValue("rc_height_mm", out var rr) ? rr / 1000 : 0.03;
            double xs = (d.XFront - d.SprungCG.X) / Math.Max(1, d.XFront - d.XRear); double hra = hrcF + (hrcR - hrcF) * xs; double hs = d.SprungCG.Z / 1000;
            double ms = d.SprungMass, msF = ms * (1 - xs), msR = ms - msF; double kTot = (kPhi[0] + kPhi[1]) * Geo.Rad; // N m / rad
            double Mel = ms * g * (hs - hra), amp = kTot / Math.Max(1, kTot - Mel); // roll compliance amplification
            double rw = m.Rw[0];
            double dF = (Mel * amp * kPhi[0] / Math.Max(1e-9, kPhi[0] + kPhi[1]) + msF * g * hrcF + (d.Unsprung[0] + d.Unsprung[1]) * g * rw) / trk[0];
            double dR = (Mel * amp * kPhi[1] / Math.Max(1e-9, kPhi[0] + kPhi[1]) + msR * g * hrcR + (d.Unsprung[2] + d.Unsprung[3]) * g * m.Rw[2]) / trk[1];
            Add("Balance", "LLTD front (steady state)", "%", 100 * dF / Math.Max(1e-9, dF + dR), 1, "Elastic (roll stiffness) + geometric (roll centres) + unsprung load transfer.");
            Add("Balance", "Roll gradient", "deg/g", Mel / Math.Max(1, kTot - Mel) * Geo.Rad, 2);
            Curve("Balance", "Brake bias front", "%", k => 100 * (v.Brakes.Bias.Active ? v.Brakes.BiasAt(k / 3.6) : v.Brakes.BiasFront), 1);

            // ---------------------------------------------------------------- aero and ride heights vs speed (map iterated to equilibrium)
            var aero = s.Speeds.Select(k => AeroAt(m, k / 3.6, kRide)).ToArray();
            Func<double, double> At(Func<(AeroCoeffs c, double dF, double dR, double down, double drag), double> f) => k => f(aero[Array.IndexOf(s.Speeds, k)]);
            Curve("Aero vs speed", "Downforce", "N", At(q => q.down), 0); Curve("Aero vs speed", "Drag", "N", At(q => q.drag), 0);
            Curve("Aero vs speed", "ClA", "m²", At(q => q.c.ClA), 3); Curve("Aero vs speed", "CdA", "m²", At(q => q.c.CdA), 3);
            Curve("Aero vs speed", "L/D", "", At(q => q.c.ClA / Math.Max(1e-9, q.c.CdA)), 2); Curve("Aero vs speed", "Aero balance front", "%", At(q => 100 * q.c.FrontShare), 1);
            Curve("Aero vs speed", "Drag power", "kW", k => aero[Array.IndexOf(s.Speeds, k)].drag * k / 3.6 / 1000, 2);
            Curve("Ride heights vs speed", "Front ride height change", "mm", At(q => -q.dF), 2, "Body at the front axle relative to static (- = lower).");
            Curve("Ride heights vs speed", "Rear ride height change", "mm", At(q => -q.dR), 2);
            Curve("Ride heights vs speed", "Rake change (rear - front)", "mm", At(q => q.dF - q.dR), 2);
            Curve("Loads vs speed", "Front axle load", "N", k => axleLoad[0] + aero[Array.IndexOf(s.Speeds, k)].down * aero[Array.IndexOf(s.Speeds, k)].c.FrontShare, 0);
            Curve("Loads vs speed", "Rear axle load", "N", k => axleLoad[1] + aero[Array.IndexOf(s.Speeds, k)].down * (1 - aero[Array.IndexOf(s.Speeds, k)].c.FrontShare), 0);
            Curve("Loads vs speed", "Total load / weight", "", k => (M * g + aero[Array.IndexOf(s.Speeds, k)].down) / (M * g), 3);
            // top speed: wheel power against drag + rolling resistance (0.015), capped at the motor speed limit
            double vTop = 0;
            for (double vv = 5; vv < topRpm / 3.6 + 1; vv += 0.25)
            {
                var q = AeroAt(m, vv, kRide); double p = v.Powertrain.PowerLimitKw * 1000 * v.Powertrain.Efficiency * (m.Cond?.PowerFactor(vv * 3.6) ?? 1);
                if (p < (q.drag + 0.015 * (M * g + q.down)) * vv) break; vTop = vv;
            }
            Add("Vehicle", "Top speed (power vs drag)", "km/h", Math.Min(topRpm, vTop * 3.6), 1, "Wheel power = drag + 1.5 % rolling resistance, capped by the motor speed limit.");
            return s;
        }
        static double Series(double a, double b) => a <= 0 || b <= 0 ? 0 : a * b / (a + b);
        /// <summary>Aero at a speed with the ride heights settled under the aero load (axle ride rates with tyres).</summary>
        static (AeroCoeffs c, double dF, double dR, double down, double drag) AeroAt(VehicleModel m, double vms, double[] kRide)
        {
            var a = m.Veh.Aero; double fb = 1 - m.D.AeroRearFraction; double dF = 0, dR = 0; AeroCoeffs c = a.Nominal(fb);
            double q = 0.5 * m.Rho * vms * vms;
            for (int it = 0; it < 25; it++)
            {
                c = m.AeroLive ? a.At(a.RefFrontRH - dF, a.RefRearRH - dR, 0, fb, vms) : m.AeroNominal;
                double down = q * c.ClA, nF = 1000 * down * c.FrontShare / Math.Max(1, 2 * kRide[0]), nR = 1000 * down * (1 - c.FrontShare) / Math.Max(1, 2 * kRide[1]);
                if (Math.Abs(nF - dF) < 1e-4 && Math.Abs(nR - dR) < 1e-4) { dF = nF; dR = nR; break; }
                dF = 0.5 * (dF + nF); dR = 0.5 * (dR + nR);
            }
            return (c, dF, dR, q * c.ClA, q * c.CdA);
        }

        // ================================================================ quick simulations
        public sealed class StraightLineResult
        {
            public SimResult Accel, Brake; public double T0To100 = double.NaN, T75m = double.NaN, VTopKmh = double.NaN, Brake100To0M = double.NaN, BrakeTopTo0M = double.NaN, VBrakeFromKmh;
            public double[] AccelV, AccelG, BrakeV, BrakeG; public List<string> Notes = new List<string>();
        }
        /// <summary>Full throttle from rest to the top speed and full braking from vFromKmh, with the 15-DOF model (yaw held straight).</summary>
        public static StraightLineResult StraightLine(VehicleModel m, SimSettings s, double vFromKmh, Action<string, double> progress = null, CancellationToken ct = default(CancellationToken))
        {
            var r = new StraightLineResult { VBrakeFromKmh = vFromKmh }; double dt = Math.Max(s.TimeStep, 0.0005);
            double steerSign = Math.Sign(m.RackFor(0.01) - m.RackFor(0));
            progress?.Invoke("Full throttle", 0.05);
            var sim = new Simulator(m, dt); var x = m.InitialState(0.5); var c = new Controls { Throttle = 1 }; var rec = new Recorder(); double t = 0, dist = 0, axF = 0;
            var av = new List<double>(); var ag = new List<double>(); int k = 0;
            while (t < 40 && !ct.IsCancellationRequested)
            {
                c.Rack = -steerSign * 2.0 * x[S.R] * Geo.Rad; sim.Step(x, c); t += dt; dist += x[S.U] * dt; k++;
                if (double.IsNaN(r.T0To100) && x[S.U] * 3.6 >= 100) r.T0To100 = t;
                if (double.IsNaN(r.T75m) && dist >= 75) r.T75m = t;
                if (k % 10 == 0) { var o = sim.Outputs(x, c); axF = axF == 0 ? o.Ax : 0.85 * axF + 0.15 * o.Ax; if (t > 0.3) { av.Add(x[S.U] * 3.6); ag.Add(axF / Geo.G); } if (k % 20 == 0) Simulator.Record(rec, t, x, c, o, m); if (t > 3 && axF < 0.05 * Geo.G) break; }
            }
            r.Accel = rec.ToResult("Straight line: full throttle"); r.VTopKmh = av.Count > 0 ? av.Max() : double.NaN; r.AccelV = av.ToArray(); r.AccelG = ag.ToArray();
            progress?.Invoke("Full braking", 0.55);
            double v0 = vFromKmh / 3.6; sim = new Simulator(m, dt); x = m.InitialState(v0); c = new Controls { Throttle = 0.3 };
            for (int i = 0; i < (int)(0.3 / dt); i++) { c.Rack = -steerSign * 2.0 * x[S.R] * Geo.Rad; sim.Step(x, c); }
            c.Throttle = 0; c.Brake = 1; rec = new Recorder(); t = 0; dist = 0; k = 0; double bF = 0; var bv = new List<double>(); var bg = new List<double>(); double vStart = x[S.U];
            double d100 = vStart * 3.6 <= 100 && vStart * 3.6 >= 95 ? 0 : double.NaN; // starting at (about) 100 km/h counts from the start
            while (x[S.U] > 0.5 && t < 20 && !ct.IsCancellationRequested)
            {
                c.Rack = -steerSign * 2.0 * x[S.R] * Geo.Rad; sim.Step(x, c); t += dt; dist += x[S.U] * dt; k++;
                if (double.IsNaN(d100) && x[S.U] * 3.6 <= 100 && vStart * 3.6 >= 99.5) d100 = dist;
                if (k % 10 == 0) { var o = sim.Outputs(x, c); bF = bF == 0 ? -o.Ax : 0.85 * bF + 0.15 * (-o.Ax); if (t > 0.15) { bv.Add(x[S.U] * 3.6); bg.Add(bF / Geo.G); } if (k % 20 == 0) Simulator.Record(rec, t, x, c, o, m); }
            }
            r.Brake = rec.ToResult("Straight line: full braking"); r.BrakeV = bv.ToArray(); r.BrakeG = bg.ToArray(); r.BrakeTopTo0M = dist;
            if (Stats.Finite(d100)) r.Brake100To0M = dist - d100;
            if (double.IsNaN(r.T0To100)) r.Notes.Add("The car does not reach 100 km/h.");
            return r;
        }

        public sealed class CornerPoint { public double Kmh, AyG, RollDeg, BodySlipDeg, SteerDeg, Lltd, UndersteerDeg, RadiusM; }
        /// <summary>Grip-limit state at each speed: a slow steer ramp at constant speed (15-DOF), read at the peak lateral acceleration.</summary>
        public static List<CornerPoint> Cornering(VehicleModel m, SimSettings s, double[] speedsKmh, Action<string, double> progress = null, CancellationToken ct = default(CancellationToken))
        {
            var pts = new CornerPoint[speedsKmh.Length]; int done = 0; double dt = Math.Max(s.TimeStep, 0.0005);
            Parallel.For(0, speedsKmh.Length, new ParallelOptions { CancellationToken = ct, MaxDegreeOfParallelism = Environment.ProcessorCount }, i =>
            {
                double ay = EnvelopeBuilder.RampSteer(m, speedsKmh[i] / 3.6, dt, out var run, ct);
                var p = new CornerPoint { Kmh = speedsKmh[i], AyG = Stats.Finite(ay) ? ay / Geo.G : double.NaN };
                if (run != null && run["ay"] != null && run.Length > 0 && Stats.Finite(p.AyG))
                {
                    // the recorded state closest to the steady peak (the run records every 0.1 s)
                    var a = run["ay"]; int best = 0; double bd = double.MaxValue;
                    for (int j = 0; j < a.Length; j++) { double dd = Math.Abs(Math.Abs(a[j]) - p.AyG); if (dd < bd) { bd = dd; best = j; } }
                    double Get(string ch) { var c = run[ch]; return c != null && best < c.Length ? c[best] : double.NaN; }
                    p.RollDeg = Math.Abs(Get("roll")); p.BodySlipDeg = Math.Abs(Get("body_slip")); p.SteerDeg = Math.Abs(Get("steering_wheel")); p.Lltd = Get("lltd_front"); p.UndersteerDeg = Get("understeer_angle");
                }
                double vms = speedsKmh[i] / 3.6; p.RadiusM = p.AyG > 0.01 ? vms * vms / (p.AyG * Geo.G) : double.NaN;
                pts[i] = p; progress?.Invoke($"{speedsKmh[i]:F0} km/h", Interlocked.Increment(ref done) / (double)speedsKmh.Length);
            });
            return pts.ToList();
        }
    }
}
