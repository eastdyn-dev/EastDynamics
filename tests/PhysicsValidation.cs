// EastDynamics physics validation (public): the 15-DOF model checked against physics that can be worked out by hand, on the
// made-up example car of PhysicsCar.cs, so anyone can run it without a team's car data.
//   energy      - with the tyres' grip and every damper off, the car's vertical motion keeps its energy; with them on it only
//                 loses energy; a coast-down follows the drag and rolling resistance equation; every joule of an
//                 acceleration run is accounted for, and the battery gives at least what reaches the wheels.
//   skidpad     - steady cornering against hand calculations: lateral load transfer, its front / rear split, body roll,
//                 slip angles, the understeer gradient (bicycle model) and the skidpad limit speed (friction and downforce).
//   engines     - the C++ core against the C# reference: derivatives and outputs at random states, and a whole run.
//   lap         - a lap of the built-in track with the path-following driver: the same car twice gives the same time, cars a
//                 few hundred grams apart give lap times a few hundredths apart, and the lap is close to its quasi-steady plan.
// Usage: EastLapTests physics [energy|skidpad|lap|engines]  (no argument: all four). Each line prints the hand value, the model's
// value and the tolerance; docs/VALIDATION.md explains the hand calculations.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.Model;
using EastLap.Native;

public static class PhysicsValidation
{
    static int fails;
    static void Ok(bool c, string what) { Console.WriteLine((c ? "  ok   " : "  FAIL ") + what); if (!c) fails++; }
    /// <summary>A check of a model value against a hand value with a relative tolerance.</summary>
    static void Near(string what, double hand, double model, double relTol, string unit = "", string fmt = "G4")
    {
        double err = Math.Abs(model - hand) / Math.Max(1e-12, Math.Abs(hand));
        Ok(err <= relTol && !double.IsNaN(model), $"{what}: hand {hand.ToString(fmt)}{unit}, model {model.ToString(fmt)}{unit} ({100 * err:F2} %, limit {100 * relTol:G3} %)");
    }

    public static int Run(string[] args)
    {
        fails = 0; string only = args.Length > 1 ? args[1] : "";
        var sw = Stopwatch.StartNew();
        Console.WriteLine("Engine: " + NativeCore.Describe());
        if (only == "" || only == "energy")
        {
            Console.WriteLine("Energy: free vibration with no grip and no damping keeps its energy"); Conservation();
            Console.WriteLine("Energy: with the dampers and tyres the car only loses energy"); Passivity();
            Console.WriteLine("Energy: coast-down against drag and rolling resistance"); CoastDown();
            Console.WriteLine("Energy: acceleration, battery to wheels to speed"); Acceleration();
        }
        if (only == "" || only == "skidpad")
        {
            Console.WriteLine("Skidpad: steady cornering against hand calculations"); SteadyCornering();
            Console.WriteLine("Skidpad: the limit speed on the skidpad"); SkidpadLimit();
        }
        if (only == "" || only == "lap")
        {
            Console.WriteLine("Lap: nearly identical cars give nearly identical lap times"); Repeatability();
        }
        if (only == "" || only == "engines")
        {
            Console.WriteLine("Engines: the C++ core against the C# reference"); Engines();
        }
        Console.WriteLine(fails == 0 ? $"PHYSICS VALIDATION PASS ({sw.Elapsed.TotalSeconds:F0} s)" : $"PHYSICS VALIDATION: {fails} FAILED");
        return fails == 0 ? 0 : 1;
    }

    static VehicleModel Model(Vehicle v, SimSettings s = null) => new VehicleModel(v, VehicleTables.Build(v), s ?? PhysicsCar.Sim());

    // ------------------------------------------------------------------ energy
    /// <summary>Mechanical energy of the car's vertical motion relative to the static pose (J): heave, roll and pitch of the sprung
    /// mass, the wheels' vertical motion, gravity, the springs (wheel rates with their static preload), the anti-roll bars and
    /// the tyres' vertical springs. Valid for the direct wheel-rate layout (no rockers) within the bump and droop stops.</summary>
    static double VerticalEnergy(VehicleModel m, double[] x)
    {
        var v = m.Veh; double g = Geo.G;
        double ke = 0.5 * m.Ms * x[S.W] * x[S.W] + 0.5 * m.Ixx * x[S.P] * x[S.P] + 0.5 * m.Iyy * x[S.Q] * x[S.Q];
        double pe = m.Ms * g * x[S.Z];
        var s = new double[4];
        for (int i = 0; i < 4; i++)
        {
            double zb = x[S.Z] - m.Xc[i] * Math.Sin(x[S.Theta]) + m.Yc[i] * Math.Sin(x[S.Phi]);
            s[i] = x[S.ZW + i] - zb;
            var sp = v.Springs(i < 2 ? "front" : "rear");
            double fz0s = m.Fz0[i] - m.Mw[i] * g;
            ke += 0.5 * m.Mw[i] * x[S.ZWd + i] * x[S.ZWd + i];
            pe += m.Mw[i] * g * x[S.ZW + i] + fz0s * s[i] + 0.5 * sp.CornerK * 1000 * s[i] * s[i];
            double comp = Math.Max(0, m.Delta0[i] - x[S.ZW + i]); pe += 0.5 * m.Kt[i] * comp * comp - 0.5 * m.Kt[i] * m.Delta0[i] * m.Delta0[i];
        }
        for (int a = 0; a < 2; a++) { double d = s[2 * a] - s[2 * a + 1]; pe += 0.25 * v.Springs(a == 0 ? "front" : "rear").ArbWheelRate * 1000 * d * d; }
        return ke + pe;
    }

    /// <summary>The car at rest, dropped from a raised, rolled and pitched pose.</summary>
    static double[] Dropped(VehicleModel m)
    {
        var x = m.InitialState(0); x[S.Z] = 0.015; x[S.Phi] = 1.0 * Geo.Deg; x[S.Theta] = -0.5 * Geo.Deg; x[S.ZW + 0] = 0.004; return x;
    }

    static void Conservation()
    {
        // no horizontal tyre forces (grip scale 0), no dampers, no tyre damping: what is left is a conservative spring-mass system
        var v = PhysicsCar.Car(); v.Tyres.GripScale = 0;
        foreach (var e in new[] { v.Tyres.FrontEdits, v.Tyres.RearEdits }) e["Y:VERTICAL_DAMPING"] = 0;
        foreach (var sp in new[] { v.FrontSprings, v.RearSprings }) sp.CornerDamper = new DamperCurve { LowSpeedBump = 0, HighSpeedBump = 0, LowSpeedRebound = 0, HighSpeedRebound = 0 };
        var m = Model(v); var sim = new Simulator(m, 0.0005); var x = Dropped(m);
        double e0 = VerticalEnergy(m, x), worst = 0, eMin = e0, eMax = e0; var c = new Controls();
        Ok(VerticalEnergy(m, m.InitialState(0)) == 0, "the static pose has zero energy (the energy is measured from it)");
        for (int k = 0; k < 6000; k++)
        {
            sim.Step(x, c); double e = VerticalEnergy(m, x);
            worst = Math.Max(worst, Math.Abs(e - e0)); eMin = Math.Min(eMin, e); eMax = Math.Max(eMax, e);
        }
        Ok(worst / e0 < 0.005, $"over 3 s the energy stays at {e0:F2} J to within {100 * worst / e0:F3} % (limit 0.5 %; range {eMin:F2} to {eMax:F2} J)");
        double ke = 0.5 * m.Ms * x[S.W] * x[S.W] + 0.5 * m.Ixx * x[S.P] * x[S.P] + 0.5 * m.Iyy * x[S.Q] * x[S.Q];
        Ok(ke > 0.01 * e0 || Math.Abs(x[S.Z]) > 1e-4, "and the car is still moving at the end (it was not damped away)");
    }

    static void Passivity()
    {
        var m = Model(PhysicsCar.Car()); var sim = new Simulator(m, 0.0005); var x = Dropped(m);
        double e0 = VerticalEnergy(m, x), eMax = 0, e1 = 0; var c = new Controls();
        for (int k = 0; k < 4000; k++) { sim.Step(x, c); double e = VerticalEnergy(m, x); eMax = Math.Max(eMax, e); if (k == 1999) e1 = e; }
        double e2 = VerticalEnergy(m, x);
        Ok(eMax <= e0 * 1.0001, $"the energy never rises above where it started ({e0:F2} J; highest {eMax:F2} J)");
        Ok(e1 < 0.05 * e0 && e2 <= e1 + 1e-6 * e0, $"and is nearly all gone after 1 s ({100 * e1 / e0:F2} % left) and 2 s ({100 * e2 / e0:F3} %)");
    }

    /// <summary>Runs fixed controls on the straight, integrating the energy flows from the model's outputs (trapezoidal rule):
    /// power into the wheels from the drive, and the losses to drag, rolling resistance and tyre slip.</summary>
    sealed class Flows { public double WheelIn, Drag, Rolling, Slip, MaxWheelPower; public double KE(VehicleModel m, double[] x) { double k = 0.5 * m.M * (x[S.U] * x[S.U] + x[S.V] * x[S.V]); for (int i = 0; i < 4; i++) k += 0.5 * m.Iw[i] * x[S.Om + i] * x[S.Om + i]; return k; } }
    static Flows Straight(VehicleModel m, double[] x, Controls c, double seconds, double dt = 0.001)
    {
        var sim = new Simulator(m, dt); var f = new Flows(); int n = (int)Math.Round(seconds / dt);
        double[] P(double[] xs) // drive in, drag, rolling resistance, slip loss (W)
        {
            var o = sim.Outputs(xs, c); double win = 0, rr = 0, slip = 0;
            for (int i = 0; i < 4; i++)
            {
                double om = xs[S.Om + i], re = m.Rw[i] - (o.Fz[i] - m.Fz0[i]) / m.Kt[i];
                win += o.DriveT[i] * om;
                rr += m.Veh.Tyres.RollingResistance * o.Fz[i] * re * Math.Abs(om);
                slip += o.Fx[i] * (re * om - xs[S.U]);
            }
            f.MaxWheelPower = Math.Max(f.MaxWheelPower, win);
            return new[] { win, o.Drag * xs[S.U], rr, slip };
        }
        var p0 = P(x);
        for (int k = 0; k < n; k++)
        {
            sim.Step(x, c); var p1 = P(x);
            f.WheelIn += 0.5 * dt * (p0[0] + p1[0]); f.Drag += 0.5 * dt * (p0[1] + p1[1]); f.Rolling += 0.5 * dt * (p0[2] + p1[2]); f.Slip += 0.5 * dt * (p0[3] + p1[3]);
            p0 = p1;
        }
        return f;
    }

    static void CoastDown()
    {
        var m = Model(PhysicsCar.Car()); var v = m.Veh; double u0 = 25, T = 8;
        // hand: (M + sum Iw / R^2) du/dt = -(rho/2 CdA u^2 + Crr (M g + rho/2 ClA u^2)), integrated with small steps
        double mEff = m.M + Enumerable.Range(0, 4).Sum(i => m.Iw[i] / (m.Rw[i] * m.Rw[i])), crr = v.Tyres.RollingResistance, q = 0.5 * v.Aero.Rho;
        double uh = u0, h = 1e-4; for (int k = 0; k < (int)(T / h); k++) uh -= h * (q * v.Aero.CdA * uh * uh + crr * (m.M * Geo.G + q * v.Aero.ClA * uh * uh)) / mEff;
        var x = m.InitialState(u0); var sim0 = new Simulator(m, 0.001);
        for (int k = 0; k < 500; k++) sim0.Step(x, new Controls()); // settle the ride height and wheel slip (0.5 s)
        double ua = x[S.U]; uh = ua; for (int k = 0; k < (int)(T / h); k++) uh -= h * (q * v.Aero.CdA * uh * uh + crr * (m.M * Geo.G + q * v.Aero.ClA * uh * uh)) / mEff;
        var f = new Flows(); double ke0 = f.KE(m, x);
        f = Straight(m, x, new Controls(), T); double ke1 = f.KE(m, x);
        Near($"speed after an {T:F0} s coast-down from {ua:F2} m/s", uh, x[S.U], 0.005, " m/s", "F3");
        double lost = ke0 - ke1, acc = f.Drag + f.Rolling + f.Slip - f.WheelIn;
        Ok(Math.Abs(lost - acc) < 0.002 * lost, $"kinetic energy lost {lost / 1000:F3} kJ = drag {f.Drag / 1000:F3} + rolling {f.Rolling / 1000:F3} + tyre slip {f.Slip / 1000:F4} kJ (balance {100 * (lost - acc) / lost:F3} %, limit 0.2 %)");
    }

    static void Acceleration()
    {
        var m = Model(PhysicsCar.Car()); var pt = m.Veh.Powertrain;
        var x = m.InitialState(3); var c = new Controls { Throttle = 1 };
        double ke0 = new Flows().KE(m, x), e0 = x[S.Energy];
        var f = Straight(m, x, c, 5); double ke1 = f.KE(m, x), elec = x[S.Energy] - e0;
        double gained = ke1 - ke0, acc = f.WheelIn - f.Drag - f.Rolling - f.Slip;
        Ok(x[S.U] > 20, $"the car accelerates (3 to {x[S.U]:F1} m/s in 5 s)");
        Ok(Math.Abs(gained - acc) < 0.002 * gained, $"kinetic energy gained {gained / 1000:F2} kJ = into the wheels {f.WheelIn / 1000:F2} - drag {f.Drag / 1000:F2} - rolling {f.Rolling / 1000:F3} - tyre slip {f.Slip / 1000:F3} kJ (balance {100 * (gained - acc) / gained:F3} %, limit 0.2 %)");
        double best = pt.Efficiency / (1 + pt.InverterLoss);
        Ok(f.WheelIn <= best * elec * 1.0001 && f.WheelIn >= 0.8 * elec, $"battery {elec / 1000:F2} kJ, wheels {f.WheelIn / 1000:F2} kJ: {100 * f.WheelIn / elec:F1} % reaches the wheels (at most efficiency / (1 + inverter loss) = {100 * best:F1} %, at least 80 %)");
        Ok(f.MaxWheelPower <= pt.PowerLimitKw * 1000 * pt.Efficiency * 1.001, $"wheel power stays under the {pt.PowerLimitKw:F0} kW limit times the drive efficiency (peak {f.MaxWheelPower / 1000:F1} kW, limit {pt.PowerLimitKw * pt.Efficiency:F1} kW)");
    }

    // ------------------------------------------------------------------ steady cornering
    sealed class Corner { public double U, R, Ay, UR, Phi, SteerF, AlphaF, AlphaR, DFzF, DFzR; }
    /// <summary>Drives at a fixed steering wheel (rack, mm) and a held speed until it settles, then averages the last second.</summary>
    static Corner Steady(VehicleModel m, double speed, double rackMm, double seconds = 8)
    {
        var sim = new Simulator(m, 0.001); var x = m.InitialState(speed); var c = new Controls { Rack = rackMm }; double integ = 0;
        int n = (int)(seconds / 0.001), avgFrom = n - 1000; var r = new Corner(); int cnt = 0;
        for (int k = 0; k < n; k++)
        {
            double e = speed - x[S.U]; integ += e * 0.001;
            double cmd = 0.5 * e + 0.5 * integ; c.Throttle = Math.Max(0, cmd); c.Brake = Math.Max(0, -cmd) * 0.2;
            sim.Step(x, c);
            if (k >= avgFrom)
            {
                var o = sim.Outputs(x, c); cnt++;
                r.U += x[S.U]; r.R += x[S.U] / x[S.R]; r.Ay += o.Ay; r.Phi += x[S.Phi]; r.SteerF += 0.5 * (o.Steer[0] + o.Steer[1]);
                r.AlphaF += 0.5 * (o.Alpha[0] + o.Alpha[1]); r.AlphaR += 0.5 * (o.Alpha[2] + o.Alpha[3]);
                r.DFzF += 0.5 * (o.Fz[1] - o.Fz[0]); r.DFzR += 0.5 * (o.Fz[3] - o.Fz[2]); r.UR += x[S.U] * x[S.R];
            }
        }
        r.U /= cnt; r.R /= cnt; r.Ay /= cnt; r.Phi /= cnt; r.SteerF /= cnt; r.AlphaF /= cnt; r.AlphaR /= cnt; r.DFzF /= cnt; r.DFzR /= cnt; r.UR /= cnt;
        return r;
    }

    static void SteadyCornering()
    {
        var v = PhysicsCar.Ideal(); var m = Model(v); var d = m.D;
        double L = d.WheelbaseMm / 1000, t = d.FrontTrackMm / 1000, h = d.CG.Z / 1000, M = m.M, g = Geo.G;
        // roll stiffness of each axle (N m/rad): wheel rate (spring + bar) and the tyres in series, t^2 / 2 per axle
        double ksF = (PhysicsCar.FrontRate + PhysicsCar.FrontArb) * 1000 * t * t / 2, ksR = PhysicsCar.RearRate * 1000 * t * t / 2, kt = PhysicsCar.TyreKz * t * t / 2;
        double keF = ksF * kt / (ksF + kt), keR = ksR * kt / (ksR + kt);
        double lltdHand = keF / (keF + keR), usHand = 1 / PhysicsCar.KappaFront - 1 / PhysicsCar.KappaRear;
        Console.WriteLine($"  the car: {M:F0} kg, CG height {1000 * h:F0} mm, wheelbase {1000 * L:F0} mm, track {1000 * t:F0} mm; roll stiffness (with the tyres) front {keF:F0}, rear {keR:F0} N m/rad");
        var runs = new List<Corner>();
        foreach (var (speed, rack) in new[] { (12.0, -1.0), (12.0, -2.0), (12.0, -6.0) })
        {
            var r = Steady(m, speed, rack); runs.Add(r); double ayg = r.Ay / g;
            Console.WriteLine($"  {r.U:F2} m/s on a {r.R:F1} m radius: {ayg:F3} g");
            Near("  steady state: the tyres' lateral force / M = speed x yaw rate", r.UR, r.Ay, 0.002, " m/s2", "F4");
            Near("  lateral load transfer, both axles: M ay h / t", M * r.Ay * h / t, r.DFzF + r.DFzR, 0.02, " N", "F1");
            Near("  front share of the load transfer: roll stiffness front / total", lltdHand, r.DFzF / (r.DFzF + r.DFzR), 0.02, "", "F4");
            Near("  body roll: M ay h / (roll stiffness front + rear)", M * r.Ay * h / (keF + keR) * Geo.Rad, Math.Abs(r.Phi) * Geo.Rad, 0.03, " deg", "F4");
            // slip angles: each axle's lateral force is its share of M ay, the same share as its static load, so Fy / Fz = ay / g on both.
            // Left out by hand: the front wheels are steered, so their forces lean back by the steer angle (cos delta, and the larger
            // outside force then pulls the nose out a little); about 1 % of the front slip angle at 0.7 g, nothing at low g.
            double aF = PhysicsCar.SlipFor(ayg, PhysicsCar.KappaFront), aR = PhysicsCar.SlipFor(ayg, PhysicsCar.KappaRear);
            Near("  front slip angle: Fy / Fz = ay / g on the tyre curve", aF * Geo.Rad, Math.Abs(r.AlphaF) * Geo.Rad, 0.015, " deg", "F4");
            Near("  rear slip angle: the same on the rear tyre", aR * Geo.Rad, Math.Abs(r.AlphaR) * Geo.Rad, 0.015, " deg", "F4");
            Near("  road-wheel steer: L / R + front slip - rear slip", (L / r.R + aF - aR) * Geo.Rad, Math.Abs(r.SteerF) * Geo.Rad, 0.01, " deg", "F4");
        }
        // the understeer gradient between the two runs (steer minus the Ackermann angle, against lateral g): the bicycle model's
        // 1 / kappa front - 1 / kappa rear, which the tyre curve's own bend raises slightly between the two lateral accelerations
        double K = (Math.Abs(runs[1].SteerF) - L / runs[1].R - (Math.Abs(runs[0].SteerF) - L / runs[0].R)) / ((runs[1].Ay - runs[0].Ay) / g); // the two gentler runs
        double a0 = runs[0].Ay / g, a1 = runs[1].Ay / g;
        double Kh = (PhysicsCar.SlipFor(a1, PhysicsCar.KappaFront) - PhysicsCar.SlipFor(a1, PhysicsCar.KappaRear) - PhysicsCar.SlipFor(a0, PhysicsCar.KappaFront) + PhysicsCar.SlipFor(a0, PhysicsCar.KappaRear)) / (a1 - a0);
        Console.WriteLine($"  understeer gradient of the bicycle model, 1 / kappa front - 1 / kappa rear: {usHand * Geo.Rad:F4} deg/g (linear tyres)");
        Near($"understeer gradient between {a0:F2} and {a1:F2} g", Kh * Geo.Rad, K * Geo.Rad, 0.03, " deg/g", "F4");
    }

    static void SkidpadLimit()
    {
        // constant friction (no load sensitivity), downforce: M v^2 / R = mu (M g + rho/2 ClA v^2)
        var v = PhysicsCar.Ideal(aero: true); var s = PhysicsCar.Sim(); var m = Model(v, s);
        double R = s.SkidpadRadius, mu = PhysicsCar.MuY, M = m.M, k = 0.5 * v.Aero.Rho * v.Aero.ClA;
        double vHand = Math.Sqrt(mu * Geo.G * R / (1 - mu * k * R / M));
        var res = LapSim.Skidpad(m, s, R);
        double ratio = res.speed / vHand;
        Ok(ratio > 0.93 && ratio < 1.005, $"limit speed on the {R:F3} m skidpad: hand {vHand:F2} m/s ({2 * Math.PI * R / vHand:F3} s), model {res.speed:F2} m/s ({res.time:F3} s): {100 * ratio:F1} % of the friction limit (expected 93 to 100.5 %: the driven rear tyres also carry the drive force)");
        double vNoAero = Math.Sqrt(mu * Geo.G * R);
        Ok(res.speed > vNoAero * 0.98, $"faster than the same car without downforce could go ({vNoAero:F2} m/s)");
    }

    // ------------------------------------------------------------------ repeatability
    static void Repeatability()
    {
        var s = PhysicsCar.Sim(); var track = Track.FromCsv(Examples.DefaultTrack(), s, s.TrackName);
        LapResult Lap(double extraKg) { var v = PhysicsCar.Car(); v.ChassisMass += extraKg; return LapSim.Run(Model(v, s), track, s, new LapOptions { Name = "Repeatability" }); }
        var laps = new[] { 0.0, 0.0, 0.1, 0.2, 0.3, 0.4 }.Select(kg => (kg, r: Lap(kg))).ToArray();
        var t = laps.Select(l => l.r.TransientLapTime).ToArray();
        Ok(t.All(Stats.Finite), "every lap finishes: " + string.Join(", ", laps.Select(l => $"+{l.kg:F1} kg {l.r.TransientLapTime:F3} s ({l.r.Iterations} pass{(l.r.Iterations > 1 ? "es" : "")})")));
        Ok(t[0] == t[1], $"the same car twice gives the same lap time ({t[0]:F3} and {t[1]:F3} s)");
        double spread = t.Max() - t.Min();
        Ok(spread < 0.05, $"cars up to 0.4 kg apart are within {spread:F3} s of each other (limit 0.05 s)");
        double plan = laps[0].r.PlanLapTime;
        Ok(Math.Abs(t[0] / plan - 1) < 0.03, $"the lap is within 3 % of its quasi-steady plan ({t[0]:F2} s against {plan:F2} s)");
        // the same with the retry passes: a tight line deviation limit (0.30 m) makes the car leave the line a few times a lap, and
        // the speed plan is cut there. The cuts are refined to the smallest that holds, so small car changes still give small
        // lap-time changes (with whole 4 % cuts these laps were up to 0.2 s apart).
        s.MaxLineDeviation = 0.30;
        var tight = new[] { 0.0, 0.1, 0.2, 0.3 }.Select(kg => (kg, r: Lap(kg))).ToArray(); var tt = tight.Select(l => l.r.TransientLapTime).ToArray();
        Ok(tt.All(Stats.Finite) && tight.All(l => l.r.Iterations > 1), "with a 0.30 m line limit every lap needs retry passes and finishes: " + string.Join(", ", tight.Select(l => $"+{l.kg:F1} kg {l.r.TransientLapTime:F3} s ({l.r.Iterations} passes)")));
        double sp2 = tt.Max() - tt.Min();
        Ok(sp2 < 0.12, $"and they are within {sp2:F3} s of each other (limit 0.12 s)");
    }

    // ------------------------------------------------------------------ C++ against C#
    static void Engines()
    {
        if (!NativeCore.Loaded) { Ok(false, "the C++ core is not loaded: " + NativeCore.LastError + " (build it with native/build.sh)"); return; }
        bool was = NativeCore.Enabled;
        try
        {
            var v = PhysicsCar.Car(); var s = PhysicsCar.Sim(); var tables = VehicleTables.Build(v);
            NativeCore.Enabled = true; var mn = new VehicleModel(v, tables, s);
            NativeCore.Enabled = false; var mm = new VehicleModel(v, tables, s);
            NativeCore.Enabled = was;
            Ok(mn.NativeModel != null && mm.NativeModel == null, "one model on the C++ core, one on the C# engine");
            // derivatives and outputs at random states and controls
            var rng = new Random(20261217); double worstD = 0, worstO = 0; string worstAt = "";
            for (int k = 0; k < 300; k++)
            {
                double u = rng.NextDouble() * 30; var x = mn.InitialState(u);
                double P(double a) => (2 * rng.NextDouble() - 1) * a;
                x[S.V] = P(1); x[S.R] = P(1); x[S.Z] = P(0.02); x[S.W] = P(0.3); x[S.Phi] = P(0.03); x[S.P] = P(0.5); x[S.Theta] = P(0.02); x[S.Q] = P(0.5);
                for (int i = 0; i < 4; i++) { x[S.ZW + i] = P(0.02); x[S.ZWd + i] = P(0.5); x[S.Om + i] *= 1 + P(0.1); x[S.Alpha + i] = P(0.12); }
                x[S.Rack] = P(25); x[S.RackV] = P(50);
                var c = new Controls { Rack = P(30), RackRate = P(100), Throttle = Math.Max(0, P(1)), Brake = Math.Max(0, P(1)) };
                var dn = new double[S.N]; var dm = new double[S.N]; var on = new ModelOut(); var om = new ModelOut();
                mn.Derivative(x, c, dn, on); mm.Derivative(x, c, dm, om);
                for (int i = 0; i < S.N; i++) { double e = Math.Abs(dn[i] - dm[i]) / (1 + Math.Abs(dm[i])); if (e > worstD) { worstD = e; worstAt = $"state {i} at sample {k}"; } }
                foreach (var (a, b) in new[] { (on.Fz, om.Fz), (on.Fx, om.Fx), (on.Fy, om.Fy), (on.Mz, om.Mz), (on.Alpha, om.Alpha), (on.Kappa, om.Kappa), (on.Camber, om.Camber), (on.Steer, om.Steer) })
                    for (int i = 0; i < 4; i++) worstO = Math.Max(worstO, Math.Abs(a[i] - b[i]) / (1 + Math.Abs(b[i])));
                foreach (var (a, b) in new[] { (on.Ax, om.Ax), (on.Ay, om.Ay), (on.PowerElec, om.PowerElec), (on.Drag, om.Drag), (on.Down, om.Down), (on.RackForce, om.RackForce) })
                    worstO = Math.Max(worstO, Math.Abs(a - b) / (1 + Math.Abs(b)));
            }
            Ok(worstD < 1e-9, $"300 random states: the derivatives agree to {worstD:E1} (relative, limit 1e-9; worst {worstAt})");
            Ok(worstO < 1e-9, $"and the tyre forces, slips, loads, accelerations and power to {worstO:E1}");
            // a whole run: 4 s of sine steer at 15 m/s with throttle, then braking
            double[] Run(VehicleModel md, out double secs)
            {
                var sim = new Simulator(md, 0.001); var x = md.InitialState(15); var w = Stopwatch.StartNew();
                for (int k = 0; k < 4000; k++)
                {
                    double t = k * 0.001; var c = new Controls { Rack = 15 * Math.Sin(2 * Math.PI * 0.8 * t), RackRate = 15 * 2 * Math.PI * 0.8 * Math.Cos(2 * Math.PI * 0.8 * t), Throttle = t < 2.5 ? 0.4 : 0, Brake = t >= 2.5 ? 0.5 : 0 };
                    sim.Step(x, c);
                }
                secs = w.Elapsed.TotalSeconds; return x;
            }
            var xn = Run(mn, out double tn); var xm = Run(mm, out double tm);
            double worst = 0; int at = 0;
            for (int i = 0; i < S.N; i++) { double e = Math.Abs(xn[i] - xm[i]) / (1 + Math.Abs(xm[i])); if (e > worst) { worst = e; at = i; } }
            Ok(worst < 1e-7, $"a 4 s run (sine steer, throttle, braking) ends in the same state to {worst:E1} (relative, limit 1e-7; worst state {at}); C++ {tn:F2} s, C# {tm:F2} s");
            Ok(Math.Abs(xn[S.Psi]) > 0.01 && Math.Abs(xn[S.X]) > 20, $"and the run did something (travelled {xn[S.X]:F1} m, ended at {xn[S.U]:F2} m/s, heading {xn[S.Psi] * Geo.Rad:F1} deg)");
        }
        finally { NativeCore.Enabled = was; }
    }
}
