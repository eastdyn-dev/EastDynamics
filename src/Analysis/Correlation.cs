// EastDynamics - correlation of the 15-DOF lap with the validated point-mass model.
// The point-mass (PM) cars of the points estimator reproduce the real competition autocross times on the built-in track
// (within ~1 %). The 15-DOF car is made to drive the same line (cone corridor), a validated reference car's inputs (mass,
// geometry, power, gearing, aero) are mapped onto it, and one 15-DOF factor - the tyre grip scale or the driver's grip
// use - is solved so the 15-DOF lap equals the reference car's PM (or real) time. The factor then carries over to the
// team's own car, which uses the same tyres on the same track. A field check runs every validated car through the
// correlated 15-DOF to show whether one factor holds across the field.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.IO;
using EastLap.Model;
using EastLap.PointMass;
using EastLap.Tyres;

namespace EastLap.Analysis
{
    public enum CorrelationKnob { GripScale, DriverGripUse }

    public sealed class CorrelationResult
    {
        public string RefCar = ""; public CorrelationKnob Knob; public bool TargetIsReal;
        public double TargetTime = double.NaN, PmTime = double.NaN, RealTime = double.NaN, Before = double.NaN, After = double.NaN, AfterPlan = double.NaN;
        public double Value = double.NaN, OldValue = double.NaN;
        public List<(double x, double t)> Steps = new List<(double, double)>();
        public List<string> Notes = new List<string>(); public LapResult Lap;
        public bool Reached => Stats.Finite(After) && Stats.Finite(TargetTime) && Math.Abs(After - TargetTime) < 0.01 * TargetTime;
    }

    public sealed class FieldCheckRow { public string Car = ""; public double Real = double.NaN, Pm = double.NaN, Dof14 = double.NaN; public double ErrPct => Stats.Finite(Real) && Stats.Finite(Dof14) ? 100 * (Dof14 - Real) / Real : double.NaN; public string Note = ""; }

    public static class Correlation
    {
        /// <summary>Point-mass description of the 15-DOF car (mass, geometry, tyre friction at static load, powertrain, aero).</summary>
        public static PmCar Twin(Vehicle v, SimSettings sim)
        {
            var d = VehicleDerived.Compute(v); var c = new PmCar { Name = v.Name + " (15-DOF twin)", Reference = true, InCompetition = false };
            c["m"] = d.TotalMass; c["L"] = d.WheelbaseMm / 1000; c["T"] = 0.5 * (d.FrontTrackMm + d.RearTrackMm) / 1000; c["h"] = d.CG.Z / 1000; c["rwb"] = d.RearWeightFraction;
            var pf = TyreFactory.Build(v.Tyres, true, null); double fz = d.StaticCornerN.Average();
            var mi = TyreAnalysis.PointMassInputs(pf, Math.Max(100, fz)); double gs = v.Tyres.GripScale;
            c["muy"] = mi.muy * gs; c["mux"] = mi.mux * gs; c["nlsy"] = mi.nlsy * gs; c["nlsx"] = mi.nlsx * gs; c["r"] = pf.UnloadedRadius; c["cold"] = 0.8;
            var pt = v.Powertrain; c["Tmax"] = (pt.TorqueNm.Length > 0 ? pt.TorqueNm.Max() : 0) * Math.Max(1, pt.Motors); c["G"] = pt.Ratio; c["Pmax"] = pt.PowerLimitKw * 1000; c["Vacc"] = 400;
            c["cap"] = pt.PackEnergyKwh(); c["awd"] = pt.Layout == DriveLayout.AllWheelDrive ? 1 : 0; c["eta"] = pt.Efficiency; c["vlim"] = sim.EnduranceSpeedLimit > 0 ? sim.EnduranceSpeedLimit : 20;
            var a = v.Aero.Nominal(1 - d.AeroRearFraction); c["CLA"] = a.ClA; c["CdA"] = a.CdA; c["aerobias"] = 1 - a.FrontShare; c["drs"] = v.Aero.DrsCdAReduction; c["lltd"] = 0.55;
            return c;
        }

        /// <summary>
        /// The 15-DOF vehicle for a point-mass car: the team's vehicle with the car's mass, geometry, powertrain and aero.
        /// Tyre friction is taken relative to the reference car (gripScale x car mu_y / reference mu_y), not from the PM mu
        /// directly, because PM mu and 15-DOF grip scale are different quantities - that relation is what the correlation finds.
        /// </summary>
        public static Vehicle Mapped(Vehicle v, SimSettings s, PmCar refCar, PmCar car, double gripScale, out SimSettings sim, List<string> unmapped)
        {
            var twin = Twin(v, s);
            foreach (var k in new[] { "muy", "mux", "nlsy", "nlsx", "lltd", "drs", "vlim", "cold", "r", "Vacc" }) twin[k] = car[k]; // not mapped
            var mv = TransientEventSim.MapCar(v, twin, car, s, out sim, unmapped ?? new List<string>());
            mv.Tyres.GripScale = gripScale * car["muy"] / Math.Max(1e-6, refCar["muy"]);
            double rx = (car["mux"] / Math.Max(1e-6, car["muy"])) / Math.Max(1e-6, refCar["mux"] / Math.Max(1e-6, refCar["muy"]));
            mv.Tyres.FrontScaling.LMUX *= rx; mv.Tyres.RearScaling.LMUX *= rx;
            // the point-mass powertrain is just torque x ratio and a power limit: no motor-specific electrical envelope or drag
            mv.Powertrain.EnvelopeInSolve = false; mv.Powertrain.MotorDragInSolve = false;
            mv.Name = car.Name;
            return mv;
        }

        public static double Lap14(Vehicle v, SimSettings s, Track track, bool transient, Envelope env, CancellationToken ct, out LapResult r)
        {
            var m = new VehicleModel(v, VehicleTables.Build(v), s);
            r = LapSim.Run(m, track, s, new LapOptions { Envelope = env, Transient = transient, Standing = !s.FlyingLap, Name = v.Name }, null, ct);
            return transient && Stats.Finite(r.TransientLapTime) ? r.TransientLapTime : r.PlanLapTime;
        }

        static double RealTime(PmState pm, string name)
        {
            var f = pm.Field.FirstOrDefault(q => string.Equals(q.Name, name, StringComparison.OrdinalIgnoreCase));
            if (f != null && f.Auto > 0) return f.Auto;
            return double.NaN;   // only the project's field has competition times (none are built in)
        }

        public static CorrelationResult Calibrate(Vehicle v, SimSettings s0, Track track, PmState pm, PmTrack pmTrack, string refName, CorrelationKnob knob, bool targetReal,
            Action<string, double> progress = null, CancellationToken ct = default(CancellationToken))
        {
            var res = new CorrelationResult { RefCar = refName, Knob = knob, TargetIsReal = targetReal };
            var refCar = pm.Cars.FirstOrDefault(c => c.Name == refName) ?? throw new ArgumentException("No point-mass car called " + refName);
            res.PmTime = PmModel.Events(refCar, pmTrack, pm.Options).Auto; res.RealTime = RealTime(pm, refName);
            res.TargetTime = targetReal && Stats.Finite(res.RealTime) ? res.RealTime : res.PmTime;
            if (targetReal && !Stats.Finite(res.RealTime)) res.Notes.Add($"{refName} has no competition autocross time; the point-mass time is used.");
            if (s0.Line != LineMode.Corridor) res.Notes.Add("The line is optimised within the track width; the point-mass model follows the track line, so use the cone corridor for a like-for-like correlation.");
            double grip0 = v.Tyres.GripScale, drv0 = s0.DriverGripUse;
            res.OldValue = knob == CorrelationKnob.GripScale ? grip0 : drv0;
            Func<double, bool, (double t, LapResult r)> T; Envelope envFixed = null;
            if (knob == CorrelationKnob.GripScale)
                T = (x, tr) => { var mv = Mapped(v, s0, refCar, refCar, x, out var sm, null); sm.DriverGripUse = drv0; double t = Lap14(mv, sm, track, tr, null, ct, out var r); return (t, r); };
            else
            {
                var mv = Mapped(v, s0, refCar, refCar, grip0, out var sm0, null);
                progress?.Invoke("Envelope of the reference car", 0.02);
                envFixed = EnvelopeBuilder.Build(new VehicleModel(mv, VehicleTables.Build(mv), sm0), sm0, null, ct);
                T = (x, tr) => { var sm = Json.Clone(sm0); sm.DriverGripUse = x; double t = Lap14(mv, sm, track, tr, envFixed, ct, out var r); return (t, r); };
            }
            double lo = knob == CorrelationKnob.GripScale ? 0.2 : 0.5, hi = knob == CorrelationKnob.GripScale ? 1.6 : 1.0;
            // lap time ~ x^-0.5 (grip-limited): Newton steps on log(t) vs log(x), then secant
            double x0 = Stats.Clamp(res.OldValue, lo, hi);
            progress?.Invoke($"15-DOF with {refName}: {knob} = {x0:F3}", 0.05);
            var p0 = T(x0, false); res.Before = p0.t; res.Steps.Add((x0, p0.t));
            double x1 = Stats.Clamp(x0 * Math.Pow(p0.t / res.TargetTime, 2), lo, hi);
            double tPrev = p0.t, xPrev = x0;
            for (int it = 0; it < 8 && !ct.IsCancellationRequested; it++)
            {
                if (Math.Abs(x1 - xPrev) < 1e-4) break;
                progress?.Invoke($"Calibrating {knob}: try {x1:F3}", 0.1 + 0.08 * it);
                var p1 = T(x1, false); res.Steps.Add((x1, p1.t));
                if (Math.Abs(p1.t - res.TargetTime) < 0.05) { xPrev = x1; tPrev = p1.t; break; }
                double slope = (Math.Log(p1.t) - Math.Log(tPrev)) / (Math.Log(x1) - Math.Log(xPrev));
                if (!Stats.Finite(slope) || slope > -0.05) slope = -0.5;
                double xn = Stats.Clamp(Math.Exp(Math.Log(x1) + (Math.Log(res.TargetTime) - Math.Log(p1.t)) / slope), lo, hi);
                xPrev = x1; tPrev = p1.t; x1 = xn;
                if ((x1 == lo || x1 == hi) && res.Steps.Any(q => Math.Abs(q.x - x1) < 1e-9)) break;
            }
            double xs = res.Steps.OrderBy(q => Math.Abs(q.t - res.TargetTime)).First().x;
            // confirm with the full transient replay; one more power-law correction on the transient time
            progress?.Invoke("15-DOF transient lap at the calibrated value", 0.8);
            var fin = T(xs, true);
            if (Stats.Finite(fin.t) && Math.Abs(fin.t - res.TargetTime) > 0.15)
            {
                double xc = Stats.Clamp(xs * Math.Pow(fin.t / res.TargetTime, 2), lo, hi);
                if (Math.Abs(xc - xs) > 1e-4) { progress?.Invoke("Transient correction", 0.9); var f2 = T(xc, true); if (Math.Abs(f2.t - res.TargetTime) < Math.Abs(fin.t - res.TargetTime)) { fin = f2; xs = xc; } }
            }
            res.Value = xs; res.After = fin.t; res.AfterPlan = fin.r?.PlanLapTime ?? double.NaN; res.Lap = fin.r;
            if (knob == CorrelationKnob.DriverGripUse && xs >= hi - 1e-6 && res.After > res.TargetTime + 0.1)
                res.Notes.Add("Even an ideal driver (1.0) is slower than the target: the car is short of grip in the 15-DOF. Calibrate the tyre grip scale instead.");
            if (xs <= lo + 1e-6 || (knob == CorrelationKnob.GripScale && xs >= hi - 1e-6)) res.Notes.Add($"The {knob} hit its limit ({xs:F3}); check the reference car's inputs and the track line.");
            return res;
        }

        /// <summary>Every validated point-mass car through the correlated 15-DOF (corridor), with its real and PM autocross times.</summary>
        public static List<FieldCheckRow> FieldCheck(Vehicle v, SimSettings s, Track track, PmState pm, PmTrack pmTrack, string refName, double gripScale, bool transient,
            Action<string, double> progress = null, CancellationToken ct = default(CancellationToken))
        {
            var refCar = pm.Cars.First(c => c.Name == refName); var rows = new List<FieldCheckRow>();
            var cars = pm.Cars.Where(c => c.Reference || Stats.Finite(RealTime(pm, c.Name))).ToList();
            for (int i = 0; i < cars.Count && !ct.IsCancellationRequested; i++)
            {
                var c = cars[i]; var row = new FieldCheckRow { Car = c.Name, Real = RealTime(pm, c.Name) };
                progress?.Invoke($"Field check {i + 1}/{cars.Count}: {c.Name}", (double)i / cars.Count);
                try
                {
                    row.Pm = PmModel.Events(c, pmTrack, pm.Options).Auto;
                    var un = new List<string>(); var mv = Mapped(v, s, refCar, c, gripScale, out var sm, un);
                    row.Dof14 = Lap14(mv, sm, track, transient, null, ct, out var r);
                    if (un.Count > 0) row.Note = "not mapped: " + string.Join(", ", un);
                }
                catch (Exception ex) { row.Note = ex.Message; }
                rows.Add(row);
            }
            return rows;
        }
    }
}
