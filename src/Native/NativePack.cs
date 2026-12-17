// EastDynamics - packs a VehicleModel for the C++ core (record layout read by native/src/api.cpp, parseModel).
using System;
using System.Collections.Generic;
using System.Linq;
using EastLap.Core;
using EastLap.Model;
using EastLap.Native;

namespace EastLap.Dynamics
{
    public sealed partial class VehicleModel
    {
        /// <summary>The model in the C++ core (null = the managed engine is used).</summary>
        internal NativeHandle NativeModel;

        /// <summary>Builds (or rebuilds after the vehicle was changed in place) the native copy of this model.</summary>
        public void SyncNative()
        {
            var old = NativeModel; NativeModel = null; old?.Dispose();
            if (!NativeCore.Active) return;
            try
            {
                var blob = PackNative(); var err = new System.Text.StringBuilder(256);
                var p = NativeCore.ed_model_create(blob, blob.Length, err, err.Capacity);
                if (p == IntPtr.Zero) { NativeCore.LastError = "model: " + err; return; }
                NativeModel = new NativeHandle(p, NativeCore.ed_model_free);
            }
            catch (Exception ex) { NativeCore.LastError = ex.Message; NativeModel = null; }
        }

        internal double[] PackNative()
        {
            var b = new List<double>(80000) { NativeCore.AbiVersion };
            var pt = Veh.Powertrain; var cond = Cond;
            double B(bool v) => v ? 1 : 0;
            // 1: scalars (order of ED_SCALARS in api.cpp)
            NativeCore.Record(b, 1, new double[]
            {
                M, Ms, Ixx, Iyy, Izz, Hs, XFront, XRear, ZCop,
                L0[0, 0], L0[0, 1], L0[1, 0], L0[1, 1], Preload[0, 0], Preload[0, 1], Preload[1, 0], Preload[1, 1],
                TbTotal, B(BiasSourced), B(HubDrive), RelaxLen, VMinSlip, VMinLat, Rho, WindX, WindY,
                B(cond != null), cond?.PowerScalePct ?? 100, cond?.PowerV1Kmh ?? 0, cond?.PowerV2Kmh ?? 0, cond?.PowerAtV2Pct ?? 100,
                B(RackDof), RackMass, RackK, RackC, RackFric, RackRp, RackStopK, RackStopC, RackCmdLimit, MaxRack,
                KappaTc, KappaAbs, B(TcOn), B(AbsOn), B(TcEllipse), EllN,
                AeroNominal.ClA, AeroNominal.CdA, AeroNominal.FrontShare, B(AeroLive), AeroRefFront, AeroRefRear,
                D.SprungCG.X, D.SprungCG.Y, D.SprungCG.Z, D.AeroRearFraction,
                pt.Ratio, pt.Efficiency, pt.PowerLimitKw, pt.Motors, B(pt.Type == DriveType.SingleMotorDifferential), B(pt.MotorDragInSolve), pt.RpmLimit, pt.Kt, pt.WindingR, pt.InverterLoss,
                Veh.Tyres.RollingResistance, Veh.Brakes.BiasFront, Veh.Aero.Rho
            });
            // 2: per-corner scalars
            var cs = new List<double>(60);
            for (int i = 0; i < 4; i++) cs.AddRange(new[] { Mw[i], Xc[i], Yc[i], Kt[i], Ct[i], Delta0[i], Rw[i], Fz0[i], Iw[i], WcZ0[i], CpX0[i], CpY0[i], TbMax[i], B(Driven[i]), TanAlphaRef[i] });
            NativeCore.Record(b, 2, cs);
            // 3: curves
            NativeCore.Curve(b, 0, pt.TorqueRpm, pt.TorqueNm);
            NativeCore.Curve(b, 1, pt.RotLossRpm, pt.RotLossW);
            NativeCore.Curve(b, 2, pt.SpinLossRpm, pt.SpinLossW);
            if (EnvRpm != null && EnvNm != null) NativeCore.Curve(b, 3, EnvRpm, EnvNm);
            if (RackSteerRev != null && RackGridRev != null) NativeCore.Curve(b, 4, RackSteerRev, RackGridRev);
            // 12: limited-slip differential (preload, lock drive, lock coast); active only with a single motor and differential
            NativeCore.Record(b, 12, new double[] { pt.Type == DriveType.SingleMotorDifferential ? 1 : 0, pt.LsdPreload, pt.LsdLockDrive, pt.LsdLockCoast });
            // 4-6: springs, dampers, axle stops / ARB
            for (int a = 0; a < 2; a++)
            {
                for (int k = 0; k < 3; k++)
                {
                    var sc = SpringCurves[a, k]; var xs = sc.Xs ?? new double[0]; var fs = sc.Fs ?? new double[0];
                    var rec = new List<double> { a, k, B(sc.Linear), sc.K0, xs.Length }; rec.AddRange(xs); rec.AddRange(fs);
                    NativeCore.Record(b, 4, rec);
                }
                var sp = Veh.Springs(a == 0 ? "front" : "rear");
                var dampers = new[] { sp.HeaveDamper, sp.RollDamper, sp.CornerDamper };
                for (int w = 0; w < 3; w++)
                {
                    var d = dampers[w]; bool tab = d.TableV != null && d.TableF != null && d.TableV.Length >= 2;
                    var tv = tab ? d.TableV : new double[0]; var tf = tab ? d.TableF : new double[0]; int n = Math.Min(tv.Length, tf.Length);
                    var rec = new List<double> { a, w, d.LowSpeedBump, d.HighSpeedBump, d.KneeBump, d.LowSpeedRebound, d.HighSpeedRebound, d.KneeRebound, n };
                    rec.AddRange(tv.Take(n)); rec.AddRange(tf.Take(n));
                    NativeCore.Record(b, 5, rec);
                }
                NativeCore.Record(b, 6, new double[] { a, sp.ArbWheelRate, sp.BumpStopTravel, sp.DroopLimit, sp.BumpStopRate });
            }
            // 7: corner kinematic tables
            for (int i = 0; i < 4; i++)
            {
                var ct = T.C[i]; var rec = new List<double> { i, B(ct.Left), B(ct.Steered), ct.NZ, ct.NR, ct.RackStep };
                rec.AddRange(ct.Z); rec.AddRange(ct.Rack);
                foreach (var arr in new[] { ct.Nx, ct.Ny, ct.Nz, ct.CpX, ct.CpY, ct.CpZ, ct.dCpX, ct.dCpY, ct.dWcX }) rec.AddRange(arr);
                NativeCore.Record(b, 7, rec);
            }
            // 8: rockers
            for (int a = 0; a < 2; a++)
            {
                var rk = T.Rockers[a]; var rec = new List<double> { a };
                if (rk == null || rk.TableZ == null) { rec.Add(0); rec.Add(0); rec.Add(0); for (int k = 0; k < 24; k++) rec.Add(0); }
                else
                {
                    rec.Add(1); rec.Add(B(rk.Corner)); rec.Add(rk.TableZ.Length); rec.AddRange(rk.TableZ); rec.AddRange(rk.TableTheta[0]); rec.AddRange(rk.TableTheta[1]);
                    for (int s = 0; s < 2; s++) { var d = rk.Def(s); NativeCore.V3(rec, d.PivFor); NativeCore.V3(rec, rk.Axis(s)); NativeCore.V3(rec, d.HevPnt); NativeCore.V3(rec, d.RolPnt); }
                }
                NativeCore.Record(b, 8, rec);
            }
            // 9: tyres
            for (int i = 0; i < 4; i++) { var rec = new List<double> { i }; rec.AddRange(Tyre[i].NativeCoefficients()); NativeCore.Record(b, 9, rec); }
            // 10, 11: aero (map, fixed base, sources) and the sourced brake bias
            {
                var ae = Veh.Aero; var map = ae.Map(); bool useMap = ae.Mode == AeroMode.RideHeightMap && map != null;
                double fallback = 1 - D.AeroRearFraction; var p = ae.Package;
                var bs = p != null ? new AeroCoeffs { ClA = p.ClA, CdA = p.CdA, FrontShare = p.FrontShare } : new AeroCoeffs { ClA = ae.ClA, CdA = ae.CdA, FrontShare = ae.BalanceFromCoP && !double.IsNaN(fallback) ? fallback : ae.FrontShare };
                var rec = new List<double> { B(ae.Live), B(useMap) };
                if (useMap)
                {
                    rec.AddRange(new[] { map.F0, map.R0, map.FMin, map.FMax, map.RMin, map.RMax, map.YawMax, B(map.UseF), B(map.UseR), B(map.UseF2), B(map.UseR2), B(map.UseFR), B(map.UseYaw) });
                    int k = map.CFront.Length; rec.Add(k); rec.AddRange(map.CFront); rec.AddRange(map.CRear.Take(k)); rec.AddRange(map.CDrag.Take(k));
                }
                else { for (int k = 0; k < 13; k++) rec.Add(0); rec.Add(0); }
                rec.AddRange(new[] { bs.ClA, bs.CdA, bs.FrontShare, B(ae.SourcesActive), ae.SourceRefSpeedKmh, ae.ClAScale, ae.CdAScale, ae.BalanceShift });
                NativeCore.Record(b, 10, rec);
                NativeCore.WriteSource(b, 0, Veh.Brakes.Bias);
                NativeCore.WriteSource(b, 1, ae.ClASource); NativeCore.WriteSource(b, 2, ae.CdASource); NativeCore.WriteSource(b, 3, ae.BalanceSource);
                NativeCore.WriteSource(b, 7, ae.SideForceSource); NativeCore.WriteSource(b, 8, ae.YawMomentSource); NativeCore.WriteSource(b, 9, ae.RollMomentSource);
            }
            // 11 (more sources): relaxation (Fz), pad friction factor (T), steering assist (v), bump stops (x) front / rear
            NativeCore.WriteSource(b, 4, Veh.Tyres.RelaxationSource); NativeCore.WriteSource(b, 5, Veh.Brakes.PadMuFactor); NativeCore.WriteSource(b, 6, Veh.Steering.AssistSource);
            NativeCore.WriteSource(b, 10, Veh.FrontSprings.BumpStopForce); NativeCore.WriteSource(b, 11, Veh.RearSprings.BumpStopForce);
            // 13: vehicle model depth
            {
                var br = Veh.Brakes; var pt2 = Veh.Powertrain; var st = Veh.Steering;
                var rec = new List<double>
                {
                    XCop, B(AeroSideOn), B(TwistOn), TwK, TwC, TwShare,
                    B(BrakeHyd), PedalMax, br.PedalRatio, br.BalanceBarFront, br.MasterCylinderFrontMm, br.MasterCylinderRearMm, br.ProportioningKneeBar, br.ProportioningSlope, BrakeKF, BrakeKR,
                    B(BrakeThermal), CoolPerSpeed, DiscCp, AmbientC, InitialDiscC, B(RelaxSourced), B(AssistOn), AssistGain, SwInertia,
                    B(TvOn), pt2.TvKp, pt2.TvKi, pt2.TvMaxDelta, pt2.TvUndersteerDegPerG, pt2.TvMuLimit, pt2.TvFrontShare, (int)pt2.Diff, pt2.ViscousCoupling, pt2.SpoolCoupling, B(CompOn), Veh.Brakes.MaxLinePressureBar
                };
                for (int i = 0; i < 4; i++) { rec.Add(DiscM[i]); rec.Add(DiscCool[i]); }
                for (int a = 0; a < 2; a++)
                {
                    var sp = Veh.Springs(a == 0 ? "front" : "rear");
                    rec.AddRange(new[] { SteerPerFy[a], ToePerFx[a], SteerPerMz[a], CamberPerFy[a], ElemFric[a], FricV[a], sp.ReboundStopRate });
                }
                NativeCore.Record(b, 13, rec);
                if (T.RackGrid != null && T.RackToSteer != null) NativeCore.Curve(b, 5, T.RackGrid, T.RackToSteer);
            }
            return b.ToArray();
        }
    }
}
