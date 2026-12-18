// EastDynamics - 15-DOF transient vehicle model (the thesis 15-DOF model, after Schramm, plus the steering rack):
//   chassis: X, Y, yaw (with full mass), heave Z, roll, pitch (sprung mass)  -> 6 DOF
//   wheels: 4 vertical (unsprung) + 4 spin                                   -> 8 DOF
//   steering rack: rack travel, driven by the steering wheel through the column compliance against the tyres'
//   kingpin moments (aligning moment, trail, scrub, kingpin inclination and caster jacking, by virtual work)  -> 1 DOF
// plus optional first-order tyre lateral relaxation states and an energy integrator.
// Suspension: rocker/heave-roll (or coil-over) elements with the exact rocker kinematics, nonlinear dampers, ARB,
// bump/droop stops; geometric (jacking / anti) forces from the kinematic contact-patch motion by virtual work;
// camber, toe, steer and track change from the validated corner solver tables; PAC2002 tyres.
using System;
using System.Linq;
using EastLap.Core;
using EastLap.Kinematics;
using EastLap.Model;
using EastLap.Tyres;
using EastLap.Native;

namespace EastLap.Dynamics
{
    /// <summary>Driver inputs: Rack is the steering wheel angle expressed as rack travel (mm; the rack itself is a state when the rack
    /// is a degree of freedom), RackRate its rate (mm/s), throttle and brake 0..1.</summary>
    public struct Controls
    {
        public double Rack; public double Throttle; public double Brake; public double RackRate;
        /// <summary>Steering by torque: the driver's torque on the steering wheel (N m, + towards a positive angle), used when
        /// SteerByTorque is 1 (the steering wheel is then a degree of freedom on the column; Rack is ignored).</summary>
        public double SteerTorque; public double SteerByTorque;
    }

    /// <summary>The road under the car at one step: grade (rad, + uphill along the heading of the track), banking (rad, + left side
    /// up), the track's heading there (rad), the road friction under each wheel (multiplier, similarity method) and the wind
    /// (track frame, m/s) when it is set by the run's wind profile.</summary>
    public sealed class RoadEnv
    {
        public bool Active; public double Grade, Bank, Heading; public readonly double[] Mu = { 1, 1, 1, 1 }; public bool WindSet; public double WindX, WindY;
        public const int N = 11;
        public void Pack(double[] b) { b[0] = Active ? 1 : 0; b[1] = Grade; b[2] = Bank; b[3] = Heading; for (int i = 0; i < 4; i++) b[4 + i] = Mu[i]; b[8] = WindSet ? 1 : 0; b[9] = WindX; b[10] = WindY; }
    }

    public static class S
    {
        public const int X = 0, Y = 1, Psi = 2, U = 3, V = 4, R = 5, Z = 6, W = 7, Phi = 8, P = 9, Theta = 10, Q = 11;
        public const int ZW = 12, ZWd = 16, Om = 20, Alpha = 24, Energy = 28, Rack = 29, RackV = 30;
        /// <summary>Disc temperatures (deg C, 4), chassis twist angle and rate (rad), the torque-vectoring integrator, the steering wheel
        /// angle and rate as rack travel (mm, mm/s; a degree of freedom only when steering by torque).</summary>
        public const int Tb = 31, Tw = 35, TwD = 36, TvI = 37, Sw = 38, SwD = 39, N = 40;
    }

    /// <summary>Per-step outputs (filled on demand).</summary>
    public sealed class ModelOut
    {
        public double Ax, Ay, Beta, Drag, Down, PowerMech, PowerElec, LltdFront = double.NaN, YawMoment, FxTotal, FyTotal;
        public double FrontRH, RearRH, ClA, CdA, AeroFront;
        public double[] Fz = new double[4], Fx = new double[4], Fy = new double[4], Mz = new double[4], Alpha = new double[4], Kappa = new double[4], Camber = new double[4], Steer = new double[4];
        public double[] Travel = new double[4], TravelRate = new double[4], Jack = new double[4], SuspForce = new double[4], DriveT = new double[4], BrakeT = new double[4];
        public double[] FxBody = new double[4], FyBody = new double[4];
        public double[] ElemLen = new double[4], ElemVel = new double[4], ElemForce = new double[4], DamperForce = new double[4]; // [front heave/left, front roll/right, rear heave/left, rear roll/right]
        public double[] RockerTheta = new double[4];
        /// <summary>Rack travel (mm), the tyres' force on the rack (N, + pushes the rack +) and the steering wheel torque (N m, + towards a
        /// positive steering wheel angle).</summary>
        public double Rack, RackForce, SteeringTorque;
        /// <summary>Compliance steer and camber of each wheel (rad), road friction under each wheel, grade and bank (rad), the torque
        /// vectoring's left-right torque (N m at the wheel, + = more on the right) and reference yaw rate (rad/s), the steering assist
        /// torque (N m at the pinion), the front / rear line pressures (bar), the aero side force (N) and yaw / roll moments (N m),
        /// and the braking power at each wheel (W).</summary>
        public double[] CompSteer = new double[4], CompCamber = new double[4], RoadMu = { 1, 1, 1, 1 }, BrakePower = new double[4];
        public double Grade, Bank, TvDelta, YawRateRef, AssistTorque, PressureF, PressureR, SideForce, AeroYawMoment, AeroRollMoment;
    }

    public sealed partial class VehicleModel
    {
        public readonly Vehicle Veh; public readonly VehicleDerived D; public readonly VehicleTables T; public readonly SimSettings Sim;
        public readonly Pac2002[] Tyre = new Pac2002[4];
        public double M, Ms, Ixx, Iyy, Izz, Hs; // total mass, sprung, inertias, sprung CG height (m)
        public double[] Mw = new double[4], Xc = new double[4], Yc = new double[4]; // unsprung mass, corner x/y rel. sprung CG (m)
        public double[] Kt = new double[4], Ct = new double[4], Delta0 = new double[4], Rw = new double[4], Fz0 = new double[4], Iw = new double[4];
        public double[] WcZ0 = new double[4], CpX0 = new double[4], CpY0 = new double[4];
        public double XFront, XRear, ZCop; // rel. sprung CG (m)
        // element static data per axle: [axle][elem]
        readonly double[,] L0 = new double[2, 2], Preload = new double[2, 2];
        public double[] TbMax = new double[4];
        public double TbTotal; public bool BiasSourced; readonly SpringCurve[,] SpringCurves = new SpringCurve[2, 3];
        public bool[] Driven = new bool[4];
        public bool HubDrive;
        public double RelaxLen, VMinSlip = 3.0, VMinLat = 1.0;
        public double GripScaleTotal = 1;
        /// <summary>Air density used (kg/m³), wind in the track frame (m/s) and the race conditions (null = off).</summary>
        public double Rho; public Model.Conditions Cond;
        double windX, windY;
        public double WindX { get => windX; set { windX = value; if (NativeModel != null) NativeCore.ed_model_set_wind(NativeModel.Ptr, windX, windY); } }
        public double WindY { get => windY; set { windY = value; if (NativeModel != null) NativeCore.ed_model_set_wind(NativeModel.Ptr, windX, windY); } }
        public double[] RackSteerRev, RackGridRev;
        /// <summary>Steering rack degree of freedom: on / off, equivalent mass at the rack (kg: rack, pinion and the wheel assemblies about
        /// their steering axes), column stiffness and damping at the rack (N/m, N s/m), friction (N s/m), rack per steering-wheel radian (m),
        /// rack stop stiffness and damping, and the steering wheel command limit (mm of rack).</summary>
        public bool RackDof; public double RackMass = 1, RackK, RackC, RackFric, RackRp = 0.014, RackStopK, RackStopC, RackCmdLimit;
        public int Dof => RackDof ? 15 : 14;
        public double RackCommandLimit => RackDof ? RackCmdLimit : MaxRack;
        public double KappaTc = 0.12, KappaAbs = 0.12; public bool TcOn = true, AbsOn = true;
        /// <summary>Slip-angle-aware TC / ABS: the slip-ratio limit follows the friction ellipse of each tyre.</summary>
        public bool TcEllipse = true; public double EllN = 2; public readonly double[] TanAlphaRef = { 0.2, 0.2, 0.2, 0.2 };
        /// <summary>Motor torque envelope at the envelope SoC (per motor, electromagnetic), when the powertrain has electrical limits.</summary>
        public double[] EnvRpm, EnvNm;
        /// <summary>Aero at the static ride heights (used by quasi-static helpers) and whether the ride-height map is live.</summary>
        public AeroCoeffs AeroNominal; public bool AeroLive; public double AeroRefFront, AeroRefRear;
        // --- vehicle model depth (configurable functions, compliance, brakes, diff, torque vectoring, frame twist, aero side loads)
        public double XCop; public bool AeroSideOn;
        public bool TwistOn; public double TwK, TwC, TwShare = 0.5;
        public bool BrakeHyd, BrakeThermal; public double[] DiscM = new double[4], DiscCool = new double[4]; public double CoolPerSpeed, DiscCp = 480, AmbientC = 25, InitialDiscC = 80, BrakeKF, BrakeKR, PedalMax;
        public bool TvOn; public double[] SteerPerFy = new double[2], ToePerFx = new double[2], SteerPerMz = new double[2], CamberPerFy = new double[2]; public bool CompOn;
        public double[] ElemFric = new double[2], FricV = { 0.005, 0.005 };
        public bool RelaxSourced, AssistOn; public double AssistGain, SwInertia = 0.04;
        public double CdANom => AeroNominal.CdA; public double ClANom => AeroNominal.ClA;

        public VehicleModel(Vehicle v, VehicleTables tables, SimSettings sim)
        {
            Veh = v; T = tables; Sim = sim; D = VehicleDerived.Compute(v);
            TcOn = sim.TractionControl; AbsOn = sim.Abs; KappaTc = sim.TcSlip; KappaAbs = sim.TcSlip;
            var tf = TyreFactory.Build(v.Tyres, true, null);
            var tr = v.Tyres.RearOwnModel ? TyreFactory.Build(v.Tyres, false, null) : tf;
            Tyre[0] = Tyre[1] = tf; Tyre[2] = Tyre[3] = tr;
            TcEllipse = sim.TcFrictionEllipse; EllN = Math.Max(1, v.Tyres.TyreEllipseExponent);
            for (int i = 0; i < 4; i++) TanAlphaRef[i] = Math.Tan(Math.Max(1 * Geo.Deg, Tyre[i].AlphaRef));
            M = D.TotalMass; Ms = D.SprungMass; Ixx = D.SprungIxx; Iyy = D.SprungIyy; Izz = D.TotalIzz; Hs = D.SprungCG.Z / 1000.0;
            var cg = D.SprungCG;
            for (int i = 0; i < 4; i++)
            {
                var ct = T.C[i]; var w = ct.Weights(0, 0);
                Mw[i] = Math.Max(0.5, D.Unsprung[i]);
                CpX0[i] = CornerTable.E(ct.CpX, w); CpY0[i] = CornerTable.E(ct.CpY, w); WcZ0[i] = CornerTable.E(ct.WcZ, w);
                Xc[i] = (CpX0[i] - cg.X) / 1000; Yc[i] = (CpY0[i] - cg.Y) / 1000;
                var ty = Tyre[i];
                Kt[i] = v.Tyres.VerticalStiffnessOverride > 0 ? v.Tyres.VerticalStiffnessOverride * 1000 : ty.VerticalStiffness;
                Ct[i] = ty.VerticalDamping;
                Rw[i] = WcZ0[i] / 1000;
                Iw[i] = v.Tyres.WheelInertia;
            }
            // static loads: sprung weight split by the sprung CG over the contact patches, unsprung weight straight down
            {
                double xf = 0.5 * (CpX0[0] + CpX0[1]), xr = 0.5 * (CpX0[2] + CpX0[3]);
                double fr = (cg.X - xr) / (xf - xr); double Wsf = Ms * Geo.G * fr, Wsr = Ms * Geo.G * (1 - fr);
                double lf = (cg.Y - CpY0[1]) / (CpY0[0] - CpY0[1]), lr = (cg.Y - CpY0[3]) / (CpY0[2] - CpY0[3]);
                double[] ws = { Wsf * lf, Wsf * (1 - lf), Wsr * lr, Wsr * (1 - lr) };
                for (int i = 0; i < 4; i++) { Fz0[i] = ws[i] + Mw[i] * Geo.G; Delta0[i] = Fz0[i] / Kt[i]; }
            }
            XFront = (D.XFront - cg.X) / 1000; XRear = (D.XRear - cg.X) / 1000; ZCop = (v.CoP.Z - cg.Z) / 1000;
            AeroNominal = v.Aero.Nominal(1 - D.AeroRearFraction); AeroLive = v.Aero.Live; AeroRefFront = v.Aero.RefFrontRH; AeroRefRear = v.Aero.RefRearRH;
            // ambient / race conditions
            Rho = v.Aero.Rho; var cond = sim.Cond;
            if (cond != null && cond.Enabled)
            {
                Rho = cond.Density(); var w = cond.Wind(); WindX = w.x; WindY = w.y; Cond = cond;
                double g = Math.Max(0.05, cond.TrackGripPct / 100); foreach (var ty in Tyre.Distinct()) ty.GripScale *= g;
            }
            RelaxLen = v.Tyres.RelaxationLength;
            // drive
            var pt = v.Powertrain; HubDrive = pt.Type == DriveType.HubMotors;
            if (pt.EnvelopeInSolve && (pt.MaxPhaseCurrent > 0 || pt.MaxDcCurrent > 0 || pt.MaxMotorPower > 0) && pt.Ns > 0 && pt.SocV.Length > 1)
            {
                var ch = new EvChain(pt, Rw[2]); double rmax = Math.Max(1000, pt.RpmLimit); EnvRpm = Interp.Linspace(0, rmax, 61);
                EnvNm = EnvRpm.Select(r => ch.Envelope(r, pt.EnvelopeSoc, null, out _)).ToArray();
            }
            Driven[0] = Driven[1] = pt.Layout != DriveLayout.RearWheelDrive; Driven[2] = Driven[3] = pt.Layout != DriveLayout.FrontWheelDrive;
            for (int i = 0; i < 4; i++) if (Driven[i]) Iw[i] += pt.RotorInertia * pt.Ratio * pt.Ratio;
            // brakes: hydraulic capacity at max line pressure, split by the bias
            var b = v.Brakes; double tot = 2 * b.MaxTorque(true, b.MaxLinePressureBar) + 2 * b.MaxTorque(false, b.MaxLinePressureBar);
            TbMax[0] = TbMax[1] = b.BiasFront * tot / 2; TbMax[2] = TbMax[3] = (1 - b.BiasFront) * tot / 2; TbTotal = tot; BiasSourced = b.Bias.Active;
            for (int a = 0; a < 2; a++) { var spa = v.Springs(a == 0 ? "front" : "rear"); SpringCurves[a, 0] = new SpringCurve(spa.HeaveRate, spa.HeaveK); SpringCurves[a, 1] = new SpringCurve(spa.RollRate, spa.RollK); SpringCurves[a, 2] = new SpringCurve(spa.CornerRate, spa.CornerK); }
            // element statics and preloads so the static equilibrium is the design pose (zero travel)
            for (int a = 0; a < 2; a++) SetupElements(a);
            if (T.RackToSteer != null)
            {
                bool inc = T.RackToSteer[T.RackToSteer.Length - 1] > T.RackToSteer[0];
                RackSteerRev = inc ? T.RackToSteer : T.RackToSteer.Reverse().ToArray(); RackGridRev = inc ? T.RackGrid : T.RackGrid.Reverse().ToArray();
            }
            // steering rack DOF: the column compliance and the inertias reflected to the rack
            var st = v.Steering;
            RackDof = st.RackDof && T.RackToSteer != null && T.RackGrid != null && T.RackGrid.Length > 2 && st.RackMmPerRev > 0 && MaxRack > 0;
            RackCmdLimit = MaxRack * (1 + Math.Max(0, st.LockOvertravelPct) / 100);
            if (st.RackMmPerRev > 0) RackRp = st.RackMmPerRev / 1000 / (2 * Math.PI);
            if (RackDof)
            {
                int mid = T.RackGrid.Length / 2; double dSteer = Math.Abs((T.RackToSteer[mid + 1] - T.RackToSteer[mid - 1]) / ((T.RackGrid[mid + 1] - T.RackGrid[mid - 1]) / 1000)); // rad per m of rack
                RackMass = Math.Max(0.2, v.RackMass) + Math.Max(0, st.PinionInertia) / (RackRp * RackRp) + 2 * Math.Max(0, st.KingpinInertia) * dSteer * dSteer;
                RackK = Math.Max(1, st.ColumnStiffness) / (RackRp * RackRp); RackC = Math.Max(0, st.ColumnDamping) / (RackRp * RackRp); RackFric = Math.Max(0, st.RackFriction);
                RackStopK = 4 * RackK; RackStopC = 2 * 0.5 * Math.Sqrt((RackStopK + RackK) * RackMass);
            }
            SetupDepth();
            SyncNative();
        }

        /// <summary>The vehicle-model-depth parameters (precomputed for both engines).</summary>
        void SetupDepth()
        {
            var v = Veh; var cg = D.SprungCG;
            XCop = (v.CoP.X - cg.X) / 1000; var ae = v.Aero; AeroSideOn = ae.SideForceSource.Active || ae.YawMomentSource.Active || ae.RollMomentSource.Active;
            TwistOn = v.ChassisTorsion > 0; TwK = v.ChassisTorsion * Geo.Rad; TwC = Math.Max(0, v.ChassisTorsionDamping) * Geo.Rad;
            double xf = 0.5 * (CpX0[0] + CpX0[1]), xr = 0.5 * (CpX0[2] + CpX0[3]);
            TwShare = v.TwistFrontInertiaShare >= 0 ? Stats.Clamp(v.TwistFrontInertiaShare, 0.05, 0.95) : Stats.Clamp((cg.X - xr) / (xf - xr), 0.05, 0.95);
            var b = v.Brakes; BrakeHyd = b.Hydraulics; BrakeThermal = b.Thermal; PedalMax = Math.Max(0, b.MaxPedalForce);
            BrakeKF = b.TorquePerPa(true); BrakeKR = b.TorquePerPa(false);
            for (int i = 0; i < 4; i++) { DiscM[i] = Math.Max(0.05, i < 2 ? b.DiscMassFront : b.DiscMassRear); DiscCool[i] = Math.Max(0, i < 2 ? b.CoolingFront : b.CoolingRear); }
            CoolPerSpeed = Math.Max(0, b.CoolingPerSpeed); DiscCp = Math.Max(1, b.DiscSpecificHeat); AmbientC = b.AmbientC; InitialDiscC = b.InitialDiscC;
            var pt = v.Powertrain;
            TvOn = pt.TorqueVectoring && pt.Type != DriveType.SingleMotorDifferential && ((Driven[0] && Driven[1]) || (Driven[2] && Driven[3]));
            CompOn = false;
            for (int a = 0; a < 2; a++)
            {
                var sp = v.Springs(a == 0 ? "front" : "rear");
                SteerPerFy[a] = sp.SteerPerFy * Geo.Deg / 1000; ToePerFx[a] = sp.ToePerFx * Geo.Deg / 1000; SteerPerMz[a] = sp.SteerPerMz * Geo.Deg / 1000; CamberPerFy[a] = sp.CamberPerFy * Geo.Deg / 1000;
                CompOn |= SteerPerFy[a] != 0 || ToePerFx[a] != 0 || SteerPerMz[a] != 0 || CamberPerFy[a] != 0;
                ElemFric[a] = Math.Max(0, sp.ElementFriction); FricV[a] = Math.Max(1e-5, sp.FrictionVelocity);
            }
            RelaxSourced = v.Tyres.RelaxationSource.Active && RelaxLen > 0;
            AssistGain = Math.Max(0, v.Steering.AssistGain); AssistOn = RackDof && (AssistGain > 0 || v.Steering.AssistSource.Active); SwInertia = Math.Max(1e-4, v.Steering.SteeringWheelInertia);
        }
        /// <summary>Road-wheel steer (rad, mean of the front wheels, + left) at a rack travel (mm).</summary>
        public double SteerFor(double rackMm) => T.RackGrid == null || T.RackToSteer == null ? 0 : Interp.LinExtrap(rackMm, T.RackGrid, T.RackToSteer);
        double RelaxAt(double fz) => RelaxSourced ? Math.Max(0.01, Veh.Tyres.RelaxationSource.Eval(RelaxLen, "Fz", fz)) : RelaxLen;

        /// <summary>Static (design-pose) length of suspension element e = 2 * axle + k (k 0 = heave / left, 1 = roll / right), mm.</summary>
        public double StaticElementLength(int e) => L0[e / 2, e % 2];
        public double RackFor(double steerRad) => RackSteerRev == null ? 0 : Interp.LinExtrap(steerRad, RackSteerRev, RackGridRev);
        public double MaxRack => Veh.Steering.MaxRackTravel;

        // ------------------------------------------------------------------ suspension elements
        void ElementGeom(int a, double sLmm, double sRmm, out double[] len, out double[,] dLds, out double thL, out double thR)
        {
            len = new double[2]; dLds = new double[2, 2]; thL = thR = 0;
            var rk = T.Rockers[a];
            if (rk == null) return;
            thL = rk.ThetaFast(0, sLmm); thR = rk.ThetaFast(1, sRmm);
            double dthL = rk.DThetaDzFast(0, sLmm), dthR = rk.DThetaDzFast(1, sRmm);
            var dL = rk.Def(0); var dR = rk.Def(1);
            if (!rk.Corner)
            {
                var hL = rk.RotatePoint(0, dL.HevPnt, thL); var hR = rk.RotatePoint(1, dR.HevPnt, thR);
                var rL = rk.RotatePoint(0, dL.RolPnt, thL); var rR = rk.RotatePoint(1, dR.RolPnt, thR);
                var eh = hL - hR; len[0] = eh.Norm; eh = eh / len[0]; var er = rL - rR; len[1] = er.Norm; er = er / len[1];
                dLds[0, 0] = Vec3.Dot(eh, rk.DPointDTheta(0, hL)) * dthL; dLds[0, 1] = -Vec3.Dot(eh, rk.DPointDTheta(1, hR)) * dthR;
                dLds[1, 0] = Vec3.Dot(er, rk.DPointDTheta(0, rL)) * dthL; dLds[1, 1] = -Vec3.Dot(er, rk.DPointDTheta(1, rR)) * dthR;
            }
            else
            {
                var pL = rk.RotatePoint(0, dL.HevPnt, thL); var pR = rk.RotatePoint(1, dR.HevPnt, thR);
                var eL = pL - dL.RolPnt; len[0] = eL.Norm; eL = eL / len[0]; var eR = pR - dR.RolPnt; len[1] = eR.Norm; eR = eR / len[1];
                dLds[0, 0] = Vec3.Dot(eL, rk.DPointDTheta(0, pL)) * dthL; dLds[1, 1] = Vec3.Dot(eR, rk.DPointDTheta(1, pR)) * dthR;
            }
        }

        void SetupElements(int a)
        {
            var sp = Veh.Springs(a == 0 ? "front" : "rear");
            ElementGeom(a, 0, 0, out var len, out var dLds, out _, out _);
            L0[a, 0] = len[0]; L0[a, 1] = len[1];
            // a ride-height change: the static equilibrium is at wheel travel s0 = -offset (the body raised by the offset), so the
            // element forces needed there are found from the geometry at s0 and the springs' own force there is taken off the preload
            double s0 = -sp.RideHeightOffset;
            if (Math.Abs(s0) > 1e-9 && T.Rockers[a] != null)
            {
                ElementGeom(a, s0, s0, out var len0, out var dL0, out _, out _);
                int jL = 2 * a, jR = 2 * a + 1;
                double wl = Fz0[jL] - Mw[jL] * Geo.G, wr = Fz0[jR] - Mw[jR] * Geo.G;
                double[,] A0 = { { dL0[0, 0], dL0[1, 0] }, { dL0[0, 1], dL0[1, 1] } };
                var f0 = LinAlg.Solve(A0, new[] { -wl, -wr }) ?? new[] { 0.0, 0.0 };
                for (int e = 0; e < 2; e++)
                {
                    var curve = SpringCurves[a, T.Rockers[a].Corner ? 2 : e];
                    Preload[a, e] = f0[e] - curve.Force(L0[a, e] - len0[e]) + (T.Rockers[a].Corner ? 0 : (e == 0 ? sp.HeavePreloadOffset * sp.HeaveK : sp.RollPreloadOffset * sp.RollK));
                }
                return;
            }
            // sprung corner loads to carry at zero travel
            int iL = 2 * a, iR = 2 * a + 1;
            double WL = Fz0[iL] - Mw[iL] * Geo.G, WR = Fz0[iR] - Mw[iR] * Geo.G;
            // Q (generalised force on wheel, + = pushing the wheel up) must equal -W at static; ARB carries nothing at static.
            if (T.Rockers[a] == null) { Preload[a, 0] = WL; Preload[a, 1] = WR; return; }
            double[,] A = { { dLds[0, 0], dLds[1, 0] }, { dLds[0, 1], dLds[1, 1] } };
            var f = LinAlg.Solve(A, new[] { -WL, -WR });
            if (f == null) { f = new[] { 0.0, 0.0 }; }
            Preload[a, 0] = f[0] + (T.Rockers[a].Corner ? 0 : sp.HeavePreloadOffset * sp.HeaveK); Preload[a, 1] = f[1] + (T.Rockers[a].Corner ? 0 : sp.RollPreloadOffset * sp.RollK);
        }

        /// <summary>Generalised suspension forces on the two wheels of an axle (N, + pushes the wheel up relative to the body).</summary>
        void AxleForces(int a, double sL, double sR, double vL, double vR, double[] Q, ModelOut o)
        {
            var sp = Veh.Springs(a == 0 ? "front" : "rear");
            int iL = 2 * a, iR = iL + 1;
            double sLmm = sL * 1000, sRmm = sR * 1000;
            Q[iL] = 0; Q[iR] = 0;
            if (T.Rockers[a] == null)
            {
                // direct wheel-rate fallback (no rocker data): corner rate at the wheel
                Q[iL] = -Fz0Sprung(iL) - SpringCurves[a, 2].Force(sLmm) + sp.CornerDamper.Force(-vL);
                Q[iR] = -Fz0Sprung(iR) - SpringCurves[a, 2].Force(sRmm) + sp.CornerDamper.Force(-vR);
            }
            else
            {
                ElementGeom(a, sLmm, sRmm, out var len, out var dLds, out var thL, out var thR);
                bool corner = T.Rockers[a].Corner;
                for (int e = 0; e < 2; e++)
                {
                    var curve = SpringCurves[a, corner ? 2 : e];
                    var damper = corner ? sp.CornerDamper : (e == 0 ? sp.HeaveDamper : sp.RollDamper);
                    double vel = dLds[e, 0] * vL + dLds[e, 1] * vR; // m/s (dL/ds dimensionless)
                    double fs = curve.Force(L0[a, e] - len[e]) + Preload[a, e];
                    double fd = -damper.Force(vel);
                    if (ElemFric[a] > 0) fd -= ElemFric[a] * Tanh(vel / FricV[a]);
                    double F = fs + fd; // + = compression (pushes the ends apart)
                    Q[iL] += F * dLds[e, 0]; Q[iR] += F * dLds[e, 1];
                    if (o != null) { int k2 = 2 * a + e; o.ElemLen[k2] = len[e]; o.ElemVel[k2] = vel; o.ElemForce[k2] = F; o.DamperForce[k2] = fd; }
                }
                if (o != null) { o.RockerTheta[iL] = thL; o.RockerTheta[iR] = thR; }
            }
            // anti-roll bar (wheel rate per side for opposite motion)
            if (sp.ArbWheelRate > 0) { double fa = 0.5 * sp.ArbWheelRate * (sLmm - sRmm); Q[iL] -= fa; Q[iR] += fa; }
            // bump and droop stops at the wheel
            Q[iL] += Stops(sp, sLmm); Q[iR] += Stops(sp, sRmm);
        }
        double Fz0Sprung(int i) => Fz0[i] - Mw[i] * Geo.G;

        /// <summary>Static suspension forces of an axle at wheel travels (mm, + bump), as the time-domain model applies them: the
        /// generalised force on each wheel (N, + pushes the wheel up relative to the body; the wheel load carried by the
        /// suspension is -Q) from the springs (maps and preloads), anti-roll bar and bump / droop stops, with the two element
        /// lengths (mm: heave and roll elements, or the left and right coil-overs).</summary>
        public void SuspensionForces(int axle, double sLmm, double sRmm, out double qL, out double qR, double[] elemLen = null)
        {
            var Q = new double[4]; var o = new ModelOut();
            AxleForces(axle, sLmm / 1000, sRmm / 1000, 0, 0, Q, o);
            qL = Q[2 * axle]; qR = Q[2 * axle + 1];
            if (elemLen != null && elemLen.Length >= 2) { elemLen[0] = o.ElemLen[2 * axle]; elemLen[1] = o.ElemLen[2 * axle + 1]; }
        }
        /// <summary>Generalised suspension forces on the two wheels of an axle (N, + pushes the wheel up relative to the body) at wheel
        /// travels (m, + bump) and travel rates (m/s, + bump): springs, preloads, dampers, anti-roll bar and stops, as the time-domain model applies them.</summary>
        public (double qL, double qR) AxleForcesAt(int axle, double sL, double sR, double vL, double vR)
        {
            var Q = new double[4]; AxleForces(axle, sL, sR, vL, vR, Q, null); return (Q[2 * axle], Q[2 * axle + 1]);
        }
        /// <summary>Suspension rates of an axle at the wheel from the model itself (springs or their maps, rockers, ARB, stops):
        /// heave = per-wheel rate with both wheels moving together, roll = per-wheel rate with the wheels moving opposite (N/m),
        /// and the matching low-speed damping (N s/m) at wheel travel s (m).</summary>
        public (double heave, double roll, double cHeave, double cRoll) WheelRates(int a, double s = 0, double ds = 0.0005, double dv = 0.02)
        {
            var q1 = new double[4]; var q2 = new double[4]; int iL = 2 * a;
            AxleForces(a, s + ds, s + ds, 0, 0, q1, null); AxleForces(a, s - ds, s - ds, 0, 0, q2, null); double kh = -(q1[iL] - q2[iL]) / (2 * ds);
            AxleForces(a, s + ds, s - ds, 0, 0, q1, null); AxleForces(a, s - ds, s + ds, 0, 0, q2, null); double kr = -(q1[iL] - q2[iL]) / (2 * ds);
            AxleForces(a, s, s, dv, dv, q1, null); AxleForces(a, s, s, -dv, -dv, q2, null); double ch = -(q1[iL] - q2[iL]) / (2 * dv);
            AxleForces(a, s, s, dv, -dv, q1, null); AxleForces(a, s, s, -dv, dv, q2, null); double cr = -(q1[iL] - q2[iL]) / (2 * dv);
            return (kh, kr, ch, cr);
        }
        internal static double Stops(AxleSprings sp, double smm)
        {
            double f = 0;
            if (smm > sp.BumpStopTravel) { double d = smm - sp.BumpStopTravel; f -= sp.BumpStopForce.Active ? sp.BumpStopForce.Eval(sp.BumpStopRate * d * (1 + d / 10), "x", d) : sp.BumpStopRate * d * (1 + d / 10); }
            if (smm < sp.DroopLimit) { double d = sp.DroopLimit - smm; f += sp.ReboundStopRate * d; }
            return f;
        }

        // ------------------------------------------------------------------ powertrain
        public double MotorRpm(double omegaWheel) => Math.Abs(omegaWheel) * Veh.Powertrain.Ratio * 60 / (2 * Math.PI);
        /// <summary>Motor iron + rotor (+ spin) loss reflected to the hub as a drag torque D = Td G / eta (N m), opposing rotation (DaveLap3D drag_in_solve).</summary>
        public double MotorDragHub(int i, double omegaWheel)
        {
            var pt = Veh.Powertrain; if (!Driven[i] || !pt.MotorDragInSolve || Math.Abs(omegaWheel) < 1e-3) return 0;
            int nDriven = Driven.Count(d => d); double share = pt.Type == DriveType.SingleMotorDifferential ? (double)pt.Motors / nDriven : 1.0;
            double td = EvChain.DragTorque(pt, MotorRpm(omegaWheel));
            double d = td * pt.Ratio / Math.Max(0.5, pt.Efficiency) * share;
            return Math.Abs(omegaWheel) < 0.5 ? d * omegaWheel / 0.5 : d * Math.Sign(omegaWheel);
        }

        /// <summary>Limited-slip differential on a single-motor axle (after Open Car Dynamics, TUM FTM, drivetrain_rwd_lsd): the
        /// locking torque M = tanh(w_diff) max(lock |T_in|, preload) moves torque from the faster to the slower wheel, with
        /// w_diff = (w_left - w_right) / 2 and the lock ratio for drive (T_in &gt; 0) or coast. Off (all zero) = open differential.</summary>
        public void ApplyLsd(double[] Tdrive, double[] x)
        {
            var pt = Veh.Powertrain;
            if (pt.Type != DriveType.SingleMotorDifferential) return;
            bool visc = pt.Diff != DiffKind.OpenOrLsd; double cv = pt.Diff == DiffKind.Locked ? pt.SpoolCoupling : pt.ViscousCoupling;
            if (!visc && pt.LsdPreload <= 0 && pt.LsdLockDrive <= 0 && pt.LsdLockCoast <= 0) return;
            for (int a = 0; a < 2; a++)
            {
                int iL = 2 * a, iR = iL + 1; if (!Driven[iL] || !Driven[iR]) continue;
                double wd = 0.5 * (x[S.Om + iL] - x[S.Om + iR]), m;
                if (visc) m = cv * wd;
                else { double tin = Tdrive[iL] + Tdrive[iR], lk = tin > 0 ? pt.LsdLockDrive : pt.LsdLockCoast; m = Tanh(wd) * Math.Max(lk * Math.Abs(tin), pt.LsdPreload); }
                Tdrive[iL] -= m; Tdrive[iR] += m;
            }
        }
        /// <summary>tanh from exp, as in the C++ core (the same operations in both engines).</summary>
        public static double Tanh(double v) { if (v > 20) return 1; if (v < -20) return -1; return 1 - 2 / (Math.Exp(2 * v) + 1); }

        public double MaxWheelTorque(int i, double omega)
        {
            if (!Driven[i]) return 0; var pt = Veh.Powertrain;
            int nDriven = Driven.Count(d => d); double perMotorShare = pt.Type == DriveType.SingleMotorDifferential ? (double)pt.Motors / nDriven : 1.0;
            double rpm = MotorRpm(omega), t = pt.MaxTorqueAt(rpm);
            if (EnvRpm != null) t = Math.Min(t, Interp.Lin(rpm, EnvRpm, EnvNm));
            return t * perMotorShare * pt.Ratio * pt.Efficiency;
        }

        // ------------------------------------------------------------------ main derivative
        /// <summary>Tyre forces with the road friction mu by the similarity method: the slips are divided by mu and the forces
        /// multiplied by it, so the cornering stiffness stays and the limit scales.</summary>
        void TyreF(int i, bool left, double kappa, double alpha, double camber, double fz, double mu, out double fx, out double fy, out double mz)
        {
            if (Math.Abs(mu - 1) < 1e-12) { Tyre[i].VehicleForces(left, kappa, alpha, camber, fz, out fx, out fy, out mz); return; }
            double m = Math.Max(0.05, mu);
            Tyre[i].VehicleForces(left, kappa / m, Math.Atan(Math.Tan(alpha) / m), camber, fz, out fx, out fy, out mz);
            fx *= m; fy *= m; mz *= m;
        }

        public void Derivative(double[] x, Controls c, double[] dx, ModelOut o = null, double roadZ0 = 0, double roadZ1 = 0, double roadZ2 = 0, double roadZ3 = 0, RoadEnv env = null)
        {
            var nh = NativeModel;
            if (nh != null && x.Length >= S.N && dx.Length >= S.N)
            {
                var ob = o != null ? NativeCore.OutBuffer() : null;
                var road = roadZ0 != 0 || roadZ1 != 0 || roadZ2 != 0 || roadZ3 != 0 ? new[] { roadZ0, roadZ1, roadZ2, roadZ3 } : null;
                double[] eb = null; if (env != null && env.Active) { eb = new double[RoadEnv.N]; env.Pack(eb); }
                NativeCore.ed_derivative_env(nh.Ptr, x, ref c, dx, ob, road, eb); GC.KeepAlive(nh);
                if (o != null) NativeCore.UnpackOut(ob, o);
                return;
            }
            bool envOn = env != null && env.Active;
            double u = x[S.U], v = x[S.V], r = x[S.R], psi = x[S.Psi];
            double Z = x[S.Z], Wz = x[S.W], phi = x[S.Phi], p = x[S.P], th = x[S.Theta], q = x[S.Q];
            // frame twist: the front and rear of the sprung mass roll apart by the twist angle (mean roll = phi)
            double tw = TwistOn ? x[S.Tw] : 0, twd = TwistOn ? x[S.TwD] : 0;
            double phiF = phi + (1 - TwShare) * tw, phiR = phi - TwShare * tw, pF = p + (1 - TwShare) * twd, pR = p - TwShare * twd;
            double sphF = Math.Sin(phiF), cphF = Math.Cos(phiF), sphR = Math.Sin(phiR), cphR = Math.Cos(phiR), sth = Math.Sin(th), cth = Math.Cos(th);
            var Qs = new double[4]; var s = new double[4]; var sd = new double[4];
            for (int i = 0; i < 4; i++)
            {
                double sph = i < 2 ? sphF : sphR, cph = i < 2 ? cphF : cphR, pp = i < 2 ? pF : pR;
                double zb = Z - Xc[i] * sth + Yc[i] * sph, zbd = Wz - Xc[i] * cth * q + Yc[i] * cph * pp;
                s[i] = x[S.ZW + i] - zb; sd[i] = x[S.ZWd + i] - zbd;
            }
            AxleForces(0, s[0], s[1], sd[0], sd[1], Qs, o); AxleForces(1, s[2], s[3], sd[2], sd[3], Qs, o);
            // steering: the wheel command (or, steering by torque, the steering wheel's own state) and the rack
            bool byTorque = RackDof && c.SteerByTorque > 0.5;
            double swCmd = byTorque ? x[S.Sw] : c.Rack, swRate = byTorque ? x[S.SwD] : c.RackRate;
            double rackCmd = byTorque ? swCmd : Stats.Clamp(swCmd, -RackCommandLimit, RackCommandLimit);
            double rack = Stats.Clamp(RackDof ? x[S.Rack] : c.Rack, -MaxRack, MaxRack), rackQ = 0;
            double sumFx = 0, sumFy = 0, Mzsum = 0, sumFbody = 0, MxF = 0, MxR = 0, My = 0;
            // the road: gravity in the car's axes from the grade and banking at the track's heading
            double gxv = 0, gyv = 0, gz = Geo.G;
            if (envOn)
            {
                double cg = Math.Cos(env.Grade), gxr = -Geo.G * Math.Sin(env.Grade), gyr = -Geo.G * cg * Math.Sin(env.Bank); gz = Geo.G * cg * Math.Cos(env.Bank);
                double dp = psi - env.Heading, cdp = Math.Cos(dp), sdp = Math.Sin(dp);
                gxv = gxr * cdp + gyr * sdp; gyv = -gxr * sdp + gyr * cdp;
            }
            // air velocity relative to the car (wind in the track frame)
            double wx = envOn && env.WindSet ? env.WindX : WindX, wy = envOn && env.WindSet ? env.WindY : WindY;
            double ua = u, va = v;
            if (wx != 0 || wy != 0) { double cps = Math.Cos(psi), sps = Math.Sin(psi); ua = u - (wx * cps + wy * sps); va = v - (-wx * sps + wy * cps); }
            double rho = Rho, q2 = 0.5 * rho * ua * ua;
            double frh = AeroRefFront + 1000 * (Z - XFront * sth), rrh = AeroRefRear + 1000 * (Z - XRear * sth);
            double yawAero = Math.Atan2(va, Math.Max(Math.Abs(ua), 1)) * Geo.Rad;
            var ac = AeroLive ? Veh.Aero.At(frh, rrh, yawAero, 1 - D.AeroRearFraction, ua) : AeroNominal;
            double drag = q2 * ac.CdA * Math.Sign(ua), down = q2 * ac.ClA;
            double aeroRear = 1 - ac.FrontShare;
            double fSide = 0, mAeroYaw = 0, mAeroRoll = 0;
            if (AeroSideOn)
            {
                var ae = Veh.Aero; fSide = q2 * ae.SideForceSource.Eval(0, "yaw", yawAero);
                mAeroYaw = q2 * ae.YawMomentSource.Eval(0, "yaw", yawAero) + XCop * fSide; mAeroRoll = q2 * ae.RollMomentSource.Eval(0, "yaw", yawAero) - ZCop * fSide;
            }
            double throttle = Stats.Clamp(c.Throttle, 0, 1), brake = Stats.Clamp(c.Brake, 0, 1);
            double biasNow = BiasSourced ? Veh.Brakes.BiasAt(u) : 0;
            double pFront = 0, pRear = 0;
            if (BrakeHyd) { var lp = Veh.Brakes.LinePressures(brake * PedalMax); pFront = lp.front; pRear = lp.rear; }
            // drive torque request and power limit
            var Tdrive = new double[4]; double pmech = 0;
            for (int i = 0; i < 4; i++) { Tdrive[i] = throttle * MaxWheelTorque(i, x[S.Om + i]); pmech += Tdrive[i] * Math.Max(0, x[S.Om + i]); }
            double plim = Veh.Powertrain.PowerLimitKw * 1000 * Veh.Powertrain.Efficiency * (Cond != null ? Cond.PowerFactor(u * 3.6) : 1);
            if (pmech > plim && pmech > 0) { double f = plim / pmech; for (int i = 0; i < 4; i++) Tdrive[i] *= f; pmech = plim; }
            ApplyLsd(Tdrive, x);
            // torque vectoring: a yaw-rate PI moves torque across each driven axle
            double tvDelta = 0, rRef = 0, tvE = 0; bool tvSat = false;
            if (TvOn)
            {
                var pt = Veh.Powertrain; double L = XFront - XRear, uu = Math.Max(Math.Abs(u), 1), kus = pt.TvUndersteerDegPerG * Geo.Deg / Geo.G;
                rRef = u * SteerFor(rack) / (L + kus * u * u); double lim = pt.TvMuLimit * Geo.G / uu; rRef = Stats.Clamp(rRef, -lim, lim);
                tvE = rRef - r; double raw = pt.TvKp * tvE + pt.TvKi * x[S.TvI];
                tvDelta = Stats.Clamp(raw, -pt.TvMaxDelta, pt.TvMaxDelta); tvSat = Math.Abs(raw) > pt.TvMaxDelta && Math.Sign(raw) == Math.Sign(tvE);
                if (Math.Abs(u) < 3) { tvDelta = 0; tvSat = true; }
                bool fr = Driven[0] && Driven[1], rr = Driven[2] && Driven[3];
                for (int a = 0; a < 2; a++)
                {
                    if (a == 0 ? !fr : !rr) continue; double sh = fr && rr ? (a == 0 ? pt.TvFrontShare : 1 - pt.TvFrontShare) : 1;
                    int iL = 2 * a, iR = iL + 1; double tl = Tdrive[iL] - 0.5 * tvDelta * sh, tr = Tdrive[iR] + 0.5 * tvDelta * sh;
                    double ml = MaxWheelTorque(iL, x[S.Om + iL]), mr = MaxWheelTorque(iR, x[S.Om + iR]);
                    Tdrive[iL] = Stats.Clamp(tl, -ml, ml); Tdrive[iR] = Stats.Clamp(tr, -mr, mr);
                }
            }
            var Fz = new double[4]; var FxB = new double[4]; var FyB = new double[4]; var J = new double[4]; double pmAct = 0;
            for (int i = 0; i < 4; i++)
            {
                var ct = T.C[i]; var w = ct.Weights(s[i] * 1000, ct.Steered ? rack : 0); int ax = i / 2;
                double nx = CornerTable.E(ct.Nx, w), ny = CornerTable.E(ct.Ny, w), nz = CornerTable.E(ct.Nz, w);
                double cpx = (CornerTable.E(ct.CpX, w) - D.SprungCG.X) / 1000, cpy = (CornerTable.E(ct.CpY, w) - D.SprungCG.Y) / 1000;
                double dxds = CornerTable.E(ct.dCpX, w), dyds = CornerTable.E(ct.dCpY, w), dwxds = CornerTable.E(ct.dWcX, w);
                bool left = ct.Left;
                double delta = VehicleTables.Heading(nx, ny, left);
                double sph = i < 2 ? sphF : sphR, cph = i < 2 ? cphF : cphR, pp = i < 2 ? pF : pR;
                double nz1 = ny * sph + nz * cph; double nz2 = -nx * sth + nz1 * cth;
                double camber = -Math.Asin(Stats.Clamp(nz2, -1, 1));
                double rz = -Hs - Z;
                double vcx = u + q * rz - r * cpy + dxds * sd[i], vcy = v + r * cpx - pp * rz + dyds * sd[i];
                double rn = Math.Sqrt(nx * nx + ny * ny);
                double cd = left ? ny / rn : -ny / rn, sdl = left ? -nx / rn : nx / rn;
                double vxw = vcx * cd + vcy * sdl, vyw = -vcx * sdl + vcy * cd;
                double alphaSS = Math.Atan2(-vyw, Math.Max(Math.Abs(vxw), VMinLat));
                double alpha = RelaxLen > 0 ? x[S.Alpha + i] : alphaSS;
                double fz = Kt[i] * (Delta0[i] - (x[S.ZW + i] - (i == 0 ? roadZ0 : i == 1 ? roadZ1 : i == 2 ? roadZ2 : roadZ3))) - Ct[i] * x[S.ZWd + i];
                if (fz < 0) fz = 0; Fz[i] = fz;
                double Re = Rw[i] - (fz - Fz0[i]) / Kt[i];
                double om = x[S.Om + i];
                double kappa = (om * Re - vxw) / Math.Max(Math.Abs(vxw), VMinSlip);
                kappa = Stats.Clamp(kappa, -1, 1);
                double mu = envOn ? env.Mu[i] : 1;
                double td = Tdrive[i];
                double ell = 1;
                if (TcEllipse) { double ra = Math.Abs(Math.Tan(alpha)) / TanAlphaRef[i]; ell = Math.Max(0.3, ra >= 1 ? 0 : EllN == 2 ? Math.Sqrt(1 - ra * ra) : Math.Pow(1 - Math.Pow(ra, EllN), 1 / EllN)); }
                double kTc = KappaTc * ell, kAbs = KappaAbs * ell;
                if (TcOn && td > 0 && kappa > kTc) td *= Math.Max(0, 1 - (kappa - kTc) / 0.04);
                double tb = BrakeHyd ? (i < 2 ? pFront * BrakeKF : pRear * BrakeKR) : brake * (BiasSourced ? (i < 2 ? biasNow : 1 - biasNow) * TbTotal / 2 : TbMax[i]);
                if (BrakeThermal) tb *= Math.Max(0, Veh.Brakes.PadMuFactor.Eval(1, "T", x[S.Tb + i]));
                if (AbsOn && tb > 0 && kappa < -kAbs) tb *= Math.Max(0, 1 - (-kappa - kAbs) / 0.04);
                pmAct += td * Math.Max(0, om);
                double fx, fy, mz; TyreF(i, left, kappa, alpha, camber, fz, mu, out fx, out fy, out mz);
                // compliance steer and camber (K&C values), from a first evaluation of the forces
                double dSteer = 0, dCamber = 0;
                if (CompOn)
                {
                    double sideK = left ? 1 : -1;
                    dSteer = SteerPerFy[ax] * fy - sideK * ToePerFx[ax] * fx + SteerPerMz[ax] * mz; dCamber = -sideK * CamberPerFy[ax] * fy;
                    double cS = Math.Cos(dSteer), sS = Math.Sin(dSteer); double cd2 = cd * cS - sdl * sS, sd2 = sdl * cS + cd * sS; cd = cd2; sdl = sd2; delta += dSteer;
                    vxw = vcx * cd + vcy * sdl; vyw = -vcx * sdl + vcy * cd;
                    alphaSS = Math.Atan2(-vyw, Math.Max(Math.Abs(vxw), VMinLat)); if (RelaxLen <= 0) alpha = alphaSS;
                    kappa = Stats.Clamp((om * Re - vxw) / Math.Max(Math.Abs(vxw), VMinSlip), -1, 1); camber += dCamber;
                    TyreF(i, left, kappa, alpha, camber, fz, mu, out fx, out fy, out mz);
                }
                double fxb = fx * cd - fy * sdl, fyb = fx * sdl + fy * cd;
                FxB[i] = fxb; FyB[i] = fyb; Fz[i] = fz;
                if (ct.Steered)
                {
                    double dX = ct.DRack(ct.CpX, w), dY = ct.DRack(ct.CpY, w), dZ = ct.DRack(ct.CpZ, w), dnx = ct.DRack(ct.Nx, w), dny = ct.DRack(ct.Ny, w);
                    double d0 = VehicleTables.Heading(nx, ny, left), dDelta = (VehicleTables.Heading(nx + 0.1 * dnx, ny + 0.1 * dny, left) - d0) / 0.1;
                    rackQ += fxb * dX + fyb * dY + fz * dZ + mz * dDelta * 1000;
                }
                double dxEff = (!HubDrive && Driven[i] && td > tb) ? dwxds : dxds;
                J[i] = -(fxb * dxEff + fyb * dyds);
                dx[S.ZW + i] = x[S.ZWd + i];
                dx[S.ZWd + i] = (fz - Mw[i] * gz + Qs[i] - J[i]) / Mw[i];
                double rr = Veh.Tyres.RollingResistance * fz * Re * Math.Sign(om);
                double tbs = om > 0.5 ? tb : om < -0.5 ? -tb : tb * om / 0.5;
                double mdrag = MotorDragHub(i, om);
                dx[S.Om + i] = (td - tbs - fx * Re - rr - mdrag) / Iw[i];
                double rl = RelaxAt(fz);
                dx[S.Alpha + i] = RelaxLen > 0 ? (Math.Abs(vxw) + 0.5) / rl * (alphaSS - x[S.Alpha + i]) : 0;
                // disc temperature: braking power in, convection out
                double pBrake = tbs * om; if (pBrake < 0) pBrake = -pBrake;
                dx[S.Tb + i] = BrakeThermal ? (pBrake - (DiscCool[i] + CoolPerSpeed * Math.Abs(u)) * (x[S.Tb + i] - AmbientC)) / (DiscM[i] * DiscCp) : 0;
                double Fb = -Qs[i] + J[i];
                sumFx += fxb; sumFy += fyb; Mzsum += cpx * fyb - cpy * fxb + mz; sumFbody += Fb;
                double mxi = cpy * Fb - rz * fyb; if (i < 2) MxF += mxi; else MxR += mxi;
                My += rz * fxb - cpx * Fb;
                if (o != null)
                {
                    o.Fz[i] = fz; o.Fx[i] = fx; o.Fy[i] = fy; o.Mz[i] = mz; o.Alpha[i] = alpha; o.Kappa[i] = kappa; o.Camber[i] = camber; o.Steer[i] = delta;
                    o.Travel[i] = s[i]; o.TravelRate[i] = sd[i]; o.Jack[i] = J[i]; o.SuspForce[i] = -Qs[i]; o.DriveT[i] = td; o.BrakeT[i] = tbs; o.FxBody[i] = fxb; o.FyBody[i] = fyb;
                    o.CompSteer[i] = dSteer; o.CompCamber[i] = dCamber; o.RoadMu[i] = mu; o.BrakePower[i] = pBrake;
                }
            }
            // translational (full mass), yaw
            double ax_ = (sumFx - drag - 0) / M, ay = (sumFy + fSide) / M;
            dx[S.U] = ax_ + v * r + gxv; dx[S.V] = ay - u * r + gyv; dx[S.R] = (Mzsum + mAeroYaw) / Izz;
            dx[S.X] = u * Math.Cos(psi) - v * Math.Sin(psi); dx[S.Y] = u * Math.Sin(psi) + v * Math.Cos(psi); dx[S.Psi] = r;
            for (int i = 0; i < 4; i++)
            {
                double rzw = (WcZ0[i] - D.SprungCG.Z) / 1000, mi = rzw * Mw[i] * ay;
                if (i < 2) MxF += mi; else MxR += mi;
                My += rzw * (-Mw[i] * ax_);
            }
            MxF += mAeroRoll * ac.FrontShare; MxR += mAeroRoll * (1 - ac.FrontShare);
            double downF = down * (1 - aeroRear), downR = down * aeroRear;
            My += ZCop * (-drag) + XFront * downF + XRear * downR;
            dx[S.Z] = Wz; dx[S.W] = (sumFbody - Ms * gz - down) / Ms;
            dx[S.Phi] = p; dx[S.P] = (MxF + MxR) / Ixx;
            if (TwistOn)
            {
                double mt = TwK * tw + TwC * twd; dx[S.Tw] = twd;
                dx[S.TwD] = (MxF - mt) / (TwShare * Ixx) - (MxR + mt) / ((1 - TwShare) * Ixx);
            }
            else { dx[S.Tw] = 0; dx[S.TwD] = 0; }
            dx[S.Theta] = q; dx[S.Q] = My / Iyy;
            // steering rack: column spring and damper from the steering wheel, assist, tyre forces, friction, rack stops
            double fCol = 0, fAssist = 0;
            if (RackDof)
            {
                double xr = x[S.Rack], vr = x[S.RackV];
                fCol = (RackK * (rackCmd - xr) + RackC * (swRate - vr)) * 1e-3;
                if (AssistOn) fAssist = Veh.Steering.AssistSource.Eval(AssistGain, "v", Math.Abs(u) * 3.6) * fCol;
                double over = Math.Abs(xr) - MaxRack, fStop = over > 0 ? -Math.Sign(xr) * RackStopK * over * 1e-3 - RackStopC * vr * 1e-3 : 0;
                dx[S.Rack] = vr; dx[S.RackV] = (fCol + fAssist + rackQ + fStop - RackFric * vr * 1e-3) / RackMass * 1000;
            }
            else { dx[S.Rack] = 0; dx[S.RackV] = 0; fCol = -rackQ; }
            // the steering wheel (steering by torque): the driver's torque against the column
            if (byTorque) { dx[S.Sw] = x[S.SwD]; dx[S.SwD] = (c.SteerTorque / RackRp - fCol) / (SwInertia / (RackRp * RackRp)) * 1000; }
            else { dx[S.Sw] = 0; dx[S.SwD] = 0; }
            dx[S.TvI] = TvOn && !tvSat ? tvE : 0;
            double pm = pmAct;
            double pe = ElectricalPower(pm, x);
            dx[S.Energy] = pe;
            if (o != null)
            {
                o.Rack = rack; o.RackForce = rackQ; o.SteeringTorque = fCol * RackRp;
                o.Ax = ax_; o.Ay = ay; o.YawMoment = Mzsum + mAeroYaw; o.FxTotal = sumFx; o.FyTotal = sumFy; o.Beta = Math.Atan2(v, Math.Max(Math.Abs(u), 0.1)); o.Drag = drag; o.Down = down; o.FrontRH = frh; o.RearRH = rrh; o.ClA = ac.ClA; o.CdA = ac.CdA; o.AeroFront = ac.FrontShare; o.PowerMech = pm; o.PowerElec = pe;
                double ltf = 0.5 * (Fz[1] - Fz[0]), ltr = 0.5 * (Fz[3] - Fz[2]);
                o.LltdFront = Math.Abs(ltf + ltr) > 0.05 * M * Geo.G ? ltf / (ltf + ltr) : double.NaN;
                o.Grade = envOn ? env.Grade : 0; o.Bank = envOn ? env.Bank : 0; o.TvDelta = tvDelta; o.YawRateRef = rRef; o.AssistTorque = fAssist * RackRp;
                o.PressureF = BrakeHyd ? pFront / 1e5 : brake * Veh.Brakes.MaxLinePressureBar; o.PressureR = BrakeHyd ? pRear / 1e5 : brake * Veh.Brakes.MaxLinePressureBar;
                o.SideForce = fSide; o.AeroYawMoment = mAeroYaw; o.AeroRollMoment = mAeroRoll;
            }
        }

        public double ElectricalPower(double pmech, double[] x)
        {
            if (pmech <= 0) return 0;
            var pt = Veh.Powertrain; double loss = 0; int nm = Math.Max(1, pt.Motors);
            double omAvg = 0; int nd = 0; for (int i = 0; i < 4; i++) if (Driven[i]) { omAvg += Math.Abs(x[S.Om + i]); nd++; }
            omAvg /= Math.Max(1, nd);
            double rpm = MotorRpm(omAvg), tm = pmech / Math.Max(1, omAvg * pt.Ratio) / nm; // per motor torque
            double I = tm * pt.Kt; loss += nm * (1.5 * I * I * pt.WindingR + Interp.Lin(rpm, pt.RotLossRpm, pt.RotLossW));
            return (pmech / pt.Efficiency + loss) * (1 + pt.InverterLoss);
        }

        /// <summary>State at static equilibrium travelling straight at speed u.</summary>
        public double[] InitialState(double u, double x0 = 0, double y0 = 0, double psi0 = 0)
        {
            var x = new double[S.N]; x[S.X] = x0; x[S.Y] = y0; x[S.Psi] = psi0; x[S.U] = u;
            for (int i = 0; i < 4; i++) { x[S.Om + i] = u / Rw[i]; x[S.Tb + i] = InitialDiscC; }
            return x;
        }

        public void Rk4(double[] x, Controls c, double dt, double[] k1, double[] k2, double[] k3, double[] k4, double[] tmp, Func<double, double, double, double, double[]> road = null)
        {
            int n = x.Length;
            Derivative(x, c, k1);
            for (int i = 0; i < n; i++) tmp[i] = x[i] + 0.5 * dt * k1[i];
            Derivative(tmp, c, k2);
            for (int i = 0; i < n; i++) tmp[i] = x[i] + 0.5 * dt * k2[i];
            Derivative(tmp, c, k3);
            for (int i = 0; i < n; i++) tmp[i] = x[i] + dt * k3[i];
            Derivative(tmp, c, k4);
            for (int i = 0; i < n; i++) x[i] += dt / 6.0 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
        }
    }
}
