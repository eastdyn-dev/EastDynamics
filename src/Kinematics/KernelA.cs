// EastDynamics - double-wishbone corner kinematics.
// A line-for-line port of the team's validated "Phase 1 kinematic solver (Front/Rear).py" (Kernel A) and the
// kinematics_engine wrappers (sweeps, combined heave+roll, pitch centre, Ackermann metrics). Conventions are kept:
//   +X forward, +Y to the LEFT, +Z up, mm and degrees; camber negative = top inboard; toe-out positive (OptimumK);
//   steer: same-direction convention; residuals are squared-length differences / 1000 plus one driving constraint.
// Generalised so the upright can be built from builder hardpoints (bearings, wheel centre) as well as from the
// optimiser sheet's half-track / static camber / static toe.
using System;
using System.Collections.Generic;
using EastLap.Core;

namespace EastLap.Kinematics
{
    public sealed class CornerDef
    {
        public string Axle = "front"; // "front" | "rear"
        public int Sgn = 1;            // +1 left, -1 right
        public Vec3 CLF, CLA, CUF, CUA, TIE0;   // chassis: lower fore/aft, upper fore/aft, inner tie / toe link
        public Vec3 PL, PU, PS, WC;             // upright: lower BJ, upper BJ, outer tie, wheel centre
        public Vec3 SP0;                        // spindle direction (unit, outboard positive)
        public double TyreRadius = 207;         // mm, used for the contact patch
        public bool HasRack;
        public Vec3 RackAxis = Vec3.UnitY;      // rack translation direction (unit)
        /// <summary>Extra points rigidly attached to the upright (e.g. a push-rod pickup on the upright).</summary>
        public Vec3[] Extra = new Vec3[0];

        /// <summary>Kernel A style construction: wheel centre and spindle from half-track, tyre diameter, static camber and toe (LEFT frame, mirrored for right).</summary>
        public static Vec3 SpindleFromCamberToe(double camberDeg, double toeDeg, int sgn)
        {
            var n = new Vec3(-Math.Tan(toeDeg * Geo.Deg), 1.0, -Math.Tan(camberDeg * Geo.Deg)).Normalized();
            return new Vec3(n.X, n.Y * sgn, n.Z);
        }

        public CornerDef Mirror()
        {
            var c = (CornerDef)MemberwiseClone();
            c.Sgn = -Sgn; c.CLF = CLF.MirrorY(); c.CLA = CLA.MirrorY(); c.CUF = CUF.MirrorY(); c.CUA = CUA.MirrorY(); c.TIE0 = TIE0.MirrorY();
            c.PL = PL.MirrorY(); c.PU = PU.MirrorY(); c.PS = PS.MirrorY(); c.WC = WC.MirrorY(); c.SP0 = SP0.MirrorY();
            c.Extra = Array.ConvertAll(Extra, p => p.MirrorY());
            return c;
        }
    }

    public sealed class VehicleParams
    {
        public double WheelbaseMm = 1525, CgHeightMm = 223, WeightDistRear = 0.55, BrakeBiasFront = 0.5;
        /// <summary>Fraction of drive force on the rear axle (anti-squat scaling; 1 = RWD as in Kernel A).</summary>
        public double DriveRear = 1.0;
    }

    public sealed class UprightPose
    {
        public Vec3 PL, PU, PS, WC, SP; public Mat3 R; public Vec3 T; public double[] X; public bool Ok; public Vec3[] Extra;
        public Vec3 Centroid0;
    }

    public sealed class CornerState
    {
        public UprightPose U; public Vec3 CP; public double CpY, CpZ, NLineY, NLineZ;
        public double Camber, Toe, Steer, Caster, Kpi, Scrub, HalfTrack;
        public bool HasIcFv, HasIcSv; public double IcFvY, IcFvZ, IcSvX, IcSvZ;
        public double AntiDive = double.NaN, AntiLift = double.NaN, AntiSquat = double.NaN;
    }

    public sealed class Corner
    {
        public readonly CornerDef D; readonly Vec3 c0;
        readonly double d2LF, d2LA, d2UF, d2UA, d2T;
        public const double FD_STEP = 0.25;
        public VehicleParams Veh = new VehicleParams();

        public Corner(CornerDef d, VehicleParams v = null)
        {
            D = d; if (v != null) Veh = v;
            c0 = (d.PL + d.PU + d.PS + d.WC) / 4.0;
            d2LF = Vec3.Dist2(d.PL, d.CLF); d2LA = Vec3.Dist2(d.PL, d.CLA); d2UF = Vec3.Dist2(d.PU, d.CUF); d2UA = Vec3.Dist2(d.PU, d.CUA); d2T = Vec3.Dist2(d.PS, d.TIE0);
        }

        public UprightPose Transform(double[] x)
        {
            var R = Mat3.FromRotVec(x[0], x[1], x[2]); var t = new Vec3(x[3], x[4], x[5]);
            var u = new UprightPose { R = R, T = t, X = (double[])x.Clone(), Centroid0 = c0 };
            u.PL = R * (D.PL - c0) + c0 + t; u.PU = R * (D.PU - c0) + c0 + t; u.PS = R * (D.PS - c0) + c0 + t; u.WC = R * (D.WC - c0) + c0 + t;
            u.SP = R * D.SP0;
            u.Extra = new Vec3[D.Extra.Length];
            for (int i = 0; i < D.Extra.Length; i++) u.Extra[i] = R * (D.Extra[i] - c0) + c0 + t;
            return u;
        }
        /// <summary>Position of any point rigidly attached to the upright, given a pose.</summary>
        public Vec3 OnUpright(UprightPose u, Vec3 p0) => u.R * (p0 - c0) + c0 + u.T;

        // Residuals in the fixed-chassis frame (heave drive).
        void ResHeave(double[] x, double[] r, double heave, double rack)
        {
            var u = Transform(x); var tieIn = D.TIE0 + D.RackAxis * rack; const double L = 1000.0;
            r[0] = (Vec3.Dist2(u.PL, D.CLF) - d2LF) / L; r[1] = (Vec3.Dist2(u.PL, D.CLA) - d2LA) / L;
            r[2] = (Vec3.Dist2(u.PU, D.CUF) - d2UF) / L; r[3] = (Vec3.Dist2(u.PU, D.CUA) - d2UA) / L;
            r[4] = (Vec3.Dist2(u.PS, tieIn) - d2T) / L;
            r[5] = u.WC.Z - (D.WC.Z + heave);
        }

        public UprightPose Solve(double heave, double rack = 0, double[] x0 = null)
        {
            if (!D.HasRack) rack = 0;
            var x = x0 != null ? (double[])x0.Clone() : new double[6];
            bool ok = Newton.Solve((xx, rr) => ResHeave(xx, rr, heave, rack), x, 1e-12);
            if (!ok) { x = new double[6]; ok = Newton.Solve((xx, rr) => ResHeave(xx, rr, heave, rack), x, 1e-12); }
            var u = Transform(x); u.Ok = ok; return u;
        }

        /// <summary>
        /// Solves by continuation from a known pose (default the design pose): rack in steps of at most 0.5 mm and heave of at most
        /// 2 mm, each step starting from the last. A pose near the steering linkage's toggle (tie rod and arm close to in line) is then
        /// reached on the branch the car is actually on, where one Newton solve from the design pose can land on the mirror solution.
        /// Stops at the first step that does not solve (the returned pose has Ok = false).
        /// </summary>
        public UprightPose SolveContinued(double heave, double rack, double[] from = null, double heaveFrom = 0, double rackFrom = 0)
        {
            if (!D.HasRack) { rack = 0; rackFrom = 0; }
            int n = Math.Max(1, (int)Math.Ceiling(Math.Max(Math.Abs(rack - rackFrom) / 0.5, Math.Abs(heave - heaveFrom) / 2.0)));
            double[] x = from; UprightPose u = null;
            for (int k = 1; k <= n; k++)
            {
                double f = (double)k / n; u = Solve(heaveFrom + f * (heave - heaveFrom), rackFrom + f * (rack - rackFrom), x);
                if (!u.Ok) return u; x = u.X;
            }
            return u;
        }

        public Vec3 ContactPatch(UprightPose u)
        {
            var n = u.SP.Normalized(); var down = new Vec3(0, 0, -1);
            var v = (down - n * Vec3.Dot(down, n)).Normalized();
            return u.WC + v * D.TyreRadius;
        }
        /// <summary>Contact patch in a frame where the ground normal is g (unit, pointing up).</summary>
        public Vec3 ContactPatchGround(UprightPose u, Vec3 up)
        {
            var n = u.SP.Normalized(); var down = -up;
            var v = (down - n * Vec3.Dot(down, n)).Normalized();
            return u.WC + v * D.TyreRadius;
        }
        public double CamberDeg(UprightPose u) => -Math.Atan2(u.SP.Z, D.Sgn * u.SP.Y) * Geo.Rad;
        public double ToeDeg(UprightPose u) => -Math.Atan2(u.SP.X, Math.Abs(u.SP.Y)) * Geo.Rad;
        public double SteerDeg(UprightPose u) => D.Sgn * Math.Atan2(u.SP.X, D.Sgn * u.SP.Y) * Geo.Rad;
        public double CasterDeg(UprightPose u) { var a = u.PU - u.PL; return Math.Atan2(-a.X, a.Z) * Geo.Rad; }
        /// <summary>KPI, +ve = top of kingpin inboard (sign-corrected convention from scalars.py, applied per side).</summary>
        public double KpiDeg(UprightPose u) { var a = u.PU - u.PL; return Math.Atan2(-a.Y * D.Sgn, a.Z) * Geo.Rad; }
        public double ScrubMm(UprightPose u)
        {
            var a = u.PU - u.PL; double s = -u.PL.Z / a.Z; double gy = u.PL.Y + s * a.Y;
            return D.Sgn * (u.WC.Y - gy);
        }
        /// <summary>Mechanical trail at the ground (mm, +ve = kingpin ground point ahead of the wheel centre).</summary>
        public double TrailMm(UprightPose u)
        {
            var a = u.PU - u.PL; double s = -u.PL.Z / a.Z; double gx = u.PL.X + s * a.X; return gx - u.WC.X;
        }

        static bool InstantCentre(Vec3 pPU, Vec3 pPL, Vec3 vPU, Vec3 vPL, int ia, int ib, out double a, out double b)
        {
            double p1a = pPU[ia], p1b = pPU[ib], d1a = -vPU[ib], d1b = vPU[ia];
            double p2a = pPL[ia], p2b = pPL[ib], d2a = -vPL[ib], d2b = vPL[ia];
            return Geo.IntersectLines(p1a, p1b, d1a, d1b, p2a, p2b, d2a, d2b, out a, out b);
        }

        public CornerState Analyse(double heave, double rack, double[] x0)
        {
            var u = Solve(heave, rack, x0);
            var st = new CornerState { U = u };
            var cp = ContactPatch(u); st.CP = cp;
            var up = Solve(heave + FD_STEP, rack, u.X); var dn = Solve(heave - FD_STEP, rack, u.X);
            var vPU = (up.PU - dn.PU) / (2 * FD_STEP); var vPL = (up.PL - dn.PL) / (2 * FD_STEP);
            st.HasIcFv = InstantCentre(u.PU, u.PL, vPU, vPL, 1, 2, out st.IcFvY, out st.IcFvZ);
            st.HasIcSv = InstantCentre(u.PU, u.PL, vPU, vPL, 0, 2, out st.IcSvX, out st.IcSvZ);
            var cpu = ContactPatch(up); var cpd = ContactPatch(dn);
            double vy = cpu.Y - cpd.Y, vz = cpu.Z - cpd.Z;
            st.CpY = cp.Y; st.CpZ = cp.Z; st.NLineY = -vz; st.NLineZ = vy;
            st.Camber = CamberDeg(u); st.Toe = ToeDeg(u); st.Steer = SteerDeg(u); st.Caster = CasterDeg(u); st.Kpi = KpiDeg(u);
            st.Scrub = ScrubMm(u); st.HalfTrack = u.WC.Y;
            if (st.HasIcSv)
            {
                double dx = st.IcSvX - cp.X, dz = st.IcSvZ - cp.Z;
                double th = dx != 0 ? Math.Atan2(dz, Math.Abs(dx)) : 0.0;
                double k = Math.Tan(th) * Veh.WheelbaseMm / Veh.CgHeightMm;
                if (D.Axle == "front")
                {
                    st.AntiDive = 100.0 * Veh.BrakeBiasFront * k;
                    st.AntiLift = 100.0 * (1 - Veh.WeightDistRear) * k;
                }
                else
                {
                    st.AntiLift = 100.0 * (1 - Veh.BrakeBiasFront) * k;
                    st.AntiSquat = 100.0 * k;
                }
            }
            return st;
        }

        // ---------------- rolled chassis (ground frame)
        void ResRolled(double[] x, double[] r, Mat3 R, double cpTarget)
        {
            var u = Transform(x); const double L = 1000.0;
            r[0] = (Vec3.Dist2(u.PL, R * D.CLF) - d2LF) / L; r[1] = (Vec3.Dist2(u.PL, R * D.CLA) - d2LA) / L;
            r[2] = (Vec3.Dist2(u.PU, R * D.CUF) - d2UF) / L; r[3] = (Vec3.Dist2(u.PU, R * D.CUA) - d2UA) / L;
            r[4] = (Vec3.Dist2(u.PS, R * D.TIE0) - d2T) / L;
            r[5] = ContactPatch(u).Z - cpTarget;
        }
        public UprightPose SolveRolled(double phiRad, double cpTarget = 0, double[] x0 = null)
        {
            var R = Mat3.RotX(phiRad); var x = x0 != null ? (double[])x0.Clone() : new double[6];
            bool ok = Newton.Solve((xx, rr) => ResRolled(xx, rr, R, cpTarget), x, 1e-12);
            if (!ok) { x = new double[6]; ok = Newton.Solve((xx, rr) => ResRolled(xx, rr, R, cpTarget), x, 1e-12); }
            var u = Transform(x); u.Ok = ok; return u;
        }
        public CornerState AnalyseRolled(double phiRad, double[] x0)
        {
            var u = SolveRolled(phiRad, 0, x0);
            var uu = SolveRolled(phiRad, FD_STEP, u.X); var ud = SolveRolled(phiRad, -FD_STEP, u.X);
            var cpu = ContactPatch(uu); var cpd = ContactPatch(ud); var cp0 = ContactPatch(u);
            double vy = cpu.Y - cpd.Y, vz = cpu.Z - cpd.Z;
            return new CornerState { U = u, CP = cp0, Camber = CamberDeg(u), Toe = ToeDeg(u), CpY = cp0.Y, CpZ = cp0.Z, NLineY = -vz, NLineZ = vy, HalfTrack = u.WC.Y };
        }

        /// <summary>Combined heave + body roll (combined.py): pure limits dispatch to the established solvers.</summary>
        public UprightPose SolveCombined(double meanHeave, double rollDeg, double[] x0 = null)
        {
            if (Math.Abs(rollDeg) <= 1e-12) return Solve(meanHeave, 0, x0);
            if (Math.Abs(meanHeave) <= 1e-12) return SolveRolled(rollDeg * Geo.Deg, 0, x0);
            return SolveRolled(rollDeg * Geo.Deg, meanHeave, x0);
        }

        public static void RollCentre(CornerState aL, CornerState aR, out double y, out double zAbs, out double height)
        {
            y = zAbs = height = double.NaN;
            double ry, rz;
            if (!Geo.IntersectLines(aL.CpY, aL.CpZ, aL.NLineY, aL.NLineZ, aR.CpY, aR.CpZ, aR.NLineY, aR.NLineZ, out ry, out rz)) return;
            double yL = aL.CpY, zL = aL.CpZ, yR = aR.CpY, zR = aR.CpZ;
            double zg = Math.Abs(yR - yL) < 1e-9 ? zL : zL + (zR - zL) * (ry - yL) / (yR - yL);
            y = ry; zAbs = rz; height = rz - zg;
        }
    }

    public sealed class SweepResult
    {
        public string Mode, Axle; public double[] Input;
        public Dictionary<string, double[]> Ch = new Dictionary<string, double[]>();
        public double[] this[string k] => Ch.TryGetValue(k, out var v) ? v : null;
        public double[] New(string k) { var a = new double[Input.Length]; for (int i = 0; i < a.Length; i++) a[i] = double.NaN; Ch[k] = a; return a; }
        public int ZeroIndex() { int b = 0; for (int i = 1; i < Input.Length; i++) if (Math.Abs(Input[i]) < Math.Abs(Input[b])) b = i; return b; }
    }

    /// <summary>Axle-level sweeps; port of kinematics_engine.sweeps.</summary>
    public sealed class AxleKinematics
    {
        public readonly Corner L, R; public readonly string Axle; public readonly VehicleParams Veh;
        public AxleKinematics(CornerDef left, CornerDef right, VehicleParams v)
        {
            Veh = v; Axle = left.Axle; L = new Corner(left, v); R = new Corner(right, v);
        }

        public SweepResult Heave(double lo, double hi, int n, RockerSystem rocker = null)
        {
            var res = new SweepResult { Mode = "heave", Axle = Axle, Input = Interp.Linspace(lo, hi, Math.Max(2, n)) };
            var cam = res.New("camber_deg"); var toe = res.New("toe_deg"); var scrub = res.New("scrub_mm"); var cas = res.New("caster_deg");
            var ht = res.New("half_track_mm"); var rch = res.New("rc_height_mm"); var kpi = res.New("kpi_deg"); var trail = res.New("trail_mm");
            var camR = res.New("camber_right_deg"); var toeR = res.New("toe_right_deg");
            double[] ad = null, al = null, asq = null;
            if (Axle == "front") { ad = res.New("antidive_pct"); al = res.New("antilift_pct"); } else { al = res.New("antilift_pct"); asq = res.New("antisquat_pct"); }
            double[] mrH = null, mrR = null, hev = null, rol = null;
            if (rocker != null) { mrH = res.New(rocker.Corner ? "mr_spring" : "mr_heave"); mrR = res.New("mr_roll_offmode"); hev = res.New(rocker.Corner ? "spring_left_mm" : "heave_element_mm"); rol = res.New(rocker.Corner ? "spring_right_mm" : "roll_element_mm"); }
            double[] xL = null, xR = null;
            for (int i = 0; i < res.Input.Length; i++)
            {
                double h = res.Input[i];
                var aL = L.Analyse(h, 0, xL); xL = aL.U.X; var aR = R.Analyse(h, 0, xR); xR = aR.U.X;
                cam[i] = aL.Camber; toe[i] = aL.Toe; scrub[i] = aL.Scrub; cas[i] = aL.Caster; ht[i] = aL.HalfTrack; kpi[i] = aL.Kpi; trail[i] = L.TrailMm(aL.U);
                camR[i] = aR.Camber; toeR[i] = aR.Toe;
                Corner.RollCentre(aL, aR, out _, out _, out rch[i]);
                if (Axle == "front") { ad[i] = aL.AntiDive; al[i] = aL.AntiLift; } else { al[i] = aL.AntiLift; asq[i] = aL.AntiSquat; }
                if (rocker != null)
                {
                    rocker.MotionRatios(h, h, out mrH[i], out mrR[i]);
                    rocker.ElementLengths(h, h, out hev[i], out rol[i]);
                }
            }
            return res;
        }

        public SweepResult Roll(double lo, double hi, int n, RockerSystem rocker = null)
        {
            var res = new SweepResult { Mode = "roll", Axle = Axle, Input = Interp.Linspace(lo, hi, Math.Max(2, n)) };
            var cL = res.New("camber_left_deg"); var cR = res.New("camber_right_deg"); var tL = res.New("toe_left_deg"); var tR = res.New("toe_right_deg");
            var rs = res.New("roll_steer_deg"); var rcy = res.New("rc_y_mm"); var rch = res.New("rc_height_mm");
            double[] mrR = null, ind = null, modal = null, mrH = null, rol = null, hev = null;
            if (rocker != null) { mrR = res.New("mr_roll"); ind = res.New("individual_roll_mr_element_per_wheel"); modal = res.New("modal_roll_mr_mm_per_deg"); mrH = res.New("mr_heave_offmode"); rol = res.New("roll_element_mm"); hev = res.New("heave_element_mm"); }
            double[] xL = null, xR = null;
            for (int i = 0; i < res.Input.Length; i++)
            {
                double phi = res.Input[i] * Geo.Deg;
                var aL = L.AnalyseRolled(phi, xL); xL = aL.U.X; var aR = R.AnalyseRolled(phi, xR); xR = aR.U.X;
                cL[i] = aL.Camber; cR[i] = aR.Camber; tL[i] = aL.Toe; tR[i] = aR.Toe; rs[i] = aL.Toe;
                Corner.RollCentre(aL, aR, out rcy[i], out _, out rch[i]);
                if (rocker != null)
                {
                    double half = Math.Abs(L.D.WC.Y);
                    double r0 = half * Math.Tan(phi);
                    rocker.MotionRatios(r0, -r0, out mrH[i], out mrR[i]);
                    rocker.RollMotionRatioDefinitions(r0, -r0, half, phi, out ind[i], out modal[i], out _);
                    rocker.ElementLengths(r0, -r0, out hev[i], out rol[i]);
                }
            }
            return res;
        }

        public SweepResult Steer(double lo, double hi, int n)
        {
            var res = new SweepResult { Mode = "steer", Axle = Axle, Input = Interp.Linspace(lo, hi, Math.Max(2, n)) };
            var sL = res.New("steer_left_deg"); var sR = res.New("steer_right_deg"); var cL = res.New("camber_left_deg"); var cR = res.New("camber_right_deg");
            var inA = res.New("inner_actual_deg"); var outA = res.New("outer_actual_deg"); var inI = res.New("inner_ideal_deg"); var outI = res.New("outer_ideal_deg");
            var asp = res.New("actual_steering_split_deg"); var isp = res.New("ideal_steering_split_deg"); var ack = res.New("ackermann_pct");
            var cas = res.New("caster_left_deg"); var scr = res.New("scrub_left_mm");
            double track = Math.Abs(L.D.WC.Y - R.D.WC.Y) / 1000.0, wb = Veh.WheelbaseMm / 1000.0;
            double[] xL = null, xR = null;
            for (int i = 0; i < res.Input.Length; i++)
            {
                double s = res.Input[i];
                var uL = L.Solve(0, s, xL); xL = uL.X; var uR = R.Solve(0, s, xR); xR = uR.X;
                sL[i] = L.SteerDeg(uL); sR[i] = R.SteerDeg(uR); cL[i] = L.CamberDeg(uL); cR[i] = R.CamberDeg(uR);
                cas[i] = L.CasterDeg(uL); scr[i] = L.ScrubMm(uL);
                var m = Ackermann(sL[i], sR[i], track, wb);
                inA[i] = m.innerActual; outA[i] = m.outerActual; inI[i] = m.innerIdeal; outI[i] = m.outerIdeal; asp[i] = m.actualSplit; isp[i] = m.idealSplit; ack[i] = m.pct;
            }
            return res;
        }

        public const double ACKERMANN_MIN_OUTER_STEER_DEG = 10.0, ACKERMANN_SPLIT_TOLERANCE_DEG = 0.10;
        public static (double innerActual, double outerActual, double innerIdeal, double outerIdeal, double actualSplit, double idealSplit, double pct) Ackermann(double steerL, double steerR, double trackM, double wbM)
        {
            double inner = Math.Max(Math.Abs(steerL), Math.Abs(steerR)), outer = Math.Min(Math.Abs(steerL), Math.Abs(steerR));
            double nan = double.NaN;
            if (outer < 1e-6 || wbM <= 0 || trackM <= 0) return (inner, outer, nan, nan, nan, nan, nan);
            double cotInner = 1.0 / Math.Tan(outer * Geo.Deg) - trackM / wbM;
            if (cotInner <= 0) return (inner, outer, nan, nan, nan, nan, nan);
            double idealInner = Math.Atan(1.0 / cotInner) * Geo.Rad, idealSplit = idealInner - outer;
            double pct = outer >= ACKERMANN_MIN_OUTER_STEER_DEG && Math.Abs(idealSplit) >= ACKERMANN_SPLIT_TOLERANCE_DEG ? 100.0 * (inner - outer) / idealSplit : nan;
            return (inner, outer, idealInner, outer, inner - outer, idealSplit, pct);
        }

        /// <summary>Static scalar set (scalars.py): caster, KPI, scrub, Ackermann at 30 mm rack.</summary>
        public Dictionary<string, double> Scalars(RockerSystem rocker = null, double ackRack = 30.0)
        {
            var d = new Dictionary<string, double>();
            var aL = L.Analyse(0, 0, null);
            d["caster_deg"] = aL.Caster; d["kpi_deg"] = aL.Kpi; d["scrub_mm"] = aL.Scrub; d["trail_mm"] = L.TrailMm(aL.U);
            d["static_camber_deg"] = aL.Camber; d["static_toe_deg"] = aL.Toe;
            var aR = R.Analyse(0, 0, null); double y, z, h; Corner.RollCentre(aL, aR, out y, out z, out h); d["rc_height_mm"] = h;
            if (Axle == "front") { d["antidive_pct"] = aL.AntiDive; d["antilift_pct"] = aL.AntiLift; }
            else { d["antisquat_pct"] = aL.AntiSquat; d["antilift_pct"] = aL.AntiLift; }
            if (L.D.HasRack)
            {
                var uL = L.Solve(0, ackRack, null); var uR = R.Solve(0, ackRack, null);
                double track = Math.Abs(L.D.WC.Y - R.D.WC.Y) / 1000.0, wb = Veh.WheelbaseMm / 1000.0;
                double inner = Math.Max(Math.Abs(L.SteerDeg(uL)), Math.Abs(R.SteerDeg(uR))), outer = Math.Min(Math.Abs(L.SteerDeg(uL)), Math.Abs(R.SteerDeg(uR)));
                d["ackermann_outer_deg"] = outer; d["ackermann_inner_deg"] = inner; d["ackermann_rack_mm"] = ackRack;
                double pct = double.NaN;
                if (outer > 1e-6)
                {
                    double cotI = 1 / Math.Tan(outer * Geo.Deg) - track / wb;
                    if (cotI > 0) { double ii = Math.Atan(1 / cotI) * Geo.Rad, den = ii - outer; if (Math.Abs(den) > 1e-9) pct = 100 * (inner - outer) / den; }
                }
                d["ackermann_pct"] = pct;
            }
            if (rocker != null) { double mh, mr; rocker.MotionRatios(0, 0, out mh, out mr); d["motion_ratio_heave"] = mh; d["motion_ratio_roll"] = mr; }
            return d;
        }

        /// <summary>Pitch sweep with pitch centre (sweeps.run_pitch). theta +ve = nose down.</summary>
        public static SweepResult Pitch(AxleKinematics front, AxleKinematics rear, double lo, double hi, int n, double? axisFromFrontMm = null)
        {
            double wb = front.Veh.WheelbaseMm, Lf = axisFromFrontMm ?? wb / 2, Lr = wb - Lf;
            var res = new SweepResult { Mode = "pitch", Axle = "both", Input = Interp.Linspace(lo, hi, Math.Max(2, n)) };
            var fh = res.New("front_heave_mm"); var rh = res.New("rear_heave_mm");
            var fc = res.New("front_camber_deg"); var frc = res.New("front_rc_height_mm"); var fad = res.New("front_antidive_pct");
            var rc = res.New("rear_camber_deg"); var rrc = res.New("rear_rc_height_mm"); var ras = res.New("rear_antisquat_pct"); var ral = res.New("rear_antilift_pct");
            var pc = res.New("pitch_centre_height_mm");
            double[] x1 = null, x2 = null, x3 = null, x4 = null;
            for (int i = 0; i < res.Input.Length; i++)
            {
                double th = res.Input[i] * Geo.Deg; fh[i] = Lf * Math.Tan(th); rh[i] = -Lr * Math.Tan(th);
                var afL = front.L.Analyse(fh[i], 0, x1); x1 = afL.U.X; var afR = front.R.Analyse(fh[i], 0, x2); x2 = afR.U.X;
                var arL = rear.L.Analyse(rh[i], 0, x3); x3 = arL.U.X; var arR = rear.R.Analyse(rh[i], 0, x4); x4 = arR.U.X;
                fc[i] = afL.Camber; fad[i] = afL.AntiDive; Corner.RollCentre(afL, afR, out _, out _, out frc[i]);
                rc[i] = arL.Camber; ras[i] = arL.AntiSquat; ral[i] = arL.AntiLift; Corner.RollCentre(arL, arR, out _, out _, out rrc[i]);
                if (afL.HasIcSv && arL.HasIcSv)
                {
                    // both axles are in one vehicle frame here, so no re-basing is needed
                    double hx, hz;
                    if (Geo.IntersectLines(afL.CP.X, afL.CP.Z, afL.IcSvX - afL.CP.X, afL.IcSvZ - afL.CP.Z, arL.CP.X, arL.CP.Z, arL.IcSvX - arL.CP.X, arL.IcSvZ - arL.CP.Z, out hx, out hz)) pc[i] = hz;
                }
            }
            return res;
        }
    }
}
