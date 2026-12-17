// EastDynamics - rocker / bell-crank and spring-element kinematics.
// Port of src/kinematics/rocker_solver.py + src/analysis/rod_trajectory.py + kinematics_engine/rocker.py:
//  * each rocker has one DOF (rotation about its own pivot axis); left and right rockers are independent (never mirrored);
//  * the rod's wheel end follows the wishbone it is mounted on (rotation about that wishbone's chassis axis by the angle the
//    ball joint swung) or the upright (rigid transform);
//  * rocker angle is found by keeping the rod length constant (Brent root, continuation from theta = 0 at zero travel);
//  * element lengths: heave/roll elements rocker-to-rocker, or coil-overs rocker-to-chassis;
//  * motion ratios by +/-0.5 mm central differences (symmetric -> heave, antisymmetric -> roll).
using System;
using System.Collections.Generic;
using EastLap.Core;

namespace EastLap.Kinematics
{
    public enum RodMount { UpperWishbone, LowerWishbone, Upright }

    public sealed class RockerDef
    {
        public Vec3 PivFor, PivAft, RodRocker, RodWheel;
        /// <summary>Heave element mount (heave/roll layout) or spring rocker eye (coil-over layout).</summary>
        public Vec3 HevPnt;
        /// <summary>Roll element mount (heave/roll layout) or spring chassis eye (coil-over layout, fixed on chassis).</summary>
        public Vec3 RolPnt;
        /// <summary>Optional ARB drop-link pickup on the rocker.</summary>
        public Vec3 ArbPnt;
    }

    public sealed class RockerSystem
    {
        readonly AxleKinematics ak; readonly RockerDef[] defs = new RockerDef[2]; readonly RodMount mount;
        public readonly bool Corner; // true: coil-over rocker->chassis per side
        readonly double[] L0 = new double[2];
        readonly Vec3[] axis = new Vec3[2];
        // cached upright solutions every 1 mm for warm starts
        readonly Dictionary<int, double[]>[] poseCache = { new Dictionary<int, double[]>(), new Dictionary<int, double[]>() };
        readonly Dictionary<int, double>[] thetaCache = { new Dictionary<int, double>(), new Dictionary<int, double>() };
        public double TravelMin = -60, TravelMax = 90;
        public const double STEP = 0.5;

        public RockerSystem(AxleKinematics ak, RockerDef left, RockerDef right, RodMount mount, bool cornerSprings)
        {
            this.ak = ak; defs[0] = left; defs[1] = right; this.mount = mount; Corner = cornerSprings;
            for (int s = 0; s < 2; s++)
            {
                L0[s] = Vec3.Dist(defs[s].RodWheel, defs[s].RodRocker);
                axis[s] = (defs[s].PivAft - defs[s].PivFor).Normalized();
                thetaCache[s][0] = 0;
            }
        }
        public RockerDef Def(int side) => defs[side];
        public RodMount Mount => mount;
        Corner CornerOf(int side) => side == 0 ? ak.L : ak.R;

        readonly object sync = new object();
        UprightPose PoseAt(int side, double travel)
        {
            lock (sync) return PoseAtCore(side, travel);
        }
        UprightPose PoseAtCore(int side, double travel)
        {
            var c = CornerOf(side); int key = (int)Math.Round(travel);
            double[] x0; poseCache[side].TryGetValue(key, out x0);
            if (x0 == null)
            {
                // walk from 0 in 1 mm steps to keep the same branch
                int dir = key >= 0 ? 1 : -1; double[] x = null;
                for (int k = 0; k != key + dir; k += dir)
                {
                    if (poseCache[side].TryGetValue(k, out var xk)) { x = xk; continue; }
                    var u0 = c.Solve(k, 0, x); x = u0.X; poseCache[side][k] = x;
                }
                x0 = poseCache[side][key];
            }
            return c.Solve(travel, 0, x0);
        }

        /// <summary>Rod wheel-end position at a wheel travel (exact Kernel A solve; Python used a 0.5 mm cubic spline).</summary>
        public Vec3 RodWheelAt(int side, double travel)
        {
            var c = CornerOf(side); var d = c.D; var u = PoseAt(side, travel); var p0 = defs[side].RodWheel;
            switch (mount)
            {
                case RodMount.Upright: return c.OnUpright(u, p0);
                case RodMount.LowerWishbone:
                    {
                        var ax = (d.CLA - d.CLF).Normalized();
                        var r0 = Geo.Perp(d.PL, d.CLF, ax); var r1 = Geo.Perp(u.PL, d.CLF, ax);
                        double th = Geo.AngleAbout(r0, r1, ax); return d.CLF + Geo.Rodrigues(p0 - d.CLF, ax, th);
                    }
                default:
                    {
                        var ax = (d.CUA - d.CUF).Normalized();
                        var r0 = Geo.Perp(d.PU, d.CUF, ax); var r1 = Geo.Perp(u.PU, d.CUF, ax);
                        double th = Geo.AngleAbout(r0, r1, ax); return d.CUF + Geo.Rodrigues(p0 - d.CUF, ax, th);
                    }
            }
        }

        public Vec3 RotatePoint(int side, Vec3 p0, double theta) => defs[side].PivFor + Geo.Rodrigues(p0 - defs[side].PivFor, axis[side], theta);

        double Residual(int side, double theta, Vec3 wis) => Vec3.Dist(wis, RotatePoint(side, defs[side].RodRocker, theta)) - L0[side];

        bool BracketSolve(int side, double guess, Vec3 wis, out double theta)
        {
            double br = 0.05; theta = double.NaN;
            while (br <= 1.5)
            {
                double a = guess - br, b = guess + br, fa = Residual(side, a, wis), fb = Residual(side, b, wis);
                if (fa * fb < 0) { theta = Roots.Brent(t => Residual(side, t, wis), a, b, 1e-13); return true; }
                br *= 2;
            }
            return false;
        }

        /// <summary>Rocker angle at a wheel travel (continuation from theta = 0, 2 mm sub-steps as in rocker_solver.solve_rocker).</summary>
        public bool SolveTheta(int side, double travel, out double theta)
        {
            lock (sync) return SolveThetaCore(side, travel, out theta);
        }
        bool SolveThetaCore(int side, double travel, out double theta)
        {
            theta = 0; if (travel == 0) return true;
            // nearest cached station toward zero
            int dir = travel > 0 ? 1 : -1; int k = (int)(Math.Floor(Math.Abs(travel) / 2.0)) * 2 * dir;
            double start = 0, th = 0;
            for (int kk = k; ; kk -= 2 * dir) { if (thetaCache[side].TryGetValue(kk, out th)) { start = kk; break; } if (kk == 0) { th = 0; start = 0; break; } }
            int n = Math.Max(1, (int)Math.Ceiling(Math.Abs(travel - start) / 2.0));
            for (int i = 1; i <= n; i++)
            {
                double t = start + (travel - start) * i / n;
                if (!BracketSolve(side, th, RodWheelAt(side, t), out th)) { theta = double.NaN; return false; }
                if (Math.Abs(t - Math.Round(t / 2) * 2) < 1e-9) { int key = (int)Math.Round(t); thetaCache[side][key] = th; }
            }
            theta = th; return true;
        }

        public bool PosedPoints(int side, double travel, out Vec3 rod, out Vec3 hev, out Vec3 rol, out double theta)
        {
            rod = hev = rol = Vec3.Zero;
            if (!SolveTheta(side, travel, out theta)) return false;
            rod = RotatePoint(side, defs[side].RodRocker, theta); hev = RotatePoint(side, defs[side].HevPnt, theta);
            rol = Corner ? defs[side].RolPnt : RotatePoint(side, defs[side].RolPnt, theta);
            return true;
        }

        /// <summary>Heave- and roll-element spans (heave/roll layout) or left/right coil-over lengths (corner layout).</summary>
        public bool ElementLengths(double left, double right, out double heave, out double roll)
        {
            heave = roll = double.NaN;
            if (!PosedPoints(0, left, out _, out var hL, out var rL, out _)) return false;
            if (!PosedPoints(1, right, out _, out var hR, out var rR, out _)) return false;
            if (Corner) { heave = Vec3.Dist(hL, rL); roll = Vec3.Dist(hR, rR); }
            else { heave = Vec3.Dist(hL, hR); roll = Vec3.Dist(rL, rR); }
            return true;
        }

        public void MotionRatios(double left, double right, out double mrHeave, out double mrRoll, double step = 0.5)
        {
            mrHeave = mrRoll = double.NaN;
            double hp1, hp2, hm1, hm2, rp1, rp2, rm1, rm2;
            if (!ElementLengths(left + step, right + step, out hp1, out hp2) || !ElementLengths(left - step, right - step, out hm1, out hm2)
                || !ElementLengths(left + step, right - step, out rp1, out rp2) || !ElementLengths(left - step, right + step, out rm1, out rm2)) return;
            if (Corner)
            {
                // per-side spring/wheel ratio (left spring vs left wheel)
                mrHeave = Math.Abs(hp1 - hm1) / (2 * step); mrRoll = Math.Abs(hp2 - hm2) / (2 * step);
            }
            else { mrHeave = Math.Abs(hp1 - hm1) / (2 * step); mrRoll = Math.Abs(rp2 - rm2) / (2 * step); }
        }

        public void RollMotionRatioDefinitions(double left, double right, double halfTrack, double phiRad, out double individual, out double modalPerDeg, out double modalPerRad, double step = 0.5)
        {
            individual = modalPerDeg = modalPerRad = double.NaN;
            double a1, a2, b1, b2;
            if (!ElementLengths(left + step, right - step, out a1, out a2) || !ElementLengths(left - step, right + step, out b1, out b2)) return;
            double signed = Corner ? (a1 - b1) / (2 * step) : (a2 - b2) / (2 * step);
            modalPerRad = signed * halfTrack / Math.Pow(Math.Cos(phiRad), 2);
            modalPerDeg = modalPerRad * Math.PI / 180.0; individual = Math.Abs(signed);
        }

        // ---------------- fast tables for time-domain simulation
        public double[] TableZ; public double[][] TableTheta = new double[2][];
        /// <summary>Precompute rocker angle vs travel for both sides on [zmin, zmax] with the given step (mm).</summary>
        public void BuildTables(double zmin, double zmax, double dz = 0.5)
        {
            int n = (int)Math.Round((zmax - zmin) / dz) + 1; TableZ = Interp.Linspace(zmin, zmax, n);
            for (int s = 0; s < 2; s++)
            {
                var th = new double[n];
                // continuation outward from zero
                int i0 = Interp.Bracket(TableZ, 0); double prev = 0;
                for (int i = i0; i < n; i++) { if (!SolveTheta(s, TableZ[i], out th[i]) || double.IsNaN(th[i])) th[i] = i > 0 ? th[i - 1] : prev; }
                for (int i = i0 - 1; i >= 0; i--) { if (!SolveTheta(s, TableZ[i], out th[i]) || double.IsNaN(th[i])) th[i] = th[i + 1]; }
                TableTheta[s] = th;
            }
        }
        public double ThetaFast(int side, double z) => Interp.LinExtrap(z, TableZ, TableTheta[side]);
        public double DThetaDzFast(int side, double z) { int i = Interp.Bracket(TableZ, z); return (TableTheta[side][i + 1] - TableTheta[side][i]) / (TableZ[i + 1] - TableZ[i]); }
        public Vec3 Axis(int side) => axis[side];
        public Vec3 Pivot(int side) => defs[side].PivFor;
        /// <summary>d(point)/d(theta) for a point rotating on the rocker.</summary>
        public Vec3 DPointDTheta(int side, Vec3 posed) => Vec3.Cross(axis[side], posed - defs[side].PivFor);
        public double StaticLength(int side) => L0[side];
    }
}
