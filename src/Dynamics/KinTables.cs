// EastDynamics - kinematic lookup tables for the time-domain model, built once from the validated corner solver.
// For each corner: spindle direction, contact patch and wheel centre on a (wheel travel x rack) grid, with travel
// derivatives (scrub / side-view motion -> jacking, anti-dive/squat) and link end points for member loads.
using System;
using System.Threading.Tasks;
using EastLap.Core;
using EastLap.Kinematics;
using EastLap.Model;

namespace EastLap.Dynamics
{
    public sealed class CornerTable
    {
        public int Index; public bool Left, Front, Steered; public RodMount RodOn;
        public double[] Z, Rack; public int NZ, NR;
        // flattened [iz * NR + ir]
        public double[] Nx, Ny, Nz, CpX, CpY, CpZ, WcX, WcY, WcZ, dCpX, dCpY, dWcX;
        public Vec3[] UBJ, LBJ, TieO, RodW;
        public Vec3 CLF, CLA, CUF, CUA, TIE0, RackAxis, RodWheel0;
        public CornerDef Def;

        public struct W { public int i00, i01, i10, i11; public double a00, a01, a10, a11; }
        public W Weights(double zmm, double rack)
        {
            int iz = NZ > 1 ? Interp.Bracket(Z, zmm) : 0; int ir = NR > 1 ? Interp.Bracket(Rack, rack) : 0;
            double tz = NZ > 1 ? (zmm - Z[iz]) / (Z[iz + 1] - Z[iz]) : 0, tr = NR > 1 ? (rack - Rack[ir]) / (Rack[ir + 1] - Rack[ir]) : 0;
            // linear extrapolation in travel (bump stops normally stop us leaving the table), clamp in rack
            tr = tr < 0 ? 0 : tr > 1 ? 1 : tr;
            int iz1 = NZ > 1 ? iz + 1 : iz, ir1 = NR > 1 ? ir + 1 : ir;
            return new W { i00 = iz * NR + ir, i01 = iz * NR + ir1, i10 = iz1 * NR + ir, i11 = iz1 * NR + ir1, a00 = (1 - tz) * (1 - tr), a01 = (1 - tz) * tr, a10 = tz * (1 - tr), a11 = tz * tr };
        }
        public static double E(double[] a, W w) => a[w.i00] * w.a00 + a[w.i01] * w.a01 + a[w.i10] * w.a10 + a[w.i11] * w.a11;
        /// <summary>Rack spacing of the table (mm).</summary>
        public double RackStep = 1;
        /// <summary>Derivative of a table value with respect to the rack (per mm) in the cell of w (0 for an unsteered corner).</summary>
        public double DRack(double[] a, W w)
        {
            if (NR < 2) return 0; double tz = w.a10 + w.a11;
            return ((a[w.i01] - a[w.i00]) * (1 - tz) + (a[w.i11] - a[w.i10]) * tz) / RackStep;
        }
        public static Vec3 E(Vec3[] a, W w) => a[w.i00] * w.a00 + a[w.i01] * w.a01 + a[w.i10] * w.a10 + a[w.i11] * w.a11;
    }

    public sealed class VehicleTables
    {
        public CornerTable[] C = new CornerTable[4];
        public RockerSystem[] Rockers = new RockerSystem[2]; // front, rear
        public AxleKinematics[] Axles = new AxleKinematics[2];
        public double[] RackToSteer; // mean road-wheel steer (rad, +left) at zero travel vs Rack grid (front)
        public double[] RackGrid;
        public double ZMin = -60, ZMax = 70;

        public static VehicleTables Build(Vehicle v, double zmin = -60, double zmax = 70, double dz = 2.5, int nRack = 21)
        {
            var t = new VehicleTables { ZMin = zmin, ZMax = zmax };
            var p = KinBridge.Params(v);
            var axles = new[] { "front", "rear" };
            for (int a = 0; a < 2; a++)
            {
                t.Axles[a] = KinBridge.Axle(v, axles[a], p);
                t.Rockers[a] = KinBridge.Rocker(v, axles[a], t.Axles[a]);
            }
            double maxRack = Math.Max(1, v.Steering.MaxRackTravel);
            Parallel.For(0, 4, ci =>
            {
                int a = ci / 2; bool left = ci % 2 == 0; var ak = t.Axles[a]; var corner = left ? ak.L : ak.R; var d = corner.D; var ax = v.Axle(axles[a]);
                var ct = new CornerTable { Index = ci, Left = left, Front = a == 0, Steered = d.HasRack, Def = d, RodOn = ax.Layout.RodOn };
                ct.Z = Interp.Linspace(zmin, zmax, (int)Math.Round((zmax - zmin) / dz) + 1); ct.NZ = ct.Z.Length;
                ct.Rack = d.HasRack ? Interp.Linspace(-maxRack, maxRack, nRack) : new[] { 0.0 }; ct.NR = ct.Rack.Length; if (ct.NR > 1) ct.RackStep = ct.Rack[1] - ct.Rack[0];
                int n = ct.NZ * ct.NR;
                ct.Nx = new double[n]; ct.Ny = new double[n]; ct.Nz = new double[n]; ct.CpX = new double[n]; ct.CpY = new double[n]; ct.CpZ = new double[n];
                ct.WcX = new double[n]; ct.WcY = new double[n]; ct.WcZ = new double[n]; ct.dCpX = new double[n]; ct.dCpY = new double[n]; ct.dWcX = new double[n];
                ct.UBJ = new Vec3[n]; ct.LBJ = new Vec3[n]; ct.TieO = new Vec3[n]; ct.RodW = new Vec3[n];
                ct.CLF = d.CLF; ct.CLA = d.CLA; ct.CUF = d.CUF; ct.CUA = d.CUA; ct.TIE0 = d.TIE0; ct.RackAxis = d.RackAxis; ct.RodWheel0 = ax.Has("rod_w") ? ax.P("rod_w", left) : d.PU;
                int iz0 = Interp.Bracket(ct.Z, 0); if (Math.Abs(ct.Z[iz0 + 1]) < Math.Abs(ct.Z[iz0])) iz0++;
                // the rack poses at zero travel by continuation outward from the centre, so a steering linkage near its toggle stays on
                // its own branch (a solve straight from the design pose can land on the mirror solution at full lock)
                var rackX = new double[ct.NR][]; int ic = 0; for (int ir = 1; ir < ct.NR; ir++) if (Math.Abs(ct.Rack[ir]) < Math.Abs(ct.Rack[ic])) ic = ir;
                { var u0 = corner.SolveContinued(0, ct.Rack[ic]); rackX[ic] = u0.X; }
                for (int ir = ic + 1; ir < ct.NR; ir++) rackX[ir] = corner.SolveContinued(0, ct.Rack[ir], rackX[ir - 1], 0, ct.Rack[ir - 1]).X;
                for (int ir = ic - 1; ir >= 0; ir--) rackX[ir] = corner.SolveContinued(0, ct.Rack[ir], rackX[ir + 1], 0, ct.Rack[ir + 1]).X;
                for (int ir = 0; ir < ct.NR; ir++)
                {
                    double[] x0 = rackX[ir];
                    // walk up then down from zero travel for continuation
                    double[] xs = x0;
                    for (int iz = iz0; iz < ct.NZ; iz++) { var u = corner.Solve(ct.Z[iz], ct.Rack[ir], xs); xs = u.X; Fill(ct, corner, u, iz * ct.NR + ir, ax.Layout.RodOn); }
                    xs = x0;
                    for (int iz = iz0 - 1; iz >= 0; iz--) { var u = corner.Solve(ct.Z[iz], ct.Rack[ir], xs); xs = u.X; Fill(ct, corner, u, iz * ct.NR + ir, ax.Layout.RodOn); }
                }
                for (int ir = 0; ir < ct.NR; ir++)
                    for (int iz = 0; iz < ct.NZ; iz++)
                    {
                        int a0 = Math.Max(0, iz - 1), b0 = Math.Min(ct.NZ - 1, iz + 1); double h = ct.Z[b0] - ct.Z[a0];
                        int k = iz * ct.NR + ir, ka = a0 * ct.NR + ir, kb = b0 * ct.NR + ir;
                        ct.dCpX[k] = (ct.CpX[kb] - ct.CpX[ka]) / h; ct.dCpY[k] = (ct.CpY[kb] - ct.CpY[ka]) / h; ct.dWcX[k] = (ct.WcX[kb] - ct.WcX[ka]) / h;
                    }
                t.C[ci] = ct;
            });
            foreach (var r in t.Rockers) r?.BuildTables(zmin - 10, zmax + 10, 0.5);
            // rack -> mean front road-wheel steer at zero travel (vehicle convention: + = heading to the left)
            var fl = t.C[0]; var fr = t.C[1];
            if (fl.Steered)
            {
                t.RackGrid = fl.Rack; t.RackToSteer = new double[fl.NR];
                int iz0 = Interp.Bracket(fl.Z, 0);
                for (int ir = 0; ir < fl.NR; ir++)
                {
                    var wl = fl.Weights(0, fl.Rack[ir]); var wr = fr.Weights(0, fr.Rack[ir]);
                    double dl = Heading(CornerTable.E(fl.Nx, wl), CornerTable.E(fl.Ny, wl), true), dr = Heading(CornerTable.E(fr.Nx, wr), CornerTable.E(fr.Ny, wr), false);
                    t.RackToSteer[ir] = 0.5 * (dl + dr);
                }
            }
            return t;
        }

        static void Fill(CornerTable ct, Corner corner, UprightPose u, int k, RodMount rodOn)
        {
            var n = u.SP.Normalized(); ct.Nx[k] = n.X; ct.Ny[k] = n.Y; ct.Nz[k] = n.Z;
            var cp = corner.ContactPatch(u); ct.CpX[k] = cp.X; ct.CpY[k] = cp.Y; ct.CpZ[k] = cp.Z;
            ct.WcX[k] = u.WC.X; ct.WcY[k] = u.WC.Y; ct.WcZ[k] = u.WC.Z;
            ct.UBJ[k] = u.PU; ct.LBJ[k] = u.PL; ct.TieO[k] = u.PS;
            var d = corner.D; var p0 = ct.RodWheel0;
            switch (rodOn)
            {
                case RodMount.Upright: ct.RodW[k] = corner.OnUpright(u, p0); break;
                case RodMount.LowerWishbone: { var ax = (d.CLA - d.CLF).Normalized(); double th = Geo.AngleAbout(Geo.Perp(d.PL, d.CLF, ax), Geo.Perp(u.PL, d.CLF, ax), ax); ct.RodW[k] = d.CLF + Geo.Rodrigues(p0 - d.CLF, ax, th); break; }
                default: { var ax = (d.CUA - d.CUF).Normalized(); double th = Geo.AngleAbout(Geo.Perp(d.PU, d.CUF, ax), Geo.Perp(u.PU, d.CUF, ax), ax); ct.RodW[k] = d.CUF + Geo.Rodrigues(p0 - d.CUF, ax, th); break; }
            }
        }

        /// <summary>Wheel heading angle (rad, + = to the left of the body x axis) from the spindle direction.</summary>
        public static double Heading(double nx, double ny, bool left) => left ? Math.Atan2(-nx, ny) : Math.Atan2(nx, -ny);

        /// <summary>Rack displacement (mm) giving a mean front road-wheel steer (rad, + left), from the table.</summary>
        public double RackFor(double steerRad)
        {
            if (RackToSteer == null) return 0;
            var s = RackToSteer; var r = RackGrid; bool inc = s[s.Length - 1] > s[0];
            if (inc) return Interp.LinExtrap(steerRad, s, r);
            var sr = (double[])s.Clone(); var rr = (double[])r.Clone(); Array.Reverse(sr); Array.Reverse(rr);
            return Interp.LinExtrap(steerRad, sr, rr);
        }
        public double SteerFor(double rack) => RackToSteer == null ? 0 : Interp.LinExtrap(rack, RackGrid, RackToSteer);
    }
}
