// EastDynamics - suspension member (link) loads.
// Each corner is solved from the upright (with wheel) free body: tyre forces at the contact patch (or at the wheel centre for
// drive torque delivered through a half shaft), the aligning moment, unsprung weight and inertia, carried by the upper and lower
// wishbones, the tie rod / toe link and the push / pull rod. A wishbone without the rod is two two-force legs. When the rod is
// mounted on a wishbone, that wishbone is a rigid arm hinged on its pickup axis: its ball-joint force is solved together with the
// rod force from the arm's moment balance about the pickup axis, and its leg forces are its pickup reaction resolved along the two
// legs (validated against DaveLap3D's multibody solver: dlval force). Positive = tension.
using System;
using System.Collections.Generic;
using System.Linq;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.Kinematics;

namespace EastLap.Analysis
{
    public sealed class MemberSet
    {
        public static readonly string[] Names = { "UWB fore", "UWB aft", "LWB fore", "LWB aft", "Tie rod", "Push/pull rod" };
        public static readonly string[] Keys = { "uwb_f", "uwb_a", "lwb_f", "lwb_a", "tie", "rod" };
    }

    public sealed class MemberLoadSummary
    {
        public string Corner, Member; public double MaxTension, MaxCompression, SAtTension, SAtCompression, TAtTension, TAtCompression, Length;
    }

    public sealed class LinkLoadResult
    {
        public Dictionary<string, double[]> Ch = new Dictionary<string, double[]>(); // "<corner>_<key>" -> N
        public List<MemberLoadSummary> Summary = new List<MemberLoadSummary>();
        public int Singular;
        public MemberLoadSummary Get(string corner, string key) => Summary.FirstOrDefault(s => s.Corner == corner && s.Member == key);
    }

    public static class LinkLoads
    {
        /// <summary>Member forces for one corner state. Points in mm (vehicle frame), forces N, moment N m.</summary>
        public static double[] Solve(CornerTable ct, RockerSystem rk, double travelMm, double rackMm, double fxBody, double fyBody, double fz, double mzNm,
                                     double unsprungKg, double axG, double ayG, bool forceAtWheelCentre, out bool ok)
        {
            var w = ct.Weights(travelMm, ct.Steered ? rackMm : 0);
            var ubj = CornerTable.E(ct.UBJ, w); var lbj = CornerTable.E(ct.LBJ, w); var tieO = CornerTable.E(ct.TieO, w); var rodW = CornerTable.E(ct.RodW, w);
            var cp = new Vec3(CornerTable.E(ct.CpX, w), CornerTable.E(ct.CpY, w), CornerTable.E(ct.CpZ, w));
            var wc = new Vec3(CornerTable.E(ct.WcX, w), CornerTable.E(ct.WcY, w), CornerTable.E(ct.WcZ, w));
            var tieI = ct.TIE0 + (ct.Steered ? ct.RackAxis * rackMm : Vec3.Zero);
            Vec3 rodI;
            int side = ct.Left ? 0 : 1;
            if (rk != null) { double th = rk.ThetaFast(side, travelMm); rodI = rk.RotatePoint(side, rk.Def(side).RodRocker, th); }
            else rodI = rodW + new Vec3(0, ct.Left ? 1 : -1, 1) * 100; // nominal when no rocker data
            Vec3 rodAt = ct.RodOn == RodMount.Upright ? rodW : ct.RodOn == RodMount.LowerWishbone ? lbj : ubj;
            var Fin = new Vec3(-unsprungKg * axG * Geo.G, -unsprungKg * ayG * Geo.G, -unsprungKg * Geo.G);
            int holder = ct.RodOn == RodMount.UpperWishbone ? 1 : ct.RodOn == RodMount.LowerWishbone ? 2 : 0;
            if (Exact && rk != null)
                return SolveCorner(ubj, lbj, tieO, rodW, ct.CUF, ct.CUA, ct.CLF, ct.CLA, tieI, rodI, holder, cp, wc, new Vec3(fxBody, fyBody, fz), new Vec3(0, 0, mzNm * 1000), Fin, Vec3.Zero, forceAtWheelCentre, out ok, out _);
            var outb = new[] { ubj, ubj, lbj, lbj, tieO, rodAt };
            var dirs = new[] { (ct.CUF - ubj), (ct.CUA - ubj), (ct.CLF - lbj), (ct.CLA - lbj), (tieI - tieO), (rodI - rodW) };
            return SolvePoints(outb, dirs, cp, wc, new Vec3(fxBody, fyBody, fz), mzNm, Fin, forceAtWheelCentre, out ok);
        }

        /// <summary>Rod on a wishbone solved exactly (rigid arm on its pickup axis); false = the rod's force taken at the ball joint.</summary>
        public static bool Exact = true;

        /// <summary>One corner, exact for a rod on a wishbone. holder: 0 = rod on the upright, 1 = on the upper wishbone, 2 = on the lower.
        /// Points in mm, forces N, moments N mm. Returns [upper fore, upper aft, lower fore, lower aft, tie rod, rod] (N, + = tension);
        /// legRemainder = the part of the rod-carrying arm's pickup reaction that its two legs cannot carry as pure axial forces (N).</summary>
        public static double[] SolveCorner(Vec3 ubj, Vec3 lbj, Vec3 tieO, Vec3 rodW, Vec3 uf, Vec3 ur, Vec3 lf, Vec3 lr, Vec3 tieI, Vec3 rodI, int holder,
                                           Vec3 cp, Vec3 wc, Vec3 Ftyre, Vec3 tyreMomentNmm, Vec3 Fin, Vec3 extraMomentNmm, bool forceAtWheelCentre, out bool ok, out double legRemainder)
            => SolveCorner(ubj, lbj, tieO, rodW, uf, ur, lf, lr, tieI, rodI, holder, cp, wc, Ftyre, tyreMomentNmm, Fin, extraMomentNmm, forceAtWheelCentre, out ok, out legRemainder, out _);
        /// <summary>As above; carryingBallJoint = the ball-joint force on the upright of the arm that carries the rod (N; zero when holder = 0).</summary>
        public static double[] SolveCorner(Vec3 ubj, Vec3 lbj, Vec3 tieO, Vec3 rodW, Vec3 uf, Vec3 ur, Vec3 lf, Vec3 lr, Vec3 tieI, Vec3 rodI, int holder,
                                           Vec3 cp, Vec3 wc, Vec3 Ftyre, Vec3 tyreMomentNmm, Vec3 Fin, Vec3 extraMomentNmm, bool forceAtWheelCentre, out bool ok, out double legRemainder, out Vec3 carryingBallJoint)
        {
            legRemainder = 0; carryingBallJoint = Vec3.Zero;
            if (holder == 0)
                return SolvePoints(new[] { ubj, ubj, lbj, lbj, tieO, rodW }, new[] { uf - ubj, ur - ubj, lf - lbj, lr - lbj, tieI - tieO, rodI - rodW }, cp, wc, Ftyre, tyreMomentNmm, Fin, extraMomentNmm, forceAtWheelCentre, out ok);
            // unknowns: the free arm's two legs, tie rod, rod, and the carrying arm's ball-joint force on the upright (3)
            Vec3 bjF = holder == 1 ? lbj : ubj, pF1 = holder == 1 ? lf : uf, pF2 = holder == 1 ? lr : ur;      // free (two-force) arm
            Vec3 bjC = holder == 1 ? ubj : lbj, pC1 = holder == 1 ? uf : lf, pC2 = holder == 1 ? ur : lr;      // arm carrying the rod
            var e1 = (pF1 - bjF).Normalized(); var e2 = (pF2 - bjF).Normalized(); var et = (tieI - tieO).Normalized(); var er = (rodI - rodW).Normalized();
            var o = wc; var A = new double[7, 7]; var b = new double[7];
            void Col(int k, Vec3 f, Vec3 at) { var m = Vec3.Cross(at - o, f); A[0, k] = f.X; A[1, k] = f.Y; A[2, k] = f.Z; A[3, k] = m.X; A[4, k] = m.Y; A[5, k] = m.Z; }
            Col(0, e1, bjF); Col(1, e2, bjF); Col(2, et, tieO);
            Col(4, new Vec3(1, 0, 0), bjC); Col(5, new Vec3(0, 1, 0), bjC); Col(6, new Vec3(0, 0, 1), bjC); // column 3 (rod) is not on the upright
            // carrying arm: moment about its pickup axis of the ball-joint reaction (-F) and the rod's pull (t er) is zero
            var ax = (pC2 - pC1).Normalized(); var rb = bjC - pC1; var rr = rodW - pC1;
            var mR = Vec3.Cross(rr, er); A[6, 3] = Vec3.Dot(mR, ax);
            var mx = Vec3.Cross(rb, new Vec3(-1, 0, 0)); var my = Vec3.Cross(rb, new Vec3(0, -1, 0)); var mz = Vec3.Cross(rb, new Vec3(0, 0, -1));
            A[6, 4] = Vec3.Dot(mx, ax); A[6, 5] = Vec3.Dot(my, ax); A[6, 6] = Vec3.Dot(mz, ax);
            var Fyz = new Vec3(0, Ftyre.Y, Ftyre.Z);
            var Mext = Vec3.Cross(cp - o, forceAtWheelCentre ? Fyz : Ftyre) + tyreMomentNmm + extraMomentNmm; var Fext = Ftyre + Fin;
            b[0] = -Fext.X; b[1] = -Fext.Y; b[2] = -Fext.Z; b[3] = -Mext.X; b[4] = -Mext.Y; b[5] = -Mext.Z; b[6] = 0;
            var x = LinAlg.Solve(A, b);
            ok = x != null && x.All(Stats.Finite); if (!ok) return new double[6];
            // the carrying arm's pickup reaction R = F - t er, resolved along its legs (two-force convention)
            var F = new Vec3(x[4], x[5], x[6]); var R = F - er * x[3]; carryingBallJoint = F;
            var c1 = (pC1 - bjC).Normalized(); var c2 = (pC2 - bjC).Normalized();
            double aa = Vec3.Dot(c1, c1), ab = Vec3.Dot(c1, c2), bb = Vec3.Dot(c2, c2), fa = Vec3.Dot(R, c1), fb = Vec3.Dot(R, c2), det = aa * bb - ab * ab;
            double l1 = (fa * bb - fb * ab) / det, l2 = (fb * aa - fa * ab) / det; legRemainder = (R - c1 * l1 - c2 * l2).Norm;
            return holder == 1 ? new[] { l1, l2, x[0], x[1], x[2], x[3] } : new[] { x[0], x[1], l1, l2, x[2], x[3] };
        }

        /// <summary>The six two-force members of a corner from explicit geometry: outb = where each member's force acts on the upright,
        /// dirs = the member directions (towards the chassis / rocker / rack), the tyre force at the contact patch cp (N, body axes), the
        /// aligning moment (N m), the unsprung weight and inertia fin (N) and the wheel centre wc (moments are taken there). Points in mm.
        /// Returns the member forces (N, + = tension).</summary>
        public static double[] SolvePoints(Vec3[] outb, Vec3[] dirs, Vec3 cp, Vec3 wc, Vec3 Ftyre, double mzNm, Vec3 Fin, bool forceAtWheelCentre, out bool ok) => SolvePoints(outb, dirs, cp, wc, Ftyre, new Vec3(0, 0, mzNm * 1000), Fin, Vec3.Zero, forceAtWheelCentre, out ok);
        /// <summary>As above with a full tyre moment and an extra moment about the wheel centre (N mm), e.g. from the unsprung inertia.</summary>
        public static double[] SolvePoints(Vec3[] outb, Vec3[] dirs, Vec3 cp, Vec3 wc, Vec3 Ftyre, Vec3 tyreMomentNmm, Vec3 Fin, Vec3 extraMomentNmm, bool forceAtWheelCentre, out bool ok)
        {
            var A = new double[6, 6]; var b = new double[6];
            var o = wc; // moments about the wheel centre (mm)
            for (int k = 0; k < 6; k++)
            {
                var e = dirs[k].Normalized(); var m = Vec3.Cross(outb[k] - o, e);
                A[0, k] = e.X; A[1, k] = e.Y; A[2, k] = e.Z; A[3, k] = m.X; A[4, k] = m.Y; A[5, k] = m.Z;
            }
            // external loads on the upright + wheel
            var Fyz = new Vec3(0, Ftyre.Y, Ftyre.Z);
            var Mext = Vec3.Cross(cp - o, forceAtWheelCentre ? Fyz : Ftyre) + tyreMomentNmm + extraMomentNmm;
            var Fext = Ftyre + Fin;
            b[0] = -Fext.X; b[1] = -Fext.Y; b[2] = -Fext.Z; b[3] = -Mext.X; b[4] = -Mext.Y; b[5] = -Mext.Z;
            var t = LinAlg.Solve(A, b);
            ok = t != null && t.All(Stats.Finite);
            return ok ? t : new double[6];
        }

        /// <summary>Member force histories from a recorded 15-DOF run.</summary>
        public static LinkLoadResult FromRun(VehicleModel m, SimResult run)
        {
            var res = new LinkLoadResult(); int n = run.Length; if (n == 0) return res;
            var rack = run["rack"]; var ax = run["ax"]; var ay = run["ay"]; var dist = run["distance"] ?? run["time"]; var time = run["time"];
            for (int i = 0; i < 4; i++)
            {
                string c = Simulator.Corners[i]; var ct = m.T.C[i]; var rk = m.T.Rockers[i / 2];
                var tr = run[$"travel_{c}"]; var fx = run[$"FxBody_{c}"]; var fy = run[$"FyBody_{c}"]; var fz = run[$"Fz_{c}"]; var mz = run[$"Mz_{c}"]; var td = run[$"drive_torque_{c}"]; var tb = run[$"brake_torque_{c}"];
                if (tr == null || fx == null) continue;
                var ch = new double[6][]; for (int k = 0; k < 6; k++) ch[k] = new double[n];
                // only the upright's share of unsprung mass is carried at the wheel centre by the members
                double mu = m.Mw[i] * 0.8;
                for (int j = 0; j < n; j++)
                {
                    bool atWc = !m.HubDrive && m.Driven[i] && td != null && tb != null && td[j] > Math.Abs(tb[j]);
                    var f = Solve(ct, rk, tr[j], rack?[j] ?? 0, fx[j], fy[j], fz[j], mz?[j] ?? 0, mu, ax?[j] ?? 0, ay?[j] ?? 0, atWc, out bool ok);
                    if (!ok) res.Singular++;
                    for (int k = 0; k < 6; k++) ch[k][j] = f[k];
                }
                for (int k = 0; k < 6; k++)
                {
                    res.Ch[$"{c}_{MemberSet.Keys[k]}"] = ch[k];
                    int it = 0, ic = 0; for (int j = 1; j < n; j++) { if (ch[k][j] > ch[k][it]) it = j; if (ch[k][j] < ch[k][ic]) ic = j; }
                    res.Summary.Add(new MemberLoadSummary
                    {
                        Corner = c, Member = MemberSet.Keys[k], MaxTension = Math.Max(0, ch[k][it]), MaxCompression = Math.Max(0, -ch[k][ic]),
                        SAtTension = dist[it], SAtCompression = dist[ic], TAtTension = time[it], TAtCompression = time[ic], Length = MemberLength(ct, rk, k)
                    });
                }
            }
            return res;
        }

        public static double MemberLength(CornerTable ct, RockerSystem rk, int k)
        {
            var w = ct.Weights(0, 0);
            var ubj = CornerTable.E(ct.UBJ, w); var lbj = CornerTable.E(ct.LBJ, w); var tieO = CornerTable.E(ct.TieO, w); var rodW = CornerTable.E(ct.RodW, w);
            switch (k)
            {
                case 0: return (ct.CUF - ubj).Norm; case 1: return (ct.CUA - ubj).Norm; case 2: return (ct.CLF - lbj).Norm; case 3: return (ct.CLA - lbj).Norm;
                case 4: return (ct.TIE0 - tieO).Norm;
                default: { int side = ct.Left ? 0 : 1; var ri = rk != null ? rk.RotatePoint(side, rk.Def(side).RodRocker, rk.ThetaFast(side, 0)) : rodW; return (ri - rodW).Norm; }
            }
        }

        /// <summary>Paper method (McDonald et al. SAE 11MSEC-0007, fig. 3/4): two-force legs of a triangular arm, a ball-joint
        /// load P in the arm plane at angle gamma (0..180 deg, measured from the vehicle's longitudinal axis, 90 = pure outward).
        /// alpha / beta: angles of the fore / aft legs from the lateral direction (included angle = alpha + beta). Tension +.
        /// Reproduces the paper's result: alpha = beta = 15 deg, P = 4.5 kN -> 9 kN peak at gamma ~ 15 deg.</summary>
        public static (double r1, double r2) PaperLegForces(double alphaDeg, double betaDeg, double gammaDeg, double P)
        {
            // legs from the ball joint to the inboard pickups at +alpha (fore) and -beta (aft) from the inboard (lateral) direction
            double a = alphaDeg * Geo.Deg, bta = betaDeg * Geo.Deg, g = gammaDeg * Geo.Deg;
            var e1 = new[] { Math.Sin(a), -Math.Cos(a) }; var e2 = new[] { -Math.Sin(bta), -Math.Cos(bta) };
            var load = new[] { P * Math.Cos(g), P * Math.Sin(g) }; // gamma = 90 deg: pure outward (tension in both legs)
            double det = e1[0] * e2[1] - e1[1] * e2[0]; if (Math.Abs(det) < 1e-12) return (double.NaN, double.NaN);
            // R1 e1 + R2 e2 + load = 0  (legs pull the joint toward the chassis when in tension)
            double r1 = (-load[0] * e2[1] + load[1] * e2[0]) / det, r2 = (-e1[0] * load[1] + e1[1] * load[0]) / det;
            return (r1, r2);
        }
    }
}
