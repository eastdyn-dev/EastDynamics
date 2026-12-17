// EastDynamics - line planning for the lap: the minimum-curvature line (in the cone corridor or inside the course boundaries)
// and its quasi-steady speed plan in the 15-DOF model's g-g-v envelope. The plan is the reference the NMPC on the 15-DOF
// model starts from (NmpcController.cs); no other vehicle model is used.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using EastLap.Core;

namespace EastLap.Dynamics
{
    public sealed class PlanResult
    {
        public double LapTime; public double[] T, S, N, V, Ax, Ay, X, Y, Xi; public double MaxViolation;
        public Track Line; public double[] LineV, LineAx, LineAy;
        /// <summary>Extra channels with the same length as T (optional).</summary>
        public Dictionary<string, double[]> Extra;
        public SimResult ToResult(string name)
        {
            var r = new SimResult { Name = name };
            r.Ch["time"] = T; r.Ch["distance"] = S; r.Ch["lateral_offset"] = N; r.Ch["speed"] = V; r.Ch["speed_kmh"] = V.Select(v => v * 3.6).ToArray();
            r.Ch["ax"] = Ax.Select(a => a / Geo.G).ToArray(); r.Ch["ay"] = Ay.Select(a => a / Geo.G).ToArray(); r.Ch["x"] = X; r.Ch["y"] = Y;
            foreach (var k in new[] { "time", "distance", "lateral_offset", "speed", "speed_kmh", "ax", "ay", "x", "y" }) r.Units[k] = k == "time" ? "s" : k.StartsWith("speed_kmh") ? "km/h" : k == "speed" ? "m/s" : k.StartsWith("a") ? "g" : "m";
            if (Extra != null)
                foreach (var kv in Extra)
                {
                    if (kv.Value.Length != T.Length) continue; r.Ch[kv.Key] = kv.Value;
                    var k = kv.Key; r.Units[k] = k.StartsWith("fz_") ? "N" : k == "rack" ? "mm" : k == "yaw_rate" ? "deg/s" : k == "throttle" || k == "brake" ? "" : "deg";
                }
            r.Scalars["lap_time"] = LapTime; return r;
        }
    }

    /// <summary>
    /// Cone corridor: the car follows the track line and may use only +/- half of a narrow corridor around it. The line inside
    /// the corridor is the minimum-curvature one (elastic-band smoothing with the offset clamped to the corridor), and the
    /// speed is the quasi-steady profile in the 15-DOF envelope - validated against the logged Calder Park lap.
    /// </summary>
    public static class CorridorPlanner
    {
        public static Track Line(Track tr, double half, int iters = 400) => half <= 1e-4 ? tr : Line(tr, i => (-half, half), iters);

        /// <summary>Minimum-curvature line inside the track boundaries less a margin (car half-width + clearance).</summary>
        public static Track WithinEdges(Track tr, double margin, int iters = 600) => WithinEdges(tr, margin, null, out _, 0.2, iters);

        static Func<int, (double lo, double hi)> EdgeBounds(Track tr, double margin, double[] extraL = null, double[] extraR = null) => i =>
        {
            double lo = tr.ER_(i) + margin + (extraR != null ? extraR[i] : 0), hi = tr.EL_(i) - margin - (extraL != null ? extraL[i] : 0);
            if (hi - lo < 0.1) { double m = 0.5 * (hi + lo); lo = m - 0.05; hi = m + 0.05; } return (lo, hi);
        };

        /// <summary>
        /// The extra room (m) each side of the line needs at each track station beyond the edge margin, from the line's curvature:
        /// in a turn the outside front corner swings out and the inside rear cuts in (SteeringLock.TurnSweep). Taken as the largest
        /// over the car's length either side of the station. extraL / extraR are for the left (+) and right edges.
        /// </summary>
        public static void TurnExtras(Track tr, Track line, SteeringLock lk, out double[] extraL, out double[] extraR)
        {
            int n = tr.N; var l0 = new double[n]; var r0 = new double[n]; extraL = new double[n]; extraR = new double[n];
            for (int i = 0; i < n; i++)
            {
                int j = Math.Min(line.N - 1, (int)Math.Round((double)i * line.N / n)); double k = line.K[j];
                var (o, inn) = lk.TurnSweep(k);
                if (k > 0) { r0[i] = o; l0[i] = inn; } else { l0[i] = o; r0[i] = inn; }   // left turn: the outside is the right edge
            }
            int w = Math.Max(1, (int)Math.Ceiling(2.0 / Math.Max(0.1, tr.Length / n)));
            for (int i = 0; i < n; i++)
                for (int d = -w; d <= w; d++)
                {
                    int q = i + d; if (tr.Closed) q = ((q % n) + n) % n; else if (q < 0 || q >= n) continue;
                    extraL[i] = Math.Max(extraL[i], l0[q]); extraR[i] = Math.Max(extraR[i], r0[q]);
                }
        }

        /// <summary>Where the planned line had to give way to the steering lock.</summary>
        public sealed class LockReport
        {
            /// <summary>Turns tighter than the lock allows: station on the track (m), line radius before (m), how far the line had to
            /// move into the edge margin (m), how far the outside front tyre sweeps past the boundary (m, + = over the cone line).</summary>
            public System.Collections.Generic.List<(double s, double rBefore, double rAfter, double intoMargin, double tyreOver)> Turns = new System.Collections.Generic.List<(double, double, double, double, double)>();
            public double RPlan;
        }

        /// <summary>
        /// Minimum-curvature line inside the edges, drivable with the car's steering lock. The elastic band gives the overall
        /// shape but wraps the inside of a turn like a string (kinks at gates, a tight wrap round an apex cone), so it is then
        /// smoothed for least curvature (sum of k^2 ds) inside the limits, which spreads each turn over the width. With a steering
        /// lock, curvature above full lock less the understeer reserve is penalised hard, and the outside limit may then use the
        /// edge margin (down to hardMargin from the cone line) at a cost; the report lists those turns and how far the outside
        /// front tyre sweeps past the boundary.
        /// </summary>
        public static Track WithinEdges(Track tr, double margin, SteeringLock lk, out LockReport rep, double hardMargin = 0.2, int iters = 600, double[] extraL = null, double[] extraR = null)
        {
            rep = new LockReport();
            var b = EdgeBounds(tr, margin, extraL, extraR); int n = tr.N;
            var nx = new double[n]; var ny = new double[n];
            for (int i = 0; i < n; i++) { nx[i] = -Math.Sin(tr.Psi[i]); ny[i] = Math.Cos(tr.Psi[i]); }
            var lim = Enumerable.Range(0, n).Select(b).ToArray();
            var off = Offsets(tr, b, iters);
            var sm = new CurvatureSmoother(tr, off, nx, ny);
            var all = Enumerable.Repeat(true, n).ToArray();
            sm.Run(lim, lim, all, 0, 500);
            Track Build() { var x = new double[n]; var y = new double[n]; for (int i = 0; i < n; i++) { x[i] = tr.X[i] + off[i] * nx[i]; y[i] = tr.Y[i] + off[i] * ny[i]; } return Track.FromPoints(x, y, lim.Select(q => q.hi - q.lo).ToArray(), tr.Closed, tr.Length / n, tr.Name + " (line)", 0); }
            if (lk == null) return Build();
            double kMax = lk.KPlan, rPlan = 1 / kMax; rep.RPlan = rPlan;
            var k0 = Enumerable.Range(0, n).Select(sm.Kappa).ToArray();
            var tight = k0.Select(k => Math.Abs(k) > kMax * 1.02).ToArray();
            if (!tight.Any(q => q)) return Build();
            var hard = Enumerable.Range(0, n).Select(i => { double lo = tr.ER_(i) + hardMargin, hi = tr.EL_(i) - hardMargin; if (hi < lo) { double m = 0.5 * (hi + lo); lo = hi = m; } return (lo, hi); }).ToArray();
            var act = new bool[n];
            for (int i = 0; i < n; i++) if (tight[i]) for (int j = -25; j <= 25; j++) { int q = i + j; if (tr.Closed) q = ((q % n) + n) % n; else if (q < 1 || q > n - 2) continue; act[q] = true; }
            sm.Run(lim, hard, act, kMax, 400);
            sm.RunBumps(lim, hard, act, kMax, 300);
            sm.Run(lim, hard, act, kMax, 200);
            // report each tight turn (contiguous run of stations whose smoothed line was tighter than the plan radius)
            var k1 = Enumerable.Range(0, n).Select(sm.Kappa).ToArray();
            int ii = 0;
            while (ii < n)
            {
                if (!tight[ii]) { ii++; continue; }
                int j0 = Math.Max(0, ii - 10), j1 = ii; while (j1 < n && tight[j1]) j1++; j1 = Math.Min(n - 1, j1 + 10);
                double rB = double.MaxValue, rA = double.MaxValue, into = 0, over = double.NegativeInfinity, sAt = tr.S[ii];
                for (int j = j0; j <= j1; j++)
                {
                    rB = Math.Min(rB, 1 / Math.Max(1e-9, Math.Abs(k0[j]))); rA = Math.Min(rA, 1 / Math.Max(1e-9, Math.Abs(k1[j])));
                    into = Math.Max(into, Math.Max(lim[j].lo - off[j], off[j] - lim[j].hi));
                    if (Math.Abs(k1[j]) > 1.0 / 8)
                    {
                        // outside of the turn: the right edge for a left turn
                        double dOut = k1[j] > 0 ? off[j] - tr.ER_(j) : tr.EL_(j) - off[j];
                        double sweep = lk.OuterSweep(lk.RRearFor(k1[j])) - 1 / Math.Abs(k1[j]);
                        if (sweep - dOut > over) { over = sweep - dOut; sAt = tr.S[j]; }
                    }
                }
                if (rA < lk.RCgMin * 0.995) over = Math.Max(over, double.PositiveInfinity);
                rep.Turns.Add((sAt, rB, rA, Math.Max(0, into), over));
                ii = j1 + 1;
            }
            return Build();
        }

        /// <summary>
        /// Least-curvature smoothing of a line given as lateral offsets: coordinate-wise Newton steps on sum(k^2 ds), plus a stiff
        /// penalty on curvature above kMax (steering lock) and a penalty for using the margin between the soft and hard limits.
        /// </summary>
        sealed class CurvatureSmoother
        {
            readonly Track tr; readonly double[] off, nx, ny; readonly int n; const double WLock = 3000, WMargin = 2;
            public CurvatureSmoother(Track t, double[] o, double[] x, double[] y) { tr = t; off = o; nx = x; ny = y; n = t.N; }
            int W(int i) => tr.Closed ? ((i % n) + n) % n : Math.Max(0, Math.Min(n - 1, i));
            public double Kappa(int i) { Seg(i, out double k, out _); return k; }
            void Seg(int i, out double k, out double ds)
            {
                int a = W(i - 1), c = W(i + 1);
                double ax = tr.X[a] + off[a] * nx[a], ay = tr.Y[a] + off[a] * ny[a], bx = tr.X[i] + off[i] * nx[i], by = tr.Y[i] + off[i] * ny[i], cx = tr.X[c] + off[c] * nx[c], cy = tr.Y[c] + off[c] * ny[c];
                double cr = (bx - ax) * (cy - by) - (by - ay) * (cx - bx), l1 = Math.Sqrt((bx - ax) * (bx - ax) + (by - ay) * (by - ay)), l2 = Math.Sqrt((cx - bx) * (cx - bx) + (cy - by) * (cy - by)), l3 = Math.Sqrt((cx - ax) * (cx - ax) + (cy - ay) * (cy - ay));
                k = 2 * cr / Math.Max(1e-9, l1 * l2 * l3); ds = 0.5 * (l1 + l2);
            }
            double Term(int j, double kMax)
            {
                if (!tr.Closed && (j < 1 || j > n - 2)) return 0;
                Seg(j, out double k, out double ds); double t = k * k;
                if (kMax > 0) { double ex = Math.Abs(k) - kMax; if (ex > 0) t += WLock * ex * ex; }
                return t * ds;
            }
            double Local(int i, double kMax, (double lo, double hi)[] soft)
            {
                double j = Term(W(i - 1), kMax) + Term(i, kMax) + Term(W(i + 1), kMax);
                double into = Math.Max(0, Math.Max(soft[i].lo - off[i], off[i] - soft[i].hi));
                return j + WMargin * into * into;
            }
            /// <summary>Same objective, with moves of smooth bumps (several widths) so whole arcs can widen together.</summary>
            public void RunBumps((double lo, double hi)[] soft, (double lo, double hi)[] hard, bool[] active, double kMax, int sweeps)
            {
                int[] widths = { 10, 6, 3 }; var save = new double[n];
                for (int sw = 0; sw < sweeps; sw++)
                {
                    double gain = 0;
                    foreach (int sg in widths)
                    {
                        int half = 3 * sg;
                        for (int c = 0; c < n; c += Math.Max(1, sg / 2))
                        {
                            if (!active[c]) continue;
                            var idx = new int[2 * half + 1]; var w = new double[idx.Length];
                            for (int j = -half; j <= half; j++) { idx[j + half] = W(c + j); w[j + half] = Math.Exp(-0.5 * j * j / (double)(sg * sg)); }
                            if (!tr.Closed && (c - half < 1 || c + half > n - 2)) continue;
                            double J(double a)
                            {
                                for (int q = 0; q < idx.Length; q++) { int i = idx[q]; off[i] = Math.Max(hard[i].lo, Math.Min(hard[i].hi, save[i] + a * w[q])); }
                                double sum = 0; for (int q = -1; q <= idx.Length; q++) sum += Term(W(c - half + q), kMax);
                                for (int q = 0; q < idx.Length; q++) { int i = idx[q]; double into = Math.Max(0, Math.Max(soft[i].lo - off[i], off[i] - soft[i].hi)); sum += WMargin * into * into; }
                                return sum;
                            }
                            foreach (int i in idx) save[i] = off[i];
                            const double e = 0.02; double j0 = J(0), jp = J(e), jm = J(-e);
                            double g = (jp - jm) / (2 * e), h = (jp - 2 * j0 + jm) / (e * e), step = h > 1e-9 ? -g / h : (g > 0 ? -e : e);
                            step = Math.Max(-0.3, Math.Min(0.3, step)); double best = 0, jb = j0;
                            for (int t = 0; t < 5; t++) { double jt = J(step); if (jt < jb) { best = step; jb = jt; break; } step *= 0.5; }
                            J(best); gain += j0 - jb;
                        }
                    }
                    if (gain < 1e-7) break;
                }
            }

            public void Run((double lo, double hi)[] soft, (double lo, double hi)[] hard, bool[] active, double kMax, int sweeps)
            {
                const double e = 0.01;
                for (int sw = 0; sw < sweeps; sw++)
                {
                    double maxStep = 0; bool fwd = sw % 2 == 0;
                    for (int c = 0; c < n; c++)
                    {
                        int i = fwd ? c : n - 1 - c; if (!active[i] || (!tr.Closed && (i < 1 || i > n - 2))) continue;
                        double o0 = off[i], lo = hard[i].lo, hi = hard[i].hi; if (hi - lo < 1e-6) continue;
                        double j0 = Local(i, kMax, soft);
                        off[i] = Math.Min(hi, o0 + e); double jp = Local(i, kMax, soft); double ep = off[i] - o0;
                        off[i] = Math.Max(lo, o0 - e); double jm = Local(i, kMax, soft); double em = o0 - off[i];
                        double step;
                        if (ep > 1e-9 && em > 1e-9)
                        {
                            double g = (jp - jm) / (ep + em), h = 2 * ((jp - j0) / ep + (jm - j0) / em) / (ep + em);
                            step = h > 1e-9 ? -g / h : (g > 0 ? -e : e);
                        }
                        else step = jp < j0 ? ep : (jm < j0 ? -em : 0);
                        step = Math.Max(-0.1, Math.Min(0.1, step));
                        double best = o0, jb = j0;
                        for (int t = 0; t < 4; t++)
                        {
                            off[i] = Math.Max(lo, Math.Min(hi, o0 + step)); double jt = Local(i, kMax, soft);
                            if (jt < jb) { best = off[i]; jb = jt; break; }
                            step *= 0.5;
                        }
                        off[i] = best; maxStep = Math.Max(maxStep, Math.Abs(best - o0));
                    }
                    if (maxStep < 2e-5) break;
                }
            }
        }

        public static Track Line(Track tr, Func<int, (double lo, double hi)> bounds, int iters = 400)
        {
            var off = Offsets(tr, bounds, iters); int n = tr.N; var lim = Enumerable.Range(0, n).Select(bounds).ToArray();
            var x = new double[n]; var y = new double[n];
            for (int i = 0; i < n; i++) { x[i] = tr.X[i] - off[i] * Math.Sin(tr.Psi[i]); y[i] = tr.Y[i] + off[i] * Math.Cos(tr.Psi[i]); }
            return Track.FromPoints(x, y, lim.Select(q => q.hi - q.lo).ToArray(), tr.Closed, tr.Length / n, tr.Name + " (line)", 0);
        }

        /// <summary>Lateral offsets of the elastic-band line from the track line (+ left), one per track station.</summary>
        public static double[] Offsets(Track tr, Func<int, (double lo, double hi)> bounds, int iters = 400)
        {
            int n = tr.N; var off = new double[n]; var lim = Enumerable.Range(0, n).Select(bounds).ToArray();
            for (int i = 0; i < n; i++) off[i] = Math.Max(lim[i].lo, Math.Min(lim[i].hi, 0));
            var nx = new double[n]; var ny = new double[n];
            for (int i = 0; i < n; i++) { nx[i] = -Math.Sin(tr.Psi[i]); ny[i] = Math.Cos(tr.Psi[i]); }
            Func<int, int> W = i => tr.Closed ? ((i % n) + n) % n : Math.Max(0, Math.Min(n - 1, i));
            for (int it = 0; it < iters; it++)
                for (int i = 0; i < n; i++)
                {
                    if (!tr.Closed && (i == 0 || i == n - 1)) continue;
                    int a = W(i - 1), b = W(i + 1);
                    double px = 0.5 * (tr.X[a] + off[a] * nx[a] + tr.X[b] + off[b] * nx[b]), py = 0.5 * (tr.Y[a] + off[a] * ny[a] + tr.Y[b] + off[b] * ny[b]);
                    double target = (px - tr.X[i]) * nx[i] + (py - tr.Y[i]) * ny[i];
                    off[i] = Math.Max(lim[i].lo, Math.Min(lim[i].hi, off[i] + 0.8 * (target - off[i])));
                }
            return off;
        }

        /// <summary>Planned lap on the corridor line as an PlanResult (so it is used exactly like the optimised line).</summary>
        public static PlanResult Plan(Track tr, Envelope env, double half, bool standing) => PlanOn(tr, Line(tr, half), env, standing);

        public static PlanResult PlanOn(Track tr, Track line, Envelope env, bool standing)
        {
            var v = QssProfile.Speed(line, env, 0, 3, standing); int n = line.N; double ds = line.Length / n;
            var r = new PlanResult { T = new double[n], S = line.S.ToArray(), N = new double[n], V = v, Ax = new double[n], Ay = new double[n], X = line.X.ToArray(), Y = line.Y.ToArray(), Xi = new double[n] };
            double t = 0;
            for (int i = 0; i < n; i++)
            {
                double vn = v[(i + 1) % n]; r.T[i] = t; t += ds / Math.Max(0.3, 0.5 * (v[i] + vn));
                r.Ax[i] = (vn * vn - v[i] * v[i]) / (2 * ds); r.Ay[i] = v[i] * v[i] * line.K[i];
                // offset from the track line, for the lateral_offset channel
                int j = (int)Math.Round(line.S[i] / Math.Max(1e-9, line.Length) * tr.N) % tr.N;
                r.N[i] = (line.X[i] - tr.X[j]) * -Math.Sin(tr.Psi[j]) + (line.Y[i] - tr.Y[j]) * Math.Cos(tr.Psi[j]);
            }
            r.LapTime = t; r.Line = line; r.LineV = v.ToArray(); r.LineAx = r.Ax.ToArray(); r.LineAy = r.Ay.ToArray(); r.MaxViolation = 0;
            return r;
        }
    }

    /// <summary>Quasi-steady speed profile on a fixed path (forward/backward passes inside the envelope).</summary>
    public static class QssProfile
    {
        public static double[] Speed(Track path, Envelope env, double vCap = 0, int reps = 3, bool standing = false)
        {
            int n = path.N; var vlim = new double[n]; double ds = path.Length / n;
            for (int i = 0; i < n; i++)
            {
                double k = Math.Max(Math.Abs(path.K[i]), 1e-4), lo = 0.5, hi = 70;
                for (int it = 0; it < 40; it++) { double m = 0.5 * (lo + hi); if (m * m * k < env.L(m)) lo = m; else hi = m; }
                if (env.Lock != null)
                {
                    // tight turns: the steering lock left over limits ay; curvature averaged over about a car length (+/- 2 samples),
                    // since the car cannot steer into a single-sample spike of the line
                    double ka = 0; int nk = 0; for (int j = -2; j <= 2; j++) { int q = i + j; if (path.Closed) q = ((q % n) + n) % n; else if (q < 0 || q >= n) continue; ka += Math.Abs(path.K[q]); nk++; }
                    lo = Math.Min(lo, env.Lock.SpeedLimit(ka / Math.Max(1, nk)));
                }
                vlim[i] = vCap > 0 ? Math.Min(lo, vCap) : lo;
            }
            int N = n * reps; var vf = new double[N]; vf[0] = standing ? 0.5 : vlim[0];
            for (int i = 0; i < N - 1; i++) { double ay = vf[i] * vf[i] * path.K[i % n]; double a = env.AxAvail(vf[i], ay, true); vf[i + 1] = Math.Min(Math.Sqrt(Math.Max(vf[i] * vf[i] + 2 * a * ds, 0)), vlim[(i + 1) % n]); }
            var vb = new double[N]; vb[N - 1] = vf[N - 1];
            for (int i = N - 1; i > 0; i--) { double ay = vb[i] * vb[i] * path.K[i % n]; double b = env.AxAvail(vb[i], ay, false); vb[i - 1] = Math.Min(Math.Sqrt(vb[i] * vb[i] + 2 * b * ds), vlim[(i - 1) % n]); }
            var v = new double[n]; for (int i = 0; i < n; i++) v[i] = Math.Min(vf[(reps - 1) * n + i], vb[(reps - 1) * n + i]);
            return v;
        }
        public static double LapTime(Track path, double[] v)
        {
            double t = 0, ds = path.Length / path.N; for (int i = 0; i < v.Length; i++) { double vn = v[(i + 1) % v.Length]; t += ds / Math.Max(0.3, 0.5 * (v[i] + vn)); }
            return t;
        }
    }
}
