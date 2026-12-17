// EastDynamics - track centreline representation (thesis section 3.3.1): s, curvature, heading, X, Y, width.
using System;
using System.Collections.Generic;
using System.Linq;
using EastLap.Core;
using EastLap.IO;
using EastLap.Native;
using EastLap.Model;

namespace EastLap.Dynamics
{
    public sealed class Track
    {
        public string Name = "Track";
        public double[] S, X, Y, Psi, K, W; public double Length; public bool Closed = true;
        /// <summary>Optional course boundaries as lateral offsets from the reference line (+ left), e.g. cone gates from the track builder; null = +/- W/2.</summary>
        public double[] EL, ER;
        /// <summary>Optional cone positions (x, y): the course's cones (FSAE cones down or out are counted against them).</summary>
        public List<double[]> Cones = new List<double[]>();
        /// <summary>Base radius of the cones (m) when the boundaries EL / ER are cone lines (cone centres), so the car must keep half its
        /// width plus this from them; 0 for paved edges.</summary>
        public double ConeRadius;
        /// <summary>Road height (m) along the line when the file has a z column; null = flat.</summary>
        public double[] Z;
        /// <summary>Road banking along the resampled line (rad, + = left side up), from a "bank" column (deg); null = none.</summary>
        public double[] Bank;
        /// <summary>Road grade (rad, + = uphill in the direction of s) from the height column, and the banking, at distance s.</summary>
        public double GradeAt(double s)
        {
            if (Z == null || Z.Length < 2) return 0; double ds = Ds; double s0 = Wrap(s - 0.5 * ds), s1 = Wrap(s + 0.5 * ds);
            double dz = At(Z, s1) - At(Z, s0); return Math.Atan(dz / ds);
        }
        public double BankAt(double s) => Bank == null ? 0 : At(Bank, s);
        /// <summary>The points as read, before resampling and smoothing (x, y), for the track page's raw overlay.</summary>
        public double[] RawX, RawY;
        public bool HasEdges => EL != null && ER != null;
        public double ELAt(double s) => EL != null ? At(EL, s) : 0.5 * WAt(s);
        public double ERAt(double s) => ER != null ? At(ER, s) : -0.5 * WAt(s);
        public double EL_(int i) => EL != null ? EL[i] : 0.5 * W[i];
        public double ER_(int i) => ER != null ? ER[i] : -0.5 * W[i];
        public int N => S.Length;
        public double Ds => S.Length > 1 ? S[1] - S[0] : 1;

        /// <summary>
        /// Reads x, y [, z, curvature, ds, ...] or a headed CSV (x, y, width ...). Resamples the centreline every ds metres,
        /// recomputes heading and curvature from the smoothed geometry (curvature column, when present, is cross-checked only).
        /// </summary>
        public static Track FromCsv(string text, double defaultWidth = 3.5, double ds = 1.0, string name = "Track", int smoothPasses = 3, bool? closedOverride = null)
        {
            var rows = Csv.Read(text); int wcol = -1, xcol = 0, ycol = 1, lcol = -1, rcol = -1, zcol = -1, bcol = -1; int start = 0; double coneR = double.NaN; var bk = new List<double>();
            if (rows.Count > 0 && rows[0].Any(c => c.Length > 0 && char.IsLetter(c[0])))
            {
                var h = rows[0].Select(c => c.Trim().ToLowerInvariant()).ToArray();
                xcol = Math.Max(0, Array.FindIndex(h, c => c == "x" || c.StartsWith("x "))); ycol = Math.Max(1, Array.FindIndex(h, c => c == "y" || c.StartsWith("y ")));
                wcol = Array.FindIndex(h, c => c.StartsWith("w") || c.Contains("width")); start = 1;
                lcol = Array.FindIndex(h, c => c.StartsWith("left")); rcol = Array.FindIndex(h, c => c.StartsWith("right"));
                zcol = Array.FindIndex(h, c => c == "z" || c.StartsWith("z ") || c.StartsWith("height") || c.StartsWith("elev"));
                bcol = Array.FindIndex(h, c => c == "bank" || c.StartsWith("bank"));
            }
            else if (rows.Count > 0 && rows[0].Length >= 3) zcol = 2; // headless x, y, z, ...
            var pts = new List<(double x, double y, double w, double l, double r)>(); var cones = new List<double[]>(); bool inCones = false; var zs = new List<double>();
            for (int i = start; i < rows.Count; i++)
            {
                var r = rows[i]; if (r.Length < 1) continue;
                if (r[0].Trim().StartsWith("cones", StringComparison.OrdinalIgnoreCase)) { inCones = true; if (r.Length > 1) coneR = Fmt.Parse(r[1]); continue; }
                if (r.Length < 2) continue;
                if (inCones) { double cx = Fmt.Parse(r[0]), cy = Fmt.Parse(r[1]); if (Stats.Finite(cx) && Stats.Finite(cy)) cones.Add(new[] { cx, cy }); continue; }
                double x = Fmt.Parse(r[xcol]), y = Fmt.Parse(r[ycol]); if (!Stats.Finite(x) || !Stats.Finite(y)) continue;
                double w = wcol >= 0 && wcol < r.Length ? Fmt.Parse(r[wcol], defaultWidth) : defaultWidth;
                double el = lcol >= 0 && lcol < r.Length ? Fmt.Parse(r[lcol]) : double.NaN, er = rcol >= 0 && rcol < r.Length ? Fmt.Parse(r[rcol]) : double.NaN;
                if (pts.Count > 0 && Math.Abs(pts[pts.Count - 1].x - x) < 1e-9 && Math.Abs(pts[pts.Count - 1].y - y) < 1e-9) continue;
                pts.Add((x, y, w, el, er)); zs.Add(zcol >= 0 && zcol < r.Length ? Fmt.Parse(r[zcol]) : double.NaN); bk.Add(bcol >= 0 && bcol < r.Length ? Fmt.Parse(r[bcol]) : double.NaN);
            }
            if (pts.Count < 10) throw new FormatException("Track needs at least 10 points (x, y columns).");
            bool closed = closedOverride ?? Math.Sqrt(Math.Pow(pts[0].x - pts[pts.Count - 1].x, 2) + Math.Pow(pts[0].y - pts[pts.Count - 1].y, 2)) < 15;
            bool edges = pts.All(p => Stats.Finite(p.l) && Stats.Finite(p.r));
            var t = FromPoints(pts.Select(p => p.x).ToArray(), pts.Select(p => p.y).ToArray(), pts.Select(p => p.w).ToArray(), closed, ds, name, edges ? 0 : smoothPasses,
                edges ? pts.Select(p => p.l).ToArray() : null, edges ? pts.Select(p => p.r).ToArray() : null);
            t.Cones = cones; t.RawX = pts.Select(p => p.x).ToArray(); t.RawY = pts.Select(p => p.y).ToArray();
            // boundaries given as left / right columns are cone lines (the track builder's export): keep the car off the cones
            if (edges) t.ConeRadius = Stats.Finite(coneR) && coneR >= 0 ? coneR : 0.15;
            // road height along the resampled line (a constant column, e.g. all zeros, counts as flat)
            if (zs.All(Stats.Finite) && zs.Max() - zs.Min() > 1e-6)
            {
                var s0 = new double[pts.Count]; for (int i = 1; i < pts.Count; i++) s0[i] = s0[i - 1] + Math.Sqrt(Math.Pow(pts[i].x - pts[i - 1].x, 2) + Math.Pow(pts[i].y - pts[i - 1].y, 2));
                double k = s0[s0.Length - 1] > 1e-9 ? t.Length / s0[s0.Length - 1] : 1; var za = zs.ToArray(); for (int i = 0; i < s0.Length; i++) s0[i] *= k;
                t.Z = t.S.Select(s => Interp.Lin(Math.Min(s, s0[s0.Length - 1]), s0, za)).ToArray();
            }
            if (bk.All(Stats.Finite) && bk.Any(b => Math.Abs(b) > 1e-9))
            {
                var s0 = new double[pts.Count]; for (int i = 1; i < pts.Count; i++) s0[i] = s0[i - 1] + Math.Sqrt(Math.Pow(pts[i].x - pts[i - 1].x, 2) + Math.Pow(pts[i].y - pts[i - 1].y, 2));
                double k = s0[s0.Length - 1] > 1e-9 ? t.Length / s0[s0.Length - 1] : 1; var ba = bk.Select(b => b * Geo.Deg).ToArray(); for (int i = 0; i < s0.Length; i++) s0[i] *= k;
                t.Bank = t.S.Select(s => Interp.Lin(Math.Min(s, s0[s0.Length - 1]), s0, ba)).ToArray();
            }
            return t;
        }

        /// <summary>A track file read with the project's pre-processing (width, resampling step, smoothing, closed / open).</summary>
        public static Track FromCsv(string text, SimSettings s, string name) =>
            FromCsv(text, s.TrackWidth, s.TrackDs >= 0.1 && s.TrackDs <= 20 ? s.TrackDs : 1.0, name, Math.Max(0, Math.Min(50, s.TrackSmoothing)), s.TrackClosed == 1 ? true : s.TrackClosed == 2 ? false : (bool?)null);

        public static Track FromPoints(double[] x, double[] y, double[] w, bool closed, double ds = 1.0, string name = "Track", int smoothPasses = 3, double[] el = null, double[] er = null)
        {
            int n0 = x.Length; var s0 = new double[n0 + (closed ? 1 : 0)];
            for (int i = 1; i < n0; i++) s0[i] = s0[i - 1] + Math.Sqrt(Math.Pow(x[i] - x[i - 1], 2) + Math.Pow(y[i] - y[i - 1], 2));
            double[] xs = x, ys = y, ws = w, ls = el, rs = er;
            if (closed)
            {
                s0[n0] = s0[n0 - 1] + Math.Sqrt(Math.Pow(x[0] - x[n0 - 1], 2) + Math.Pow(y[0] - y[n0 - 1], 2)); xs = x.Concat(new[] { x[0] }).ToArray(); ys = y.Concat(new[] { y[0] }).ToArray(); ws = w.Concat(new[] { w[0] }).ToArray();
                if (el != null) ls = el.Concat(new[] { el[0] }).ToArray(); if (er != null) rs = er.Concat(new[] { er[0] }).ToArray();
            }
            double L = s0[s0.Length - 1]; int n = Math.Max(10, (int)Math.Round(L / ds)); double h = L / n;
            int m = closed ? n : n + 1;
            var t = new Track { Name = name, Closed = closed, Length = L, S = new double[m], X = new double[m], Y = new double[m], W = new double[m], Psi = new double[m], K = new double[m] };
            if (ls != null && rs != null) { t.EL = new double[m]; t.ER = new double[m]; }
            for (int i = 0; i < m; i++)
            {
                double s = i * h; t.S[i] = s; t.X[i] = Interp.Lin(s, s0, xs); t.Y[i] = Interp.Lin(s, s0, ys); t.W[i] = Interp.Lin(s, s0, ws);
                if (t.EL != null) { t.EL[i] = Interp.Lin(s, s0, ls); t.ER[i] = Interp.Lin(s, s0, rs); }
            }
            // light smoothing of the coordinates (removes digitisation noise) then heading and curvature
            for (int p = 0; p < smoothPasses; p++) { t.X = Smooth(t.X, closed); t.Y = Smooth(t.Y, closed); }
            for (int i = 0; i < m; i++)
            {
                int a = closed ? (i - 1 + m) % m : Math.Max(0, i - 1), b = closed ? (i + 1) % m : Math.Min(m - 1, i + 1);
                t.Psi[i] = Math.Atan2(t.Y[b] - t.Y[a], t.X[b] - t.X[a]);
            }
            // unwrap heading
            for (int i = 1; i < m; i++) { double d = t.Psi[i] - t.Psi[i - 1]; while (d > Math.PI) { t.Psi[i] -= 2 * Math.PI; d -= 2 * Math.PI; } while (d < -Math.PI) { t.Psi[i] += 2 * Math.PI; d += 2 * Math.PI; } }
            for (int i = 0; i < m; i++)
            {
                int a = closed ? (i - 1 + m) % m : Math.Max(0, i - 1), b = closed ? (i + 1) % m : Math.Min(m - 1, i + 1);
                double dpsi = t.Psi[b] - t.Psi[a]; if (closed && i == 0) dpsi = t.Psi[1] - (t.Psi[m - 1] - 2 * Math.PI * Math.Round((t.Psi[m - 1] - t.Psi[0]) / (2 * Math.PI)));
                if (closed && i == m - 1) dpsi = (t.Psi[0] + 2 * Math.PI * Math.Round((t.Psi[m - 1] - t.Psi[0]) / (2 * Math.PI))) - t.Psi[m - 2];
                double dsv = (b - a + (closed && b < a ? m : 0)) * h; if (dsv <= 0) dsv = h;
                t.K[i] = dpsi / dsv;
            }
            t.K = Smooth(Smooth(t.K, closed), closed);
            return t;
        }

        static double[] Smooth(double[] v, bool closed)
        {
            int n = v.Length; var r = new double[n];
            for (int i = 0; i < n; i++)
            {
                if (closed) r[i] = 0.25 * v[(i - 1 + n) % n] + 0.5 * v[i] + 0.25 * v[(i + 1) % n];
                else r[i] = i == 0 || i == n - 1 ? v[i] : 0.25 * v[i - 1] + 0.5 * v[i] + 0.25 * v[i + 1];
            }
            return r;
        }

        /// <summary>CSV with the point-mass columns (x, y, z, curvature, ds) plus width and, when present, the left / right boundaries and the cones.</summary>
        public string ToCsv()
        {
            var sb = new System.Text.StringBuilder(); var ci = System.Globalization.CultureInfo.InvariantCulture; double h = Length / (Closed ? N : N - 1);
            sb.AppendLine(HasEdges ? "x,y,z,curvature,ds,width,left,right" : "x,y,z,curvature,ds,width");
            for (int i = 0; i < N; i++)
            {
                sb.Append(string.Format(ci, "{0:F4},{1:F4},0,{2:F6},{3:F4},{4:F3}", X[i], Y[i], K[i], i == 0 ? 0 : h, W[i]));
                if (HasEdges) sb.Append(string.Format(ci, ",{0:F3},{1:F3}", EL[i], ER[i])); sb.AppendLine();
            }
            if (Cones.Count > 0) { sb.AppendLine(ConeRadius > 0 ? string.Format(ci, "cones,{0:F3}", ConeRadius) : "cones"); foreach (var c in Cones) sb.AppendLine(string.Format(ci, "{0:F3},{1:F3}", c[0], c[1])); }
            return sb.ToString();
        }

        Native.NativeHandle native; readonly object nativeLock = new object();
        /// <summary>This centreline in the C++ core (created on first use; the arrays must not change afterwards).</summary>
        internal Native.NativeHandle NativeHandle()
        {
            if (native != null) return native;
            lock (nativeLock)
            {
                if (native == null && N > 1 && X != null && Y != null && Psi != null && K != null)
                {
                    var p = NativeCore.ed_track_create(S, X, Y, Psi, K, N, Length, Closed ? 1 : 0);
                    if (p != IntPtr.Zero) native = new Native.NativeHandle(p, NativeCore.ed_track_free);
                }
                return native;
            }
        }
        public double Wrap(double s) { if (!Closed) return Stats.Clamp(s, 0, Length); s %= Length; return s < 0 ? s + Length : s; }
        double At(double[] a, double s)
        {
            s = Wrap(s); double f = s / (Length / (Closed ? N : N - 1)); int i = (int)Math.Floor(f); double t = f - i;
            if (Closed) { int j = (i + 1) % N; i %= N; return a[i] + (a[j] - a[i]) * t; }
            if (i >= N - 1) return a[N - 1]; return a[i] + (a[i + 1] - a[i]) * t;
        }
        public double KAt(double s) => At(K, s);
        public double WAt(double s) => At(W, s);
        public double XAt(double s) => At(X, s);
        public double YAt(double s) => At(Y, s);
        public double PsiAt(double s)
        {
            s = Wrap(s); double f = s / (Length / (Closed ? N : N - 1)); int i = (int)Math.Floor(f) % N; double t = f - Math.Floor(f);
            int j = Closed ? (i + 1) % N : Math.Min(i + 1, N - 1);
            double a = Psi[i], b = Psi[j]; while (b - a > Math.PI) b -= 2 * Math.PI; while (b - a < -Math.PI) b += 2 * Math.PI; return a + (b - a) * t;
        }
        /// <summary>Project a point onto the centreline near a guess; returns s and signed lateral offset (left +).</summary>
        public void Project(double x, double y, double sGuess, double window, out double s, out double n)
        {
            double best = double.MaxValue; s = sGuess; double step = Length / (Closed ? N : N - 1);
            int k0 = (int)Math.Round((sGuess - window) / step), k1 = (int)Math.Round((sGuess + window) / step);
            for (int k = k0; k <= k1; k++)
            {
                double sk = Wrap(k * step), dx = x - XAt(sk), dy = y - YAt(sk), d = dx * dx + dy * dy;
                if (d < best) { best = d; s = sk; }
            }
            // refine by projecting onto the local tangent
            double psi = PsiAt(s), ddx = x - XAt(s), ddy = y - YAt(s);
            double along = ddx * Math.Cos(psi) + ddy * Math.Sin(psi); s = Wrap(s + along);
            psi = PsiAt(s); ddx = x - XAt(s); ddy = y - YAt(s);
            n = -ddx * Math.Sin(psi) + ddy * Math.Cos(psi);
        }
    }
}
