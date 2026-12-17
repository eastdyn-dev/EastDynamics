// EastDynamics - general (non-symmetric) eigenvalues, complex linear algebra helpers, FFT, Welch PSD, histograms.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;

namespace EastLap.Core
{
    public static class EigenGeneral
    {
        /// <summary>Eigenvalues of a real general matrix (balance, Hessenberg reduction, shifted QR - after Numerical Recipes).</summary>
        public static Complex[] Values(double[,] A0)
        {
            int n = A0.GetLength(0); var a = (double[,])A0.Clone();
            Balance(a, n); Hessenberg(a, n);
            var wr = new double[n]; var wi = new double[n];
            Hqr(a, n, wr, wi);
            var r = new Complex[n]; for (int i = 0; i < n; i++) r[i] = new Complex(wr[i], wi[i]);
            return r.OrderBy(c => c.Magnitude).ToArray();
        }

        static void Balance(double[,] a, int n)
        {
            const double RADIX = 2; double sqrdx = RADIX * RADIX; bool done = false;
            while (!done)
            {
                done = true;
                for (int i = 0; i < n; i++)
                {
                    double r = 0, c = 0;
                    for (int j = 0; j < n; j++) if (j != i) { c += Math.Abs(a[j, i]); r += Math.Abs(a[i, j]); }
                    if (c != 0 && r != 0)
                    {
                        double g = r / RADIX, f = 1, s = c + r;
                        while (c < g) { f *= RADIX; c *= sqrdx; }
                        g = r * RADIX;
                        while (c > g) { f /= RADIX; c /= sqrdx; }
                        if ((c + r) / f < 0.95 * s)
                        {
                            done = false; g = 1 / f;
                            for (int j = 0; j < n; j++) a[i, j] *= g;
                            for (int j = 0; j < n; j++) a[j, i] *= f;
                        }
                    }
                }
            }
        }

        static void Hessenberg(double[,] a, int n)
        {
            for (int m = 1; m < n - 1; m++)
            {
                double x = 0; int i = m;
                for (int j = m; j < n; j++) if (Math.Abs(a[j, m - 1]) > Math.Abs(x)) { x = a[j, m - 1]; i = j; }
                if (i != m)
                {
                    for (int j = m - 1; j < n; j++) { double t = a[i, j]; a[i, j] = a[m, j]; a[m, j] = t; }
                    for (int j = 0; j < n; j++) { double t = a[j, i]; a[j, i] = a[j, m]; a[j, m] = t; }
                }
                if (x != 0)
                    for (i = m + 1; i < n; i++)
                    {
                        double y = a[i, m - 1];
                        if (y != 0)
                        {
                            y /= x; a[i, m - 1] = y;
                            for (int j = m; j < n; j++) a[i, j] -= y * a[m, j];
                            for (int j = 0; j < n; j++) a[j, m] += y * a[j, i];
                        }
                    }
            }
        }

        static void Hqr(double[,] a, int n, double[] wr, double[] wi)
        {
            int nn, m, l, k, j, its, i, mmin; double z = 0, y, x, w, v, u, t, s, r = 0, q = 0, p = 0, anorm = 0;
            for (i = 0; i < n; i++) for (j = Math.Max(i - 1, 0); j < n; j++) anorm += Math.Abs(a[i, j]);
            nn = n - 1; t = 0.0;
            while (nn >= 0)
            {
                its = 0;
                do
                {
                    for (l = nn; l >= 1; l--)
                    {
                        s = Math.Abs(a[l - 1, l - 1]) + Math.Abs(a[l, l]);
                        if (s == 0.0) s = anorm;
                        if (Math.Abs(a[l, l - 1]) + s == s) { a[l, l - 1] = 0; break; }
                    }
                    x = a[nn, nn];
                    if (l == nn) { wr[nn] = x + t; wi[nn--] = 0.0; }
                    else
                    {
                        y = a[nn - 1, nn - 1]; w = a[nn, nn - 1] * a[nn - 1, nn];
                        if (l == nn - 1)
                        {
                            p = 0.5 * (y - x); q = p * p + w; z = Math.Sqrt(Math.Abs(q)); x += t;
                            if (q >= 0.0)
                            {
                                z = p + (p >= 0 ? Math.Abs(z) : -Math.Abs(z)); wr[nn - 1] = wr[nn] = x + z;
                                if (z != 0) wr[nn] = x - w / z; wi[nn - 1] = wi[nn] = 0.0;
                            }
                            else { wr[nn - 1] = wr[nn] = x + p; wi[nn - 1] = -(wi[nn] = z); }
                            nn -= 2;
                        }
                        else
                        {
                            if (its == 60) throw new InvalidOperationException("Too many iterations in hqr");
                            if (its == 10 || its == 20)
                            {
                                t += x; for (i = 0; i <= nn; i++) a[i, i] -= x;
                                s = Math.Abs(a[nn, nn - 1]) + Math.Abs(a[nn - 1, nn - 2]); y = x = 0.75 * s; w = -0.4375 * s * s;
                            }
                            ++its;
                            for (m = nn - 2; m >= l; m--)
                            {
                                z = a[m, m]; r = x - z; s = y - z;
                                p = (r * s - w) / a[m + 1, m] + a[m, m + 1]; q = a[m + 1, m + 1] - z - r - s; r = a[m + 2, m + 1];
                                s = Math.Abs(p) + Math.Abs(q) + Math.Abs(r); p /= s; q /= s; r /= s;
                                if (m == l) break;
                                u = Math.Abs(a[m, m - 1]) * (Math.Abs(q) + Math.Abs(r));
                                v = Math.Abs(p) * (Math.Abs(a[m - 1, m - 1]) + Math.Abs(z) + Math.Abs(a[m + 1, m + 1]));
                                if (u + v == v) break;
                            }
                            for (i = m; i < nn - 1; i++) { a[i + 2, i] = 0.0; if (i != m) a[i + 2, i - 1] = 0.0; }
                            for (k = m; k < nn; k++)
                            {
                                if (k != m)
                                {
                                    p = a[k, k - 1]; q = a[k + 1, k - 1]; r = 0.0;
                                    if (k + 1 != nn) r = a[k + 2, k - 1];
                                    if ((x = Math.Abs(p) + Math.Abs(q) + Math.Abs(r)) != 0.0) { p /= x; q /= x; r /= x; }
                                }
                                double sq = Math.Sqrt(p * p + q * q + r * r); s = p >= 0 ? sq : -sq;
                                if (s != 0)
                                {
                                    if (k == m) { if (l != m) a[k, k - 1] = -a[k, k - 1]; }
                                    else a[k, k - 1] = -s * x;
                                    p += s; x = p / s; y = q / s; z = r / s; q /= p; r /= p;
                                    for (j = k; j <= nn; j++)
                                    {
                                        p = a[k, j] + q * a[k + 1, j];
                                        if (k + 1 != nn) { p += r * a[k + 2, j]; a[k + 2, j] -= p * z; }
                                        a[k + 1, j] -= p * y; a[k, j] -= p * x;
                                    }
                                    mmin = nn < k + 3 ? nn : k + 3;
                                    for (i = l; i <= mmin; i++)
                                    {
                                        p = x * a[i, k] + y * a[i, k + 1];
                                        if (k + 1 != nn) { p += z * a[i, k + 2]; a[i, k + 2] -= p * r; }
                                        a[i, k + 1] -= p * q; a[i, k] -= p;
                                    }
                                }
                            }
                        }
                    }
                } while (l < nn - 1);
            }
        }

        /// <summary>Eigenvector for a (simple) eigenvalue by inverse iteration.</summary>
        public static Complex[] Vector(double[,] A, Complex lambda)
        {
            int n = A.GetLength(0); var M = new Complex[n, n];
            var shift = lambda + new Complex(1e-7 * (1 + lambda.Magnitude), 1e-7 * (1 + lambda.Magnitude));
            for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) M[i, j] = A[i, j] - (i == j ? shift : Complex.Zero);
            var v = new Complex[n]; for (int i = 0; i < n; i++) v[i] = new Complex(1.0 / (1 + i), 0.3 / (1 + i));
            for (int it = 0; it < 3; it++)
            {
                var w = Eigen.SolveComplex(M, v); if (w == null) break;
                double nrm = Math.Sqrt(w.Sum(c => c.Magnitude * c.Magnitude)); if (nrm == 0) break;
                for (int i = 0; i < n; i++) v[i] = w[i] / nrm;
            }
            // normalise the largest component to be real positive
            int k = 0; for (int i = 1; i < n; i++) if (v[i].Magnitude > v[k].Magnitude) k = i;
            var ph = v[k] / v[k].Magnitude; for (int i = 0; i < n; i++) v[i] /= ph;
            return v;
        }
    }

    public static class Fft
    {
        /// <summary>In-place radix-2 complex FFT (length must be a power of two).</summary>
        public static void Transform(Complex[] a, bool inverse = false)
        {
            int n = a.Length;
            for (int i = 1, j = 0; i < n; i++)
            {
                int bit = n >> 1; for (; (j & bit) != 0; bit >>= 1) j ^= bit; j ^= bit;
                if (i < j) { var t = a[i]; a[i] = a[j]; a[j] = t; }
            }
            for (int len = 2; len <= n; len <<= 1)
            {
                double ang = 2 * Math.PI / len * (inverse ? 1 : -1); var wl = new Complex(Math.Cos(ang), Math.Sin(ang));
                for (int i = 0; i < n; i += len)
                {
                    var w = Complex.One;
                    for (int j = 0; j < len / 2; j++) { var u = a[i + j]; var v = a[i + j + len / 2] * w; a[i + j] = u + v; a[i + j + len / 2] = u - v; w *= wl; }
                }
            }
            if (inverse) for (int i = 0; i < n; i++) a[i] /= n;
        }

        /// <summary>One-sided power spectral density by Welch's method (Hann window, 50 % overlap). Returns (f Hz, PSD unit^2/Hz).</summary>
        public static (double[] f, double[] psd) Welch(double[] x, double fs, int nseg = 1024)
        {
            int n = x.Length; if (n < 16) return (new double[0], new double[0]);
            int seg = 1; while (seg * 2 <= Math.Min(nseg, n)) seg *= 2;
            var win = new double[seg]; double wss = 0; for (int i = 0; i < seg; i++) { win[i] = 0.5 * (1 - Math.Cos(2 * Math.PI * i / (seg - 1))); wss += win[i] * win[i]; }
            var acc = new double[seg / 2 + 1]; int count = 0; double mean = x.Average();
            for (int start = 0; start + seg <= n; start += seg / 2)
            {
                var c = new Complex[seg]; for (int i = 0; i < seg; i++) c[i] = (x[start + i] - mean) * win[i];
                Transform(c);
                for (int k = 0; k <= seg / 2; k++) { double p = c[k].Magnitude * c[k].Magnitude; acc[k] += (k == 0 || k == seg / 2) ? p : 2 * p; }
                count++;
            }
            var f = new double[seg / 2 + 1]; var psd = new double[seg / 2 + 1];
            for (int k = 0; k <= seg / 2; k++) { f[k] = k * fs / seg; psd[k] = acc[k] / Math.Max(1, count) / (fs * wss); }
            return (f, psd);
        }

        public static double PeakFrequency(double[] f, double[] psd, double fmin, double fmax)
        {
            int best = -1; for (int i = 0; i < f.Length; i++) if (f[i] >= fmin && f[i] <= fmax && (best < 0 || psd[i] > psd[best])) best = i;
            return best < 0 ? double.NaN : f[best];
        }
    }

    public static class Histogram
    {
        /// <summary>Counts per bin (fraction of samples); edges length = bins + 1.</summary>
        public static double[] Fractions(IEnumerable<double> data, double[] edges)
        {
            var c = new double[edges.Length - 1]; int n = 0;
            foreach (var v in data)
            {
                if (!Stats.Finite(v)) continue; n++;
                int i = Interp.Bracket(edges, v); if (v < edges[0] || v > edges[edges.Length - 1]) continue; c[Math.Min(c.Length - 1, i)]++;
            }
            if (n > 0) for (int i = 0; i < c.Length; i++) c[i] /= n;
            return c;
        }
    }
}
