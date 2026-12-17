// EastDynamics - core maths: vectors, small matrices, linear solvers, Newton, roots, interpolation.
using System;
using System.Collections.Generic;
using System.Globalization;

namespace EastLap.Core
{
    public struct Vec3
    {
        public double X, Y, Z;
        public Vec3(double x, double y, double z) { X = x; Y = y; Z = z; }
        public static readonly Vec3 Zero = new Vec3(0, 0, 0);
        public static readonly Vec3 UnitX = new Vec3(1, 0, 0);
        public static readonly Vec3 UnitY = new Vec3(0, 1, 0);
        public static readonly Vec3 UnitZ = new Vec3(0, 0, 1);
        public double this[int i]
        {
            get { return i == 0 ? X : i == 1 ? Y : Z; }
            set { if (i == 0) X = value; else if (i == 1) Y = value; else Z = value; }
        }
        public static Vec3 operator +(Vec3 a, Vec3 b) => new Vec3(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
        public static Vec3 operator -(Vec3 a, Vec3 b) => new Vec3(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
        public static Vec3 operator -(Vec3 a) => new Vec3(-a.X, -a.Y, -a.Z);
        public static Vec3 operator *(Vec3 a, double s) => new Vec3(a.X * s, a.Y * s, a.Z * s);
        public static Vec3 operator *(double s, Vec3 a) => new Vec3(a.X * s, a.Y * s, a.Z * s);
        public static Vec3 operator /(Vec3 a, double s) => new Vec3(a.X / s, a.Y / s, a.Z / s);
        public static double Dot(Vec3 a, Vec3 b) => a.X * b.X + a.Y * b.Y + a.Z * b.Z;
        public static Vec3 Cross(Vec3 a, Vec3 b) => new Vec3(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
        public double Norm => Math.Sqrt(X * X + Y * Y + Z * Z);
        public double Norm2 => X * X + Y * Y + Z * Z;
        public Vec3 Normalized() { double n = Norm; return n > 0 ? this / n : Zero; }
        public Vec3 MirrorY() => new Vec3(X, -Y, Z);
        public static double Dist(Vec3 a, Vec3 b) => (a - b).Norm;
        public static double Dist2(Vec3 a, Vec3 b) => (a - b).Norm2;
        public static Vec3 Lerp(Vec3 a, Vec3 b, double t) => a + (b - a) * t;
        public bool IsFinite => !(double.IsNaN(X) || double.IsNaN(Y) || double.IsNaN(Z) || double.IsInfinity(X) || double.IsInfinity(Y) || double.IsInfinity(Z));
        public double[] ToArray() => new[] { X, Y, Z };
        public static Vec3 FromArray(double[] a) => a == null || a.Length < 3 ? Zero : new Vec3(a[0], a[1], a[2]);
        public override string ToString() => string.Format(CultureInfo.InvariantCulture, "({0:0.###}, {1:0.###}, {2:0.###})", X, Y, Z);
    }

    /// <summary>3x3 matrix, row-major.</summary>
    public struct Mat3
    {
        public double M00, M01, M02, M10, M11, M12, M20, M21, M22;
        public static Mat3 Identity => new Mat3 { M00 = 1, M11 = 1, M22 = 1 };
        public static Vec3 operator *(Mat3 m, Vec3 v) => new Vec3(
            m.M00 * v.X + m.M01 * v.Y + m.M02 * v.Z,
            m.M10 * v.X + m.M11 * v.Y + m.M12 * v.Z,
            m.M20 * v.X + m.M21 * v.Y + m.M22 * v.Z);
        public static Mat3 operator *(Mat3 a, Mat3 b)
        {
            var r = new Mat3();
            r.M00 = a.M00 * b.M00 + a.M01 * b.M10 + a.M02 * b.M20;
            r.M01 = a.M00 * b.M01 + a.M01 * b.M11 + a.M02 * b.M21;
            r.M02 = a.M00 * b.M02 + a.M01 * b.M12 + a.M02 * b.M22;
            r.M10 = a.M10 * b.M00 + a.M11 * b.M10 + a.M12 * b.M20;
            r.M11 = a.M10 * b.M01 + a.M11 * b.M11 + a.M12 * b.M21;
            r.M12 = a.M10 * b.M02 + a.M11 * b.M12 + a.M12 * b.M22;
            r.M20 = a.M20 * b.M00 + a.M21 * b.M10 + a.M22 * b.M20;
            r.M21 = a.M20 * b.M01 + a.M21 * b.M11 + a.M22 * b.M21;
            r.M22 = a.M20 * b.M02 + a.M21 * b.M12 + a.M22 * b.M22;
            return r;
        }
        public Mat3 Transpose() => new Mat3 { M00 = M00, M01 = M10, M02 = M20, M10 = M01, M11 = M11, M12 = M21, M20 = M02, M21 = M12, M22 = M22 };
        /// <summary>Rotation matrix from a rotation vector (axis * angle), Rodrigues; matches scipy Rotation.from_rotvec.</summary>
        public static Mat3 FromRotVec(double rx, double ry, double rz)
        {
            double th = Math.Sqrt(rx * rx + ry * ry + rz * rz);
            if (th < 1e-14)
            {
                // first-order: I + [r]x
                return new Mat3 { M00 = 1, M01 = -rz, M02 = ry, M10 = rz, M11 = 1, M12 = -rx, M20 = -ry, M21 = rx, M22 = 1 };
            }
            double kx = rx / th, ky = ry / th, kz = rz / th, c = Math.Cos(th), s = Math.Sin(th), v = 1 - c;
            return new Mat3
            {
                M00 = c + kx * kx * v, M01 = kx * ky * v - kz * s, M02 = kx * kz * v + ky * s,
                M10 = ky * kx * v + kz * s, M11 = c + ky * ky * v, M12 = ky * kz * v - kx * s,
                M20 = kz * kx * v - ky * s, M21 = kz * ky * v + kx * s, M22 = c + kz * kz * v
            };
        }
        public static Mat3 AxisAngle(Vec3 axis, double angle) { var k = axis.Normalized(); return FromRotVec(k.X * angle, k.Y * angle, k.Z * angle); }
        public static Mat3 RotX(double a) { double c = Math.Cos(a), s = Math.Sin(a); return new Mat3 { M00 = 1, M11 = c, M12 = -s, M21 = s, M22 = c }; }
        public static Mat3 RotY(double a) { double c = Math.Cos(a), s = Math.Sin(a); return new Mat3 { M00 = c, M02 = s, M11 = 1, M20 = -s, M22 = c }; }
        public static Mat3 RotZ(double a) { double c = Math.Cos(a), s = Math.Sin(a); return new Mat3 { M00 = c, M01 = -s, M10 = s, M11 = c, M22 = 1 }; }
    }

    public static class Geo
    {
        /// <summary>Rotate vector v about unit axis k by angle theta (Rodrigues).</summary>
        public static Vec3 Rodrigues(Vec3 v, Vec3 k, double theta)
        {
            double c = Math.Cos(theta), s = Math.Sin(theta);
            return v * c + Vec3.Cross(k, v) * s + k * (Vec3.Dot(k, v) * (1 - c));
        }
        /// <summary>Perpendicular component of P - origin about an axis, and the axial coordinate.</summary>
        public static Vec3 Perp(Vec3 p, Vec3 origin, Vec3 axisUnit)
        {
            var d = p - origin; return d - axisUnit * Vec3.Dot(d, axisUnit);
        }
        /// <summary>Signed angle from r0 to r1 about axis (both perpendicular to the axis).</summary>
        public static double AngleAbout(Vec3 r0, Vec3 r1, Vec3 axisUnit)
        {
            double y = Vec3.Dot(Vec3.Cross(r0, r1), axisUnit), x = Vec3.Dot(r0, r1);
            return Math.Atan2(y, x);
        }
        /// <summary>Intersect 2D lines p1 + t d1 and p2 + s d2. Returns false when parallel.</summary>
        public static bool IntersectLines(double p1x, double p1y, double d1x, double d1y, double p2x, double p2y, double d2x, double d2y, out double x, out double y)
        {
            double det = d1x * (-d2y) - (-d2x) * d1y;
            x = y = double.NaN;
            if (Math.Abs(det) < 1e-9) return false;
            double bx = p2x - p1x, by = p2y - p1y;
            double t = (bx * (-d2y) - (-d2x) * by) / det;
            x = p1x + t * d1x; y = p1y + t * d1y; return true;
        }
        public const double Deg = Math.PI / 180.0;
        public const double Rad = 180.0 / Math.PI;
        public const double G = 9.80665;
    }

    public static class LinAlg
    {
        /// <summary>Solve A x = b by Gaussian elimination with partial pivoting. A and b are destroyed. Returns false if singular.</summary>
        public static bool SolveInPlace(double[,] A, double[] b, double[] x, int n = -1)
        {
            if (n < 0) n = b.Length;
            for (int i = 0; i < n; i++)
            {
                int p = i; double best = Math.Abs(A[i, i]);
                for (int j = i + 1; j < n; j++) { double v = Math.Abs(A[j, i]); if (v > best) { best = v; p = j; } }
                if (best < 1e-300) return false;
                if (p != i)
                {
                    for (int k = 0; k < n; k++) { double t = A[i, k]; A[i, k] = A[p, k]; A[p, k] = t; }
                    double tb = b[i]; b[i] = b[p]; b[p] = tb;
                }
                double inv = 1.0 / A[i, i];
                for (int j = i + 1; j < n; j++)
                {
                    double f = A[j, i] * inv; if (f == 0) continue;
                    for (int k = i; k < n; k++) A[j, k] -= f * A[i, k];
                    b[j] -= f * b[i];
                }
            }
            for (int i = n - 1; i >= 0; i--)
            {
                double s = b[i];
                for (int k = i + 1; k < n; k++) s -= A[i, k] * x[k];
                x[i] = s / A[i, i];
            }
            return true;
        }
        public static double[] Solve(double[,] A, double[] b)
        {
            int n = b.Length; var a = (double[,])A.Clone(); var bb = (double[])b.Clone(); var x = new double[n];
            return SolveInPlace(a, bb, x, n) ? x : null;
        }
        /// <summary>Least squares via normal equations with small Tikhonov regularisation.</summary>
        public static double[] LeastSquares(double[,] A, double[] b, double reg = 1e-12)
        {
            int m = A.GetLength(0), n = A.GetLength(1);
            var N = new double[n, n]; var r = new double[n];
            for (int i = 0; i < n; i++)
            {
                for (int j = 0; j < n; j++) { double s = 0; for (int k = 0; k < m; k++) s += A[k, i] * A[k, j]; N[i, j] = s; }
                double t = 0; for (int k = 0; k < m; k++) t += A[k, i] * b[k]; r[i] = t;
                N[i, i] += reg;
            }
            return Solve(N, r);
        }
        public static double[,] Inverse(double[,] A)
        {
            int n = A.GetLength(0); var inv = new double[n, n];
            for (int c = 0; c < n; c++)
            {
                var e = new double[n]; e[c] = 1; var x = Solve(A, e); if (x == null) return null;
                for (int r = 0; r < n; r++) inv[r, c] = x[r];
            }
            return inv;
        }
        public static double MaxAbs(double[] v) { double m = 0; for (int i = 0; i < v.Length; i++) { double a = Math.Abs(v[i]); if (a > m || double.IsNaN(a)) m = double.IsNaN(a) ? double.PositiveInfinity : a; } return m; }
    }

    public static class Newton
    {
        /// <summary>Damped Newton-Raphson with forward-difference Jacobian. f writes residuals into r (length n). Returns true on convergence.</summary>
        public static bool Solve(Action<double[], double[]> f, double[] x, double tol = 1e-11, int maxIter = 60, double[] step = null)
        {
            int n = x.Length;
            var r = new double[n]; var rp = new double[n]; var xp = new double[n]; var J = new double[n, n]; var dx = new double[n]; var xt = new double[n]; var rt = new double[n];
            f(x, r);
            double norm = LinAlg.MaxAbs(r);
            for (int it = 0; it < maxIter; it++)
            {
                if (norm < tol) return true;
                for (int j = 0; j < n; j++)
                {
                    Array.Copy(x, xp, n);
                    double h = step != null ? step[j] : 1e-7 * Math.Max(1.0, Math.Abs(x[j]));
                    xp[j] += h; f(xp, rp);
                    for (int i = 0; i < n; i++) J[i, j] = (rp[i] - r[i]) / h;
                }
                var b = new double[n]; for (int i = 0; i < n; i++) b[i] = -r[i];
                if (!LinAlg.SolveInPlace(J, b, dx, n)) return false;
                double lam = 1.0; bool accepted = false;
                for (int ls = 0; ls < 30; ls++)
                {
                    for (int i = 0; i < n; i++) xt[i] = x[i] + lam * dx[i];
                    f(xt, rt);
                    double nt = LinAlg.MaxAbs(rt);
                    if (nt < norm || nt < tol) { Array.Copy(xt, x, n); Array.Copy(rt, r, n); norm = nt; accepted = true; break; }
                    lam *= 0.5;
                }
                if (!accepted) return norm < tol * 1e3;
            }
            return norm < tol * 10;
        }
    }

    public static class Roots
    {
        /// <summary>Brent's method on [a,b] with f(a) f(b) &lt; 0.</summary>
        public static double Brent(Func<double, double> f, double a, double b, double xtol = 1e-12, int maxIter = 200)
        {
            double fa = f(a), fb = f(b);
            if (fa * fb > 0) return double.NaN;
            if (Math.Abs(fa) < Math.Abs(fb)) { double t = a; a = b; b = t; t = fa; fa = fb; fb = t; }
            double c = a, fc = fa, d = b - a; bool mflag = true;
            for (int i = 0; i < maxIter; i++)
            {
                if (fb == 0 || Math.Abs(b - a) < xtol) return b;
                double s;
                if (fa != fc && fb != fc)
                    s = a * fb * fc / ((fa - fb) * (fa - fc)) + b * fa * fc / ((fb - fa) * (fb - fc)) + c * fa * fb / ((fc - fa) * (fc - fb));
                else s = b - fb * (b - a) / (fb - fa);
                double q = (3 * a + b) / 4;
                bool cond = !((s > Math.Min(q, b) && s < Math.Max(q, b)))
                    || (mflag && Math.Abs(s - b) >= Math.Abs(b - c) / 2)
                    || (!mflag && Math.Abs(s - b) >= Math.Abs(c - d) / 2)
                    || (mflag && Math.Abs(b - c) < xtol) || (!mflag && Math.Abs(c - d) < xtol);
                if (cond) { s = (a + b) / 2; mflag = true; } else mflag = false;
                double fs = f(s); d = c; c = b; fc = fb;
                if (fa * fs < 0) { b = s; fb = fs; } else { a = s; fa = fs; }
                if (Math.Abs(fa) < Math.Abs(fb)) { double t = a; a = b; b = t; t = fa; fa = fb; fb = t; }
            }
            return b;
        }
        /// <summary>Bisection fallback; f(lo) and f(hi) must bracket.</summary>
        public static double Bisect(Func<double, double> f, double lo, double hi, int iter = 60)
        {
            double flo = f(lo);
            for (int i = 0; i < iter; i++) { double m = 0.5 * (lo + hi), fm = f(m); if ((fm < 0) == (flo < 0)) { lo = m; flo = fm; } else hi = m; }
            return 0.5 * (lo + hi);
        }
    }

    public static class Interp
    {
        public static int Bracket(double[] xs, double x)
        {
            int n = xs.Length; if (x <= xs[0]) return 0; if (x >= xs[n - 1]) return n - 2;
            int lo = 0, hi = n - 1;
            while (hi - lo > 1) { int m = (lo + hi) >> 1; if (xs[m] <= x) lo = m; else hi = m; }
            return lo;
        }
        /// <summary>Linear interpolation with end clamping (numpy.interp semantics).</summary>
        public static double Lin(double x, double[] xs, double[] ys)
        {
            int n = xs.Length; if (n == 0) return double.NaN; if (n == 1) return ys[0];
            if (x <= xs[0]) return ys[0]; if (x >= xs[n - 1]) return ys[n - 1];
            int i = Bracket(xs, x); double t = (x - xs[i]) / (xs[i + 1] - xs[i]);
            return ys[i] + (ys[i + 1] - ys[i]) * t;
        }
        /// <summary>Linear interpolation with linear extrapolation at ends.</summary>
        public static double LinExtrap(double x, double[] xs, double[] ys)
        {
            int n = xs.Length; if (n == 1) return ys[0];
            int i = Bracket(xs, x); double t = (x - xs[i]) / (xs[i + 1] - xs[i]);
            return ys[i] + (ys[i + 1] - ys[i]) * t;
        }
        public static double[] Linspace(double a, double b, int n)
        {
            var r = new double[Math.Max(n, 1)]; if (n <= 1) { r[0] = a; return r; }
            for (int i = 0; i < n; i++) r[i] = a + (b - a) * i / (n - 1);
            return r;
        }
        public static double[] Gradient(double[] y, double[] x)
        {
            int n = y.Length; var g = new double[n]; if (n < 2) return g;
            g[0] = (y[1] - y[0]) / (x[1] - x[0]); g[n - 1] = (y[n - 1] - y[n - 2]) / (x[n - 1] - x[n - 2]);
            for (int i = 1; i < n - 1; i++)
            {
                // numpy.gradient second-order interior for non-uniform spacing
                double hs = x[i] - x[i - 1], hd = x[i + 1] - x[i];
                g[i] = (hs * hs * y[i + 1] + (hd * hd - hs * hs) * y[i] - hd * hd * y[i - 1]) / (hs * hd * (hd + hs));
            }
            return g;
        }
    }

    /// <summary>1D table with clamped linear interpolation and slope.</summary>
    public sealed class Table1D
    {
        public double[] X, Y;
        public Table1D(double[] x, double[] y) { X = x; Y = y; }
        public double Eval(double x) => Interp.Lin(x, X, Y);
        public double Slope(double x)
        {
            int i = Interp.Bracket(X, x); return (Y[i + 1] - Y[i]) / (X[i + 1] - X[i]);
        }
    }

    /// <summary>2D regular-grid table with bilinear interpolation (clamped).</summary>
    public sealed class Grid2D
    {
        public double[] X, Y; public double[,] Z;
        public Grid2D(double[] x, double[] y) { X = x; Y = y; Z = new double[x.Length, y.Length]; }
        public double Eval(double x, double y)
        {
            int nx = X.Length, ny = Y.Length;
            if (nx == 1 && ny == 1) return Z[0, 0];
            int i = nx > 1 ? Interp.Bracket(X, x) : 0, j = ny > 1 ? Interp.Bracket(Y, y) : 0;
            double tx = nx > 1 ? Clamp01((x - X[i]) / (X[i + 1] - X[i])) : 0, ty = ny > 1 ? Clamp01((y - Y[j]) / (Y[j + 1] - Y[j])) : 0;
            int i1 = nx > 1 ? i + 1 : i, j1 = ny > 1 ? j + 1 : j;
            double a = Z[i, j] + (Z[i1, j] - Z[i, j]) * tx, b = Z[i, j1] + (Z[i1, j1] - Z[i, j1]) * tx;
            return a + (b - a) * ty;
        }
        /// <summary>Bilinear value with partial derivative along X.</summary>
        public double EvalDx(double x, double y)
        {
            int nx = X.Length, ny = Y.Length; if (nx < 2) return 0;
            int i = Interp.Bracket(X, x), j = ny > 1 ? Interp.Bracket(Y, y) : 0; double ty = ny > 1 ? Clamp01((y - Y[j]) / (Y[j + 1] - Y[j])) : 0;
            int j1 = ny > 1 ? j + 1 : j; double h = X[i + 1] - X[i];
            double a = (Z[i + 1, j] - Z[i, j]) / h, b = (Z[i + 1, j1] - Z[i, j1]) / h; return a + (b - a) * ty;
        }
        static double Clamp01(double t) => t < 0 ? 0 : t > 1 ? 1 : t;
    }

    public sealed class CubicSpline
    {
        readonly double[] x, a, b, c, d;
        /// <summary>Natural cubic spline.</summary>
        public CubicSpline(double[] xs, double[] ys)
        {
            int n = xs.Length; x = (double[])xs.Clone(); a = (double[])ys.Clone(); b = new double[n]; c = new double[n]; d = new double[n];
            if (n < 3) { for (int i = 0; i < n - 1; i++) b[i] = (a[i + 1] - a[i]) / (x[i + 1] - x[i]); return; }
            var h = new double[n - 1]; for (int i = 0; i < n - 1; i++) h[i] = x[i + 1] - x[i];
            var al = new double[n]; for (int i = 1; i < n - 1; i++) al[i] = 3 / h[i] * (a[i + 1] - a[i]) - 3 / h[i - 1] * (a[i] - a[i - 1]);
            var l = new double[n]; var mu = new double[n]; var z = new double[n]; l[0] = 1;
            for (int i = 1; i < n - 1; i++) { l[i] = 2 * (x[i + 1] - x[i - 1]) - h[i - 1] * mu[i - 1]; mu[i] = h[i] / l[i]; z[i] = (al[i] - h[i - 1] * z[i - 1]) / l[i]; }
            l[n - 1] = 1;
            for (int j = n - 2; j >= 0; j--) { c[j] = z[j] - mu[j] * c[j + 1]; b[j] = (a[j + 1] - a[j]) / h[j] - h[j] * (c[j + 1] + 2 * c[j]) / 3; d[j] = (c[j + 1] - c[j]) / (3 * h[j]); }
        }
        public double Eval(double xv)
        {
            int i = Interp.Bracket(x, xv); double dx = xv - x[i];
            return a[i] + b[i] * dx + c[i] * dx * dx + d[i] * dx * dx * dx;
        }
    }

    public static class Stats
    {
        public static double Max(double[] v) { double m = double.NegativeInfinity; foreach (var x in v) if (x > m) m = x; return m; }
        public static double Min(double[] v) { double m = double.PositiveInfinity; foreach (var x in v) if (x < m) m = x; return m; }
        public static double MaxAbs(double[] v) { double m = 0; foreach (var x in v) if (Math.Abs(x) > m) m = Math.Abs(x); return m; }
        public static double Mean(double[] v) { if (v.Length == 0) return double.NaN; double s = 0; foreach (var x in v) s += x; return s / v.Length; }
        public static double Rms(double[] v) { if (v.Length == 0) return double.NaN; double s = 0; foreach (var x in v) s += x * x; return Math.Sqrt(s / v.Length); }
        public static double Std(double[] v) { double m = Mean(v), s = 0; foreach (var x in v) s += (x - m) * (x - m); return Math.Sqrt(s / Math.Max(1, v.Length - 1)); }
        public static double Clamp(double x, double lo, double hi) => x < lo ? lo : x > hi ? hi : x;
        public static bool Finite(double x) => !(double.IsNaN(x) || double.IsInfinity(x));
    }

    public static class Fmt
    {
        public static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
        public static string F(double v, int d = 3) => Stats.Finite(v) ? v.ToString("F" + d, Inv) : "-";
        public static string G(double v, int sig = 6) => Stats.Finite(v) ? v.ToString("G" + sig, Inv) : "-";
        public static double Parse(string s, double fallback = double.NaN)
        {
            if (string.IsNullOrWhiteSpace(s)) return fallback;
            double v; return double.TryParse(s.Trim(), NumberStyles.Float, Inv, out v) ? v : fallback;
        }
    }
}
