// EastDynamics - bounded Levenberg-Marquardt least squares for the tyre fitter.
// Minimises 0.5 * sum(r_i(x)^2) with lo <= x <= hi. Works in scaled variables u = x / typical so parameters of very
// different size (a shape factor near 1, a stiffness near 50) take comparable steps. The Jacobian is by finite differences.
// Bounds: a step is projected onto the box, and a parameter sitting on a bound whose gradient pushes it outward is held for
// that step (a simple active set), so the solver neither stalls on a bound nor leaves the box. Written for EastDynamics
// from the textbook method (Marquardt 1963; Nocedal & Wright ch. 10); MIT like the rest of the app.
using System;
using System.Threading;

namespace EastLap.Tyres.Fitting
{
    public sealed class LmOptions
    {
        public int MaxIterations = 300;
        /// <summary>Stop when the relative cost change stays below this for three accepted steps in a row.</summary>
        public double CostTolerance = 1e-10;
        /// <summary>Stop when the scaled step is shorter than this.</summary>
        public double StepTolerance = 1e-10;
        public double InitialLambda = 1e-3;
    }

    public sealed class LmResult
    {
        public double[] X;
        /// <summary>0.5 * sum of squared residuals at X.</summary>
        public double Cost;
        /// <summary>Root mean square residual at X.</summary>
        public double Rms;
        /// <summary>One standard error per parameter from the Gauss-Newton covariance (NaN when the data do not determine it).</summary>
        public double[] StdErr;
        public int Iterations, Evaluations;
        public bool Converged;
        public string Message = "";
    }

    public static class LevenbergMarquardt
    {
        /// <summary>
        /// residuals(x, r) fills r (length m) for parameters x and returns false if x cannot be evaluated (treated as an infinite cost).
        /// typical: a positive size per parameter for scaling (null = max(|x0|, 1)).
        /// </summary>
        public static LmResult Solve(Func<double[], double[], bool> residuals, int m, double[] x0, double[] lo, double[] hi, double[] typical = null,
            LmOptions opt = null, CancellationToken ct = default(CancellationToken))
        {
            opt = opt ?? new LmOptions();
            int n = x0.Length;
            var typ = new double[n];
            for (int j = 0; j < n; j++) typ[j] = typical != null && typical[j] > 0 ? typical[j] : Math.Max(1, Math.Abs(x0[j]));
            var res = new LmResult { X = new double[n], StdErr = new double[n] };
            var x = new double[n];
            for (int j = 0; j < n; j++) x[j] = Clamp(x0[j], lo[j], hi[j]);
            var r = new double[m]; var rTry = new double[m]; var rH = new double[m];
            var J = new double[m, n];
            var xTry = new double[n]; var xH = new double[n];
            double cost = Eval(residuals, x, r, ref res.Evaluations);
            if (double.IsInfinity(cost)) { res.Message = "the model cannot be evaluated at the start values"; Array.Copy(x, res.X, n); res.Cost = cost; res.Rms = double.NaN; FillNaN(res.StdErr); return res; }
            double lambda = opt.InitialLambda; int small = 0;
            var A = new double[n, n]; var g = new double[n]; var dlt = new double[n]; var held = new bool[n];
            int it;
            for (it = 0; it < opt.MaxIterations; it++)
            {
                ct.ThrowIfCancellationRequested();
                Jacobian(residuals, x, r, lo, hi, typ, J, xH, rH, ref res.Evaluations);
                // gradient and normal matrix in scaled variables
                for (int a = 0; a < n; a++)
                {
                    double s = 0; for (int i = 0; i < m; i++) s += J[i, a] * r[i]; g[a] = s;
                    for (int b = 0; b <= a; b++) { double t = 0; for (int i = 0; i < m; i++) t += J[i, a] * J[i, b]; A[a, b] = A[b, a] = t; }
                }
                // a parameter on a bound with the descent direction (-g) pointing out of the box is held this iteration
                double gnorm = 0;
                for (int a = 0; a < n; a++)
                {
                    bool atLo = x[a] <= lo[a] + 1e-12 * typ[a], atHi = x[a] >= hi[a] - 1e-12 * typ[a];
                    held[a] = (atLo && g[a] > 0) || (atHi && g[a] < 0);
                    if (!held[a]) gnorm = Math.Max(gnorm, Math.Abs(g[a]));
                }
                if (gnorm < 1e-14 * Math.Max(1, cost)) { res.Converged = true; res.Message = "gradient is zero"; break; }
                bool accepted = false;
                for (int tries = 0; tries < 30 && !accepted; tries++)
                {
                    var M = new double[n, n]; var rhs = new double[n];
                    for (int a = 0; a < n; a++)
                    {
                        for (int b = 0; b < n; b++) M[a, b] = held[a] || held[b] ? 0 : A[a, b];
                        M[a, a] = held[a] ? 1 : A[a, a] * (1 + lambda) + lambda * 1e-9;
                        rhs[a] = held[a] ? 0 : -g[a];
                    }
                    if (!SolveSpd(M, rhs, dlt)) { lambda *= 10; continue; }
                    double stepNorm = 0;
                    for (int a = 0; a < n; a++) { xTry[a] = Clamp(x[a] + dlt[a] * typ[a], lo[a], hi[a]); stepNorm = Math.Max(stepNorm, Math.Abs(xTry[a] - x[a]) / typ[a]); }
                    if (stepNorm < opt.StepTolerance) { res.Converged = true; res.Message = "step is negligible"; goto done; }
                    double cTry = Eval(residuals, xTry, rTry, ref res.Evaluations);
                    if (cTry < cost)
                    {
                        double rel = (cost - cTry) / Math.Max(cost, 1e-300);
                        Array.Copy(xTry, x, n); Array.Copy(rTry, r, m); cost = cTry;
                        lambda = Math.Max(lambda / 3, 1e-12); accepted = true;
                        small = rel < opt.CostTolerance ? small + 1 : 0;
                    }
                    else lambda *= 4;
                }
                if (!accepted) { res.Converged = true; res.Message = "no step lowers the cost (a minimum)"; break; }
                if (small >= 3) { res.Converged = true; res.Message = "cost no longer changes"; break; }
            }
            if (it >= opt.MaxIterations) res.Message = "iteration limit reached";
            done:
            res.Iterations = it;
            Array.Copy(x, res.X, n); res.Cost = cost; res.Rms = Math.Sqrt(2 * cost / Math.Max(1, m));
            Errors(residuals, x, r, lo, hi, typ, J, xH, rH, cost, m, n, res);
            return res;
        }

        static void Errors(Func<double[], double[], bool> f, double[] x, double[] r, double[] lo, double[] hi, double[] typ, double[,] J, double[] xH, double[] rH,
            double cost, int m, int n, LmResult res)
        {
            int ev = 0;
            Jacobian(f, x, r, lo, hi, typ, J, xH, rH, ref ev);
            res.Evaluations += ev;
            var A = new double[n, n];
            for (int a = 0; a < n; a++) for (int b = 0; b <= a; b++) { double t = 0; for (int i = 0; i < m; i++) t += J[i, a] * J[i, b]; A[a, b] = A[b, a] = t; }
            double s2 = m > n ? 2 * cost / (m - n) : double.NaN;
            var inv = Invert(A, n);
            for (int a = 0; a < n; a++) res.StdErr[a] = inv == null || double.IsNaN(s2) ? double.NaN : Math.Sqrt(Math.Max(0, s2 * inv[a, a])) * typ[a];
        }

        static double Eval(Func<double[], double[], bool> f, double[] x, double[] r, ref int count)
        {
            count++;
            if (!f(x, r)) return double.PositiveInfinity;
            double s = 0; for (int i = 0; i < r.Length; i++) { if (double.IsNaN(r[i]) || double.IsInfinity(r[i])) return double.PositiveInfinity; s += r[i] * r[i]; }
            return 0.5 * s;
        }

        /// <summary>Forward differences in scaled variables, stepping inward from a bound. Columns are d r / d u (u = x / typical).</summary>
        static void Jacobian(Func<double[], double[], bool> f, double[] x, double[] r, double[] lo, double[] hi, double[] typ, double[,] J, double[] xH, double[] rH, ref int count)
        {
            int n = x.Length, m = r.Length;
            Array.Copy(x, xH, n);
            for (int j = 0; j < n; j++)
            {
                double h = 1e-7 * Math.Max(Math.Abs(x[j]) / typ[j], 1) * typ[j];
                if (x[j] + h > hi[j]) h = -h;
                xH[j] = x[j] + h; h = xH[j] - x[j];
                double c = Eval(f, xH, rH, ref count);
                for (int i = 0; i < m; i++) J[i, j] = double.IsInfinity(c) ? 0 : (rH[i] - r[i]) / h * typ[j];
                xH[j] = x[j];
            }
        }

        /// <summary>Cholesky solve of a symmetric positive definite system; false if it is not positive definite.</summary>
        static bool SolveSpd(double[,] M, double[] b, double[] x)
        {
            int n = b.Length; var L = new double[n, n];
            for (int i = 0; i < n; i++)
                for (int j = 0; j <= i; j++)
                {
                    double s = M[i, j]; for (int k = 0; k < j; k++) s -= L[i, k] * L[j, k];
                    if (i == j) { if (!(s > 0)) return false; L[i, i] = Math.Sqrt(s); } else L[i, j] = s / L[j, j];
                }
            var y = new double[n];
            for (int i = 0; i < n; i++) { double s = b[i]; for (int k = 0; k < i; k++) s -= L[i, k] * y[k]; y[i] = s / L[i, i]; }
            for (int i = n - 1; i >= 0; i--) { double s = y[i]; for (int k = i + 1; k < n; k++) s -= L[k, i] * x[k]; x[i] = s / L[i, i]; }
            return true;
        }

        /// <summary>Inverse by Gauss-Jordan with partial pivoting; null when the matrix is (near) singular.</summary>
        static double[,] Invert(double[,] A, int n)
        {
            var a = (double[,])A.Clone(); var inv = new double[n, n];
            double scale = 0; for (int i = 0; i < n; i++) scale = Math.Max(scale, Math.Abs(a[i, i]));
            if (scale <= 0) return null;
            for (int i = 0; i < n; i++) inv[i, i] = 1;
            for (int c = 0; c < n; c++)
            {
                int p = c; for (int i = c + 1; i < n; i++) if (Math.Abs(a[i, c]) > Math.Abs(a[p, c])) p = i;
                if (Math.Abs(a[p, c]) < 1e-13 * scale) return null;
                if (p != c) for (int k = 0; k < n; k++) { double t = a[c, k]; a[c, k] = a[p, k]; a[p, k] = t; t = inv[c, k]; inv[c, k] = inv[p, k]; inv[p, k] = t; }
                double d = a[c, c];
                for (int k = 0; k < n; k++) { a[c, k] /= d; inv[c, k] /= d; }
                for (int i = 0; i < n; i++)
                {
                    if (i == c) continue; double f = a[i, c]; if (f == 0) continue;
                    for (int k = 0; k < n; k++) { a[i, k] -= f * a[c, k]; inv[i, k] -= f * inv[c, k]; }
                }
            }
            return inv;
        }

        static double Clamp(double v, double lo, double hi) => v < lo ? lo : v > hi ? hi : v;
        static void FillNaN(double[] a) { for (int i = 0; i < a.Length; i++) a[i] = double.NaN; }
    }
}
