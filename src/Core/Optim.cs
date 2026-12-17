// EastDynamics - optimisers: differential evolution (scipy best1bin style), Nelder-Mead, BFGS, golden section.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;

namespace EastLap.Core
{
    public sealed class OptProgress
    {
        public int Generation, Generations, Evaluations;
        public double BestScore, Convergence;
        public double[] BestX;
        public string Message;
    }

    public sealed class OptResult
    {
        public double[] X; public double F; public int Evaluations; public int Generations;
        public List<double> History = new List<double>();
        public bool Cancelled;
    }

    public static class DifferentialEvolution
    {
        /// <summary>
        /// DE/best/1/bin with dithered mutation, binomial crossover (CR), Latin-hypercube initialisation and
        /// deferred (parallel-safe) updating. Mirrors scipy.optimize.differential_evolution defaults where practical.
        /// </summary>
        public static OptResult Minimize(Func<double[], double> f, double[] lo, double[] hi, int maxIter = 50, int popSize = 15,
            int seed = 1, double mutLo = 0.5, double mutHi = 1.0, double cr = 0.7, double tol = 0.01, bool parallel = true,
            double[] x0 = null, Action<OptProgress> progress = null, CancellationToken ct = default(CancellationToken))
        {
            int n = lo.Length; int np = Math.Max(5, popSize * n);
            var rng = new Random(seed);
            var pop = new double[np][]; var fit = new double[np];
            // Latin hypercube initialisation
            for (int j = 0; j < n; j++)
            {
                var perm = Enumerable.Range(0, np).OrderBy(_ => rng.Next()).ToArray();
                for (int i = 0; i < np; i++)
                {
                    if (pop[i] == null) pop[i] = new double[n];
                    double u = (perm[i] + rng.NextDouble()) / np;
                    pop[i][j] = lo[j] + u * (hi[j] - lo[j]);
                }
            }
            if (x0 != null) pop[0] = Clip((double[])x0.Clone(), lo, hi);
            int evals = 0;
            Eval(f, pop, fit, parallel, ct); evals += np;
            var res = new OptResult();
            int best = ArgMin(fit);
            for (int gen = 0; gen < maxIter; gen++)
            {
                if (ct.IsCancellationRequested) { res.Cancelled = true; break; }
                double F = mutLo + rng.NextDouble() * (mutHi - mutLo);
                var trials = new double[np][];
                for (int i = 0; i < np; i++)
                {
                    int r1, r2; do r1 = rng.Next(np); while (r1 == i || r1 == best);
                    do r2 = rng.Next(np); while (r2 == i || r2 == best || r2 == r1);
                    var t = (double[])pop[i].Clone(); int jr = rng.Next(n);
                    for (int j = 0; j < n; j++)
                    {
                        if (j == jr || rng.NextDouble() < cr)
                        {
                            double v = pop[best][j] + F * (pop[r1][j] - pop[r2][j]);
                            if (v < lo[j] || v > hi[j]) v = lo[j] + rng.NextDouble() * (hi[j] - lo[j]);
                            t[j] = v;
                        }
                    }
                    trials[i] = t;
                }
                var tf = new double[np];
                Eval(f, trials, tf, parallel, ct); evals += np;
                for (int i = 0; i < np; i++) if (tf[i] <= fit[i]) { pop[i] = trials[i]; fit[i] = tf[i]; }
                best = ArgMin(fit);
                res.History.Add(fit[best]);
                double mean = fit.Where(Stats.Finite).DefaultIfEmpty(0).Average();
                double sd = Math.Sqrt(fit.Where(Stats.Finite).Select(v => (v - mean) * (v - mean)).DefaultIfEmpty(0).Average());
                double conv = sd / Math.Max(1e-12, Math.Abs(mean));
                progress?.Invoke(new OptProgress { Generation = gen + 1, Generations = maxIter, Evaluations = evals, BestScore = fit[best], BestX = (double[])pop[best].Clone(), Convergence = conv });
                res.Generations = gen + 1;
                if (sd <= tol * Math.Abs(mean) + 1e-12 && gen > 2) break;
            }
            res.X = pop[best]; res.F = fit[best]; res.Evaluations = evals;
            return res;
        }

        static void Eval(Func<double[], double> f, double[][] xs, double[] fx, bool parallel, CancellationToken ct)
        {
            if (parallel)
                Parallel.For(0, xs.Length, new ParallelOptions { CancellationToken = ct }, i => { fx[i] = Safe(f, xs[i]); });
            else for (int i = 0; i < xs.Length; i++) { if (ct.IsCancellationRequested) return; fx[i] = Safe(f, xs[i]); }
        }
        static double Safe(Func<double[], double> f, double[] x)
        {
            try { double v = f(x); return Stats.Finite(v) ? v : 1e12; } catch { return 1e12; }
        }
        static int ArgMin(double[] v) { int b = 0; for (int i = 1; i < v.Length; i++) if (v[i] < v[b]) b = i; return b; }
        public static double[] Clip(double[] x, double[] lo, double[] hi) { for (int i = 0; i < x.Length; i++) x[i] = Stats.Clamp(x[i], lo[i], hi[i]); return x; }
    }

    public static class NelderMead
    {
        public static OptResult Minimize(Func<double[], double> f, double[] x0, double[] scale, double[] lo = null, double[] hi = null,
            int maxEval = 400, double ftol = 1e-6, Action<OptProgress> progress = null, CancellationToken ct = default(CancellationToken))
        {
            int n = x0.Length; var simplex = new double[n + 1][]; var fv = new double[n + 1]; int evals = 0;
            Func<double[], double> F = x => { var c = (double[])x.Clone(); if (lo != null) DifferentialEvolution.Clip(c, lo, hi); evals++; double v; try { v = f(c); } catch { v = 1e12; } return Stats.Finite(v) ? v : 1e12; };
            simplex[0] = (double[])x0.Clone(); fv[0] = F(simplex[0]);
            for (int i = 0; i < n; i++) { var p = (double[])x0.Clone(); p[i] += scale[i]; simplex[i + 1] = p; fv[i + 1] = F(p); }
            var res = new OptResult();
            while (evals < maxEval && !ct.IsCancellationRequested)
            {
                var idx = Enumerable.Range(0, n + 1).OrderBy(i => fv[i]).ToArray();
                simplex = idx.Select(i => simplex[i]).ToArray(); fv = idx.Select(i => fv[i]).ToArray();
                res.History.Add(fv[0]);
                progress?.Invoke(new OptProgress { Evaluations = evals, BestScore = fv[0], BestX = (double[])simplex[0].Clone(), Generation = res.History.Count });
                if (Math.Abs(fv[n] - fv[0]) <= ftol * (Math.Abs(fv[0]) + 1e-12)) break;
                var c = new double[n];
                for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) c[j] += simplex[i][j] / n;
                var xr = new double[n]; for (int j = 0; j < n; j++) xr[j] = c[j] + (c[j] - simplex[n][j]);
                double fr = F(xr);
                if (fr < fv[0])
                {
                    var xe = new double[n]; for (int j = 0; j < n; j++) xe[j] = c[j] + 2 * (c[j] - simplex[n][j]);
                    double fe = F(xe);
                    if (fe < fr) { simplex[n] = xe; fv[n] = fe; } else { simplex[n] = xr; fv[n] = fr; }
                }
                else if (fr < fv[n - 1]) { simplex[n] = xr; fv[n] = fr; }
                else
                {
                    bool outside = fr < fv[n];
                    var xc = new double[n]; for (int j = 0; j < n; j++) xc[j] = outside ? c[j] + 0.5 * (xr[j] - c[j]) : c[j] + 0.5 * (simplex[n][j] - c[j]);
                    double fc = F(xc);
                    if (fc < (outside ? fr : fv[n])) { simplex[n] = xc; fv[n] = fc; }
                    else
                    {
                        for (int i = 1; i <= n; i++) { for (int j = 0; j < n; j++) simplex[i][j] = simplex[0][j] + 0.5 * (simplex[i][j] - simplex[0][j]); fv[i] = F(simplex[i]); }
                    }
                }
            }
            int b = Array.IndexOf(fv, fv.Min());
            res.X = (double[])simplex[b].Clone(); if (lo != null) DifferentialEvolution.Clip(res.X, lo, hi);
            res.F = fv[b]; res.Evaluations = evals; res.Cancelled = ct.IsCancellationRequested;
            return res;
        }
    }

    /// <summary>Dense BFGS with finite-difference gradients (forward, or central) and Armijo backtracking. Intended for small problems (NMPC).</summary>
    public sealed class Bfgs
    {
        readonly int n; readonly double[,] H; readonly double[] g, gNew, x1, d, s, y, xh;
        public int MaxIter = 40; public double GradTol = 1e-6; public double FdStep = 1e-5; public double MaxStep = 0.5;
        /// <summary>Evaluates the finite-difference gradient on all cores (the cost function must be thread-safe).</summary>
        public bool ParallelGradient;
        /// <summary>Central differences (two evaluations per variable): far less sensitive to a cost that is not smooth on the scale of FdStep.</summary>
        public bool Central;
        double D(Func<double[], double> f, double[] xi, int i, double xc, double fx)
        {
            double h = FdStep * Math.Max(1, Math.Abs(xc)); xi[i] = xc + h; double fp = f(xi);
            if (!Central) { xi[i] = xc; return (fp - fx) / h; }
            xi[i] = xc - h; double fm = f(xi); xi[i] = xc; return (fp - fm) / (2 * h);
        }
        public Bfgs(int n)
        {
            this.n = n; H = new double[n, n]; g = new double[n]; gNew = new double[n]; x1 = new double[n]; d = new double[n]; s = new double[n]; y = new double[n]; xh = new double[n];
        }
        void Grad(Func<double[], double> f, double[] x, double fx, double[] gr)
        {
            if (ParallelGradient && n > 2)
            {
                var xs = (double[])x.Clone();
                System.Threading.Tasks.Parallel.For(0, n, i => gr[i] = D(f, (double[])xs.Clone(), i, xs[i], fx));
                return;
            }
            Array.Copy(x, xh, n);
            for (int i = 0; i < n; i++) gr[i] = D(f, xh, i, x[i], fx);
        }
        public double Minimize(Func<double[], double> f, double[] x)
        {
            for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) H[i, j] = i == j ? 1 : 0;
            double fx = f(x); Grad(f, x, fx, g);
            for (int it = 0; it < MaxIter; it++)
            {
                double gn = 0; for (int i = 0; i < n; i++) gn = Math.Max(gn, Math.Abs(g[i]));
                if (gn < GradTol) break;
                double dg = 0;
                for (int i = 0; i < n; i++) { double v = 0; for (int j = 0; j < n; j++) v -= H[i, j] * g[j]; d[i] = v; dg += v * g[i]; }
                if (dg >= 0) { for (int i = 0; i < n; i++) { d[i] = -g[i]; for (int j = 0; j < n; j++) H[i, j] = i == j ? 1 : 0; } dg = 0; for (int i = 0; i < n; i++) dg += d[i] * g[i]; }
                double dn = 0; for (int i = 0; i < n; i++) dn = Math.Max(dn, Math.Abs(d[i]));
                double a = dn > MaxStep ? MaxStep / dn : 1, f1 = fx; bool ok = false;
                for (int ls = 0; ls < 25; ls++)
                {
                    for (int i = 0; i < n; i++) x1[i] = x[i] + a * d[i];
                    f1 = f(x1);
                    if (f1 <= fx + 1e-4 * a * dg) { ok = true; break; }
                    a *= 0.4;
                }
                if (!ok) break;
                Grad(f, x1, f1, gNew);
                double sy = 0;
                for (int i = 0; i < n; i++) { s[i] = x1[i] - x[i]; y[i] = gNew[i] - g[i]; sy += s[i] * y[i]; }
                Array.Copy(x1, x, n); Array.Copy(gNew, g, n);
                double df = fx - f1; fx = f1;
                if (sy > 1e-12)
                {
                    var Hy = new double[n]; double yHy = 0;
                    for (int i = 0; i < n; i++) { double v = 0; for (int j = 0; j < n; j++) v += H[i, j] * y[j]; Hy[i] = v; yHy += y[i] * v; }
                    double r = 1.0 / sy;
                    for (int i = 0; i < n; i++) for (int j = 0; j < n; j++)
                        H[i, j] += (1 + yHy * r) * r * s[i] * s[j] - r * (Hy[i] * s[j] + s[i] * Hy[j]);
                }
                if (Math.Abs(df) < 1e-12 * Math.Max(1, Math.Abs(fx))) break;
            }
            return fx;
        }
    }

    public static class Golden
    {
        public static double Minimize(Func<double, double> f, double a, double b, double tol = 1e-6, int maxIter = 100)
        {
            double gr = (Math.Sqrt(5) - 1) / 2, c = b - gr * (b - a), d = a + gr * (b - a), fc = f(c), fd = f(d);
            for (int i = 0; i < maxIter && Math.Abs(b - a) > tol; i++)
            {
                if (fc < fd) { b = d; d = c; fd = fc; c = b - gr * (b - a); fc = f(c); }
                else { a = c; c = d; fc = fd; d = a + gr * (b - a); fd = f(d); }
            }
            return 0.5 * (a + b);
        }
    }

    public static class Eigen
    {
        /// <summary>Jacobi eigen-decomposition of a symmetric matrix. Returns eigenvalues (ascending) and eigenvectors in columns.</summary>
        public static void Symmetric(double[,] A, out double[] values, out double[,] vectors)
        {
            int n = A.GetLength(0); var a = (double[,])A.Clone(); var v = new double[n, n];
            for (int i = 0; i < n; i++) v[i, i] = 1;
            for (int sweep = 0; sweep < 100; sweep++)
            {
                double off = 0; for (int i = 0; i < n; i++) for (int j = i + 1; j < n; j++) off += a[i, j] * a[i, j];
                if (off < 1e-22) break;
                for (int p = 0; p < n; p++) for (int q = p + 1; q < n; q++)
                {
                    if (Math.Abs(a[p, q]) < 1e-300) continue;
                    double th = (a[q, q] - a[p, p]) / (2 * a[p, q]);
                    double t = Math.Sign(th) / (Math.Abs(th) + Math.Sqrt(th * th + 1)); if (th == 0) t = 1;
                    double c = 1 / Math.Sqrt(t * t + 1), s = t * c;
                    for (int k = 0; k < n; k++) { double akp = a[k, p], akq = a[k, q]; a[k, p] = c * akp - s * akq; a[k, q] = s * akp + c * akq; }
                    for (int k = 0; k < n; k++) { double apk = a[p, k], aqk = a[q, k]; a[p, k] = c * apk - s * aqk; a[q, k] = s * apk + c * aqk; }
                    for (int k = 0; k < n; k++) { double vkp = v[k, p], vkq = v[k, q]; v[k, p] = c * vkp - s * vkq; v[k, q] = s * vkp + c * vkq; }
                }
            }
            var idx = Enumerable.Range(0, n).OrderBy(i => a[i, i]).ToArray();
            values = idx.Select(i => a[i, i]).ToArray(); vectors = new double[n, n];
            for (int c = 0; c < n; c++) for (int r = 0; r < n; r++) vectors[r, c] = v[r, idx[c]];
        }

        /// <summary>Solve complex linear system (A) x = b by Gaussian elimination.</summary>
        public static System.Numerics.Complex[] SolveComplex(System.Numerics.Complex[,] A, System.Numerics.Complex[] b)
        {
            int n = b.Length; var a = (System.Numerics.Complex[,])A.Clone(); var bb = (System.Numerics.Complex[])b.Clone();
            for (int i = 0; i < n; i++)
            {
                int p = i; double best = a[i, i].Magnitude;
                for (int j = i + 1; j < n; j++) if (a[j, i].Magnitude > best) { best = a[j, i].Magnitude; p = j; }
                if (best < 1e-300) return null;
                if (p != i) { for (int k = 0; k < n; k++) { var t = a[i, k]; a[i, k] = a[p, k]; a[p, k] = t; } var tb = bb[i]; bb[i] = bb[p]; bb[p] = tb; }
                for (int j = i + 1; j < n; j++) { var f = a[j, i] / a[i, i]; for (int k = i; k < n; k++) a[j, k] -= f * a[i, k]; bb[j] -= f * bb[i]; }
            }
            var x = new System.Numerics.Complex[n];
            for (int i = n - 1; i >= 0; i--) { var s = bb[i]; for (int k = i + 1; k < n; k++) s -= a[i, k] * x[k]; x[i] = s / a[i, i]; }
            return x;
        }
    }
}
