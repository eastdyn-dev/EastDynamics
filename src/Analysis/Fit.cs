// EastDynamics - least-squares fits for the metrics dashboard and the sweep's parameter impact.
using System;
using System.Linq;
using EastLap.Core;

namespace EastLap.Analysis
{
    public static class Fit
    {
        /// <summary>Polynomial least squares y = c0 + c1 x + c2 x² ... (degree 1 or 2) over the finite pairs; R² of the fit.</summary>
        public static (double[] c, double r2, int n) Poly(double[] xs, double[] ys, int degree = 1)
        {
            var pts = xs.Zip(ys, (x, y) => (x, y)).Where(q => Stats.Finite(q.x) && Stats.Finite(q.y)).ToArray(); int n = pts.Length, k = degree + 1;
            if (n < k + 1 || pts.Select(q => q.x).Distinct().Count() < k) return (null, double.NaN, n);
            var A = new double[k, k]; var b = new double[k];
            foreach (var (x, y) in pts) for (int i = 0; i < k; i++) { b[i] += Math.Pow(x, i) * y; for (int j = 0; j < k; j++) A[i, j] += Math.Pow(x, i + j); }
            var c = LinAlg.Solve(A, b); if (c == null) return (null, double.NaN, n);
            double my = pts.Average(q => q.y), ssTot = pts.Sum(q => (q.y - my) * (q.y - my)), ssRes = pts.Sum(q => { double f = Eval(c, q.x); return (q.y - f) * (q.y - f); });
            return (c, ssTot > 1e-300 ? 1 - ssRes / ssTot : 1, n);
        }
        public static double Eval(double[] c, double x) { double s = 0, p = 1; foreach (var ci in c) { s += ci * p; p *= x; } return s; }
        public static double R2(double[] xs, double[] ys) => Poly(xs, ys, 1).r2;
        public static string Describe(double[] c, string x = "x") => c == null ? "" : c.Length == 2 ? $"y = {Fmt.G(c[1], 4)} {x} {(c[0] >= 0 ? "+" : "-")} {Fmt.G(Math.Abs(c[0]), 4)}" : $"y = {Fmt.G(c[2], 4)} {x}² {(c[1] >= 0 ? "+" : "-")} {Fmt.G(Math.Abs(c[1]), 4)} {x} {(c[0] >= 0 ? "+" : "-")} {Fmt.G(Math.Abs(c[0]), 4)}";
    }
}
