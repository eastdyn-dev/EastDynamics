// EastDynamics - linear analysis of the 15-DOF model (LINEARIZE): the car is trimmed at a speed and a steady lateral
// acceleration (0 = straight running), and the model's derivative and outputs are differentiated about that point by central
// differences: dx = A x + B u, y = C x + D u, with the states the model actually uses (positions and the energy left out),
// inputs steering wheel angle (deg), throttle and brake, and outputs yaw rate, lateral acceleration, body slip, roll, pitch,
// speed, road-wheel steer and the wheel loads. The eigenvalues (QR on the Hessenberg form) give every mode's frequency and
// damping, named by the states that dominate its eigenvector; the frequency response is C (jw I - A)^-1 B + D.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Numerics;
using System.Text;
using EastLap.Core;
using EastLap.Dynamics;

namespace EastLap.Analysis
{
    public sealed class LinearModel
    {
        public double[,] A, B, C, D; public int[] States; public string[] StateNames, InputNames, OutputNames, OutputUnits;
        public double[] X0; public Controls U0; public double SpeedKmh, AyG;
        /// <summary>Rack travel per degree of the steering-wheel input (+ wheel = left, as in the analysis dialogs).</summary>
        public double RackPerDeg;
        /// <summary>Typical size of each state, for comparing eigenvector components.</summary>
        public double[] Scale;
        public Complex[] Eigen; public string[] ModeNames;
        public int N => States.Length;
    }

    public static class LinearAnalysis
    {
        static readonly string[] SNames = { "x", "y", "heading", "forward speed", "lateral speed", "yaw rate", "heave", "heave rate", "roll", "roll rate", "pitch", "pitch rate",
            "wheel FL vertical", "wheel FR vertical", "wheel RL vertical", "wheel RR vertical", "wheel FL vertical rate", "wheel FR vertical rate", "wheel RL vertical rate", "wheel RR vertical rate",
            "wheel FL spin", "wheel FR spin", "wheel RL spin", "wheel RR spin", "tyre FL relaxation", "tyre FR relaxation", "tyre RL relaxation", "tyre RR relaxation", "energy", "rack", "rack rate",
            "disc FL temperature", "disc FR temperature", "disc RL temperature", "disc RR temperature", "chassis twist", "chassis twist rate", "torque vectoring integrator", "steering wheel", "steering wheel rate" };
        public static readonly string[] Outputs = { "yaw_rate", "ay", "body_slip", "roll", "pitch", "speed", "steer", "Fz_FL", "Fz_FR", "Fz_RL", "Fz_RR" };
        static readonly string[] OutUnits = { "deg/s", "g", "deg", "deg", "deg", "m/s", "deg", "N", "N", "N", "N" };
        static double[] Y(ModelOut o, double[] x) => new[] { x[S.R] * Geo.Rad, o.Ay / Geo.G, o.Beta * Geo.Rad, x[S.Phi] * Geo.Rad, x[S.Theta] * Geo.Rad, x[S.U], 0.5 * (o.Steer[0] + o.Steer[1]) * Geo.Rad, o.Fz[0], o.Fz[1], o.Fz[2], o.Fz[3] };

        /// <summary>Trims the car at the speed and lateral acceleration (speed PI on throttle / brake, steering PI on ay), then linearises.</summary>
        public static LinearModel Linearise(VehicleModel m, double speedKmh, double ayG, Func<double, bool> progress = null)
        {
            double v = speedKmh / 3.6, perRev = m.Veh.Steering.RackMmPerRev > 0 ? m.Veh.Steering.RackMmPerRev : 87.9, sg = Math.Sign(m.RackFor(0.02) - m.RackFor(0)); if (sg == 0) sg = 1;
            var sim = new Simulator(m, 0.001); var x = m.InitialState(v); var c = new Controls(); double iv = 0, ia = 0, rack = 0; int settled = 0;
            for (int k = 0; k < 20000; k++)
            {
                double e = v - x[S.U]; iv = Stats.Clamp(iv + e * 0.001, -2, 2); double cmd = 0.8 * e + 1.2 * iv; c.Throttle = Stats.Clamp(cmd, 0, 1); c.Brake = Stats.Clamp(-0.3 * cmd, 0, 1);
                double ea = 0;
                if (ayG != 0 && k % 10 == 0) { double ay = x[S.U] * x[S.R] / Geo.G; ea = ayG - ay; ia = Stats.Clamp(ia + ea * 0.05, -100, 100); rack = Stats.Clamp(sg * (6 * ea + 4 * ia), -m.RackCommandLimit, m.RackCommandLimit); }
                c.Rack = rack; sim.Step(x, c);
                // settled: speed and lateral acceleration on target for a second (after at least 4 s)
                if (k % 10 == 0) settled = Math.Abs(e) < 0.01 && Math.Abs(ayG - x[S.U] * x[S.R] / Geo.G) < 0.002 ? settled + 1 : 0;
                if (k > 4000 && settled > 100) break;
                if (progress != null && k % 1000 == 0 && !progress(0.6 * k / 20000)) throw new OperationCanceledException();
            }
            var lm = new LinearModel { X0 = (double[])x.Clone(), U0 = c, SpeedKmh = speedKmh, AyG = x[S.U] * x[S.R] / Geo.G, RackPerDeg = sg * perRev / 360 };
            // the states the model uses
            var st = new List<int> { S.U, S.V, S.R, S.Z, S.W, S.Phi, S.P, S.Theta, S.Q }; for (int i = 0; i < 4; i++) { st.Add(S.ZW + i); st.Add(S.ZWd + i); st.Add(S.Om + i); }
            if (m.RelaxLen > 0) for (int i = 0; i < 4; i++) st.Add(S.Alpha + i);
            if (m.RackDof) { st.Add(S.Rack); st.Add(S.RackV); }
            if (m.TwistOn) { st.Add(S.Tw); st.Add(S.TwD); }
            if (m.TvOn) st.Add(S.TvI);
            if (m.BrakeThermal) for (int i = 0; i < 4; i++) st.Add(S.Tb + i);
            lm.States = st.ToArray(); lm.StateNames = st.Select(i => SNames[i]).ToArray(); lm.Scale = st.Select(i => Typical(m, i)).ToArray();
            lm.InputNames = new[] { "steering wheel (deg, + left)", "throttle", "brake" }; lm.OutputNames = Outputs; lm.OutputUnits = OutUnits;
            int n = st.Count, ni = 3, no = Outputs.Length; lm.A = new double[n, n]; lm.B = new double[n, ni]; lm.C = new double[no, n]; lm.D = new double[no, ni];
            Func<double[], Controls, (double[] dx, double[] y)> F = (xx, cc) => { var dx = new double[S.N]; var o = new ModelOut(); m.Derivative(xx, cc, dx, o); return (dx, Y(o, xx)); };
            for (int j = 0; j < n; j++)
            {
                int sj = st[j]; double h = Step(sj, x[sj]); var xp = (double[])x.Clone(); var xm = (double[])x.Clone(); xp[sj] += h; xm[sj] -= h;
                var fp = F(xp, c); var fm = F(xm, c);
                for (int i = 0; i < n; i++) lm.A[i, j] = (fp.dx[st[i]] - fm.dx[st[i]]) / (2 * h);
                for (int i = 0; i < no; i++) lm.C[i, j] = (fp.y[i] - fm.y[i]) / (2 * h);
            }
            for (int k = 0; k < ni; k++)
            {
                double h = k == 0 ? 0.05 : 0.002; var cp = c; var cm = c;
                if (k == 0) { cp.Rack += h * lm.RackPerDeg; cm.Rack -= h * lm.RackPerDeg; } else if (k == 1) { cp.Throttle += h; cm.Throttle -= h; } else { cp.Brake += h; cm.Brake -= h; }
                // inputs at a saturation edge use one-sided differences
                double hh = 2 * h; if (k == 1 && c.Throttle <= 0) { cm = c; hh = h; } if (k == 2 && c.Brake <= 0) { cm = c; hh = h; }
                var fp = F(x, cp); var fm = F(x, cm);
                for (int i = 0; i < n; i++) lm.B[i, k] = (fp.dx[st[i]] - fm.dx[st[i]]) / hh;
                for (int i = 0; i < no; i++) lm.D[i, k] = (fp.y[i] - fm.y[i]) / hh;
            }
            progress?.Invoke(0.8);
            lm.Eigen = Eig(lm.A); lm.ModeNames = lm.Eigen.Select(l => ModeName(lm, l)).ToArray();
            return lm;
        }
        /// <summary>A typical size of state s (SI; the rack in mm), so that eigenvector components compare as motions.</summary>
        static double Typical(VehicleModel m, int s)
        {
            if (s == S.U || s == S.V) return 0.5; if (s == S.R) return 0.1; if (s == S.Z || (s >= S.ZW && s < S.ZW + 4)) return 0.005; if (s == S.Phi || s == S.Theta || s == S.Tw) return 0.01;
            if (s == S.W || s == S.P || s == S.Q || s == S.TwD || (s >= S.ZWd && s < S.ZWd + 4)) return double.NaN;   // rates: from the position's size and the mode
            if (s >= S.Om && s < S.Om + 4) return 0.5 / Math.Max(0.1, m.Rw[s - S.Om]); if (s >= S.Alpha && s < S.Alpha + 4) return 0.01; if (s == S.Rack) return 1; if (s == S.RackV) return double.NaN;
            if (s >= S.Tb && s < S.Tb + 4) return 10; if (s == S.TvI) return 0.05; if (s == S.Sw) return 5; if (s == S.SwD) return double.NaN; return 1;
        }
        static int RateOf(int s) => s == S.W ? S.Z : s == S.P ? S.Phi : s == S.Q ? S.Theta : s == S.TwD ? S.Tw : s >= S.ZWd && s < S.ZWd + 4 ? S.ZW + (s - S.ZWd) : s == S.RackV ? S.Rack : s == S.SwD ? S.Sw : -1;
        static double Step(int s, double x)
        {
            double basis = s == S.U || (s >= S.Om && s < S.Om + 4) ? 1e-4 : s >= S.Tb && s < S.Tb + 4 ? 1e-2 : s == S.Rack || s == S.RackV ? 1e-3 : 1e-6;
            return basis * Math.Max(1, Math.Abs(x));
        }

        // ------------------------------------------------------------------ eigenvalues: Hessenberg reduction + shifted QR (hqr)
        public static Complex[] Eig(double[,] A0)
        {
            int n = A0.GetLength(0); var a = (double[,])A0.Clone();
            // balance (scaling) for accuracy
            const double radix = 2; bool done = false;
            while (!done)
            {
                done = true;
                for (int i = 0; i < n; i++)
                {
                    double r = 0, c = 0; for (int j = 0; j < n; j++) if (j != i) { c += Math.Abs(a[j, i]); r += Math.Abs(a[i, j]); }
                    if (c == 0 || r == 0) continue;
                    double g = r / radix, f = 1, s = c + r; while (c < g) { f *= radix; c *= radix * radix; } g = r * radix; while (c > g) { f /= radix; c /= radix * radix; }
                    if ((c + r) / f < 0.95 * s) { done = false; g = 1 / f; for (int j = 0; j < n; j++) a[i, j] *= g; for (int j = 0; j < n; j++) a[j, i] *= f; }
                }
            }
            // Hessenberg (Gaussian elimination with pivoting, elmhes)
            for (int m = 1; m < n - 1; m++)
            {
                double x = 0; int i0 = m;
                for (int j = m; j < n; j++) if (Math.Abs(a[j, m - 1]) > Math.Abs(x)) { x = a[j, m - 1]; i0 = j; }
                if (i0 != m) { for (int j = m - 1; j < n; j++) { var t = a[i0, j]; a[i0, j] = a[m, j]; a[m, j] = t; } for (int j = 0; j < n; j++) { var t = a[j, i0]; a[j, i0] = a[j, m]; a[j, m] = t; } }
                if (x != 0)
                    for (int i = m + 1; i < n; i++)
                    {
                        double y = a[i, m - 1]; if (y == 0) continue; y /= x; a[i, m - 1] = y;
                        for (int j = m; j < n; j++) a[i, j] -= y * a[m, j];
                        for (int j = 0; j < n; j++) a[j, m] += y * a[j, i];
                    }
            }
            for (int i = 2; i < n; i++) for (int j = 0; j < i - 1; j++) a[i, j] = 0;
            // QR iterations (hqr)
            var wr = new double[n]; var wi = new double[n]; double anorm = 0;
            for (int i = 0; i < n; i++) for (int j = Math.Max(i - 1, 0); j < n; j++) anorm += Math.Abs(a[i, j]);
            int nn = n - 1; double tt = 0;
            while (nn >= 0)
            {
                int its = 0, l;
                do
                {
                    for (l = nn; l >= 1; l--) { double s = Math.Abs(a[l - 1, l - 1]) + Math.Abs(a[l, l]); if (s == 0) s = anorm; if (Math.Abs(a[l, l - 1]) + s == s) { a[l, l - 1] = 0; break; } }
                    double x = a[nn, nn];
                    if (l == nn) { wr[nn] = x + tt; wi[nn--] = 0; }
                    else
                    {
                        double y = a[nn - 1, nn - 1], w = a[nn, nn - 1] * a[nn - 1, nn];
                        if (l == nn - 1)
                        {
                            double p = 0.5 * (y - x), q = p * p + w, z = Math.Sqrt(Math.Abs(q)); x += tt;
                            if (q >= 0) { z = p + (p >= 0 ? Math.Abs(z) : -Math.Abs(z)); wr[nn - 1] = wr[nn] = x + z; if (z != 0) wr[nn] = x - w / z; wi[nn - 1] = wi[nn] = 0; }
                            else { wr[nn - 1] = wr[nn] = x + p; wi[nn - 1] = -(wi[nn] = z); }
                            nn -= 2;
                        }
                        else
                        {
                            if (its == 60) throw new InvalidOperationException("eigenvalues: too many iterations");
                            if (its == 10 || its == 20) { tt += x; for (int i = 0; i <= nn; i++) a[i, i] -= x; double s = Math.Abs(a[nn, nn - 1]) + Math.Abs(a[nn - 1, nn - 2]); y = x = 0.75 * s; w = -0.4375 * s * s; }
                            ++its; int m; double p = 0, q = 0, r = 0, z;
                            for (m = nn - 2; m >= l; m--)
                            {
                                z = a[m, m]; r = x - z; double s = y - z; p = (r * s - w) / a[m + 1, m] + a[m, m + 1]; q = a[m + 1, m + 1] - z - r - s; r = a[m + 2, m + 1];
                                s = Math.Abs(p) + Math.Abs(q) + Math.Abs(r); p /= s; q /= s; r /= s;
                                if (m == l) break;
                                double u = Math.Abs(a[m, m - 1]) * (Math.Abs(q) + Math.Abs(r)), v = Math.Abs(p) * (Math.Abs(a[m - 1, m - 1]) + Math.Abs(z) + Math.Abs(a[m + 1, m + 1]));
                                if (u + v == v) break;
                            }
                            for (int i = m + 2; i <= nn; i++) { a[i, i - 2] = 0; if (i != m + 2) a[i, i - 3] = 0; }
                            for (int k = m; k <= nn - 1; k++)
                            {
                                if (k != m) { p = a[k, k - 1]; q = a[k + 1, k - 1]; r = 0; if (k != nn - 1) r = a[k + 2, k - 1]; if ((x = Math.Abs(p) + Math.Abs(q) + Math.Abs(r)) != 0) { p /= x; q /= x; r /= x; } }
                                double s = Math.Sqrt(p * p + q * q + r * r); if (p < 0) s = -s;
                                if (s != 0)
                                {
                                    if (k == m) { if (l != m) a[k, k - 1] = -a[k, k - 1]; } else a[k, k - 1] = -s * x;
                                    p += s; x = p / s; y = q / s; z = r / s; q /= p; r /= p;
                                    for (int j = k; j <= nn; j++) { p = a[k, j] + q * a[k + 1, j]; if (k != nn - 1) { p += r * a[k + 2, j]; a[k + 2, j] -= p * z; } a[k + 1, j] -= p * y; a[k, j] -= p * x; }
                                    int mmin = nn < k + 3 ? nn : k + 3;
                                    for (int i = l; i <= mmin; i++) { p = x * a[i, k] + y * a[i, k + 1]; if (k != nn - 1) { p += z * a[i, k + 2]; a[i, k + 2] -= p * r; } a[i, k + 1] -= p * q; a[i, k] -= p; }
                                }
                            }
                        }
                    }
                } while (l < nn - 1);
            }
            return Enumerable.Range(0, n).Select(i => new Complex(wr[i], wi[i])).OrderBy(z => Math.Abs(z.Imaginary) < 1e-9 ? 0 : 1).ThenBy(z => z.Magnitude).ToArray();
        }

        /// <summary>The eigenvector of eigenvalue l (inverse iteration on A - l I) and the states that dominate it.</summary>
        static string ModeName(LinearModel lm, Complex l)
        {
            int n = lm.N; var M = new Complex[n, n]; for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) M[i, j] = lm.A[i, j] - (i == j ? l * (1 + 1e-9) + 1e-9 : Complex.Zero);
            var v = Enumerable.Repeat(Complex.One, n).ToArray();
            for (int it = 0; it < 3; it++) { var w = Solve(M, v); if (w == null) break; double nm = Math.Sqrt(w.Sum(q => q.Magnitude * q.Magnitude)); if (nm == 0) break; v = w.Select(q => q / nm).ToArray(); }
            // each component against its state's typical size; a rate against its position's size times the mode's |lambda|
            double lam = Math.Max(1, l.Magnitude); var mag = new double[n];
            for (int i = 0; i < n; i++)
            {
                double sc = lm.Scale[i]; if (double.IsNaN(sc)) { int pi = RateOf(lm.States[i]); int pj = Array.IndexOf(lm.States, pi); sc = (pj >= 0 ? lm.Scale[pj] : 1) * lam; }
                mag[i] = v[i].Magnitude / sc;
            }
            var idx = Enumerable.Range(0, n).OrderByDescending(i => mag[i]).ToList();
            var names = new List<string>(); foreach (var i in idx) { if (mag[i] < 0.3 * mag[idx[0]] || names.Count >= 3) break; var nm = Motion(lm.StateNames[i]); if (!names.Contains(nm)) names.Add(nm); }
            return string.Join(" + ", names);
        }

        static string Motion(string state)
        {
            var t = state.Replace(" rate", "").Replace(" vertical", " hop");
            if (t == "heave") return "heave"; if (t == "lateral speed") return "sideslip"; if (t == "yaw") return "yaw"; return t;
        }
        /// <summary>Complex Gaussian elimination with partial pivoting (null when singular).</summary>
        public static Complex[] Solve(Complex[,] A, Complex[] b)
        {
            int n = b.Length; var a = (Complex[,])A.Clone(); var x = (Complex[])b.Clone();
            for (int k = 0; k < n; k++)
            {
                int p = k; for (int i = k + 1; i < n; i++) if (a[i, k].Magnitude > a[p, k].Magnitude) p = i;
                if (a[p, k].Magnitude < 1e-300) return null;
                if (p != k) { for (int j = 0; j < n; j++) { var t = a[k, j]; a[k, j] = a[p, j]; a[p, j] = t; } var tb = x[k]; x[k] = x[p]; x[p] = tb; }
                for (int i = k + 1; i < n; i++) { var f = a[i, k] / a[k, k]; if (f == Complex.Zero) continue; for (int j = k; j < n; j++) a[i, j] -= f * a[k, j]; x[i] -= f * x[k]; }
            }
            for (int i = n - 1; i >= 0; i--) { var s = x[i]; for (int j = i + 1; j < n; j++) s -= a[i, j] * x[j]; x[i] = s / a[i, i]; }
            return x;
        }

        /// <summary>Frequency response of output o to input k at f (Hz): C (jw I - A)^-1 B + D.</summary>
        public static Complex Frf(LinearModel lm, int o, int k, double f)
        {
            int n = lm.N; var w = 2 * Math.PI * f; var M = new Complex[n, n];
            for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) M[i, j] = (i == j ? new Complex(0, w) : Complex.Zero) - lm.A[i, j];
            var b = new Complex[n]; for (int i = 0; i < n; i++) b[i] = lm.B[i, k];
            var x = Solve(M, b); if (x == null) return new Complex(double.NaN, double.NaN);
            Complex y = lm.D[o, k]; for (int j = 0; j < n; j++) y += lm.C[o, j] * x[j]; return y;
        }

        /// <summary>The analysis result: frequency response pages, eigenvalue scatter, mode table and the steady gains.</summary>
        public static SimResult Result(LinearModel lm, string name)
        {
            var r = new SimResult { Name = name }; int nf = 240; var f = Enumerable.Range(0, nf).Select(i => 0.05 * Math.Pow(30 / 0.05, i / (double)(nf - 1))).ToArray();
            r.Ch["frequency"] = f; r.Units["frequency"] = "Hz";
            foreach (var (o, nm, unit) in new[] { (0, "yaw_rate", "(deg/s)/deg"), (1, "ay", "g/deg"), (2, "body_slip", "deg/deg"), (3, "roll", "deg/deg"), (6, "steer", "deg/deg") })
            {
                var h = f.Select(ff => Frf(lm, o, 0, ff)).ToArray(); double ph0 = 0; var ph = new double[nf];
                for (int i = 0; i < nf; i++) { double p = h[i].Phase * Geo.Rad; if (i > 0) { while (p - ph[i - 1] > 180) p -= 360; while (p - ph[i - 1] < -180) p += 360; } else { ph0 = p; } ph[i] = p; }
                r.Ch[nm + "_gain"] = h.Select(q => q.Magnitude).ToArray(); r.Units[nm + "_gain"] = unit; r.Ch[nm + "_phase"] = ph; r.Units[nm + "_phase"] = "deg";
                r.Scalars[$"steady {nm} gain|{unit}"] = Frf(lm, o, 0, 1e-4).Real;
            }
            var re = new double[nf]; var im = new double[nf]; for (int i = 0; i < nf; i++) { re[i] = double.NaN; im[i] = double.NaN; }
            for (int i = 0; i < Math.Min(nf, lm.Eigen.Length); i++) { re[i] = lm.Eigen[i].Real; im[i] = lm.Eigen[i].Imaginary / (2 * Math.PI); }
            r.Ch["eigen_real"] = re; r.Units["eigen_real"] = "1/s"; r.Ch["eigen_imag"] = im; r.Units["eigen_imag"] = "Hz";
            var sb = new StringBuilder($"Modes at {lm.SpeedKmh:F0} km/h, {lm.AyG:F2} g ({lm.N} states):\n");
            int kk = 0;
            for (int i = 0; i < lm.Eigen.Length; i++)
            {
                var l = lm.Eigen[i]; if (l.Imaginary < -1e-9) continue; double wn = l.Magnitude, fn = wn / (2 * Math.PI), z = wn > 0 ? -l.Real / wn : double.NaN; kk++;
                bool osc = Math.Abs(l.Imaginary) > 1e-9;
                sb.Append($"  {kk,2}. {(osc ? $"{fn,7:F2} Hz, damping {z,6:F3}" : $"real {l.Real,9:F3} 1/s{(l.Real > 0 ? " (unstable)" : "")}"),-36} {lm.ModeNames[i]}\n");
                if (osc) { r.Scalars[$"mode {kk}: {lm.ModeNames[i]}|frequency|Hz"] = fn; r.Scalars[$"mode {kk}: {lm.ModeNames[i]}|damping ratio|-"] = z; }
            }
            r.Scalars["unstable modes"] = lm.Eigen.Count(l => l.Real > 1e-6); r.Scalars["trim lateral acceleration|g"] = lm.AyG;
            r.Notes.Add(sb.ToString().TrimEnd());
            r.Notes.Add($"Linearised about the trimmed state at {lm.SpeedKmh:F1} km/h and {lm.AyG:F3} g: A {lm.N}x{lm.N}, B {lm.N}x3 (steering wheel deg, throttle, brake), C {lm.OutputNames.Length}x{lm.N}, D {lm.OutputNames.Length}x3 ({string.Join(", ", lm.OutputNames)}).");
            return r;
        }

        /// <summary>A, B, C, D as a MATLAB script (with the state, input and output names) and as CSV files.</summary>
        public static List<string> Export(LinearModel lm, string dir, string name)
        {
            Directory.CreateDirectory(dir); var C = CultureInfo.InvariantCulture; var files = new List<string>();
            string safe = new string(name.Select(ch => char.IsLetterOrDigit(ch) ? ch : '_').ToArray());
            string Mat(double[,] a) { var sb = new StringBuilder("["); for (int i = 0; i < a.GetLength(0); i++) { for (int j = 0; j < a.GetLength(1); j++) sb.Append(a[i, j].ToString("R", C)).Append(j + 1 < a.GetLength(1) ? " " : ""); sb.Append(i + 1 < a.GetLength(0) ? ";\n " : "]"); } return sb.ToString(); }
            string Names(string[] n) => "{" + string.Join(", ", n.Select(q => "'" + q.Replace("'", "") + "'")) + "}";
            var m = new StringBuilder($"% EastDynamics linear model: {name}\n% {lm.SpeedKmh:F1} km/h, {lm.AyG:F3} g. dx = A x + B u, y = C x + D u (SI units; steering wheel in deg).\n");
            m.Append("A = ").Append(Mat(lm.A)).Append(";\nB = ").Append(Mat(lm.B)).Append(";\nC = ").Append(Mat(lm.C)).Append(";\nD = ").Append(Mat(lm.D)).Append(";\n");
            m.Append("states = ").Append(Names(lm.StateNames)).Append(";\ninputs = ").Append(Names(lm.InputNames)).Append(";\noutputs = ").Append(Names(lm.OutputNames)).Append(";\n");
            m.Append("% sys = ss(A, B, C, D, 'StateName', states, 'InputName', inputs, 'OutputName', outputs);\n");
            var fm = Path.Combine(dir, safe + "_ABCD.m"); File.WriteAllText(fm, m.ToString()); files.Add(fm);
            foreach (var (k, a, rows, cols) in new[] { ("A", lm.A, lm.StateNames, lm.StateNames), ("B", lm.B, lm.StateNames, lm.InputNames), ("C", lm.C, lm.OutputNames, lm.StateNames), ("D", lm.D, lm.OutputNames, lm.InputNames) })
            {
                var sb = new StringBuilder("," + string.Join(",", cols.Select(q => "\"" + q + "\"")) + "\r\n");
                for (int i = 0; i < a.GetLength(0); i++) { sb.Append('"').Append(rows[i]).Append('"'); for (int j = 0; j < a.GetLength(1); j++) sb.Append(',').Append(a[i, j].ToString("R", C)); sb.Append("\r\n"); }
                var f = Path.Combine(dir, safe + "_" + k + ".csv"); File.WriteAllText(f, sb.ToString()); files.Add(f);
            }
            return files;
        }
    }

    /// <summary>Spectrum analysis of a run's channels: power spectral density (Welch), and with an input channel the transfer function
    /// H1 = Pxy / Pxx (gain, phase) and the coherence.</summary>
    public static class Spectrum
    {
        static (double[] t, double fs) Uniform(SimResult r)
        {
            var t = r["time"]; if (t == null || t.Length < 16) throw new InvalidOperationException("the result has no time channel");
            double dt = (t[t.Length - 1] - t[0]) / (t.Length - 1); return (t, 1 / dt);
        }
        static double[] Resample(double[] t, double[] y, double fs)
        {
            int n = (int)Math.Floor((t[t.Length - 1] - t[0]) * fs) + 1; var o = new double[n];
            for (int i = 0; i < n; i++) o[i] = Interp.Lin(t[0] + i / fs, t, y); return o;
        }
        public static SimResult Analyse(SimResult r, IList<string> outputs, string input, int segment = 1024)
        {
            var (t, fs) = Uniform(r); var res = new SimResult { Name = r.Name + " spectrum" };
            double[] f = null;
            foreach (var ch in outputs)
            {
                var y = r[ch]; if (y == null) continue; var (ff, p) = Fft.Welch(Resample(t, y, fs), fs, segment); f = f ?? ff;
                res.Ch["psd_" + ch] = p.Take(f.Length).ToArray(); res.Units["psd_" + ch] = $"({(r.Units.TryGetValue(ch, out var u) ? u : "")})^2/Hz";
                res.Scalars[$"peak frequency {ch}|Hz"] = Fft.PeakFrequency(ff, p, ff.Length > 1 ? ff[1] : 0, fs / 2); res.Scalars[$"rms {ch}|{u}"] = Math.Sqrt(y.Select(q => q * q).Average());
            }
            if (f == null) throw new InvalidOperationException("none of the channels is in the result");
            res.Ch["frequency"] = f; res.Units["frequency"] = "Hz";
            if (!string.IsNullOrEmpty(input) && r[input] != null)
            {
                var x = Resample(t, r[input], fs);
                foreach (var ch in outputs)
                {
                    if (ch == input || r[ch] == null) continue; var y = Resample(t, r[ch], fs);
                    var (ff, gain, phase, coh) = Transfer(x, y, fs, segment);
                    res.Ch[$"tf_gain_{ch}"] = gain.Take(f.Length).ToArray(); res.Units[$"tf_gain_{ch}"] = $"{(r.Units.TryGetValue(ch, out var uo) ? uo : "")}/{(r.Units.TryGetValue(input, out var ui) ? ui : "")}";
                    res.Ch[$"tf_phase_{ch}"] = phase.Take(f.Length).ToArray(); res.Units[$"tf_phase_{ch}"] = "deg";
                    res.Ch[$"coherence_{ch}"] = coh.Take(f.Length).ToArray(); res.Units[$"coherence_{ch}"] = "-";
                }
                res.Notes.Add($"Transfer functions from {input} (H1 = Pxy / Pxx), Hann windows of {segment} samples, 50 % overlap, {fs:F1} Hz.");
            }
            res.Notes.Add($"Power spectral density by Welch's method of \"{r.Name}\": {string.Join(", ", outputs)}.");
            return res;
        }
        /// <summary>H1 transfer function and coherence by Welch averaging.</summary>
        public static (double[] f, double[] gain, double[] phase, double[] coh) Transfer(double[] x, double[] y, double fs, int nseg)
        {
            int n = Math.Min(x.Length, y.Length), seg = 1; while (seg * 2 <= Math.Min(nseg, n)) seg *= 2; int nf = seg / 2 + 1;
            var win = Enumerable.Range(0, seg).Select(i => 0.5 * (1 - Math.Cos(2 * Math.PI * i / (seg - 1)))).ToArray();
            var pxx = new double[nf]; var pyy = new double[nf]; var pxy = new Complex[nf]; double mx = x.Take(n).Average(), my = y.Take(n).Average();
            for (int s = 0; s + seg <= n; s += seg / 2)
            {
                var X = new Complex[seg]; var Y = new Complex[seg]; for (int i = 0; i < seg; i++) { X[i] = (x[s + i] - mx) * win[i]; Y[i] = (y[s + i] - my) * win[i]; }
                Fft.Transform(X); Fft.Transform(Y);
                for (int k = 0; k < nf; k++) { pxx[k] += X[k].Magnitude * X[k].Magnitude; pyy[k] += Y[k].Magnitude * Y[k].Magnitude; pxy[k] += Complex.Conjugate(X[k]) * Y[k]; }
            }
            var f = Enumerable.Range(0, nf).Select(k => k * fs / seg).ToArray();
            var gain = new double[nf]; var phase = new double[nf]; var coh = new double[nf];
            for (int k = 0; k < nf; k++) { var h = pxx[k] > 0 ? pxy[k] / pxx[k] : Complex.Zero; gain[k] = h.Magnitude; phase[k] = h.Phase * Geo.Rad; coh[k] = pxx[k] > 0 && pyy[k] > 0 ? pxy[k].Magnitude * pxy[k].Magnitude / (pxx[k] * pyy[k]) : 0; }
            return (f, gain, phase, coh);
        }
    }
}
