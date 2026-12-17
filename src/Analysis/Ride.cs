// EastDynamics - ride, modal and damping analysis built on the 15-DOF model.
//  * Linearisation: the 14 vertical states (body heave/roll/pitch, 4 wheel hops; positions + velocities) of the full
//    model are linearised numerically about the static, straight-running equilibrium at a given speed. Rocker geometry,
//    motion ratios, anti/jacking geometry, tyre stiffness/damping and the dampers are all included; damper
//    non-linearity is represented by a describing function (central difference at a chosen velocity amplitude).
//  * Modes: eigenvalues (natural / damped frequency, damping ratio) and mode shapes with automatic naming.
//  * FRFs: body accelerations, tyre load variation and wheel travel for road inputs (heave / roll / single wheel), with
//    the front-to-rear wheelbase delay; ISO 8608 random road response (RMS) with left/right coherence.
//  * Damper targets: low-speed slopes to reach target body-mode damping ratios, high-speed slopes for wheel-hop
//    damping, rebound/bump split -> force-velocity tables for the dyno.
//  * Lap data: damper velocity histograms (bump/rebound, low/high speed split) and travel / body PSDs.
//  * Damper optimiser: differential evolution on the damper curve parameters with a frequency-domain (grip/ride/
//    platform) objective or a 15-DOF time-domain manoeuvre objective.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using System.Threading;
using System.Threading.Tasks;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.Model;
using EastLap.IO;

namespace EastLap.Analysis
{
    public sealed class LinearRideModel
    {
        // 14 vertical states (positions, velocities) + wheel spin and tyre lateral relaxation states so that the
        // vertical-to-longitudinal/lateral tyre couplings (effective rolling radius, scrub, anti geometry) settle correctly
        public static readonly string[] StateNames = { "heave", "roll", "pitch", "zw_FL", "zw_FR", "zw_RL", "zw_RR", "heave_vel", "roll_rate", "pitch_rate", "zwd_FL", "zwd_FR", "zwd_RL", "zwd_RR",
                                                       "spin_FL", "spin_FR", "spin_RL", "spin_RR", "alpha_FL", "alpha_FR", "alpha_RL", "alpha_RR" };
        public static readonly int[] Map = { S.Z, S.Phi, S.Theta, S.ZW, S.ZW + 1, S.ZW + 2, S.ZW + 3, S.W, S.P, S.Q, S.ZWd, S.ZWd + 1, S.ZWd + 2, S.ZWd + 3,
                                             S.Om, S.Om + 1, S.Om + 2, S.Om + 3, S.Alpha, S.Alpha + 1, S.Alpha + 2, S.Alpha + 3 };
        public const int N = 22;
        public double[,] A = new double[N, N], B = new double[N, 4]; public double[] Iw = new double[4];
        public double[] X0; public double Speed, VelocityAmp;
        public double[] Kt = new double[4], Ct = new double[4], Xc = new double[4], Yc = new double[4], Fz0 = new double[4];
        public double Wheelbase, HalfTrack, Ms, Ixx, Iyy; public double[] Mw = new double[4];
    }

    public sealed class RideMode
    {
        public string Name; public double FreqHz, DampedHz, Zeta; public Complex[] Shape; public Complex Lambda;
        public double HeaveShare, RollShare, PitchShare, FrontWheelShare, RearWheelShare;
        public override string ToString() => $"{Name}: {FreqHz:F2} Hz, zeta {Zeta:F2}";
    }

    public enum RoadInput { Heave, Roll, FrontLeftOnly, RearLeftOnly, LeftTrack, RightTrack }

    public sealed class FrfResult
    {
        public double[] F; public Dictionary<string, double[]> Mag = new Dictionary<string, double[]>(), Phase = new Dictionary<string, double[]>();
        public Dictionary<string, string> Units = new Dictionary<string, string>();
    }

    public sealed class DamperElementRef
    {
        public string Name; public int Axle; public string Kind; // heave, roll, corner
        public DamperCurve Get(Vehicle v) { var sp = Axle == 0 ? v.FrontSprings : v.RearSprings; return Kind == "heave" ? sp.HeaveDamper : Kind == "roll" ? sp.RollDamper : sp.CornerDamper; }
        public void Set(Vehicle v, DamperCurve c) { var sp = Axle == 0 ? v.FrontSprings : v.RearSprings; if (Kind == "heave") sp.HeaveDamper = c; else if (Kind == "roll") sp.RollDamper = c; else sp.CornerDamper = c; }
    }

    public sealed class DamperTargetResult
    {
        public List<RideMode> Before, After; public Dictionary<string, DamperCurve> Curves = new Dictionary<string, DamperCurve>();
        public List<string> Notes = new List<string>();
    }

    public sealed class RideSettings
    {
        public double Speed = 15, VelocityAmp = 0.05, HighSpeedAmp = 0.2; public int RoadClass = 2;
        public double FMin = 0.3, FMax = 40; public int NFreq = 240;
        public double TargetZetaHeave = 0.65, TargetZetaPitch = 0.65, TargetZetaRoll = 0.75, TargetZetaWheel = 0.3, ReboundBumpRatio = 1.5, KneeMs = 0.05;
    }

    public static class RideAnalysis
    {
        public static List<DamperElementRef> Elements(VehicleModel m)
        {
            var l = new List<DamperElementRef>();
            for (int a = 0; a < 2; a++)
            {
                string ax = a == 0 ? "Front" : "Rear"; var rk = m.T.Rockers[a];
                if (rk == null || rk.Corner) l.Add(new DamperElementRef { Name = ax + " corner", Axle = a, Kind = "corner" });
                else { l.Add(new DamperElementRef { Name = ax + " heave", Axle = a, Kind = "heave" }); l.Add(new DamperElementRef { Name = ax + " roll", Axle = a, Kind = "roll" }); }
            }
            return l;
        }

        /// <summary>Static straight-running equilibrium of the vertical states at speed u (Newton on the accelerations).</summary>
        public static double[] Equilibrium(VehicleModel m, double u)
        {
            var x = m.InitialState(u); var dx = new double[S.N]; var c = new Controls();
            int[] pos = { S.Z, S.Phi, S.Theta, S.ZW, S.ZW + 1, S.ZW + 2, S.ZW + 3, S.Om, S.Om + 1, S.Om + 2, S.Om + 3 };
            int[] res = { S.W, S.P, S.Q, S.ZWd, S.ZWd + 1, S.ZWd + 2, S.ZWd + 3, S.Om, S.Om + 1, S.Om + 2, S.Om + 3 };
            int n = pos.Length;
            for (int it = 0; it < 15; it++)
            {
                m.Derivative(x, c, dx); var f0 = res.Select(i => dx[i]).ToArray();
                if (f0.Max(Math.Abs) < 1e-7) break;
                var J = new double[n, n];
                for (int j = 0; j < n; j++)
                {
                    double h = j < 7 ? 1e-6 : 1e-4; double keep = x[pos[j]]; x[pos[j]] = keep + h; m.Derivative(x, c, dx);
                    for (int i = 0; i < n; i++) J[i, j] = (dx[res[i]] - f0[i]) / h; x[pos[j]] = keep;
                }
                var step = LinAlg.Solve(J, f0.Select(v => -v).ToArray()); if (step == null) break;
                for (int j = 0; j < n; j++) x[pos[j]] += j < 7 ? Stats.Clamp(step[j], -0.02, 0.02) : Stats.Clamp(step[j], -5, 5);
            }
            return x;
        }

        public static LinearRideModel Linearise(VehicleModel m, double u, double vAmp = 0.05)
        {
            var lm = new LinearRideModel { Speed = u, VelocityAmp = vAmp };
            var x0 = Equilibrium(m, u); lm.X0 = x0; var c = new Controls();
            var dp = new double[S.N]; var dmn = new double[S.N];
            double half = Math.Abs(m.Yc[0] - m.Yc[1]) / 2, wbh = (m.XFront - m.XRear) / 2;
            lm.Wheelbase = m.XFront - m.XRear; lm.HalfTrack = half;
            int N = LinearRideModel.N;
            for (int j = 0; j < N; j++)
            {
                int sj = LinearRideModel.Map[j];
                double h = j < 7 ? 1e-5 : j < 14 ? (sj == S.P ? vAmp / Math.Max(0.3, half) : sj == S.Q ? vAmp / Math.Max(0.3, wbh) : vAmp) : j < 18 ? 0.02 : 1e-4;
                var xp = (double[])x0.Clone(); xp[sj] += h; var xm = (double[])x0.Clone(); xm[sj] -= h;
                m.Derivative(xp, c, dp); m.Derivative(xm, c, dmn);
                for (int i = 0; i < N; i++) { int si = LinearRideModel.Map[i]; lm.A[i, j] = (dp[si] - dmn[si]) / (2 * h); }
            }
            for (int k = 0; k < 4; k++)
            {
                double h = 1e-5; var r = new double[4]; r[k] = h;
                m.Derivative(x0, c, dp, null, r[0], r[1], r[2], r[3]); r[k] = -h; m.Derivative(x0, c, dmn, null, r[0], r[1], r[2], r[3]);
                for (int i = 0; i < N; i++) { int si = LinearRideModel.Map[i]; lm.B[i, k] = (dp[si] - dmn[si]) / (2 * h); }
            }
            var o = new ModelOut(); m.Derivative(x0, c, dp, o);
            for (int i = 0; i < 4; i++) { lm.Kt[i] = m.Kt[i]; lm.Ct[i] = m.Ct[i]; lm.Xc[i] = m.Xc[i]; lm.Yc[i] = m.Yc[i]; lm.Fz0[i] = o.Fz[i]; lm.Mw[i] = m.Mw[i]; lm.Iw[i] = m.Iw[i]; }
            lm.Ms = m.Ms; lm.Ixx = m.Ixx; lm.Iyy = m.Iyy;
            return lm;
        }

        public static List<RideMode> Modes(LinearRideModel lm)
        {
            var ev = EigenGeneral.Values(lm.A); var modes = new List<RideMode>(); var reals = new List<RideMode>();
            foreach (var l in ev)
            {
                if (l.Imaginary < -1e-9) continue; // one of each conjugate pair (positive imaginary) and the real roots
                var v = EigenGeneral.Vector(lm.A, l);
                double wn = l.Magnitude; var md = new RideMode { Lambda = l, FreqHz = wn / (2 * Math.PI), DampedHz = Math.Abs(l.Imaginary) / (2 * Math.PI), Zeta = wn > 0 ? -l.Real / wn : 1, Shape = v };
                // modal kinetic-energy distribution (mass weighted); modes dominated by wheel spin / tyre relaxation are
                // the fast longitudinal-slip and lag roots, not suspension modes, and are not listed
                double l2 = Math.Max(1e-12, wn * wn);
                double eh = lm.Ms * Sq(v[0]), er = lm.Ixx * Sq(v[1]), ep = lm.Iyy * Sq(v[2]), ef = lm.Mw[0] * Sq(v[3]) + lm.Mw[1] * Sq(v[4]), erw = lm.Mw[2] * Sq(v[5]) + lm.Mw[3] * Sq(v[6]);
                double tot = eh + er + ep + ef + erw; if (tot <= 0) continue;
                double spin = 0; for (int i = 0; i < 4; i++) spin += lm.Iw[i] * Sq(v[14 + i]);
                double alphaNorm = 0; for (int i = 0; i < 4; i++) alphaNorm += Sq(v[18 + i]);
                double posNorm = 0; for (int i = 0; i < 7; i++) posNorm += Sq(v[i]);
                if (spin > tot * l2 || alphaNorm > 100 * posNorm) continue;
                md.HeaveShare = eh / tot; md.RollShare = er / tot; md.PitchShare = ep / tot; md.FrontWheelShare = ef / tot; md.RearWheelShare = erw / tot;
                md.Name = NameMode(md, v);
                if (md.DampedHz < 1e-6) reals.Add(md); else modes.Add(md);
            }
            // overdamped modes appear as pairs of real roots with similar shapes: pair them greedily by mass-weighted shape
            // similarity and combine each pair into one equivalent mode (wn = sqrt(l1 l2), zeta = -(l1 + l2) / (2 wn) >= 1)
            double[] W = { lm.Ms, lm.Ixx, lm.Iyy, lm.Mw[0], lm.Mw[1], lm.Mw[2], lm.Mw[3] };
            Func<RideMode, double[]> shape = r => { var a = new double[7]; double nn = 0; for (int i = 0; i < 7; i++) { a[i] = r.Shape[i].Real * Math.Sqrt(W[i]); nn += a[i] * a[i]; } nn = Math.Sqrt(nn); for (int i = 0; i < 7; i++) a[i] /= Math.Max(1e-30, nn); return a; };
            var left = reals.ToList();
            while (left.Count >= 2)
            {
                int bi = 0, bj = 1; double best = -1;
                for (int i = 0; i < left.Count; i++) for (int j = i + 1; j < left.Count; j++) { var si = shape(left[i]); var sj = shape(left[j]); double d = Math.Abs(si.Zip(sj, (x, y) => x * y).Sum()); if (d > best) { best = d; bi = i; bj = j; } }
                if (best < 0.5) break;
                var a = left[bi]; var b = left[bj]; left.RemoveAt(bj); left.RemoveAt(bi);
                double l1 = a.Lambda.Real, l2 = b.Lambda.Real; double wn = Math.Sqrt(Math.Abs(l1 * l2));
                var c = new RideMode { Lambda = a.Lambda, FreqHz = wn / (2 * Math.PI), DampedHz = 0, Zeta = wn > 0 ? -(l1 + l2) / (2 * wn) : 1, Shape = a.FreqHz < b.FreqHz ? a.Shape : b.Shape,
                    HeaveShare = 0.5 * (a.HeaveShare + b.HeaveShare), RollShare = 0.5 * (a.RollShare + b.RollShare), PitchShare = 0.5 * (a.PitchShare + b.PitchShare),
                    FrontWheelShare = 0.5 * (a.FrontWheelShare + b.FrontWheelShare), RearWheelShare = 0.5 * (a.RearWheelShare + b.RearWheelShare) };
                c.Name = NameMode(c, c.Shape) + " (overdamped)"; modes.Add(c);
            }
            foreach (var r in left) { r.Name += " (real root)"; modes.Add(r); }
            return modes.OrderBy(q => q.FreqHz).ToList();
        }
        static double Sq(Complex c) => c.Magnitude * c.Magnitude;

        static string NameMode(RideMode m, Complex[] v)
        {
            double body = m.HeaveShare + m.RollShare + m.PitchShare;
            if (body > 0.5)
            {
                if (m.HeaveShare >= m.RollShare && m.HeaveShare >= m.PitchShare) return m.PitchShare > 0.25 * m.HeaveShare ? "Heave (with pitch)" : "Heave";
                if (m.PitchShare >= m.RollShare) return m.HeaveShare > 0.25 * m.PitchShare ? "Pitch (with heave)" : "Pitch";
                return "Roll";
            }
            bool front = m.FrontWheelShare >= m.RearWheelShare; int a = front ? 3 : 5;
            double phase = (v[a] * Complex.Conjugate(v[a + 1])).Real;
            return (front ? "Front" : "Rear") + (phase >= 0 ? " wheel hop (in phase)" : " wheel tramp (anti-phase)");
        }

        public static Complex[] InputVector(RoadInput ic, double w, double tau)
        {
            var d = Complex.Exp(new Complex(0, -w * tau));
            switch (ic)
            {
                case RoadInput.Heave: return new[] { Complex.One, Complex.One, d, d };
                case RoadInput.Roll: return new[] { Complex.One, -Complex.One, d, -d };
                case RoadInput.FrontLeftOnly: return new[] { Complex.One, Complex.Zero, Complex.Zero, Complex.Zero };
                case RoadInput.RearLeftOnly: return new[] { Complex.Zero, Complex.Zero, Complex.One, Complex.Zero };
                case RoadInput.LeftTrack: return new[] { Complex.One, Complex.Zero, d, Complex.Zero };
                default: return new[] { Complex.Zero, Complex.One, Complex.Zero, d };
            }
        }

        /// <summary>Complex response of all outputs at frequency f (Hz) to the input vector (road heights, m).</summary>
        public static Dictionary<string, Complex> Response(LinearRideModel lm, double fHz, Complex[] u)
        {
            double w = 2 * Math.PI * fHz; int n = LinearRideModel.N; var M = new Complex[n, n]; var b = new Complex[n];
            for (int i = 0; i < n; i++)
            {
                for (int j = 0; j < n; j++) M[i, j] = (i == j ? new Complex(0, w) : Complex.Zero) - lm.A[i, j];
                var s = Complex.Zero; for (int k = 0; k < 4; k++) s += lm.B[i, k] * u[k]; b[i] = s;
            }
            var X = Eigen.SolveComplex(M, b); var r = new Dictionary<string, Complex>();
            if (X == null) return r;
            var jw = new Complex(0, w);
            r["heave_acc"] = jw * X[7] / Geo.G; r["roll_acc"] = jw * X[8]; r["pitch_acc"] = jw * X[9];
            r["heave"] = X[0] * 1000; r["roll"] = X[1] * Geo.Rad; r["pitch"] = X[2] * Geo.Rad;
            string[] cn = Simulator.Corners;
            for (int i = 0; i < 4; i++)
            {
                var fz = -lm.Kt[i] * (X[3 + i] - u[i]) - lm.Ct[i] * X[10 + i];
                r["dFz_" + cn[i]] = fz / Math.Max(1, lm.Fz0[i]);
                var zb = X[0] - lm.Xc[i] * X[2] + lm.Yc[i] * X[1];
                r["travel_" + cn[i]] = (X[3 + i] - zb) * 1000;
            }
            return r;
        }

        public static readonly Dictionary<string, string> OutputUnits = new Dictionary<string, string>
        {
            { "heave_acc", "g/m" }, { "roll_acc", "rad/s2/m" }, { "pitch_acc", "rad/s2/m" }, { "heave", "mm/m" }, { "roll", "deg/m" }, { "pitch", "deg/m" },
            { "dFz_FL", "(dFz/Fz0)/m" }, { "dFz_FR", "(dFz/Fz0)/m" }, { "dFz_RL", "(dFz/Fz0)/m" }, { "dFz_RR", "(dFz/Fz0)/m" },
            { "travel_FL", "mm/m" }, { "travel_FR", "mm/m" }, { "travel_RL", "mm/m" }, { "travel_RR", "mm/m" },
        };

        public static FrfResult Frf(LinearRideModel lm, RoadInput ic, double fmin = 0.3, double fmax = 40, int n = 240)
        {
            var res = new FrfResult { F = Interp.Linspace(Math.Log10(fmin), Math.Log10(fmax), n).Select(q => Math.Pow(10, q)).ToArray() };
            double tau = lm.Wheelbase / Math.Max(0.5, lm.Speed);
            foreach (var k in OutputUnits.Keys) { res.Mag[k] = new double[n]; res.Phase[k] = new double[n]; res.Units[k] = OutputUnits[k]; }
            for (int i = 0; i < n; i++)
            {
                var r = Response(lm, res.F[i], InputVector(ic, 2 * Math.PI * res.F[i], tau));
                foreach (var kv in r) if (res.Mag.ContainsKey(kv.Key)) { res.Mag[kv.Key][i] = kv.Value.Magnitude; res.Phase[kv.Key][i] = kv.Value.Phase * Geo.Rad; }
            }
            return res;
        }

        /// <summary>RMS responses to an ISO 8608 random road (class 1 = A ... 3 = C) at the model speed; long waves L/R coherent.</summary>
        public static Dictionary<string, double> RoadRms(LinearRideModel lm, int roadClass, double fmin = 0.3, double fmax = 40, int n = 300)
        {
            double gd0 = RoadProfile.ClassGd[Math.Max(1, Math.Min(3, roadClass))], n0 = 0.1, u = Math.Max(0.5, lm.Speed), tau = lm.Wheelbase / u;
            var f = Interp.Linspace(Math.Log10(fmin), Math.Log10(fmax), n).Select(q => Math.Pow(10, q)).ToArray();
            var acc = new Dictionary<string, double>();
            for (int i = 0; i < n; i++)
            {
                double df = i == 0 ? f[1] - f[0] : i == n - 1 ? f[n - 1] - f[n - 2] : 0.5 * (f[i + 1] - f[i - 1]);
                double ns = f[i] / u; double G = gd0 * Math.Pow(ns / n0, -2) / u; // m^2/Hz
                double w = 2 * Math.PI * f[i];
                var rl = Response(lm, f[i], InputVector(RoadInput.LeftTrack, w, tau)); var rr = Response(lm, f[i], InputVector(RoadInput.RightTrack, w, tau));
                bool coherent = ns < 0.15;
                foreach (var k in rl.Keys)
                {
                    double p = coherent ? (rl[k] + rr[k]).Magnitude * (rl[k] + rr[k]).Magnitude : rl[k].Magnitude * rl[k].Magnitude + rr[k].Magnitude * rr[k].Magnitude;
                    acc[k] = (acc.TryGetValue(k, out var a) ? a : 0) + p * G * df;
                }
            }
            return acc.ToDictionary(kv => kv.Key, kv => Math.Sqrt(kv.Value));
        }

        // ------------------------------------------------------------------ damper targets
        static DamperCurve Linear(double c, double ratio, double knee, double hs)
        {
            double cb = 2 * c / (1 + ratio), cr = ratio * cb; double hb = 2 * hs / (1 + ratio), hr = ratio * hb;
            return new DamperCurve { LowSpeedBump = cb, LowSpeedRebound = cr, KneeBump = knee, KneeRebound = knee, HighSpeedBump = hb, HighSpeedRebound = hr };
        }

        /// <summary>Damping ratio of the mode with the largest share of the given motion (Heave, Pitch, Roll, FrontHop, RearHop).</summary>
        public static double ModeZeta(List<RideMode> modes, string type) => ModeOf(modes, type)?.Zeta ?? double.NaN;
        public static RideMode ModeOf(List<RideMode> modes, string type)
        {
            Func<RideMode, double> share = q => type == "Heave" ? q.HeaveShare : type == "Pitch" ? q.PitchShare : type == "Roll" ? q.RollShare : type == "FrontHop" ? q.FrontWheelShare : q.RearWheelShare;
            return modes.Where(q => share(q) > 0.3).OrderByDescending(share).FirstOrDefault();
        }
        static double FindZeta(List<RideMode> modes, string key) => ModeZeta(modes, key);

        /// <summary>Recommends damper curves to reach target body-mode and wheel-hop damping ratios.</summary>
        public static DamperTargetResult DamperTargets(Vehicle v0, VehicleTables tables, SimSettings sim, RideSettings rs, CancellationToken ct = default(CancellationToken))
        {
            var res = new DamperTargetResult(); var v = Json.Clone(v0);
            var m = new VehicleModel(v, tables, sim); var els = Elements(m);
            res.Before = Modes(Linearise(m, rs.Speed, rs.VelocityAmp));
            // start from the current average low-speed / high-speed slopes; least squares on the five damping-ratio
            // targets (body heave / pitch / roll at the low-speed amplitude, front / rear wheel hop at the high-speed
            // amplitude) in log space. A minimiser rather than Newton because damping ratio is not monotonic in
            // damper rate: too much damping locks the wheel to the body and the body then bounces on the tyre.
            var cLs = els.Select(e => { var d = e.Get(v); return 0.5 * (d.LowSpeedBump + d.LowSpeedRebound); }).ToArray();
            var cHs = els.Select(e => { var d = e.Get(v); return 0.5 * (d.HighSpeedBump + d.HighSpeedRebound); }).ToArray();
            int ne = els.Count;
            void Apply(double[] ls, double[] hs) { for (int i = 0; i < ne; i++) els[i].Set(v, Linear(Math.Max(50, ls[i]), rs.ReboundBumpRatio, rs.KneeMs, Math.Max(50, hs[i]))); m.SyncNative(); } // the C++ copy of the model takes the new dampers
            Func<double[], double> obj = z =>
            {
                var ls = z.Take(ne).Select(q => Math.Exp(q)).ToArray(); var hs2 = z.Skip(ne).Select(q => Math.Exp(q)).ToArray(); Apply(ls, hs2);
                var mdL = Modes(Linearise(m, rs.Speed, rs.VelocityAmp)); var mdH = Modes(Linearise(m, rs.Speed, rs.HighSpeedAmp));
                double e = 0;
                foreach (var t in new[] { ("Heave", rs.TargetZetaHeave, mdL), ("Pitch", rs.TargetZetaPitch, mdL), ("Roll", rs.TargetZetaRoll, mdL), ("FrontHop", rs.TargetZetaWheel, mdH), ("RearHop", rs.TargetZetaWheel, mdH) })
                { double zt = ModeZeta(t.Item3, t.Item1); e += double.IsNaN(zt) ? 0.25 : (zt - t.Item2) * (zt - t.Item2); }
                for (int i = 0; i < ne; i++) { e += 1e-3 * Math.Pow(z[i] - Math.Log(cLs[i]), 2) + 1e-3 * Math.Pow(z[ne + i] - Math.Log(cHs[i]), 2); }
                return e;
            };
            var z0 = cLs.Select(q => Math.Log(q)).Concat(cHs.Select(q => Math.Log(q))).ToArray();
            var loZ = z0.Select(_ => Math.Log(50.0)).ToArray(); var hiZ = z0.Select(_ => Math.Log(30000.0)).ToArray();
            var nm = NelderMead.Minimize(obj, z0, z0.Select(_ => 0.5).ToArray(), loZ, hiZ, 400, 1e-7, null, ct);
            var cur = nm.X.Take(ne).Select(q => Math.Exp(q)).ToArray(); var hs = nm.X.Skip(ne).Select(q => Math.Exp(q)).ToArray();
            Apply(cur, hs);
            res.After = Modes(Linearise(m, rs.Speed, rs.VelocityAmp));
            foreach (var t in new[] { ("Heave", rs.TargetZetaHeave), ("Pitch", rs.TargetZetaPitch), ("Roll", rs.TargetZetaRoll) })
            {
                double z = ModeZeta(res.After, t.Item1);
                if (!double.IsNaN(z) && Math.Abs(z - t.Item2) > 0.1)
                    res.Notes.Add($"{t.Item1} damping ratio {z:F2} could not reach the target {t.Item2:F2}: with wheel rates comparable to or stiffer than the tyre the body mode is dominated by tyre deflection, and more damper force locks the wheel to the body instead of damping the body (max. achievable body damping is limited).");
            }
            for (int i = 0; i < els.Count; i++) res.Curves[els[i].Name] = els[i].Get(v).Clone();
            res.Notes.Add($"Low-speed slopes set at the describing-function amplitude {rs.VelocityAmp * 1000:F0} mm/s; high-speed slopes for wheel-hop zeta {rs.TargetZetaWheel:F2} at {rs.HighSpeedAmp * 1000:F0} mm/s. Rebound:bump {rs.ReboundBumpRatio:F2}:1, knee {rs.KneeMs * 1000:F0} mm/s.");
            return res;
        }

        public static (double[] v, double[] f) CurveTable(DamperCurve c, double vmax = 0.3, int n = 61)
        {
            var vv = Interp.Linspace(-vmax, vmax, n); return (vv, vv.Select(c.Force).ToArray());
        }

        // ------------------------------------------------------------------ lap data
        public sealed class VelocityStats { public string Name; public double[] Edges, Fraction; public double BumpFrac, ReboundFrac, LowSpeedFrac, HighSpeedFrac, Rms, P95; }

        public static VelocityStats Velocity(string name, double[] vel, double knee, double binMms = 10, double rangeMms = 300)
        {
            var st = new VelocityStats { Name = name }; int nb = (int)(2 * rangeMms / binMms);
            st.Edges = Interp.Linspace(-rangeMms, rangeMms, nb + 1); var mm = vel.Where(Stats.Finite).Select(x => x * 1000).ToArray();
            st.Fraction = Histogram.Fractions(mm, st.Edges);
            if (mm.Length == 0) return st;
            st.BumpFrac = mm.Count(x => x < 0) / (double)mm.Length; st.ReboundFrac = 1 - st.BumpFrac;
            st.LowSpeedFrac = mm.Count(x => Math.Abs(x) <= knee * 1000) / (double)mm.Length; st.HighSpeedFrac = 1 - st.LowSpeedFrac;
            st.Rms = Math.Sqrt(mm.Average(x => x * x)); var sorted = mm.Select(Math.Abs).OrderBy(x => x).ToArray(); st.P95 = sorted[(int)(0.95 * (sorted.Length - 1))];
            return st;
        }

        public static Dictionary<string, (double[] f, double[] psd, double peak)> LapSpectra(SimResult run)
        {
            var r = new Dictionary<string, (double[], double[], double)>(); var t = run["time"]; if (t == null || t.Length < 64) return r;
            double fs = (t.Length - 1) / Math.Max(1e-6, t[t.Length - 1] - t[0]);
            foreach (var k in new[] { "heave", "roll", "pitch", "travel_FL", "travel_FR", "travel_RL", "travel_RR", "Fz_FL", "Fz_RR" })
            {
                var x = run[k]; if (x == null) continue;
                var w = Fft.Welch(x, fs, 1024); r[k] = (w.f, w.psd, Fft.PeakFrequency(w.f, w.psd, 0.5, Math.Min(30, fs / 2)));
            }
            return r;
        }

        // ------------------------------------------------------------------ damper optimiser
        public sealed class DamperOptSettings
        {
            public bool TimeDomain = false; public double WGrip = 1.0, WRide = 0.3, WPlatform = 0.5, WZetaBand = 0.5; public double ZetaMin = 0.3, ZetaMax = 1.2;
            public double LsMin = 300, LsMax = 12000, HsMin = 200, HsMax = 6000, KneeMin = 0.02, KneeMax = 0.12, RatioMin = 1.0, RatioMax = 2.5;
            public int Generations = 25, Population = 6, Seed = 1; public double[] Speeds = { 10, 18 };
        }

        public sealed class DamperOptResult
        {
            public Dictionary<string, DamperCurve> Curves = new Dictionary<string, DamperCurve>(); public double Score0, Score; public Dictionary<string, double> Metrics0, Metrics;
            public List<double> History = new List<double>(); public List<RideMode> Modes;
        }

        static Dictionary<string, double> FreqMetrics(VehicleModel m, RideSettings rs, DamperOptSettings o)
        {
            var met = new Dictionary<string, double>(); double grip = 0, ride = 0, plat = 0;
            foreach (var u in o.Speeds)
            {
                var lm = Linearise(m, u, rs.VelocityAmp); var r = RoadRms(lm, rs.RoadClass, rs.FMin, rs.FMax, 120);
                grip += (r["dFz_FL"] + r["dFz_FR"] + r["dFz_RL"] + r["dFz_RR"]) / 4; ride += r["heave_acc"]; plat += r["roll"] / 0.2 + r["pitch"] / 0.2;
            }
            int ns = o.Speeds.Length; met["Tyre load variation RMS (dFz/Fz0)"] = grip / ns; met["Body heave acc RMS (g)"] = ride / ns; met["Platform (roll+pitch RMS / 0.2 deg)"] = plat / ns;
            var md = Modes(Linearise(m, rs.Speed, rs.VelocityAmp)); double band = 0;
            foreach (var k in new[] { "Heave", "Pitch", "Roll" }) { double z = FindZeta(md, k); if (double.IsNaN(z)) continue; met["zeta " + k] = z; band += Math.Max(0, o.ZetaMin - z) + Math.Max(0, z - o.ZetaMax); }
            met["zeta band violation"] = band;
            return met;
        }

        static Dictionary<string, double> TimeMetrics(VehicleModel m, SimSettings s, RideSettings rs)
        {
            // constant speed over an ISO road, then a step steer to ~1.2 g: tyre load variation, roll overshoot, ay gain
            double u = rs.Speed, dt = 0.001; var sim = new Simulator(m, dt) { Road = new RoadProfile(rs.RoadClass, 200, 7) };
            var x = m.InitialState(u); var c = new Controls(); double sumFz = 0; int nFz = 0; double rackStep = m.RackFor(Math.Atan((m.XFront - m.XRear) * 1.2 * Geo.G / (u * u)));
            double rollMax = 0, rollEnd = 0, ayEnd = 0; int nEnd = 0;
            for (int k = 0; k < 4000; k++)
            {
                double t = k * dt; c.Rack = t < 1.5 ? 0 : rackStep * Math.Min(1, (t - 1.5) / 0.1);
                double drag = 0.5 * m.Veh.Aero.Rho * x[S.U] * x[S.U] * m.CdANom; c.Throttle = Stats.Clamp((drag + 2 * m.M * (u - x[S.U])) / 2500, 0, 1);
                sim.Step(x, c);
                if (k % 5 == 0)
                {
                    var o = sim.Outputs(x, c);
                    if (t > 0.3 && t < 1.5) { for (int i = 0; i < 4; i++) { double d = (o.Fz[i] - m.Fz0[i]) / m.Fz0[i]; sumFz += d * d; } nFz += 4; }
                    if (t > 1.5) rollMax = Math.Max(rollMax, Math.Abs(x[S.Phi]));
                    if (t > 3.2) { rollEnd += Math.Abs(x[S.Phi]); ayEnd += Math.Abs(o.Ay); nEnd++; }
                }
                if (double.IsNaN(x[S.U])) break;
            }
            rollEnd /= Math.Max(1, nEnd); ayEnd /= Math.Max(1, nEnd);
            return new Dictionary<string, double>
            {
                { "Tyre load variation RMS (dFz/Fz0)", Math.Sqrt(sumFz / Math.Max(1, nFz)) }, { "Roll overshoot (%)", rollEnd > 1e-6 ? 100 * (rollMax / rollEnd - 1) : 0 },
                { "Steady ay after step (g)", ayEnd / Geo.G }
            };
        }

        static double Score(Dictionary<string, double> met, DamperOptSettings o)
        {
            if (o.TimeDomain) return o.WGrip * met["Tyre load variation RMS (dFz/Fz0)"] * 10 + o.WPlatform * met["Roll overshoot (%)"] / 10 - o.WRide * met["Steady ay after step (g)"];
            return o.WGrip * met["Tyre load variation RMS (dFz/Fz0)"] * 10 + o.WRide * met["Body heave acc RMS (g)"] * 10 + o.WPlatform * met["Platform (roll+pitch RMS / 0.2 deg)"] + o.WZetaBand * met["zeta band violation"];
        }

        public static DamperOptResult OptimiseDampers(Vehicle v0, VehicleTables tables, SimSettings sim, RideSettings rs, DamperOptSettings o, Action<OptProgress> progress = null, CancellationToken ct = default(CancellationToken))
        {
            var res = new DamperOptResult();
            var mBase = new VehicleModel(Json.Clone(v0), tables, sim); var els = Elements(mBase);
            Func<double[], Vehicle> build = z =>
            {
                var v = Json.Clone(v0);
                for (int i = 0; i < els.Count; i++)
                {
                    double ls = z[4 * i], hs = z[4 * i + 1], knee = z[4 * i + 2], ratio = z[4 * i + 3];
                    els[i].Set(v, Linear(ls, ratio, knee, hs));
                }
                return v;
            };
            Func<Vehicle, Dictionary<string, double>> metrics = v => { var m = new VehicleModel(v, tables, sim); return o.TimeDomain ? TimeMetrics(m, sim, rs) : FreqMetrics(m, rs, o); };
            var lo = new List<double>(); var hi = new List<double>(); var x0 = new List<double>();
            foreach (var e in els)
            {
                var d = e.Get(v0);
                lo.AddRange(new[] { o.LsMin, o.HsMin, o.KneeMin, o.RatioMin }); hi.AddRange(new[] { o.LsMax, o.HsMax, o.KneeMax, o.RatioMax });
                x0.AddRange(new[] { Stats.Clamp(0.5 * (d.LowSpeedBump + d.LowSpeedRebound), o.LsMin, o.LsMax), Stats.Clamp(0.5 * (d.HighSpeedBump + d.HighSpeedRebound), o.HsMin, o.HsMax),
                                    Stats.Clamp(0.5 * (d.KneeBump + d.KneeRebound), o.KneeMin, o.KneeMax), Stats.Clamp(d.LowSpeedRebound / Math.Max(1, d.LowSpeedBump), o.RatioMin, o.RatioMax) });
            }
            res.Metrics0 = metrics(Json.Clone(v0)); res.Score0 = Score(res.Metrics0, o);
            var de = DifferentialEvolution.Minimize(z => { try { return Score(metrics(build(z)), o); } catch { return 1e9; } }, lo.ToArray(), hi.ToArray(), o.Generations, o.Population, o.Seed, 0.5, 1.0, 0.7, 1e-6, true, x0.ToArray(), progress, ct);
            var vb = build(de.X); res.Metrics = metrics(vb); res.Score = Score(res.Metrics, o); res.History = de.History;
            if (res.Score > res.Score0) { vb = Json.Clone(v0); res.Metrics = res.Metrics0; res.Score = res.Score0; }
            foreach (var e in els) res.Curves[e.Name] = e.Get(vb).Clone();
            res.Modes = Modes(Linearise(new VehicleModel(vb, tables, sim), rs.Speed, rs.VelocityAmp));
            return res;
        }
    }
}
