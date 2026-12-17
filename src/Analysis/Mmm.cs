// EastDynamics - Milliken Moment Method (yaw moment diagram) with the full 15-DOF model.
// For each (body slip beta, steer) pair at constant speed the planar velocities are held (u, v = u tan beta) while
// the yaw rate is iterated to the steady-state path value r = ay / u and all other states (heave, roll, pitch, wheel
// hop, wheel spin, tyre relaxation) are integrated until they settle. Drive torque holds the speed. Outputs are the
// lateral acceleration and the (un-balanced) yaw moment, giving the classic constant-beta / constant-steer grid,
// plus LLTD, roll, tyre loads and slip angles at every point. Derived: trim (N = 0) ay, maximum ay, control and
// stability moments, understeer gradient, LLTD vs ay along the trim line.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using EastLap.Core;
using EastLap.Dynamics;

namespace EastLap.Analysis
{
    public sealed class MmmPoint
    {
        public double BetaDeg, SteerDeg, Rack, Ay, Ax, N, Cn, Lltd, RollDeg, PitchDeg, R; public double[] Fz = new double[4], Alpha = new double[4], Fy = new double[4]; public bool Converged;
    }

    public sealed class MmmResult
    {
        public double Speed; public double[] Betas, Steers; public MmmPoint[,] P; // [beta, steer]
        public double AyMax, AyTrim, CnAtTrimMax, ControlCn, StabilityCn, UndersteerDegPerG = double.NaN; public List<(double ay, double lltd)> TrimLltd = new List<(double, double)>();
        public List<string> Notes = new List<string>();
    }

    public sealed class MmmSettings
    {
        public double Speed = 15, BetaMax = 8, SteerMax = 15; public int NBeta = 13, NSteer = 13; public double SettleTime = 1.0, Dt = 0.001;
    }

    /// <summary>Yaw moment diagrams over speed (3-D YMD), optionally for several centre-of-pressure positions.</summary>
    public sealed class MmmSweep
    {
        public double[] Speeds; public double WeightFront, CopRefFront;
        public List<MmmVariant> Variants = new List<MmmVariant>();
    }
    public sealed class MmmVariant
    {
        public string Name = ""; public double Shift; public List<MmmResult> Runs = new List<MmmResult>(); public double[] AeroFront, DownforceN;
    }

    public static class Mmm
    {
        /// <summary>
        /// YMD at each speed for each aero-balance shift (front share, fraction): downforce grows with speed and its balance moves the
        /// trim and stability of the car, so the diagrams show how the centre of pressure changes handling across the speed range.
        /// </summary>
        public static MmmSweep RunSpeeds(Model.Vehicle v, Model.SimSettings sim, MmmSettings st, double[] speeds, double[] shifts, Action<string, double> progress = null, CancellationToken ct = default(CancellationToken))
        {
            var sw = new MmmSweep { Speeds = speeds.ToArray() }; var d = Model.VehicleDerived.Compute(v); sw.WeightFront = 1 - d.RearWeightFraction;
            sw.CopRefFront = v.Aero.Nominal(1 - d.AeroRearFraction).FrontShare;
            var tables = VehicleTables.Build(v); int tot = speeds.Length * shifts.Length, done = 0;
            foreach (var sh in shifts)
            {
                var vv = IO.Json.Clone(v); vv.Aero.BalanceShift += sh; var m = new VehicleModel(vv, tables, sim);
                var va = new MmmVariant { Shift = sh, Name = Math.Abs(sh) < 1e-9 ? $"CoP as designed ({100 * (sw.CopRefFront):F0} % front)" : $"CoP {(sh > 0 ? "forward" : "rearward")} {100 * Math.Abs(sh):F0} % ({100 * (sw.CopRefFront + sh):F0} % front)" };
                va.AeroFront = speeds.Select(u => Math.Min(1, Math.Max(0, vv.Aero.Nominal(1 - d.AeroRearFraction).FrontShare))).ToArray();
                va.DownforceN = speeds.Select(u => 0.5 * vv.Aero.Rho * u * u * vv.Aero.Nominal(1 - d.AeroRearFraction).ClA).ToArray();
                foreach (var u in speeds)
                {
                    ct.ThrowIfCancellationRequested();
                    var s2 = IO.Json.Clone(st); s2.Speed = u; int k = done;
                    va.Runs.Add(Run(m, s2, q => progress?.Invoke($"{va.Name}: {u:F0} m/s", (k + q) / tot), ct)); done++;
                }
                sw.Variants.Add(va);
            }
            return sw;
        }

        public static MmmPoint Point(VehicleModel m, double u, double beta, double rack, MmmSettings st)
        {
            var x = RideAnalysis.Equilibrium(m, u); x[S.V] = u * Math.Tan(beta); x[S.R] = 0;
            var c = new Controls { Rack = rack };
            var k1 = new double[S.N]; var k2 = new double[S.N]; var k3 = new double[S.N]; var k4 = new double[S.N]; var tmp = new double[S.N];
            var o = new ModelOut(); double thrInt = 0; int n = (int)(st.SettleTime / st.Dt); double ayPrev = 0; bool conv = false; double rHold = 0;
            for (int k = 0; k < n; k++)
            {
                // longitudinal: drive / brake to hold the speed (PI on the longitudinal force balance)
                m.Derivative(x, c, k1, o);
                double fxNeed = o.FxTotal - o.Drag; thrInt += -fxNeed * st.Dt * 0.002;
                double cmd = Stats.Clamp(-fxNeed / 3000 + thrInt, -1, 1); c.Throttle = Math.Max(0, cmd); c.Brake = Math.Max(0, -cmd);
                // planar states held, yaw rate relaxed toward the path value ay / u
                double rT = o.Ay / u; rHold += (rT - rHold) * Math.Min(1, 40 * st.Dt); x[S.R] = rHold;
                m.Rk4(x, c, st.Dt, k1, k2, k3, k4, tmp);
                x[S.U] = u; x[S.V] = u * Math.Tan(beta); x[S.R] = rHold; x[S.X] = 0; x[S.Y] = 0; x[S.Psi] = 0;
                if (double.IsNaN(x[S.Phi])) break;
                if (k > n / 2 && Math.Abs(o.Ay - ayPrev) < 1e-4 && Math.Abs(rT - x[S.R]) < 1e-3) conv = true;
                ayPrev = o.Ay;
            }
            m.Derivative(x, c, k1, o);
            var p = new MmmPoint { BetaDeg = beta * Geo.Rad, Rack = rack, SteerDeg = 0.5 * (o.Steer[0] + o.Steer[1]) * Geo.Rad, Ay = o.Ay / Geo.G, Ax = (o.FxTotal - o.Drag) / m.M / Geo.G, N = o.YawMoment,
                Cn = o.YawMoment / (m.M * Geo.G * (m.XFront - m.XRear)), Lltd = o.LltdFront, RollDeg = x[S.Phi] * Geo.Rad, PitchDeg = x[S.Theta] * Geo.Rad, R = x[S.R], Converged = conv };
            for (int i = 0; i < 4; i++) { p.Fz[i] = o.Fz[i]; p.Alpha[i] = o.Alpha[i] * Geo.Rad; p.Fy[i] = o.Fy[i]; }
            return p;
        }

        public static MmmResult Run(VehicleModel m, MmmSettings st, Action<double> progress = null, CancellationToken ct = default(CancellationToken))
        {
            var r = new MmmResult { Speed = st.Speed, Betas = Interp.Linspace(-st.BetaMax, st.BetaMax, st.NBeta), Steers = Interp.Linspace(-st.SteerMax, st.SteerMax, st.NSteer) };
            r.P = new MmmPoint[st.NBeta, st.NSteer]; int done = 0, tot = st.NBeta * st.NSteer;
            Parallel.For(0, tot, new ParallelOptions { CancellationToken = ct }, k =>
            {
                int i = k / st.NSteer, j = k % st.NSteer;
                double rack = m.RackFor(r.Steers[j] * Geo.Deg);
                r.P[i, j] = Point(m, st.Speed, r.Betas[i] * Geo.Deg, rack, st);
                progress?.Invoke((double)Interlocked.Increment(ref done) / tot);
            });
            Derive(r, m);
            return r;
        }

        static void Derive(MmmResult r, VehicleModel m)
        {
            int nb = r.Betas.Length, ns = r.Steers.Length;
            r.AyMax = 0; for (int i = 0; i < nb; i++) for (int j = 0; j < ns; j++) if (r.P[i, j] != null && Stats.Finite(r.P[i, j].Ay)) r.AyMax = Math.Max(r.AyMax, Math.Abs(r.P[i, j].Ay));
            // trim line: along each constant-steer line find the beta where Cn = 0
            var trim = new List<(double ay, double lltd, double steer)>();
            for (int j = 0; j < ns; j++)
                for (int i = 0; i + 1 < nb; i++)
                {
                    var a = r.P[i, j]; var b = r.P[i + 1, j]; if (a == null || b == null) continue;
                    if (a.Cn == 0 || Math.Sign(a.Cn) != Math.Sign(b.Cn))
                    {
                        double t = Math.Abs(b.Cn - a.Cn) > 1e-12 ? -a.Cn / (b.Cn - a.Cn) : 0;
                        trim.Add((a.Ay + t * (b.Ay - a.Ay), a.Lltd + t * (b.Lltd - a.Lltd), a.SteerDeg + t * (b.SteerDeg - a.SteerDeg)));
                    }
                }
            r.AyTrim = trim.Count > 0 ? trim.Max(q => Math.Abs(q.ay)) : double.NaN;
            r.TrimLltd = trim.Where(q => Stats.Finite(q.lltd)).OrderBy(q => q.ay).Select(q => (q.ay, q.lltd)).ToList();
            // control / stability moments about the origin (beta = 0, steer = 0) by central differences
            int i0 = nb / 2, j0 = ns / 2;
            if (nb >= 3 && ns >= 3 && r.P[i0, j0 + 1] != null && r.P[i0, j0 - 1] != null && r.P[i0 + 1, j0] != null && r.P[i0 - 1, j0] != null)
            {
                r.ControlCn = (r.P[i0, j0 + 1].Cn - r.P[i0, j0 - 1].Cn) / (r.Steers[j0 + 1] - r.Steers[j0 - 1]);
                r.StabilityCn = (r.P[i0 + 1, j0].Cn - r.P[i0 - 1, j0].Cn) / (r.Betas[i0 + 1] - r.Betas[i0 - 1]);
            }
            // understeer gradient from the trim line: d(steer)/d(ay) minus the Ackermann slope (L / (u^2) in deg per g)
            var lin = trim.Where(q => Math.Abs(q.ay) <= 0.6 * Math.Max(0.1, r.AyTrim)).ToList();
            if (lin.Count < 2) lin = trim.OrderBy(q => Math.Abs(q.ay)).Take(2).ToList();
            lin.Add((0, double.NaN, 0)); // the trim line passes through the origin
            if (lin.Count >= 2)
            {
                double sxy = 0, sxx = 0, mx = lin.Average(q => q.ay), my = lin.Average(q => q.steer);
                foreach (var q in lin) { sxy += (q.ay - mx) * (q.steer - my); sxx += (q.ay - mx) * (q.ay - mx); }
                double slope = sxx > 0 ? sxy / sxx : double.NaN; double ack = (m.XFront - m.XRear) * Geo.G / (r.Speed * r.Speed) * Geo.Rad;
                r.UndersteerDegPerG = slope - ack;
            }
            int nc = 0; foreach (var p in r.P) if (p != null && !p.Converged) nc++;
            if (nc > 0) r.Notes.Add($"{nc} of {nb * ns} points did not fully settle (typically beyond the limit, where the car cannot hold the state).");
        }
    }
}
