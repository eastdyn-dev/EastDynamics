// EastDynamics - nonlinear model predictive control of the 15-DOF vehicle model.
//
// One vehicle model throughout: the 15-DOF model is both the car being driven (integrated at the simulation time step)
// and the NMPC's prediction model (the same equations, integrated at a coarser step over the horizon).
//
// The 15 degrees of freedom:
//   sprung body (6):     longitudinal x, lateral y, yaw psi, heave z, roll phi, pitch theta
//   wheels (8):          vertical travel of each of the four unsprung masses, and spin of each of the four wheels
//   steering rack (1):   rack travel, moved by the steering wheel through the column compliance against the tyres' kingpin moments
// i.e. a double-track model with yaw, roll and pitch dynamics plus suspension / tyre vertical dynamics, wheel spin and steering
// compliance, with the PAC2002 tyres (combined slip, relaxation length), the kinematics tables, springs / rockers / anti-roll bars /
// bump stops / dampers, the aero map, the powertrain with traction control and the brakes with ABS.
//
// The controller: every move block (horizon / blocks) it predicts the car over the horizon from its current state, with the
// path-following driver as the base policy and move-blocked corrections to its steering wheel angle and throttle / brake as the
// decision variables. It maximises progress along the path, keeps the car inside the allowed band, limits rear-axle slip, keeps near
// the speed plan and ends the horizon at a speed the rest of the lap can carry; solved with BFGS (finite-difference gradient on all
// cores), warm-started from the previous solution shifted by one block. The gradient is a central difference with a wide step
// (0.05 on corrections that run from -1 to 1): the cost is not smooth on small scales (tyre slip limits, traction control, ABS), and a narrow
// forward difference made the solver's path, and so the lap time, jump between nearly identical cars.
using System;
using EastLap.Core;
using EastLap.Model;
using EastLap.Native;

namespace EastLap.Dynamics
{
    public sealed class NmpcController
    {
        readonly VehicleModel m; readonly Track path; readonly double horizon, predDt, blockLen, tol; readonly int nb;
        /// <summary>Cost weights (progress is in metres): band violation (per m^2, averaged), rear-axle slip angle over SlipLimit (per rad^2,
        /// averaged; unlike the body slip it has no kinematic part in tight turns), move smoothness, speed above the plan by more than
        /// OverMargin and below it by more than UnderMargin (per (m/s)^2, averaged; the lower bound stops the car from giving up progress
        /// to stay inside the band where it cannot, e.g. a hairpin at full lock), and terminal speed above the plan (per (m/s)^2; the plan's
        /// speed already allows for the corners after the horizon, so this keeps the next corner reachable).</summary>
        /// <summary>WTrack: pull towards the planned line (per m^2 of offset, averaged); small, so the car leaves the line where that gains
        /// time but does not wander across a wide course into a turn it then cannot make at full lock.</summary>
        public double WTrack = 2;
        public double WBand = 300, WSlip = 3000, WSmooth = 0.2, WOver = 2, WUnder = 2, WTerm = 5, OverMargin = 0.03, UnderMargin = 0.15, SlipLimit = 8 * Geo.Deg;
        /// <summary>Steering correction range as a fraction of the rack travel.</summary>
        public double SteerCorr = 0.25;
        readonly double[] z; readonly Bfgs bfgs; double tNext = double.NegativeInfinity; int solves; long evals;
        double[] bLo, bHi;
        public int Solves => solves; public long Evaluations => evals;
        public string Describe() => $"horizon {horizon:F2} s in {nb} move blocks of {blockLen:F2} s, prediction step {1000 * predDt:F0} ms";

        public NmpcController(VehicleModel model, Track path, double band, double horizonS = 1.5, double predictionDt = 0.005, int blocks = 5, int iterations = 4)
        {
            m = model; this.path = path; tol = Math.Max(0.05, band); horizon = Math.Max(0.5, horizonS); predDt = Stats.Clamp(predictionDt, 0.001, 0.01); nb = Math.Max(2, blocks);
            blockLen = horizon / nb; z = new double[2 * nb];
            bfgs = new Bfgs(2 * nb) { MaxIter = Math.Max(1, iterations), FdStep = 5e-2, Central = true, GradTol = 1e-4, MaxStep = 0.5, ParallelGradient = true };
        }

        /// <summary>The allowed band as a corridor of the original track (track line +/- half width, or the boundaries less the edge margin),
        /// expressed as lateral offsets from the driven path; the path +/- minHalf is always allowed (where the steering lock pushes the planned
        /// line into the edge margin, for example).</summary>
        public void SetBandFromTrack(Track track, Func<double, (double lo, double hi)> trackBand, double minHalf = 0.02)
        {
            int n = path.N; bLo = new double[n]; bHi = new double[n]; int j = 0, nt = track.N;
            for (int i = 0; i < n; i++)
            {
                double best = double.MaxValue; int bj = j;
                if (i == 0) { for (int k = 0; k < nt; k++) { double dx = path.X[0] - track.X[k], dy = path.Y[0] - track.Y[k], e = dx * dx + dy * dy; if (e < best) { best = e; bj = k; } } }
                else for (int d = -40; d <= 40; d++) { int k = ((j + d) % nt + nt) % nt; double dx = path.X[i] - track.X[k], dy = path.Y[i] - track.Y[k], e = dx * dx + dy * dy; if (e < best) { best = e; bj = k; } }
                j = bj; double ps = track.Psi[bj]; double o = -(path.X[i] - track.X[bj]) * Math.Sin(ps) + (path.Y[i] - track.Y[bj]) * Math.Cos(ps);
                var (lo, hi) = trackBand(track.S[bj]); bLo[i] = Math.Min(-minHalf, lo - o); bHi[i] = Math.Max(minHalf, hi - o);
            }
        }

        /// <summary>Allowed lateral offset from the path at distance s (positive left).</summary>
        public (double lo, double hi) Band(double s)
        {
            if (bLo == null) return (-tol, tol);
            double f = path.Wrap(s) / path.Length * bLo.Length; int i = ((int)f % bLo.Length + bLo.Length) % bLo.Length; int k = (i + 1) % bLo.Length; double t = f - Math.Floor(f);
            return (bLo[i] * (1 - t) + bLo[k] * t, bHi[i] * (1 - t) + bHi[k] * t);
        }
        /// <summary>How far the offset n is outside the band at s (0 inside).</summary>
        public double Outside(double s, double n) { var (lo, hi) = Band(s); return Math.Max(0, Math.Max(n - hi, lo - n)); }

        static double C1(double v) => v < -1 ? -1 : v > 1 ? 1 : v;

        /// <summary>Driver command with a block's corrections: a steering wheel offset (as rack travel) and a throttle / brake shift.</summary>
        Controls Correct(Controls c, double zr, double zu)
        {
            c.Rack = Stats.Clamp(c.Rack + SteerCorr * m.MaxRack * zr, -m.RackCommandLimit, m.RackCommandLimit);
            double u = c.Throttle - c.Brake + zu; c.Throttle = Math.Max(0, Math.Min(1, u)); c.Brake = Math.Max(0, Math.Min(1, -u));
            return c;
        }

        /// <summary>Predicted cost of the corrections zz from the state x0 with the driver in state drv0 (thread-safe: works on copies).</summary>
        double Cost(double[] x0, PathDriver drv0, double[] zz)
        {
            System.Threading.Interlocked.Increment(ref evals);
            var dp = drv0.NativePtr;
            if (dp != IntPtr.Zero && x0.Length >= S.N)
            {
                // the whole roll-out (horizon / prediction step RK4 steps with the driver) in one native call
                var st = new double[NativeCore.DriverStateN]; drv0.PackState(st);
                var pp = new double[NativeCore.NmpcParamsN];
                pp[0] = horizon; pp[1] = predDt; pp[2] = blockLen; pp[3] = nb; pp[4] = tol; pp[5] = WTrack; pp[6] = WBand; pp[7] = WSlip; pp[8] = WSmooth;
                pp[9] = WOver; pp[10] = WUnder; pp[11] = WTerm; pp[12] = OverMargin; pp[13] = UnderMargin; pp[14] = SlipLimit; pp[15] = SteerCorr;
                double r = NativeCore.ed_nmpc_cost(dp, pp, bLo, bHi, bLo != null ? bLo.Length : 0, x0, st, zz, zz.Length);
                GC.KeepAlive(drv0); return r;
            }
            var x = (double[])x0.Clone(); var drv = drv0.Clone(); var sim = new Simulator(m, predDt);
            int steps = (int)Math.Round(horizon / predDt), per = Math.Max(1, (int)Math.Round(blockLen / predDt));
            double sPrev = drv.CurS, prog = 0, pen = 0, slip = 0, spd = 0, trk = 0; int samples = 0;
            for (int k = 0; k < steps; k++)
            {
                int b = Math.Min(nb - 1, k / per);
                var c = Correct(drv.Update(x, predDt), C1(zz[2 * b]), C1(zz[2 * b + 1]));
                sim.Step(x, c);
                if (!Stats.Finite(x[S.U]) || !Stats.Finite(x[S.V])) return 1e6;
                double ds = drv.CurS - sPrev; if (ds < -path.Length / 2) ds += path.Length; if (ds > path.Length / 2) ds -= path.Length;
                prog += Math.Max(0, ds); sPrev = drv.CurS;
                if (k % 4 == 3)
                {
                    samples++; double over = Outside(drv.CurS, drv.CurN); pen += over * over; trk += drv.CurN * drv.CurN;
                    double ar = Math.Abs(Math.Atan2(x[S.V] + m.XRear * x[S.R], Math.Max(1, x[S.U]))) - SlipLimit; if (ar > 0) slip += ar * ar;
                    double vp = drv.VRefAt(drv.CurS), ov = x[S.U] - (1 + OverMargin) * vp, un = (1 - UnderMargin) * vp - x[S.U];
                    if (ov > 0) spd += WOver * ov * ov; if (un > 0) spd += WUnder * un * un;
                }
            }
            samples = Math.Max(1, samples);
            double sm = 0; for (int b = 1; b < nb; b++) { double a = zz[2 * b] - zz[2 * b - 2], c2 = zz[2 * b + 1] - zz[2 * b - 1]; sm += a * a + c2 * c2; }
            double box = 0; foreach (var v in zz) { double e = Math.Abs(v) - 1; if (e > 0) box += e * e; }
            double vEx = Math.Max(0, x[S.U] - drv.VRefAt(drv.CurS));
            return -prog + (WBand * pen + WSlip * slip + spd + WTrack * trk) / samples + WSmooth * sm + 50 * box + WTerm * vEx * vEx;
        }

        /// <summary>Called by the lap loop with the driver's command: re-solves when a move block has passed and returns the corrected command.</summary>
        public Controls Apply(double[] x, PathDriver drv, Controls c, double t)
        {
            if (t >= tNext)
            {
                if (solves > 0) { for (int b = 0; b + 1 < nb; b++) { z[2 * b] = z[2 * b + 2]; z[2 * b + 1] = z[2 * b + 3]; } }
                var xs = (double[])x.Clone(); var d0 = drv.Clone();
                bfgs.Minimize(zz => Cost(xs, d0, zz), z);
                for (int i = 0; i < z.Length; i++) z[i] = C1(z[i]);
                tNext = t + blockLen; solves++;
            }
            return Correct(c, z[0], z[1]);
        }
    }
}
