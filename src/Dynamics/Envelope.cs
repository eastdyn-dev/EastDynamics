// EastDynamics - performance envelope from the 15-DOF model (thesis section 3.2, 4.2):
//   acceleration run to top speed, braking run from top speed, constant-speed increasing-steer tests -> a_acc(v), a_brk(v), a_lat(v);
//   approximated by two semi-ellipses joined at the lateral axis (eq. 3.6).
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using EastLap.Core;

namespace EastLap.Dynamics
{
    public sealed class Envelope
    {
        public double[] V, Acc, Brk, Lat; public double Exponent = 2; public double VTop;
        public SimResult AccelRun, BrakeRun; public List<SimResult> LateralRuns = new List<SimResult>();
        /// <summary>Steering lock of the car (tightest followable path, lock-limited speed in tight turns); null = not limited.</summary>
        public SteeringLock Lock;
        public double A(double v) => Math.Max(0, Interp.Lin(v, V, Acc));
        public double B(double v) => Math.Max(0.5, Interp.Lin(v, V, Brk));
        public double L(double v) => Math.Max(0.5, Interp.Lin(v, V, Lat));
        /// <summary>Longitudinal capability left at a given lateral demand (semi-ellipse with exponent p).</summary>
        public double AxAvail(double v, double ay, bool accel)
        {
            double r = Math.Min(1, Math.Abs(ay) / L(v)); double f = Math.Pow(Math.Max(0, 1 - Math.Pow(r, Exponent)), 1.0 / Exponent);
            return (accel ? A(v) : B(v)) * f;
        }
        public Envelope Scaled(double latScale, double accScale = 1, double brkScale = 1) => new Envelope { V = V, Acc = Acc.Select(a => a * accScale).ToArray(), Brk = Brk.Select(a => a * brkScale).ToArray(), Lat = Lat.Select(a => a * latScale).ToArray(), Exponent = Exponent, VTop = VTop, Lock = Lock };
    }

    public static class EnvelopeBuilder
    {
        static double YawHold(double[] x, double kp = 30) => -kp * x[S.R] * 1000 / 1000.0; // rack mm per rad/s yaw rate (keeps the car straight)

        /// <summary>The g-g-v envelope in still air (wind acts in the transient laps, where the heading is known).</summary>
        public static Envelope Build(VehicleModel m, Model.SimSettings s, Action<string, double> progress = null, CancellationToken ct = default(CancellationToken))
        {
            double wx = m.WindX, wy = m.WindY; m.WindX = m.WindY = 0;
            try { return BuildStill(m, s, progress, ct); } finally { m.WindX = wx; m.WindY = wy; }
        }
        static Envelope BuildStill(VehicleModel m, Model.SimSettings s, Action<string, double> progress, CancellationToken ct)
        {
            var env = new Envelope { Exponent = s.EllipseExponent };
            double dt = Math.Max(s.TimeStep, 0.0005);
            // ---- acceleration to top speed
            progress?.Invoke("Acceleration run", 0.05);
            var sim = new Simulator(m, dt); var x = m.InitialState(1.0); var c = new Controls { Throttle = 1 };
            var recA = new Recorder(); var axs = new List<double>(); var vs = new List<double>(); double t = 0, axF = 0;
            double steerSign = Math.Sign(m.RackFor(0.01) - m.RackFor(0));
            while (t < 40 && !ct.IsCancellationRequested)
            {
                c.Rack = -steerSign * 2.0 * x[S.R] * Geo.Rad; // yaw damping keeps it straight
                sim.Step(x, c); t += dt;
                var o = (((int)(t / dt)) % 10 == 0) ? sim.Outputs(x, c) : null;
                if (o != null)
                {
                    axF = axF == 0 ? o.Ax : 0.8 * axF + 0.2 * o.Ax; axs.Add(axF); vs.Add(x[S.U]);
                    if (((int)(t / dt)) % 50 == 0) Simulator.Record(recA, t, x, c, o, m);
                    if (t > 3 && axF < 0.2) break;
                }
            }
            env.AccelRun = recA.ToResult("Acceleration (envelope)");
            env.VTop = vs.Count > 0 ? vs.Max() : 30;
            // ---- braking from top speed
            progress?.Invoke("Braking run", 0.15);
            double vTopUse = Math.Min(env.VTop, s.EnvelopeVMax);
            sim = new Simulator(m, dt); x = m.InitialState(vTopUse); c = new Controls { Brake = 1 };
            var recB = new Recorder(); var bxs = new List<double>(); var bvs = new List<double>(); t = 0; double bxF = 0;
            // settle at speed first (aero squat)
            for (int i = 0; i < (int)(0.3 / dt); i++) { c.Brake = 0; c.Throttle = 0.3; sim.Step(x, c); }
            c.Throttle = 0; c.Brake = 1;
            while (x[S.U] > 2.5 && t < 20 && !ct.IsCancellationRequested)
            {
                c.Rack = -steerSign * 2.0 * x[S.R] * Geo.Rad;
                sim.Step(x, c); t += dt;
                if (((int)(t / dt)) % 10 == 0)
                {
                    var o = sim.Outputs(x, c); bxF = bxF == 0 ? -o.Ax : 0.8 * bxF + 0.2 * (-o.Ax); if (t > 0.25) { bxs.Add(bxF); bvs.Add(x[S.U]); }
                    if (((int)(t / dt)) % 50 == 0) Simulator.Record(recB, t, x, c, o, m);
                }
            }
            env.BrakeRun = recB.ToResult("Braking (envelope)");
            // ---- lateral: constant-speed increasing-steer at each speed
            int n = Math.Max(3, s.EnvelopeSpeeds); // top test speed below the power-limited top speed, so the car has reserve to hold speed in a turn (steady state)
            var speeds = Interp.Linspace(s.EnvelopeVMin, Math.Max(s.EnvelopeVMin + 1, Math.Min(vTopUse, 0.85 * env.VTop)), n);
            var lat = new double[n]; var runs = new SimResult[n]; int done = 0;
            Parallel.For(0, n, new ParallelOptions { CancellationToken = ct }, k =>
            {
                lat[k] = RampSteer(m, speeds[k], dt, out runs[k], ct);
                Interlocked.Increment(ref done); progress?.Invoke($"Increasing-steer test {done}/{n}", 0.2 + 0.75 * done / n);
            });
            env.LateralRuns = runs.Where(r => r != null).ToList();
            // at the slowest test speeds the ramp steer can run out of steering lock before the tyres saturate (ay = v^2 / R at full
            // lock); the envelope is tyre grip, and the lock is applied separately (SteeringLock), so those points take the grip of
            // the slowest test that was not lock-limited
            {
                int free = -1; double rmax = Math.Abs(m.MaxRack);
                for (int k = 0; k < n; k++)
                {
                    var rk = runs[k]?["rack_command"] ?? runs[k]?["rack"]; bool locked = rmax > 0 && rk != null && rk.Length > 0 && rk.Max(Math.Abs) >= 0.93 * rmax;
                    if (!locked) { free = k; break; }
                }
                for (int k = 0; k < free; k++) lat[k] = Math.Max(lat[k], lat[free]);
            }
            // ---- assemble envelope on a common speed grid
            var grid = Interp.Linspace(0, Math.Max(vTopUse, speeds.Last()) + 2, 40);
            env.V = grid;
            env.Acc = grid.Select(v => BinMax(vs, axs, v, 0.75)).ToArray();
            env.Brk = grid.Select(v => BinMax(bvs, bxs, v, 0.75)).ToArray();
            // fill gaps by nearest valid
            Fill(env.Acc); Fill(env.Brk);
            for (int i = 0; i < grid.Length; i++) if (grid[i] > env.VTop) env.Acc[i] = 0;
            // above the highest steady test speed: scale the last value with the normal load (weight + downforce), exponent 0.85 for tyre load sensitivity
            double vL = speeds.Last(), latL = lat.Last(), qk = 0.5 * m.Veh.Aero.Rho * m.ClANom, W = m.M * Geo.G;
            env.Lat = grid.Select(v => v <= vL ? Interp.Lin(v, speeds, lat) : latL * Math.Pow((W + qk * v * v) / (W + qk * vL * vL), 0.85)).ToArray();
            env.Lock = SteeringLock.For(m, env);
            progress?.Invoke("Full-lock circles", 0.97);
            try { var fl = FullLock(m, dt, ct); if (fl.v.Length >= 2) { env.Lock.LockV = fl.v; env.Lock.LockR = fl.r; env.Lock.LockAy = fl.ay; } } catch (OperationCanceledException) { throw; } catch { }
            progress?.Invoke("Envelope ready", 1);
            return env;
        }

        static double BinMax(List<double> v, List<double> a, double c, double half)
        {
            double best = double.NaN; for (int i = 0; i < v.Count; i++) if (Math.Abs(v[i] - c) <= half) best = double.IsNaN(best) ? a[i] : Math.Max(best, a[i]);
            return best;
        }
        static void Fill(double[] a)
        {
            int first = Array.FindIndex(a, x => !double.IsNaN(x)); if (first < 0) { for (int i = 0; i < a.Length; i++) a[i] = 5; return; }
            for (int i = 0; i < first; i++) a[i] = a[first];
            for (int i = first + 1; i < a.Length; i++) if (double.IsNaN(a[i])) a[i] = a[i - 1];
        }

        /// <summary>
        /// Steady circles at full rack at low speeds: the radius the 15-DOF car actually holds at full lock as the speed (and
        /// ay) rises - includes Ackermann scrub, load transfer and tyre slip, which a kinematic turning circle does not. Stops at
        /// the first speed the car cannot hold steadily (grip or stability limit). Returns CG speed (m/s), CG path radius (m), ay (m/s^2).
        /// </summary>
        public static (double[] v, double[] r, double[] ay) FullLock(VehicleModel m, double dt, CancellationToken ct = default(CancellationToken))
        {
            double[] speeds = { 1.5, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.5 };
            var R = new double[speeds.Length]; var A = new double[speeds.Length]; var ok = new bool[speeds.Length];
            double sign = Math.Sign(m.RackFor(0.05) - m.RackFor(0)); if (sign == 0) sign = 1;
            Parallel.For(0, speeds.Length, new ParallelOptions { CancellationToken = ct }, k =>
            {
                double v0 = speeds[k]; var sim = new Simulator(m, dt); var x = m.InitialState(v0); var c = new Controls();
                double t = 0, integ = 0, sr = 0, sa = 0, sv = 0; int cnt = 0, step = 0; bool good = true; double rack = sign * Math.Max(0, m.RackCommandLimit - 0.02); // with the rack DOF the driver winds past the stop so the rack sits on it
                while (t < 4.5 && good && !ct.IsCancellationRequested)
                {
                    c.Rack = rack * Math.Min(1, t / 0.6);
                    double err = v0 - x[S.U]; integ += err * dt; double drive = 0.3 * err + 0.6 * integ + 0.05;
                    c.Throttle = Stats.Clamp(drive, 0, 1); c.Brake = Stats.Clamp(-drive, 0, 1);
                    sim.Step(x, c); t += dt; step++;
                    if (step % 20 == 0)
                    {
                        var o = sim.Outputs(x, c); double V = Math.Sqrt(x[S.U] * x[S.U] + x[S.V] * x[S.V]);
                        if (Math.Abs(o.Beta) > 25 * Geo.Deg || x[S.U] < 0.6 * v0) good = false;
                        if (t > 3.3 && Math.Abs(x[S.R]) > 1e-3) { sr += V / Math.Abs(x[S.R]); sa += Math.Abs(o.Ay); sv += V; cnt++; }
                    }
                }
                ok[k] = good && cnt > 10 && Math.Abs(sv / cnt - v0) < 0.05 * v0; if (cnt > 0) { R[k] = sr / cnt; A[k] = sa / cnt; }
            });
            int n = 0; while (n < speeds.Length && ok[n] && (n == 0 || A[n] > A[n - 1] + 0.05)) n++;
            return (speeds.Take(n).ToArray(), R.Take(n).ToArray(), A.Take(n).ToArray());
        }

        /// <summary>Constant-speed ramp steer; returns the peak steady lateral acceleration (m/s^2).</summary>
        public static double RampSteer(VehicleModel m, double v0, double dt, out SimResult run, CancellationToken ct = default(CancellationToken))
        {
            var sim = new Simulator(m, dt); var x = m.InitialState(v0); var c = new Controls(); var rec = new Recorder();
            double sign = Math.Sign(m.RackFor(0.05) - m.RackFor(0)); if (sign == 0) sign = 1;
            // ramp road-wheel steer so the lateral acceleration builds at ~0.25 g/s regardless of speed
            double L = (m.XFront - m.XRear); double rateRad = 0.25 * Geo.G * L / Math.Max(v0 * v0, 4) + 0.01;
            double t = 0, ayF = 0, best = 0, steer = 0; int sinceBest = 0;
            double integ = 0;
            while (t < 30 && !ct.IsCancellationRequested)
            {
                steer += rateRad * dt; c.Rack = m.RackFor(steer);
                double err = v0 - x[S.U]; integ += err * dt; double drive = 0.2 * err + 0.4 * integ + 0.15;
                c.Throttle = Stats.Clamp(drive, 0, 1); c.Brake = Stats.Clamp(-drive, 0, 1);
                sim.Step(x, c); t += dt;
                if (((int)Math.Round(t / dt)) % 20 == 0)
                {
                    var o = sim.Outputs(x, c); ayF = 0.9 * ayF + 0.1 * Math.Abs(o.Ay);
                    if (((int)Math.Round(t / dt)) % 100 == 0) Simulator.Record(rec, t, x, c, o, m);
                    // steady state only: the car must still hold the test speed (within 2 %) - an oversteering car that is
                    // spinning or scrubbing speed shows a transient ay spike that it cannot sustain
                    // (near top speed the car may be power-limited at full throttle: then a slow speed loss is accepted)
                    bool steady = (x[S.U] >= 0.98 * v0 && Math.Abs(o.Beta) < 8 * Geo.Deg) || (c.Throttle >= 0.98 && Math.Abs(o.Beta) < 3 * Geo.Deg && x[S.U] >= 0.9 * v0);
                    if (steady && ayF > best + 1e-3) { best = ayF; sinceBest = 0; } else sinceBest++;
                    if (Math.Abs(o.Beta) > 10 * Geo.Deg || x[S.U] < 0.85 * v0 || sinceBest > 40 || Math.Abs(steer) > 0.6 || Math.Abs(c.Rack) >= m.MaxRack - 0.01) break;
                }
            }
            run = rec.ToResult($"Increasing steer {v0:F1} m/s");
            return best;
        }
    }
}
