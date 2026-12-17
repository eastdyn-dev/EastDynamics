// EastDynamics - open-loop steering by torque: the driver's hands apply a torque to the steering wheel (the steering wheel,
// column, assist and rack are then free and move with the tyres' aligning moments), either as a torque step from straight
// running or as a release (hands off) from a steady turn. Speed is held by the throttle and brake.
using System;
using System.Linq;
using EastLap.Core;
using EastLap.Dynamics;

namespace EastLap.Analysis
{
    public static class TorqueSteer
    {
        /// <summary>mode 0: torque step of torqueNm (+ = to the left) after t0, rising over rise s; mode 1: steady at swDeg (+ left)
        /// until t0, then hands off (zero torque). rackPerDeg converts steering-wheel degrees (+ left) to rack travel.</summary>
        public static SimResult Run(VehicleModel m, int mode, double speedKmh, double torqueNm, double swDeg, double rise, double duration, double rackPerDeg, double t0 = 2, Func<double, bool> progress = null)
        {
            double v = speedKmh / 3.6, dt = 0.001; var sim = new Simulator(m, dt).ForRun();
            var x = m.Sim?.StartState != null && m.Sim.StartState.Length == S.N ? (double[])m.Sim.StartState.Clone() : m.InitialState(v);
            var c = new Controls(); var rec = new Recorder(); double integ = 0, t = 0; int n = (int)Math.Ceiling((t0 + duration) / dt);
            double rackHold = mode == 1 ? swDeg * rackPerDeg : 0; bool freed = false;
            // the torque sign: + = turning the wheel to the left, as the steering wheel angle; the model's torque acts on the rack sign
            double sg = Math.Sign(rackPerDeg); if (sg == 0) sg = 1;
            for (int k = 0; k < n; k++)
            {
                double e = v - x[S.U]; integ = Math.Max(-1.5, Math.Min(1.5, integ + e * dt)); double cmd = 0.6 * e + 0.8 * integ;
                c.Throttle = Math.Max(0, Math.Min(1, cmd)); c.Brake = Math.Max(0, Math.Min(1, -0.3 * cmd));
                if (t < t0 && mode == 1) { c.SteerByTorque = 0; c.Rack = rackHold * Math.Min(1, t / 0.5); c.RackRate = 0; }
                else if (t < t0) { c.SteerByTorque = 0; c.Rack = 0; }
                else
                {
                    if (!freed) { x[S.Sw] = c.Rack; x[S.SwD] = 0; freed = true; }   // the wheel is let go where it is
                    c.SteerByTorque = 1; c.SteerTorque = mode == 0 ? sg * torqueNm * Math.Min(1, (t - t0) / Math.Max(1e-3, rise)) : 0;
                }
                sim.Step(x, c); t += dt;
                if (k % 10 == 0)
                {
                    var o = sim.Outputs(x, c); Simulator.Record(rec, t, x, sim.Effective(c), o, m);
                    rec.Add("steering_wheel_angle", (freed ? x[S.Sw] : c.Rack) / rackPerDeg, "deg"); rec.Add("hand_torque", freed ? c.SteerTorque * sg : double.NaN, "N m");
                }
                if (progress != null && k % 2000 == 0 && !progress((double)k / n)) throw new OperationCanceledException();
                if (sim.StopRequested) break;
            }
            var r = rec.ToResult(mode == 0 ? "torque step" : "release"); Metrics(r, mode, t0, torqueNm);
            r.Notes.Add(mode == 0 ? $"Steering by torque: {torqueNm:F1} N m step at {t0:F1} s (rise {rise:F2} s), {speedKmh:F0} km/h held." : $"Hands off at {t0:F1} s from {swDeg:F0} deg of steering wheel, {speedKmh:F0} km/h held.");
            return r;
        }

        static void Metrics(SimResult r, int mode, double t0, double torque)
        {
            var t = r["time"]; var sw = r["steering_wheel_angle"]; var yr = r["yaw_rate"]; var ay = r["ay"]; if (t == null || sw == null || yr == null) return;
            int i0 = Array.FindIndex(t, q => q >= t0); if (i0 < 0) return; int n = t.Length;
            double Mean(double[] a, double from) { var idx = Enumerable.Range(0, n).Where(i => t[i] >= from).ToList(); return idx.Count == 0 ? double.NaN : idx.Average(i => a[i]); }
            if (mode == 0)
            {
                double tEnd = t[n - 1], swS = Mean(sw, tEnd - 1), yrS = Mean(yr, tEnd - 1), ayS = ay != null ? Mean(ay, tEnd - 1) : double.NaN;
                r.Scalars["steady steering wheel angle|deg"] = swS; r.Scalars["steady yaw rate|deg/s"] = yrS; r.Scalars["steady lateral acceleration|g"] = ayS;
                if (Math.Abs(torque) > 1e-9) { r.Scalars["steering wheel angle per N m|deg/(N m)"] = swS / torque; r.Scalars["lateral acceleration per N m (steering sensitivity)|g/(N m)"] = ayS / torque; if (Math.Abs(ayS) > 1e-6) r.Scalars["steering torque per g|N m/g"] = torque / ayS; }
                int i90 = Enumerable.Range(i0, n - i0).FirstOrDefault(i => Math.Abs(yr[i] - yr[i0]) >= 0.9 * Math.Abs(yrS - yr[i0])); if (i90 > 0) r.Scalars["yaw rate response time (90 %)|s"] = t[i90] - t0;
                r.Scalars["yaw rate overshoot|%"] = Math.Abs(yrS) > 1e-6 ? 100 * (Enumerable.Range(i0, n - i0).Max(i => yr[i] * Math.Sign(yrS)) / Math.Abs(yrS) - 1) : double.NaN;
            }
            else
            {
                double s0 = sw[i0]; int i10 = Enumerable.Range(i0, n - i0).FirstOrDefault(i => Math.Abs(sw[i]) <= 0.1 * Math.Abs(s0));
                if (i10 > 0) r.Scalars["return time to 10 % of the angle|s"] = t[i10] - t0;
                double over = Enumerable.Range(i0, n - i0).Max(i => -sw[i] * Math.Sign(s0)); r.Scalars["overshoot past centre|deg"] = Math.Max(0, over);
                r.Scalars["steering wheel angle at release|deg"] = s0; r.Scalars["steering wheel angle at the end|deg"] = sw[n - 1];
                r.Scalars["yaw rate at release|deg/s"] = yr[i0]; r.Scalars["yaw rate at the end|deg/s"] = yr[n - 1];
                // damping of the return from the first two peaks of the steering wheel angle (when it oscillates)
                var peaks = Enumerable.Range(i0 + 1, Math.Max(0, n - i0 - 2)).Where(i => Math.Abs(sw[i]) > Math.Abs(sw[i - 1]) && Math.Abs(sw[i]) >= Math.Abs(sw[i + 1]) && Math.Sign(sw[i]) != Math.Sign(s0)).Take(1).ToList();
                if (peaks.Count == 1 && Math.Abs(s0) > 1e-6) { double d = Math.Log(Math.Abs(s0) / Math.Max(1e-9, Math.Abs(sw[peaks[0]]))); r.Scalars["return damping ratio (from the overshoot)|-"] = d / Math.Sqrt(Math.PI * Math.PI + d * d); }
            }
        }
    }
}
