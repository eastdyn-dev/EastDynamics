// EastDynamics - the 15-DOF model driven through the same open-loop manoeuvres as the multibody engine, and channel-by-
// channel comparison of two runs. Used by the Multibody page (overlay of the two engines) and the checks.
using System;
using System.Collections.Generic;
using System.Linq;
using EastLap.Core;
using EastLap.Dynamics;

namespace EastLap.Chrono
{
    public static class EngineCompare
    {
        /// <summary>Open-loop steering input of the 15-DOF model (rack mm at time t), the same shapes as the multibody runs.</summary>
        public static Func<double, (double rack, double rate)> SteerInput(string type, double amp, double t0, double ramp, double freq, double f0, double f1, double dur, bool dwell = false)
        {
            double phase = 0, lastT = 0;
            return t =>
            {
                double tt = t - t0; if (tt <= 0) return (0, 0);
                switch (type)
                {
                    case "step_steer": return (amp * Math.Min(1, tt / Math.Max(1e-3, ramp)), tt < ramp ? amp / ramp : 0);
                    case "sine_steer":
                        {
                            double T = 1 / freq;
                            if (dwell)
                            {
                                if (tt < 0.75 * T) return (amp * Math.Sin(2 * Math.PI * freq * tt), amp * 2 * Math.PI * freq * Math.Cos(2 * Math.PI * freq * tt));
                                if (tt < 0.75 * T + 0.5) return (-amp, 0);
                                if (tt < T + 0.5) { double s = tt - 0.5; return (amp * Math.Sin(2 * Math.PI * freq * s), amp * 2 * Math.PI * freq * Math.Cos(2 * Math.PI * freq * s)); }
                                return (0, 0);
                            }
                            return tt < T ? (amp * Math.Sin(2 * Math.PI * freq * tt), amp * 2 * Math.PI * freq * Math.Cos(2 * Math.PI * freq * tt)) : (0, 0);
                        }
                    case "freq_sweep":
                        {
                            double fr = f0 + (f1 - f0) * tt / dur; phase += 2 * Math.PI * fr * Math.Max(0, t - lastT); lastT = t;
                            return tt < dur ? (amp * Math.Sin(phase), amp * 2 * Math.PI * fr * Math.Cos(phase)) : (0, 0);
                        }
                }
                return (0, 0);
            };
        }

        /// <summary>The 15-DOF model through an open-loop steering manoeuvre at a held speed (PI on speed, as the multibody run).</summary>
        public static SimResult Run15Dof(VehicleModel m, string type, double speedKmh, double rackMm, double duration, double t0 = 1.0, double ramp = 0.15,
                                         double freq = 0.5, double f0 = 0.2, double f1 = 4, bool dwell = false, double sampleHz = 100, Func<double, bool> progress = null)
        {
            double v = speedKmh / 3.6, dt = 0.001; var sim = new Simulator(m, dt).ForRun(); var x = m.Sim?.StartState != null && m.Sim.StartState.Length == S.N ? (double[])m.Sim.StartState.Clone() : m.InitialState(v); var c = new Controls();
            var input = SteerInput(type, rackMm, t0, ramp, freq, f0, f1, duration, dwell);
            var rec = new Recorder(); double integ = 0, t = 0; int every = Math.Max(1, (int)Math.Round(1 / (sampleHz * dt)));
            int n = (int)Math.Ceiling((duration + t0) / dt);
            for (int k = 0; k < n; k++)
            {
                var (rk, rr) = input(t); c.Rack = rk; c.RackRate = rr;
                double e = v - x[S.U]; integ = Math.Max(-1.5, Math.Min(1.5, integ + e * dt)); double cmd = 0.6 * e + 0.8 * integ;
                c.Throttle = Math.Max(0, Math.Min(1, cmd)); c.Brake = Math.Max(0, Math.Min(1, -0.3 * cmd));
                sim.Step(x, c); t += dt;
                if (k % every == 0) { var o = sim.Outputs(x, c); Simulator.Record(rec, t, x, sim.Effective(c), o, m); }
                if (progress != null && k % 2000 == 0 && !progress((double)k / n)) break;
                if (sim.StopRequested) break;
            }
            var r = rec.ToResult("15-DOF " + type); r.Notes.Add("Engine: 15-DOF");
            return r;
        }

        /// <summary>Means of each channel over [t0, t1] in both runs (by time).</summary>
        public static List<(string channel, string unit, double a, double b)> Means(SimResult a, SimResult b, double t0, double t1, IEnumerable<string> channels = null)
        {
            var list = new List<(string, string, double, double)>();
            var ta = a["time"]; var tb = b["time"]; if (ta == null || tb == null) return list;
            var names = channels ?? a.Names.Where(k => b.Ch.ContainsKey(k) && k != "time");
            foreach (var k in names)
            {
                var ca = a[k]; var cb = b[k]; if (ca == null || cb == null) continue;
                double ma = Mean(ta, ca, t0, t1), mb = Mean(tb, cb, t0, t1);
                list.Add((k, a.Units.TryGetValue(k, out var u) ? u : "", ma, mb));
            }
            return list;
        }
        static double Mean(double[] t, double[] v, double t0, double t1)
        {
            double s = 0; int n = 0;
            for (int i = 0; i < Math.Min(t.Length, v.Length); i++) if (t[i] >= t0 && t[i] <= t1 && !double.IsNaN(v[i])) { s += v[i]; n++; }
            return n > 0 ? s / n : double.NaN;
        }

        /// <summary>RMS difference of a channel between two runs, the second interpolated at the first's times.</summary>
        public static double RmsDiff(SimResult a, SimResult b, string channel, double t0 = 0, double t1 = double.MaxValue)
        {
            var ta = a["time"]; var tb = b["time"]; var ca = a[channel]; var cb = b[channel];
            if (ta == null || tb == null || ca == null || cb == null) return double.NaN;
            double s = 0; int n = 0;
            for (int i = 0; i < ta.Length; i++)
            {
                if (ta[i] < t0 || ta[i] > t1 || ta[i] < tb[0] || ta[i] > tb[tb.Length - 1]) continue;
                double vb = Interp.Lin(ta[i], tb, cb); double d = ca[i] - vb; if (double.IsNaN(d)) continue; s += d * d; n++;
            }
            return n > 0 ? Math.Sqrt(s / n) : double.NaN;
        }
    }
}
