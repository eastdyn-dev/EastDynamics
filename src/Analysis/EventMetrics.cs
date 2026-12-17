// EastDynamics - key results of full-vehicle analyses, worked out the same way for the 15-DOF and the multibody car from
// their recorded channels: step-steer response (ISO 7401 style gains, response times, overshoot), sine with dwell
// (FMVSS 126 style yaw-rate ratios and lateral displacement), frequency response from a swept-sine run, constant-radius
// gradients (understeer, roll, sideslip), straight-line acceleration and braking, lap summaries and ride / kerb loads.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using EastLap.Core;
using EastLap.Dynamics;

namespace EastLap.Analysis
{
    public static class EventMetrics
    {
        static double Mean(double[] t, double[] y, double a, double b)
        {
            double s = 0; int k = 0; if (t == null || y == null) return double.NaN;
            for (int i = 0; i < Math.Min(t.Length, y.Length); i++) if (t[i] >= a && t[i] <= b && Stats.Finite(y[i])) { s += y[i]; k++; }
            return k > 0 ? s / k : double.NaN;
        }
        static double At(double[] t, double[] y, double x) => t == null || y == null || t.Length < 2 ? double.NaN : Interp.Lin(x, t, y);
        static double First(double[] t, double[] y, double from, Func<double, bool> cond)
        {
            for (int i = 0; i < Math.Min(t.Length, y.Length); i++) if (t[i] >= from && Stats.Finite(y[i]) && cond(y[i])) return t[i];
            return double.NaN;
        }
        public static double Slope(double[] x, double[] y, Func<double, bool> keep = null)
        {
            double sx = 0, sy = 0, sxx = 0, sxy = 0; int k = 0;
            for (int i = 0; i < Math.Min(x.Length, y.Length); i++)
            {
                if (!Stats.Finite(x[i]) || !Stats.Finite(y[i]) || (keep != null && !keep(x[i]))) continue;
                sx += x[i]; sy += y[i]; sxx += x[i] * x[i]; sxy += x[i] * y[i]; k++;
            }
            double d = k * sxx - sx * sx; return k < 3 || Math.Abs(d) < 1e-12 ? double.NaN : (k * sxy - sx * sy) / d;
        }

        /// <summary>Step steer: steady-state gains and the transient response (times from 50 % of the steering input).</summary>
        public static void StepSteer(SimResult r)
        {
            var t = r["time"]; var st = r["steer"]; var yr = r["yaw_rate"]; var ay = r["ay"]; if (t == null || st == null || yr == null || ay == null) return;
            double tEnd = t.Max(), dss = Mean(t, st, tEnd - 1, tEnd), rss = Mean(t, yr, tEnd - 1, tEnd), ass = Mean(t, ay, tEnd - 1, tEnd);
            double s = Math.Sign(dss == 0 ? 1 : dss), t50 = First(t, st, 0, v => s * v >= 0.5 * Math.Abs(dss));
            var S = r.Scalars;
            S["steer_ss"] = dss; S["yaw_rate_ss"] = rss; S["ay_ss"] = ass;
            if (Math.Abs(dss) > 1e-6) { S["yaw_rate_gain"] = rss / dss; S["ay_gain"] = ass / dss; }
            var sw = r["steering_wheel"]; if (sw != null) { double swss = Mean(t, sw, tEnd - 1, tEnd); if (Math.Abs(swss) > 1e-6) S["ay_gain_per_100deg_sw"] = 100 * ass / swss; }
            void Resp(string key, double[] y, double ss)
            {
                if (!Stats.Finite(ss) || Math.Abs(ss) < 1e-6 || !Stats.Finite(t50)) return; double sg = Math.Sign(ss);
                double t90 = First(t, y, t50, v => sg * v >= 0.9 * Math.Abs(ss)); S[key + "_response_time"] = t90 - t50;
                int ip = -1; double best = double.NegativeInfinity; for (int i = 0; i < t.Length; i++) if (t[i] >= t50 && Stats.Finite(y[i]) && sg * y[i] > best) { best = sg * y[i]; ip = i; }
                if (ip >= 0) { S[key + "_peak_time"] = t[ip] - t50; S[key + "_overshoot"] = 100 * (best / Math.Abs(ss) - 1); }
            }
            Resp("yaw_rate", yr, rss); Resp("ay", ay, ass);
            var roll = r["roll"]; if (roll != null && Math.Abs(ass) > 0.02) S["roll_gradient"] = Mean(t, roll, tEnd - 1, tEnd) / ass;
            var bs = r["body_slip"]; if (bs != null && Math.Abs(ass) > 0.02) S["sideslip_gradient"] = Mean(t, bs, tEnd - 1, tEnd) / ass;
            var us = r["understeer_angle"]; if (us != null && Math.Abs(ass) > 0.02) S["understeer_gradient"] = Mean(t, us, tEnd - 1, tEnd) / Math.Abs(ass);
        }

        /// <summary>Sine with dwell (FMVSS 126 style): yaw-rate ratios after the completion of steer and the lateral displacement.</summary>
        public static void SineDwell(SimResult r, double t0, double freqHz, double dwell = 0.5)
        {
            var t = r["time"]; var yr = r["yaw_rate"]; if (t == null || yr == null) return;
            double T = 1 / Math.Max(1e-3, freqHz), cos = t0 + T + dwell;
            double peak = 0; for (int i = 0; i < t.Length; i++) if (t[i] >= t0 + 0.5 * T && t[i] <= cos && Stats.Finite(yr[i])) peak = Math.Max(peak, Math.Abs(yr[i]));
            var S = r.Scalars; S["yaw_rate_peak"] = peak;
            if (peak > 1e-6) { S["yaw_rate_ratio_1s"] = 100 * Math.Abs(At(t, yr, cos + 1.0)) / peak; S["yaw_rate_ratio_1_75s"] = 100 * Math.Abs(At(t, yr, cos + 1.75)) / peak; }
            var x = r["x"]; var y = r["y"]; var h = r["heading"];
            if (x != null && y != null && h != null)
            {
                int i0 = 0; while (i0 < t.Length - 1 && t[i0] < t0) i0++;
                double ps = h[i0] * Math.PI / 180, x0 = x[i0], y0 = y[i0], tb = t0 + 1.07;
                double xa = At(t, x, tb), ya = At(t, y, tb); S["lateral_displacement_1_07s"] = (ya - y0) * Math.Cos(ps) - (xa - x0) * Math.Sin(ps);
            }
            var ay = r["ay"]; if (ay != null) S["ay_peak"] = ay.Where(Stats.Finite).Select(Math.Abs).DefaultIfEmpty(0).Max();
        }

        /// <summary>Frequency response of yaw rate, lateral acceleration, roll and body slip to the road-wheel steer, from a
        /// swept-sine run (ratio of Hann-windowed Fourier integrals at log-spaced frequencies), with the yaw bandwidth.</summary>
        public static SimResult FrequencyResponse(SimResult r, double f0, double f1, double tStart, double tEnd, int n = 60)
        {
            var t = r["time"]; var u = r["steer"]; if (t == null || u == null) return null;
            var idx = Enumerable.Range(0, t.Length).Where(i => t[i] >= tStart && t[i] <= tEnd).ToArray(); if (idx.Length < 50) return null;
            double ta = t[idx[0]], tb = t[idx[idx.Length - 1]], span = Math.Max(1e-6, tb - ta);
            double lo = Math.Max(0.05, f0), hi = Math.Max(lo * 1.5, f1);
            var fs = Enumerable.Range(0, n).Select(i => lo * Math.Pow(hi / lo, i / (double)(n - 1))).ToArray();
            Complex Ft(double[] y, double f)
            {
                Complex s = Complex.Zero; double w = 2 * Math.PI * f; double um = idx.Average(i => y[i]);
                for (int k = 1; k < idx.Length; k++)
                {
                    int i = idx[k]; double dt = t[i] - t[idx[k - 1]]; double win = 0.5 - 0.5 * Math.Cos(2 * Math.PI * (t[i] - ta) / span);
                    s += win * (y[i] - um) * dt * Complex.Exp(new Complex(0, -w * t[i]));
                }
                return s;
            }
            var res = new SimResult { Name = r.Name + " frequency response" };
            res.Ch["frequency"] = fs; res.Units["frequency"] = "Hz";
            var U = fs.Select(f => Ft(u, f)).ToArray();
            foreach (var (ch, unit) in new[] { ("yaw_rate", "deg/s / deg"), ("ay", "g / deg"), ("roll", "deg / deg"), ("body_slip", "deg / deg") })
            {
                var y = r[ch]; if (y == null) continue;
                var H = fs.Select((f, k) => Ft(y, f) / U[k]).ToArray();
                res.Ch[ch + "_gain"] = H.Select(h => h.Magnitude).ToArray(); res.Units[ch + "_gain"] = unit;
                var ph = H.Select(h => h.Phase * 180 / Math.PI).ToArray(); for (int k = 1; k < ph.Length; k++) { while (ph[k] - ph[k - 1] > 180) ph[k] -= 360; while (ph[k] - ph[k - 1] < -180) ph[k] += 360; }
                res.Ch[ch + "_phase"] = ph; res.Units[ch + "_phase"] = "deg";
            }
            var g = res["yaw_rate_gain"]; var p = res["yaw_rate_phase"];
            if (g != null)
            {
                double g0 = g.Take(Math.Max(1, n / 10)).Average(); var S = r.Scalars; S["yaw_rate_gain_low"] = g0;
                int ipk = Array.IndexOf(g, g.Max()); S["yaw_rate_peak_gain_ratio"] = g[ipk] / Math.Max(1e-9, g0); S["yaw_rate_peak_frequency"] = fs[ipk];
                double bw = double.NaN; for (int k = 0; k < n; k++) if (g[k] < g0 / Math.Sqrt(2)) { bw = fs[k]; break; }
                S["yaw_rate_bandwidth"] = bw;
                double ph45 = double.NaN; for (int k = 0; k < n; k++) if (p[k] - p[0] < -45) { ph45 = fs[k]; break; }
                S["yaw_rate_45deg_phase_frequency"] = ph45;
                S["yaw_rate_phase_1hz"] = Interp.Lin(1.0, fs, p) - p[0]; S["yaw_rate_delay_1hz"] = -S["yaw_rate_phase_1hz"] / 360 * 1000;
            }
            return res;
        }

        /// <summary>Constant radius (steer against lateral acceleration): understeer, roll and sideslip gradients, the limit.</summary>
        public static void ConstantRadius(SimResult r)
        {
            var ay = r["ay"]; if (ay == null) return; var S = r.Scalars;
            double amax = ay.Where(Stats.Finite).Select(Math.Abs).DefaultIfEmpty(0).Max(); S["ay_max"] = amax;
            var a = ay.Select(Math.Abs).ToArray(); Func<double, bool> mid = v => v >= 0.1 * amax && v <= 0.7 * amax;
            double Sl(string ch) { var y = r[ch]; return y == null ? double.NaN : Slope(a, y.Select(Math.Abs).ToArray(), mid); }
            S["understeer_gradient"] = r["understeer_angle"] != null ? Slope(a, r["understeer_angle"], mid) : double.NaN;
            S["roll_gradient"] = Sl("roll"); S["sideslip_gradient"] = Sl("body_slip"); S["steer_gradient"] = Sl("steer");
            var u = r["speed"]; if (u != null) { int ib = Array.IndexOf(a, amax); if (ib >= 0 && ib < u.Length) S["speed_at_ay_max"] = u[ib] * 3.6; }
            var ll = r["lltd_front"]; if (ll != null) S["lltd_front_mean"] = Mean(a, ll, 0.3 * amax, 0.9 * amax);
        }

        /// <summary>Straight-line acceleration or braking.</summary>
        public static void Straight(SimResult r, bool braking)
        {
            var t = r["time"]; var u = r["speed"]; if (t == null || u == null) return; var S = r.Scalars;
            var d = r["distance"] ?? Integrate(t, u); var ax = r["ax"]; var pitch = r["pitch"];
            if (!braking)
            {
                double t0 = t[0], t75 = double.NaN;
                for (int i = 1; i < d.Length; i++) if (d[i] - d[0] >= 75) { t75 = t[i] - t0; break; }
                S["time_75m"] = t75;
                double t100 = double.NaN; for (int i = 0; i < u.Length; i++) if (u[i] * 3.6 >= 100) { t100 = t[i] - t0; break; }
                S["time_0_100"] = t100; S["speed_max"] = u.Max() * 3.6;
                if (ax != null) { S["ax_peak"] = ax.Max(); S["ax_mean"] = ax.Where(Stats.Finite).Average(); }
            }
            else
            {
                double v0 = u.Where(Stats.Finite).DefaultIfEmpty(0).Max(); int i0 = Array.IndexOf(u, v0); int i1 = u.Length - 1;
                for (int i = i0; i < u.Length; i++) if (u[i] < 0.5) { i1 = i; break; }
                S["speed_start"] = v0 * 3.6; S["stopping_distance"] = d[i1] - d[i0]; S["stopping_time"] = t[i1] - t[i0];
                if (S["stopping_distance"] > 0) S["decel_mean"] = v0 * v0 / (2 * S["stopping_distance"] * Geo.G);
                if (ax != null) S["decel_peak"] = -ax.Min();
            }
            if (pitch != null && ax != null) S["pitch_gradient"] = Slope(ax, pitch, v => Math.Abs(v) > 0.2);
        }
        static double[] Integrate(double[] t, double[] u) { var d = new double[t.Length]; for (int i = 1; i < t.Length; i++) d[i] = d[i - 1] + 0.5 * (u[i] + u[i - 1]) * (t[i] - t[i - 1]); return d; }

        /// <summary>Lap summary.</summary>
        public static void Lap(SimResult r, double lapTime)
        {
            var S = r.Scalars; var t = r["time"]; var u = r["speed"]; if (u == null) return;
            if (Stats.Finite(lapTime)) S["lap_time"] = lapTime;
            S["speed_max"] = u.Where(Stats.Finite).Max() * 3.6; S["speed_min"] = u.Where(Stats.Finite).Min() * 3.6;
            if (t != null && Stats.Finite(lapTime) && lapTime > 0) { var d = r["distance"]; if (d != null) S["speed_mean"] = (d.Where(Stats.Finite).Max() - d.Where(Stats.Finite).Min()) / lapTime * 3.6; }
            var ay = r["ay"]; if (ay != null) S["ay_max"] = ay.Where(Stats.Finite).Select(Math.Abs).Max();
            var ax = r["ax"]; if (ax != null) { S["ax_max"] = ax.Where(Stats.Finite).Max(); S["decel_max"] = -ax.Where(Stats.Finite).Min(); }
            var th = r["throttle"]; var br = r["brake"];
            if (th != null) S["full_throttle_share"] = 100.0 * th.Count(v => v > 0.95) / th.Length;
            if (br != null) S["braking_share"] = 100.0 * br.Count(v => v > 0.05) / br.Length;
            var e = r["energy"]; if (e != null) S["energy_used"] = e.Where(Stats.Finite).Max() - e.Where(Stats.Finite).Min();
        }

        /// <summary>Ride and kerb runs: wheel load spread (dynamic load coefficient), lift, travel, and the peak link loads.</summary>
        public static void Ride(SimResult r)
        {
            var S = r.Scalars; string[] c = { "FL", "FR", "RL", "RR" };
            foreach (var k in c)
            {
                var fz = r["Fz_" + k]; if (fz == null) continue; var f = fz.Where(Stats.Finite).ToArray(); if (f.Length == 0) continue;
                double m = f.Average(), sd = Math.Sqrt(f.Select(v => (v - m) * (v - m)).Average());
                S["dlc_" + k] = m > 1 ? sd / m : double.NaN; S["fz_max_" + k] = f.Max(); S["fz_min_" + k] = f.Min();
                var t = r["time"]; if (t != null && t.Length == fz.Length) { double lift = 0; for (int i = 1; i < t.Length; i++) if (fz[i] < 10) lift += t[i] - t[i - 1]; S["lift_time_" + k] = lift; }
                var tr = r["travel_" + k]; if (tr != null) { S["travel_max_" + k] = tr.Where(Stats.Finite).Max(); S["travel_min_" + k] = tr.Where(Stats.Finite).Min(); }
            }
            foreach (var name in r.Names.Where(n => n.StartsWith("load_")).ToList())
            {
                var v = r[name].Where(Stats.Finite).ToArray(); if (v.Length == 0) continue;
                S["peak_" + name] = v.OrderByDescending(Math.Abs).First();
            }
        }

        public static readonly Dictionary<string, (string label, string unit, string fmt)> Info = new Dictionary<string, (string, string, string)>
        {
            { "steer_ss", ("Steady road-wheel steer", "deg", "F2") }, { "yaw_rate_ss", ("Steady yaw rate", "deg/s", "F2") }, { "ay_ss", ("Steady lateral acceleration", "g", "F3") },
            { "yaw_rate_gain", ("Yaw rate gain", "(deg/s)/deg", "F3") }, { "ay_gain", ("Lateral acceleration gain", "g/deg", "F4") }, { "ay_gain_per_100deg_sw", ("Lateral acceleration per 100 deg steering wheel", "g", "F3") },
            { "yaw_rate_response_time", ("Yaw rate response time (90 %)", "s", "F3") }, { "yaw_rate_peak_time", ("Yaw rate peak response time", "s", "F3") }, { "yaw_rate_overshoot", ("Yaw rate overshoot", "%", "F1") },
            { "ay_response_time", ("Lateral acceleration response time (90 %)", "s", "F3") }, { "ay_peak_time", ("Lateral acceleration peak time", "s", "F3") }, { "ay_overshoot", ("Lateral acceleration overshoot", "%", "F1") },
            { "roll_gradient", ("Roll gradient", "deg/g", "F2") }, { "sideslip_gradient", ("Sideslip gradient", "deg/g", "F2") }, { "understeer_gradient", ("Understeer gradient", "deg/g", "F2") },
            { "steer_gradient", ("Road-wheel steer gradient", "deg/g", "F2") },
            { "yaw_rate_peak", ("Peak yaw rate", "deg/s", "F1") }, { "yaw_rate_ratio_1s", ("Yaw rate ratio 1.00 s after steer (limit 35 %)", "%", "F1") }, { "yaw_rate_ratio_1_75s", ("Yaw rate ratio 1.75 s after steer (limit 20 %)", "%", "F1") },
            { "lateral_displacement_1_07s", ("Lateral displacement 1.07 s after start", "m", "F2") }, { "ay_peak", ("Peak lateral acceleration", "g", "F2") },
            { "yaw_rate_gain_low", ("Yaw rate gain, low frequency", "(deg/s)/deg", "F3") }, { "yaw_rate_peak_gain_ratio", ("Yaw rate peak gain ratio", "-", "F2") }, { "yaw_rate_peak_frequency", ("Yaw rate peak at", "Hz", "F2") },
            { "yaw_rate_bandwidth", ("Yaw rate bandwidth (-3 dB)", "Hz", "F2") }, { "yaw_rate_45deg_phase_frequency", ("Frequency at 45 deg yaw phase lag", "Hz", "F2") },
            { "yaw_rate_phase_1hz", ("Yaw rate phase at 1 Hz", "deg", "F1") }, { "yaw_rate_delay_1hz", ("Yaw rate delay at 1 Hz", "ms", "F0") },
            { "ay_max", ("Maximum lateral acceleration", "g", "F3") }, { "speed_at_ay_max", ("Speed at the maximum", "km/h", "F1") }, { "lltd_front_mean", ("Front lateral load transfer distribution", "-", "F3") },
            { "time_75m", ("Time over 75 m", "s", "F3") }, { "time_0_100", ("0-100 km/h", "s", "F2") }, { "speed_max", ("Maximum speed", "km/h", "F1") }, { "speed_min", ("Minimum speed", "km/h", "F1") }, { "speed_mean", ("Average speed", "km/h", "F1") },
            { "ax_peak", ("Peak acceleration", "g", "F3") }, { "ax_mean", ("Mean acceleration", "g", "F3") }, { "pitch_gradient", ("Pitch gradient", "deg/g", "F2") },
            { "speed_start", ("Braking from", "km/h", "F1") }, { "stopping_distance", ("Stopping distance", "m", "F2") }, { "stopping_time", ("Stopping time", "s", "F2") },
            { "decel_mean", ("Mean deceleration", "g", "F3") }, { "decel_peak", ("Peak deceleration", "g", "F3") },
            { "lap_time", ("Lap time", "s", "F3") }, { "cones_struck", ("Cones struck (down or out)", "", "F0") }, { "cone_penalty", ("Cone penalty (2 s per cone)", "s", "F0") }, { "lap_time_penalised", ("Lap time with cone penalties", "s", "F3") }, { "ax_max", ("Maximum acceleration", "g", "F3") }, { "decel_max", ("Maximum braking", "g", "F3") },
            { "full_throttle_share", ("Time at full throttle", "%", "F1") }, { "braking_share", ("Time braking", "%", "F1") }, { "energy_used", ("Energy used", "kWh", "F3") },
        };
    }
}
