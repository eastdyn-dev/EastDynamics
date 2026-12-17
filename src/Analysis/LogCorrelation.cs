// EastDynamics - correlation against logged data (MoTeC .ld / CSV).
//
//   * channel mapping: logger names (with unit handling) -> the simulation's channel names, auto-detected from the usual
//     MoTeC / AiM / Bosch names and editable;
//   * laps: split by a lap-number channel or by GPS (returns to the start point), or a time window;
//   * track: built from the logged GPS trace (the line the driver actually drove);
//   * comparison by distance: RMS error, bias and correlation per channel, and the time slip (cumulative time gained /
//     lost along the lap);
//   * fit: grip scale, aero ClA / CdA scale and power scale solved (Nelder-Mead) so the simulated speed trace follows
//     the logged one over the lap (the quasi-steady plan on the logged line, then a transient check lap).
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Threading;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.IO;
using EastLap.Model;

namespace EastLap.Analysis
{
    public sealed class ChannelMap
    {
        /// <summary>Simulation channel -> logger channel name ("" = not mapped).</summary>
        public Dictionary<string, string> Map = new Dictionary<string, string>();
        /// <summary>Scale applied to the logged values after the unit conversion (e.g. -1 for a sign flip, a damper motion ratio).</summary>
        public Dictionary<string, double> Scale = new Dictionary<string, double>();

        /// <summary>Candidate logger names for each simulation channel, most specific first (case-insensitive, then "contains").</summary>
        public static readonly Dictionary<string, string[]> Candidates = new Dictionary<string, string[]>
        {
            { "speed_kmh", new[] { "Ground Speed", "Corr Speed", "Vehicle Speed", "Speed", "GPS Speed", "Drive Speed", "Wheel Speed Avg" } },
            { "ay", new[] { "G Force Lat", "Accel Lat", "Lateral Accel", "Lat Accel", "LatAcc", "Acc Lat", "G Lat", "IMU Acc Y" } },
            { "ax", new[] { "G Force Long", "Accel Long", "Longitudinal Accel", "Long Accel", "LongAcc", "Acc Long", "G Long", "IMU Acc X" } },
            { "yaw_rate", new[] { "Gyro Yaw Velocity", "Yaw Rate", "Yaw Velocity", "Gyro Z", "IMU Yaw Rate", "Rate Yaw" } },
            { "steer_wheel", new[] { "Steered Angle", "Steering Angle", "Steering Wheel Angle", "Steer Angle", "SWA" } },
            { "throttle_pos", new[] { "Throttle Pos", "Throttle Position", "Pedal Pos", "APPS", "Accel Pedal" } },
            { "brake_pressure", new[] { "Brake Pres Front", "Brake Pressure Front", "Brake Pressure", "Brake Pres", "BPF" } },
            { "damper_FL", new[] { "Damper Pos FL", "Damper FL", "Susp Pos FL", "Shock FL", "Suspension FL" } },
            { "damper_FR", new[] { "Damper Pos FR", "Damper FR", "Susp Pos FR", "Shock FR", "Suspension FR" } },
            { "damper_RL", new[] { "Damper Pos RL", "Damper RL", "Susp Pos RL", "Shock RL", "Suspension RL" } },
            { "damper_RR", new[] { "Damper Pos RR", "Damper RR", "Susp Pos RR", "Shock RR", "Suspension RR" } },
            { "distance", new[] { "Lap Distance", "Distance", "Odometer", "Dist" } },
            { "lap", new[] { "Lap Number", "Lap Count", "Lap", "Laps" } },
            { "lat", new[] { "GPS Latitude", "Latitude", "GPS Lat", "Lat" } },
            { "lon", new[] { "GPS Longitude", "Longitude", "GPS Long", "GPS Lon", "Lon", "Long" } },
            { "power_elec", new[] { "Inverter Power", "DC Power", "Battery Power", "Pack Power", "Motor Power" } },
            { "motor_rpm", new[] { "Motor Speed", "Motor RPM", "Engine RPM", "RPM" } },
        };

        public static ChannelMap Detect(MotecLog log)
        {
            var m = new ChannelMap();
            foreach (var kv in Candidates)
            {
                LogChannel hit = null;
                foreach (var c in kv.Value) { hit = log.Channels.FirstOrDefault(ch => string.Equals(ch.Name, c, StringComparison.OrdinalIgnoreCase)); if (hit != null) break; }
                if (hit == null)
                    foreach (var c in kv.Value)
                    {
                        hit = log.Channels.FirstOrDefault(ch => ch.Name.IndexOf(c, StringComparison.OrdinalIgnoreCase) >= 0 && !(kv.Key == "lon" && ch.Name.IndexOf("Accel", StringComparison.OrdinalIgnoreCase) >= 0));
                        if (hit != null) break;
                    }
                m.Map[kv.Key] = hit?.Name ?? "";
            }
            return m;
        }

        public string Describe() => string.Join(", ", Map.Where(kv => !string.IsNullOrEmpty(kv.Value)).Select(kv => $"{kv.Key} <- {kv.Value}"));
    }

    public sealed class LoggedLap { public int Number; public double T0, T1; public double Time => T1 - T0; public bool Complete = true; public override string ToString() => $"Lap {Number}: {Time:F3} s{(Complete ? "" : " (partial)")}"; }

    public sealed class CompareRow
    {
        public string Channel = "", Unit = ""; public double Rms = double.NaN, Bias = double.NaN, R = double.NaN, SimMean = double.NaN, LogMean = double.NaN; public int N;
    }

    public sealed class LogCompare
    {
        public List<CompareRow> Rows = new List<CompareRow>();
        /// <summary>Distance grid (m, the simulation's) and the time slip there: simulation time minus logged time (s, + = simulation slower).</summary>
        public double[] S, TimeSlip; public double SimLapTime = double.NaN, LogLapTime = double.NaN, DistanceScale = 1;
        public SimResult AsRun(string name)
        {
            var r = new SimResult { Name = name }; r.Ch["distance"] = S; r.Ch["time_slip"] = TimeSlip; r.Units["distance"] = "m"; r.Units["time_slip"] = "s";
            r.Ch["time"] = S.Select((_, i) => (double)i).ToArray(); r.Units["time"] = "-";
            return r;
        }
    }

    public sealed class LogFitResult
    {
        public double GripScale = double.NaN, ClAScale = double.NaN, CdAScale = double.NaN, PowerScale = double.NaN;
        public double RmsBefore = double.NaN, RmsAfter = double.NaN, LapBefore = double.NaN, LapAfter = double.NaN, LogLap = double.NaN, TransientLap = double.NaN;
        public int Evaluations; public List<string> Notes = new List<string>();
        public Vehicle Fitted; public SimSettings FittedSim;
        /// <summary>The path match of the last pass (FitMatched).</summary>
        public PathMatch Match;
        /// <summary>Speed RMS rise (m/s) for a 5 % change of each fitted scale from the fitted car (FitMatched with aero or power).</summary>
        public Dictionary<string, double> Sensitivity = new Dictionary<string, double>();
    }

    /// <summary>The logged path, the line the 15-DOF driver is given so it drives that path, and the lap on it.</summary>
    public sealed class PathMatch
    {
        public Track Logged, Target; public LapResult Lap; public double[] Shift;
        /// <summary>RMS offset of the driven path from the logged one per matching lap (m); MaxOffset of the last lap.</summary>
        public List<double> Rms = new List<double>(); public double MaxOffset = double.NaN;
        public double FinalRms => Rms.Count > 0 ? Rms[Rms.Count - 1] : double.NaN;
    }

    public static class LogCorrelation
    {
        static double ToSi(string target, string unit, double v)
        {
            var u = (unit ?? "").Trim().ToLowerInvariant();
            switch (target)
            {
                case "speed_kmh": return u == "m/s" ? v * 3.6 : u == "mph" ? v * 1.609344 : u == "ft/s" ? v * 1.09728 : v;
                case "ay": case "ax": return u == "m/s/s" || u == "m/s^2" || u == "m/s2" || u == "m/s²" ? v / Geo.G : v;
                case "yaw_rate": return u == "rad/s" ? v * Geo.Rad : v;
                case "steer_wheel": return u == "rad" ? v * Geo.Rad : v;
                case "distance": return u == "km" ? v * 1000 : u == "mi" ? v * 1609.344 : u == "ft" ? v * 0.3048 : v;
                case "damper_FL": case "damper_FR": case "damper_RL": case "damper_RR": return u == "m" ? v * 1000 : u == "in" ? v * 25.4 : v;
                case "brake_pressure": return u == "kpa" ? v / 100 : u == "psi" ? v * 0.0689476 : u == "mpa" ? v * 10 : v;
                case "power_elec": return u == "w" ? v / 1000 : v;
                default: return v;
            }
        }

        /// <summary>The mapped channels resampled at hz over [t0, t1] (log time), with distance (integrated speed unless mapped) and x, y from GPS.</summary>
        public static SimResult ToRun(MotecLog log, ChannelMap map, double hz = 50, double t0 = 0, double t1 = double.MaxValue, string name = null)
        {
            t1 = Math.Min(t1, log.Duration); int n = Math.Max(2, (int)Math.Floor((t1 - t0) * hz) + 1);
            var t = new double[n]; for (int i = 0; i < n; i++) t[i] = t0 + i / hz;
            var r = new SimResult { Name = name ?? (log.Source + $" {t0:F1}-{t1:F1} s") };
            r.Ch["time"] = t.Select(x => x - t0).ToArray(); r.Units["time"] = "s";
            foreach (var kv in map.Map)
            {
                if (string.IsNullOrEmpty(kv.Value)) continue; var ch = log[kv.Value]; if (ch == null || ch.Data.Length < 2) continue;
                double sc = map.Scale.TryGetValue(kv.Key, out var s) ? s : 1;
                var y = new double[n];
                for (int i = 0; i < n; i++) y[i] = sc * ToSi(kv.Key, ch.Unit, Sample(ch, t[i]));
                r.Ch[kv.Key] = y; r.Units[kv.Key] = Unit(kv.Key);
            }
            if (r["speed_kmh"] != null)
            {
                r.Ch["speed"] = r["speed_kmh"].Select(v => v / 3.6).ToArray(); r.Units["speed"] = "m/s";
                if (r["distance"] == null || r["distance"].Max() - r["distance"].Min() < 1)
                {
                    var d = new double[n]; for (int i = 1; i < n; i++) d[i] = d[i - 1] + 0.5 * (r["speed"][i] + r["speed"][i - 1]) / hz;
                    r.Ch["distance"] = d; r.Units["distance"] = "m";
                }
                else { var d0 = r["distance"][0]; r.Ch["distance"] = r["distance"].Select(v => v - d0).ToArray(); }
            }
            if (r["lat"] != null && r["lon"] != null)
            {
                double la0 = r["lat"][0], lo0 = r["lon"][0], R = 6371000, c = Math.Cos(la0 * Geo.Deg);
                r.Ch["x"] = r["lon"].Select(v => R * c * (v - lo0) * Geo.Deg).ToArray(); r.Ch["y"] = r["lat"].Select(v => R * (v - la0) * Geo.Deg).ToArray(); r.Units["x"] = r.Units["y"] = "m";
            }
            r.Notes.Add("Logged data: " + log.Source + (string.IsNullOrEmpty(log.Venue) ? "" : ", " + log.Venue) + (string.IsNullOrEmpty(log.Driver) ? "" : ", " + log.Driver));
            return r;
        }

        static string Unit(string k) => k == "speed_kmh" ? "km/h" : k == "ay" || k == "ax" ? "g" : k == "yaw_rate" ? "deg/s" : k == "steer_wheel" ? "deg" : k.StartsWith("damper_") ? "mm" : k == "distance" ? "m" : k == "brake_pressure" ? "bar" : k == "throttle_pos" ? "%" : k == "power_elec" ? "kW" : k == "motor_rpm" ? "rpm" : "";

        static double Sample(LogChannel ch, double t)
        {
            if (ch.Time == null)
            {
                double f = t * ch.Freq; int i = (int)Math.Floor(f); if (i < 0) return ch.Data[0]; if (i >= ch.Data.Length - 1) return ch.Data[ch.Data.Length - 1];
                return ch.Data[i] + (ch.Data[i + 1] - ch.Data[i]) * (f - i);
            }
            return Interp.Lin(t, ch.Time, ch.Data);
        }

        /// <summary>Laps from a lap-number channel, else from GPS returns to the start (beacon radius r), else the whole log.</summary>
        public static List<LoggedLap> SplitLaps(MotecLog log, ChannelMap map, double beaconRadius = 15, double minLap = 20)
        {
            var laps = new List<LoggedLap>();
            var lapCh = !string.IsNullOrEmpty(map.Map.TryGetValue("lap", out var ln) ? ln : "") ? log[ln] : null;
            if (lapCh != null && lapCh.Data.Length > 2)
            {
                double prev = lapCh.Data[0], tStart = 0; int num = (int)prev;
                for (int i = 1; i < lapCh.Data.Length; i++)
                    if (Math.Round(lapCh.Data[i]) != Math.Round(prev)) { double t = lapCh.T(i); laps.Add(new LoggedLap { Number = num, T0 = tStart, T1 = t, Complete = laps.Count > 0 }); tStart = t; prev = lapCh.Data[i]; num = (int)Math.Round(prev); }
                laps.Add(new LoggedLap { Number = num, T0 = tStart, T1 = lapCh.Duration, Complete = false });
                return laps.Where(l => l.Time > 1).ToList();
            }
            var run = ToRun(log, map, 20);
            if (run["x"] != null)
            {
                var x = run["x"]; var y = run["y"]; var t = run["time"];
                // start/finish: the first point once the car is moving
                int s0 = 0; var v = run["speed"]; if (v != null) while (s0 < v.Length - 1 && v[s0] < 3) s0++;
                double xs = x[s0], ys = y[s0], tPrev = t[s0]; bool away = false; int num = 1;
                for (int i = s0 + 1; i < x.Length; i++)
                {
                    double d = Math.Sqrt((x[i] - xs) * (x[i] - xs) + (y[i] - ys) * (y[i] - ys));
                    if (d > 3 * beaconRadius) away = true;
                    if (away && d < beaconRadius && t[i] - tPrev > minLap)
                    {
                        // refine: closest approach within the beacon
                        int k = i; double best = d;
                        while (k + 1 < x.Length) { double d2 = Math.Sqrt((x[k + 1] - xs) * (x[k + 1] - xs) + (y[k + 1] - ys) * (y[k + 1] - ys)); if (d2 > best) break; best = d2; k++; }
                        laps.Add(new LoggedLap { Number = num++, T0 = tPrev, T1 = t[k] }); tPrev = t[k]; away = false; i = k;
                    }
                }
                if (laps.Count > 0) return laps;
            }
            laps.Add(new LoggedLap { Number = 1, T0 = 0, T1 = log.Duration, Complete = false });
            return laps;
        }

        /// <summary>The line the driver drove over a lap, dead-reckoned from the speed and the course (velocity direction) rate.
        /// The course rate is the lateral acceleration over the speed (a_n / u: the path's own curvature, through the body slip
        /// changes at corner entry and exit) above 6 m/s, blending to the yaw rate below 3 m/s (and the yaw rate alone when no lateral
        /// acceleration is logged). Scaled so the lap turns exactly once (gyro / accelerometer scale and roll-gravity bias), the
        /// closure error spread along the lap: curvature stays sharp, unlike a smoothed GPS trace. Falls back to GPS.</summary>
        public static Track LineFromLog(SimResult lapRun, double width = 3.5, string name = "Logged line")
        {
            var r = lapRun["yaw_rate"]; var v = lapRun["speed"]; var t = lapRun["time"]; var ay = lapRun["ay"];
            if (v == null || t == null || t.Length < 50 || (r == null && ay == null)) return TrackFromGps(lapRun, width, name);
            int n = t.Length; var psi = new double[n];
            for (int i = 1; i < n; i++)
            {
                double dt = t[i] - t[i - 1], vm = 0.5 * (v[i] + v[i - 1]);
                double yaw = r != null ? 0.5 * (r[i] + r[i - 1]) * Geo.Deg : 0, rate = yaw;
                if (ay != null && !double.IsNaN(ay[i]) && !double.IsNaN(ay[i - 1]))
                {
                    double w = r == null ? 1 : Math.Max(0, Math.Min(1, (vm - 3) / 3)), an = 0.5 * (ay[i] + ay[i - 1]) * Geo.G;
                    rate = w * an / Math.Max(0.5, vm) + (1 - w) * yaw;
                }
                psi[i] = psi[i - 1] + rate * dt;
            }
            double turns = Math.Round(psi[n - 1] / (2 * Math.PI)); if (turns == 0) turns = Math.Sign(psi[n - 1]);
            double k = Math.Abs(psi[n - 1]) > 1 ? 2 * Math.PI * turns / psi[n - 1] : 1;  // sensor scale / bias from the loop
            var x = new double[n]; var y = new double[n]; var d = new double[n];
            for (int i = 1; i < n; i++)
            {
                double dt = t[i] - t[i - 1], vm = 0.5 * (v[i] + v[i - 1]), pm = 0.5 * (psi[i] + psi[i - 1]) * k;
                x[i] = x[i - 1] + vm * Math.Cos(pm) * dt; y[i] = y[i - 1] + vm * Math.Sin(pm) * dt; d[i] = d[i - 1] + vm * dt;
            }
            double ex = x[n - 1] - x[0], ey = y[n - 1] - y[0], L = Math.Max(1, d[n - 1]);
            for (int i = 0; i < n; i++) { x[i] -= ex * d[i] / L; y[i] -= ey * d[i] / L; }
            var xs = new List<double> { x[0] }; var ys = new List<double> { y[0] };
            for (int i = 1; i < n - 1; i++) if (Math.Sqrt(Math.Pow(x[i] - xs.Last(), 2) + Math.Pow(y[i] - ys.Last(), 2)) > 0.25) { xs.Add(x[i]); ys.Add(y[i]); }
            var tr = Track.FromPoints(xs.ToArray(), ys.ToArray(), xs.Select(_ => width).ToArray(), true, 1.0, name, 2);
            return tr;
        }

        /// <summary>Lateral offset (m, + left) of a run's x, y from a line, binned per line point and smoothed over about 7 m; RMS and max.</summary>
        public static double[] PathOffsets(Track line, SimResult run, out double rms, out double max)
        {
            var x = run["x"]; var y = run["y"]; int N = line.N; var sum = new double[N]; var cnt = new double[N];
            rms = double.NaN; max = double.NaN; if (x == null || y == null || x.Length == 0) return new double[N];
            double sg = 0, se = 0; int ne = 0; max = 0;
            for (int i = 0; i < x.Length; i++)
            {
                line.Project(x[i], y[i], sg, i == 0 ? line.Length / 2 + 1 : 15, out double s, out double nn); sg = s;
                int kk = (int)Math.Round(s / line.Length * N) % N; sum[kk] += nn; cnt[kk]++; se += nn * nn; ne++; max = Math.Max(max, Math.Abs(nn));
            }
            rms = Math.Sqrt(se / Math.Max(1, ne));
            var e = new double[N]; for (int kk = 0; kk < N; kk++) e[kk] = cnt[kk] > 0 ? sum[kk] / cnt[kk] : double.NaN;
            for (int kk = 0; kk < N; kk++)
                if (double.IsNaN(e[kk]))
                {
                    int a = 1, b = 1; while (a < N && double.IsNaN(e[((kk - a) % N + N) % N])) a++; while (b < N && double.IsNaN(e[(kk + b) % N])) b++;
                    double ea = e[((kk - a) % N + N) % N], eb = e[(kk + b) % N]; e[kk] = double.IsNaN(ea) ? 0 : double.IsNaN(eb) ? ea : (ea * b + eb * a) / (a + b);
                }
            var o = new double[N]; const int h = 3;
            for (int kk = 0; kk < N; kk++) { double z = 0; for (int j = -h; j <= h; j++) z += e[((kk + j) % N + N) % N]; o[kk] = z / (2 * h + 1); }
            return o;
        }

        static Track ShiftLine(Track l, double[] sh, string name)
        {
            var xs = new double[l.N]; var ys = new double[l.N];
            for (int i = 0; i < l.N; i++) { xs[i] = l.X[i] - sh[i] * Math.Sin(l.Psi[i]); ys[i] = l.Y[i] + sh[i] * Math.Cos(l.Psi[i]); }
            return Track.FromPoints(xs, ys, l.W.ToArray(), l.Closed, 1.0, name, 1);
        }

        /// <summary>The line to give the 15-DOF path-following driver so the path it actually drives is the logged one. A preview
        /// driver cuts inside the line it is given (about 0.25 m RMS here), and corner speed goes with the radius it drives, so
        /// handing it the logged path itself makes the car several per cent quicker than the car that made the log. The target is
        /// moved by the driven offset, lap after lap, until the driven path is within a few centimetres of the logged one.</summary>
        public static PathMatch MatchPath(VehicleModel m, SimSettings s, Track logged, int iterations = 3, Action<string, double> progress = null, CancellationToken ct = default(CancellationToken), double[] startShift = null)
        {
            var res = new PathMatch { Logged = logged, Target = logged };
            var env = EnvelopeBuilder.Build(m, s, null, ct); var shift = new double[logged.N];
            if (startShift != null && startShift.Length == logged.N) { shift = (double[])startShift.Clone(); res.Target = ShiftLine(logged, shift, logged.Name + " (driver target)"); res.Shift = (double[])shift.Clone(); }
            for (int it = 0; it <= iterations; it++)
            {
                ct.ThrowIfCancellationRequested();
                progress?.Invoke($"matching the logged path, lap {it + 1} of {iterations + 1}", (double)it / (iterations + 1));
                var lap = LapSim.Run(m, res.Target, s, new LapOptions { Name = "on the logged path", PlanLine = false, Controller = false, Envelope = env }, null, ct);
                if (lap.Transient == null) break;
                var e = PathOffsets(logged, lap.Transient, out double rms, out double max);
                res.Lap = lap; res.Rms.Add(rms); res.MaxOffset = max;
                if (it == iterations || rms < 0.03) break;
                for (int k = 0; k < logged.N; k++) shift[k] -= e[k];
                res.Target = ShiftLine(logged, shift, logged.Name + " (driver target)");
                res.Shift = (double[])shift.Clone();
            }
            return res;
        }

        /// <summary>The line from the GPS trace of a lap (a closed track, smoothed against GPS noise; curvature peaks are softened).</summary>
        public static Track TrackFromGps(SimResult lapRun, double width = 3.5, string name = "Logged line")
        {
            var x = lapRun["x"]; var y = lapRun["y"]; if (x == null || y == null) throw new InvalidOperationException("the log has no GPS latitude / longitude mapped");
            // keep points at least minSpacing apart (standing, GPS jitter would otherwise lengthen the line) and close the loop
            const double minSpacing = 2.0;
            var xs = new List<double> { x[0] }; var ys = new List<double> { y[0] };
            for (int i = 1; i < x.Length; i++) if (Math.Sqrt(Math.Pow(x[i] - xs.Last(), 2) + Math.Pow(y[i] - ys.Last(), 2)) > minSpacing) { xs.Add(x[i]); ys.Add(y[i]); }
            while (xs.Count > 3 && Math.Sqrt(Math.Pow(xs.Last() - xs[0], 2) + Math.Pow(ys.Last() - ys[0], 2)) < minSpacing) { xs.RemoveAt(xs.Count - 1); ys.RemoveAt(ys.Count - 1); }
            return Track.FromPoints(xs.ToArray(), ys.ToArray(), xs.Select(_ => width).ToArray(), true, 1.0, name, 8);
        }

        /// <summary>Channel-by-channel comparison along the lap (the logged distance scaled to the simulated lap length).</summary>
        public static LogCompare Compare(SimResult sim, SimResult log, IEnumerable<string> channels = null, double ds = 1.0)
        {
            var res = new LogCompare();
            var sS = sim["distance"]; var sL = log["distance"]; var tS = sim["time"]; var tL = log["time"];
            if (sS == null || sL == null) throw new InvalidOperationException("both runs need a distance channel");
            double lenS = sS.Last() - sS[0], lenL = sL.Last() - sL[0]; if (lenS <= 0 || lenL <= 0) throw new InvalidOperationException("zero-length runs");
            res.DistanceScale = lenS / lenL;
            int n = (int)(lenS / ds); var grid = new double[n]; for (int i = 0; i < n; i++) grid[i] = sS[0] + i * ds;
            var sLs = sL.Select(v => (v - sL[0]) * res.DistanceScale + sS[0]).ToArray();
            double[] On(double[] s, double[] y) => Mono(s, y, grid);
            var timeS = On(sS, tS); var timeL = On(sLs, tL);
            res.S = grid; res.TimeSlip = new double[n]; for (int i = 0; i < n; i++) res.TimeSlip[i] = (timeS[i] - timeS[0]) - (timeL[i] - timeL[0]);
            res.SimLapTime = tS.Last() - tS[0]; res.LogLapTime = tL.Last() - tL[0];
            var keys = channels ?? new[] { "speed_kmh", "ay", "ax", "yaw_rate", "steer_wheel", "throttle_pos" };
            foreach (var k in keys)
            {
                var a = sim[k]; var b = log[k]; if (a == null || b == null) continue;
                var ya = On(sS, a); var yb = On(sLs, b);
                double se = 0, sb = 0, ma = 0, mb = 0; int m = 0;
                for (int i = 0; i < n; i++) { if (double.IsNaN(ya[i]) || double.IsNaN(yb[i])) continue; ma += ya[i]; mb += yb[i]; m++; }
                if (m < 3) continue; ma /= m; mb /= m;
                double sab = 0, saa = 0, sbb = 0;
                for (int i = 0; i < n; i++) { if (double.IsNaN(ya[i]) || double.IsNaN(yb[i])) continue; double d = ya[i] - yb[i]; se += d * d; sb += d; sab += (ya[i] - ma) * (yb[i] - mb); saa += (ya[i] - ma) * (ya[i] - ma); sbb += (yb[i] - mb) * (yb[i] - mb); }
                res.Rows.Add(new CompareRow { Channel = k, Unit = sim.Units.TryGetValue(k, out var u) ? u : "", Rms = Math.Sqrt(se / m), Bias = sb / m, R = sab / Math.Sqrt(Math.Max(1e-30, saa * sbb)), SimMean = ma, LogMean = mb, N = m });
            }
            return res;
        }

        // interpolation on a distance axis that may not be strictly increasing (standing, GPS noise): made monotonic first
        static double[] Mono(double[] s, double[] y, double[] grid)
        {
            var xs = new List<double>(); var ys = new List<double>(); double last = double.NegativeInfinity;
            for (int i = 0; i < Math.Min(s.Length, y.Length); i++) if (s[i] > last + 1e-6) { xs.Add(s[i]); ys.Add(y[i]); last = s[i]; }
            var X = xs.ToArray(); var Y = ys.ToArray(); return grid.Select(g => Interp.Lin(g, X, Y)).ToArray();
        }

        /// <summary>Solves the grip scale (and optionally the ClA, CdA and power scales) so the simulated lap on the logged line follows
        /// the logged speed (RMS over distance). transient: each evaluation is a 15-DOF lap with the path-following driver on the
        /// line (like for like with a driven lap); otherwise the quasi-steady speed limit on the line (faster, biased high).</summary>
        public static LogFitResult Fit(Vehicle v, SimSettings s, Track line, SimResult logLap, bool fitAero = true, bool fitPower = true, bool transient = true,
                                       Action<string, double> progress = null, CancellationToken ct = default(CancellationToken), double span = 0.4,
                                       Vehicle prior = null, SimSettings priorSim = null, double priorWeight = 1.0)
        {
            // a weak pull toward the prior car (by default the car given): priorWeight (m/s) x the squared log of each scale's ratio
            // to it. A scale the log hardly constrains (ClA against grip on a slow course, power on a short lap) then stays put instead
            // of wandering along a flat direction of the speed RMS; for a scale the log does constrain the pull moves the answer by
            // about 0.1 % or less.
            prior = prior ?? v; priorSim = priorSim ?? s;
            double P(SimSettings q) => q?.Cond != null && q.Cond.Enabled ? q.Cond.PowerScalePct : 100;
            double[] r0 = { v.Tyres.GripScale / prior.Tyres.GripScale, v.Aero.ClAScale / prior.Aero.ClAScale, v.Aero.CdAScale / prior.Aero.CdAScale, P(s) / P(priorSim) };
            var res = new LogFitResult(); res.LogLap = logLap["time"].Last() - logLap["time"][0];
            var logS = logLap["distance"]; var logV = logLap["speed"]; double scale = line.Length / Math.Max(1, logS.Last() - logS[0]);
            var sL = logS.Select(x => (x - logS[0]) * scale).ToArray();
            int evals = 0, dimTot = 1 + (fitAero ? 2 : 0) + (fitPower ? 1 : 0), budget = dimTot == 1 ? (span > 0.2 ? 14 : 10) : (span > 0.2 ? 40 : 28);
            Func<double[], (Vehicle, SimSettings)> make = p =>
            {
                var vv = IO.Json.Clone(v); var ss = IO.Json.Clone(s);
                vv.Tyres.GripScale = v.Tyres.GripScale * p[0];
                if (fitAero) { vv.Aero.ClAScale = v.Aero.ClAScale * p[1]; vv.Aero.CdAScale = v.Aero.CdAScale * p[2]; }
                if (fitPower) { if (ss.Cond == null) ss.Cond = new Conditions(); ss.Cond.Enabled = true; ss.Cond.PowerScalePct = (s.Cond != null && s.Cond.Enabled ? s.Cond.PowerScalePct : 100) * p[3]; }
                return (vv, ss);
            };
            Func<double[], (double rms, double lap)> eval = p =>
            {
                var (vv, ss) = make(p); var r = SpeedRms(vv, ss, line, sL, logV, transient, ct);
                evals++; progress?.Invoke($"fit: lap {evals}", Math.Min(0.9, (double)evals / budget));
                return r;
            };
            var b = eval(new[] { 1.0, 1.0, 1.0, 1.0 }); res.RmsBefore = b.rms; res.LapBefore = b.lap;
            Func<double[], double[]> expand = q => { var p = new[] { 1.0, 1.0, 1.0, 1.0 }; int k = 0; p[0] = q[k++]; if (fitAero) { p[1] = q[k++]; p[2] = q[k++]; } if (fitPower) p[3] = q[k++]; return p; };
            double[] best;
            Func<double[], double> pen = p =>
            {
                double z = Math.Pow(Math.Log(p[0] * r0[0]), 2);
                if (fitAero) z += Math.Pow(Math.Log(p[1] * r0[1]), 2) + Math.Pow(Math.Log(p[2] * r0[2]), 2);
                if (fitPower) z += Math.Pow(Math.Log(p[3] * r0[3]), 2);
                return priorWeight * z;
            };
            if (dimTot == 1) { double g = Golden.Minimize(x => { var p = new[] { x, 1, 1, 1 }; return eval(p).rms + pen(p); }, 1 - span, 1 + span, 2e-3, budget); best = new[] { g, 1.0, 1.0, 1.0 }; }
            else
            {
                var lo = Enumerable.Repeat(Math.Max(0.5, 1 - span), dimTot).ToArray(); var hi = Enumerable.Repeat(Math.Min(1.6, 1 + 1.5 * span), dimTot).ToArray();
                var opt = NelderMead.Minimize(q => { var p = expand(q); return eval(p).rms + pen(p); }, Enumerable.Repeat(1.0, dimTot).ToArray(), Enumerable.Repeat(Math.Min(0.08, 0.4 * span), dimTot).ToArray(), lo, hi, maxEval: budget, ftol: 1e-4, ct: ct);
                best = expand(opt.X);
            }
            var a = eval(best);
            res.GripScale = v.Tyres.GripScale * best[0]; res.ClAScale = v.Aero.ClAScale * best[1]; res.CdAScale = v.Aero.CdAScale * best[2]; res.PowerScale = 100 * best[3];
            res.RmsAfter = a.rms; res.LapAfter = a.lap; res.TransientLap = transient ? a.lap : double.NaN; res.Evaluations = evals;
            var (fv, fs) = make(best); res.Fitted = fv; res.FittedSim = fs;
            res.Notes.Add($"Speed RMS {res.RmsBefore:F2} -> {res.RmsAfter:F2} m/s over the lap ({evals} {(transient ? "15-DOF" : "quasi-steady")} laps on the logged line); lap {res.LapBefore:F2} -> {res.LapAfter:F2} s, logged {res.LogLap:F2} s.");
            res.Notes.Add($"Grip scale {v.Tyres.GripScale:F3} -> {res.GripScale:F3}" + (fitAero ? $", ClA x{best[1]:F3}, CdA x{best[2]:F3}" : "") + (fitPower ? $", power {res.PowerScale:F1} %" : "") + ".");
            progress?.Invoke("fit done", 1);
            return res;
        }

        /// <summary>RMS of the simulated speed minus the logged speed over distance (m/s; a lap that did not finish is penalised by the
        /// share it missed) and the lap time: a 15-DOF lap with the path-following driver on the line, or the quasi-steady limit.</summary>
        static (double rms, double lap) SpeedRms(Vehicle vv, SimSettings ss, Track line, double[] sL, double[] logV, bool transient, CancellationToken ct)
        {
            ct.ThrowIfCancellationRequested();
            var m = new VehicleModel(vv, VehicleTables.Build(vv), ss);
            double[] ps, pv; double lapT;
            if (transient)
            {
                var lap = LapSim.Run(m, line, ss, new LapOptions { Name = "fit", PlanLine = false, Controller = false }, null, ct);
                var tr = lap.Transient; if (tr == null || tr["distance"] == null) return (1e9, double.NaN);
                ps = tr["distance"]; pv = tr["speed"]; lapT = lap.TransientLapTime;
                double d0 = ps[0]; ps = ps.Select(x => x - d0).ToArray();
            }
            else
            {
                var env = EnvelopeBuilder.Build(m, ss, null, ct);
                ps = line.S; pv = QssProfile.Speed(line, env, 0); lapT = QssProfile.LapTime(line, pv);
            }
            var X = new List<double>(); var Y = new List<double>(); double last = double.NegativeInfinity;
            for (int i = 0; i < ps.Length; i++) if (ps[i] > last + 1e-6) { X.Add(ps[i]); Y.Add(pv[i]); last = ps[i]; }
            var xa = X.ToArray(); var ya = Y.ToArray();
            double se = 0; int n = 0;
            for (int i = 0; i < sL.Length; i += 2) { if (sL[i] > xa[xa.Length - 1]) break; double vs = Interp.Lin(sL[i], xa, ya); if (double.IsNaN(vs)) continue; double d = vs - logV[i]; se += d * d; n++; }
            double cover = n * 2.0 / Math.Max(1, sL.Length);
            return (n > 0 ? Math.Sqrt(se / n) / Math.Max(0.05, cover) : 1e9, lapT);
        }

        /// <summary>How much each fitted scale is pinned down by the log: the rise in speed RMS (m/s) when the scale is moved 5 % either
        /// way from the fitted car (mean of the two), on the same driver target. Small against the fit's own RMS = poorly determined.</summary>
        public static Dictionary<string, double> Sensitivity(Vehicle v, SimSettings s, Track line, SimResult logLap, bool fitAero, bool fitPower, double step = 0.05,
                                                             Action<string, double> progress = null, CancellationToken ct = default(CancellationToken))
        {
            var logS = logLap["distance"]; var logV = logLap["speed"]; double scale = line.Length / Math.Max(1, logS.Last() - logS[0]);
            var sL = logS.Select(x => (x - logS[0]) * scale).ToArray();
            double baseRms = SpeedRms(v, s, line, sL, logV, true, ct).rms;
            var keys = new List<string> { "grip" }; if (fitAero) { keys.Add("ClA"); keys.Add("CdA"); } if (fitPower) keys.Add("power");
            var res = new Dictionary<string, double>(); int k = 0;
            foreach (var key in keys)
            {
                double rise = 0;
                foreach (var f in new[] { 1 + step, 1 - step })
                {
                    progress?.Invoke($"sensitivity: {key} x{f:F2}", (double)k++ / (2 * keys.Count));
                    var vv = IO.Json.Clone(v); var ss = IO.Json.Clone(s);
                    if (key == "grip") vv.Tyres.GripScale *= f; else if (key == "ClA") vv.Aero.ClAScale *= f; else if (key == "CdA") vv.Aero.CdAScale *= f;
                    else { if (ss.Cond == null) ss.Cond = new Conditions(); double p0 = ss.Cond.Enabled ? ss.Cond.PowerScalePct : 100; ss.Cond.Enabled = true; ss.Cond.PowerScalePct = p0 * f; }
                    rise += 0.5 * (SpeedRms(vv, ss, line, sL, logV, true, ct).rms - baseRms);
                }
                res[key] = rise;
            }
            return res;
        }

        /// <summary>The fit with the driver's line re-matched to the logged path around each fitted car: the line a preview driver
        /// must be given to drive a path depends on the car and its speed, so a target matched for the starting car biases the fit
        /// toward it (about 5 % in grip when starting 8 % low). Outer passes (match the path, fit, repeat with a narrower range)
        /// until the scales settle; on the car's own log the grip comes back within about 1 % from 8 % low or 6 % high.</summary>
        public static LogFitResult FitMatched(Vehicle v, SimSettings s, Track logged, SimResult logLap, bool fitAero = true, bool fitPower = true, int maxOuter = 5,
                                              Action<string, double> progress = null, CancellationToken ct = default(CancellationToken))
        {
            Vehicle cur = v; SimSettings curS = s; LogFitResult first = null, last = null; int evals = 0; PathMatch pm = null;
            var notes = new List<string>();
            for (int o = 0; o < maxOuter; o++)
            {
                double f0 = (double)o / maxOuter, f1 = (double)(o + 1) / maxOuter;
                var m = new VehicleModel(cur, VehicleTables.Build(cur), curS);
                // the same matching for every pass (3 corrections from the logged path), so the passes converge to one definition of
                // "the target that makes this car drive the logged path" rather than drifting with an ever deeper match
                pm = MatchPath(m, curS, logged, 3, (msg, f) => progress?.Invoke($"pass {o + 1}: {msg}", f0 + 0.2 * (f1 - f0) * f), ct);
                var f = Fit(cur, curS, pm.Target, logLap, fitAero, fitPower, true, (msg, x) => progress?.Invoke($"pass {o + 1}: {msg}", f0 + (0.2 + 0.8 * x) * (f1 - f0)), ct, o == 0 ? 0.4 : 0.12, v, s);
                evals += f.Evaluations; if (first == null) first = f; last = f;
                double dg = f.GripScale / cur.Tyres.GripScale - 1, da = fitAero ? Math.Max(Math.Abs(f.ClAScale / cur.Aero.ClAScale - 1), Math.Abs(f.CdAScale / cur.Aero.CdAScale - 1)) : 0;
                double dp = fitPower ? Math.Abs(f.PowerScale / 100 - 1) : 0;
                notes.Add($"pass {o + 1}: path matched to {pm.FinalRms:F3} m RMS; grip scale {cur.Tyres.GripScale:F4} -> {f.GripScale:F4}" + (fitAero ? $", ClA scale {f.ClAScale:F4}, CdA scale {f.CdAScale:F4}" : "") + (fitPower ? $", power x{f.PowerScale / 100:F4}" : "") + $"; speed RMS {f.RmsAfter:F3} m/s");
                cur = f.Fitted; curS = f.FittedSim;
                if (Math.Abs(dg) < 0.0025 && da < 0.004 && dp < 0.004) break;
            }
            double p0 = s.Cond != null && s.Cond.Enabled ? s.Cond.PowerScalePct : 100, p1 = curS.Cond != null && curS.Cond.Enabled ? curS.Cond.PowerScalePct : 100;
            var res = new LogFitResult
            {
                GripScale = cur.Tyres.GripScale, ClAScale = cur.Aero.ClAScale, CdAScale = cur.Aero.CdAScale, PowerScale = 100 * p1 / p0,
                RmsBefore = first.RmsBefore, LapBefore = first.LapBefore, RmsAfter = last.RmsAfter, LapAfter = last.LapAfter, TransientLap = last.TransientLap, LogLap = last.LogLap,
                Evaluations = evals, Fitted = cur, FittedSim = curS, Match = pm,
            };
            res.Notes.Add($"Speed RMS {res.RmsBefore:F2} -> {res.RmsAfter:F2} m/s over the lap; lap {res.LapBefore:F2} -> {res.LapAfter:F2} s, logged {res.LogLap:F2} s ({evals} 15-DOF laps).");
            res.Notes.AddRange(notes);
            if (pm != null && (fitAero || fitPower))
            {
                res.Sensitivity = Sensitivity(cur, curS, pm.Target, logLap, fitAero, fitPower, 0.05, (msg, f) => progress?.Invoke(msg, 0.97 + 0.03 * f), ct);
                res.Notes.Add("Speed RMS rise for a 5 % change from the fitted car: " + string.Join(", ", res.Sensitivity.Select(kv => $"{kv.Key} {kv.Value:F3} m/s"))
                              + ". A rise well below about 0.02 m/s means the log hardly constrains that scale.");
            }
            if (res.RmsAfter > 0.97 * res.RmsBefore) res.Notes.Add("The speed RMS hardly changed: the log does not pin these scales down beyond the matching's own spread (about 1 % in lap time), so they stay near the car's values. Fit fewer scales, or a lap with more of what each scale changes (high-speed corners for ClA, long straights for power and CdA).");
            progress?.Invoke("fit done", 1);
            return res;
        }
    }
}
