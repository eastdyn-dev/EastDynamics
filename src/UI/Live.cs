// EastDynamics - a run as a stream of samples for the 3D animation: filled at once from a finished run, or row by row while
// the multibody engine computes.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Linq;
using System.Windows.Forms;
using EastLap.Dynamics;

namespace EastLap.UI
{
    /// <summary>One car's run as samples against race time (time since the car crossed the start line).</summary>
    public sealed class LiveRun
    {
        public static readonly string[] Keys = { "time", "x", "y", "heading", "speed", "ax", "ay", "steer", "throttle", "brake", "roll", "pitch", "distance", "steering_wheel", "rack",
                                                 "Fz_FL", "Fz_FR", "Fz_RL", "Fz_RR", "wheel_steer_FL", "wheel_steer_FR", "wheel_steer_RL", "wheel_steer_RR", "travel_FL", "travel_FR", "travel_RL", "travel_RR",
                                                 "heave", "wheel_speed_FL", "wheel_speed_FR", "wheel_speed_RL", "wheel_speed_RR", "Fx_FL", "Fx_FR", "Fx_RL", "Fx_RR", "Fy_FL", "Fy_FR", "Fy_RL", "Fy_RR",
                                                 "slip_angle_FL", "slip_angle_FR", "slip_angle_RL", "slip_angle_RR",
                                                 "camber_FL", "camber_FR", "camber_RL", "camber_RR" };
        public const int T = 0, X = 1, Y = 2, Head = 3, U = 4, Ax = 5, Ay = 6, Steer = 7, Thr = 8, Brk = 9, Roll = 10, Pitch = 11, Dist = 12, Sw = 13, Rack = 14, Fz = 15, Ws = 19, Trv = 23,
            Heave = 27, Wsp = 28, Fxw = 32, Fyw = 36, Sa = 40, Cam = 44;
        /// <summary>Computed columns after the channels: each wheel's spin angle (rad, rolling forward positive), the wheel speed integrated.</summary>
        public static readonly int Spin = Keys.Length;
        static readonly int NC = Keys.Length, NK = Keys.Length + 4;

        public string Name = ""; public Color Color = Color.White;
        public volatile bool Computing; public volatile float Progress; public string Status = "";
        /// <summary>Engine time when the car crossed the start line; race time = engine time - T0.</summary>
        public double T0 = double.NaN;
        /// <summary>Lap length (m), for spotting the start line in a distance that wraps; and the lap time when known.</summary>
        public double LapLength = double.NaN, LapTime = double.NaN, RackMmPerRev = double.NaN;
        public double[] StaticFz = { 700, 700, 800, 800 };
        /// <summary>Wheel radii (m) for the spin angle, set before the first row.</summary>
        public double[] Rw = { 0.2, 0.2, 0.2, 0.2 };
        readonly object gate = new object(); readonly List<double[]> rows = new List<double[]>(); int[] map;

        public int Count { get { lock (gate) return rows.Count; } }

        /// <summary>The run's channels; the start line is found from the distance channel (the first sample, or the wrap after a lead-in).</summary>
        public static LiveRun From(SimResult r, string name, Color c, double lapLength, double[] rw = null)
        {
            var lr = new LiveRun { Name = name, Color = c, LapLength = lapLength }; if (rw != null && rw.Length == 4) lr.Rw = (double[])rw.Clone();
            lr.SetNames(r.Names.ToArray()); var cols = lr.map.Select(j => j < 0 ? null : r[r.Names.ElementAt(j)]).ToArray();
            int n = r.Length;
            for (int i = 0; i < n; i++) { var row = new double[NK]; for (int k = 0; k < NK; k++) row[k] = k < NC && cols[k] != null && i < cols[k].Length ? cols[k][i] : double.NaN; lr.Add(row); }
            return lr;
        }

        public void SetNames(string[] names)
        {
            var m = new int[NC]; for (int k = 0; k < NC; k++) m[k] = Array.IndexOf(names, Keys[k]);
            lock (gate) map = m;
        }

        /// <summary>A row in the order of the names given to SetNames (the live engine's rows).</summary>
        public void AddRaw(double[] raw)
        {
            var m = map; if (m == null) return; var row = new double[NK];
            for (int k = 0; k < NK; k++) row[k] = k < NC && m[k] >= 0 && m[k] < raw.Length ? raw[m[k]] : double.NaN;
            Add(row);
        }

        void Add(double[] row)
        {
            if (double.IsNaN(row[Sw]) && !double.IsNaN(row[Rack]) && RackMmPerRev > 0) row[Sw] = row[Rack] / RackMmPerRev * 360;
            lock (gate)
            {
                if (double.IsNaN(T0))
                {
                    double d = row[Dist];
                    if (rows.Count == 0) { if (!double.IsNaN(d) && (d < 0.5 * (double.IsNaN(LapLength) ? 1e9 : LapLength)) && d >= 0) T0 = row[T]; }
                    else
                    {
                        double dp = rows[rows.Count - 1][Dist];
                        if (!double.IsNaN(d) && !double.IsNaN(dp) && ((dp < 0 && d >= 0) || (!double.IsNaN(LapLength) && dp > 0.5 * LapLength && d < 0.5 * LapLength))) T0 = row[T];
                    }
                }
                // spin angles: the wheel speed (rolling speed, km/h) integrated over time (trapezoidal)
                var prev = rows.Count > 0 ? rows[rows.Count - 1] : null;
                for (int i = 0; i < 4; i++)
                {
                    double w = Omega(row, i);
                    row[Spin + i] = prev == null ? 0 : prev[Spin + i] + 0.5 * (Omega(prev, i) + w) * Math.Max(0, row[T] - prev[T]);
                    if (double.IsNaN(row[Spin + i])) row[Spin + i] = 0;
                }
                rows.Add(row);
            }
        }

        /// <summary>Wheel spin rate (rad/s) from the wheel speed channel, else from the car speed.</summary>
        public double Omega(double[] row, int i)
        {
            double r = Rw[i] > 0.05 ? Rw[i] : 0.2, v = row[Wsp + i];
            if (double.IsNaN(v)) v = row[U] * 3.6;
            return double.IsNaN(v) ? 0 : v / 3.6 / r;
        }

        double T0OrFirst { get { lock (gate) return !double.IsNaN(T0) ? T0 : rows.Count > 0 ? rows[0][T] : 0; } }
        public double MinTime { get { lock (gate) return rows.Count == 0 ? 0 : rows[0][T] - T0OrFirst; } }
        public double MaxTime { get { lock (gate) return rows.Count == 0 ? 0 : rows[rows.Count - 1][T] - T0OrFirst; } }

        /// <summary>The state at race time t (interpolated); null before the first sample. Past the last sample: the last one.</summary>
        public double[] At(double t)
        {
            lock (gate)
            {
                int n = rows.Count; if (n == 0) return null; double tt = t + T0OrFirst;
                if (tt <= rows[0][T]) return rows[0];
                if (tt >= rows[n - 1][T]) return rows[n - 1];
                int lo = 0, hi = n - 1; while (hi - lo > 1) { int mid = (lo + hi) / 2; if (rows[mid][T] <= tt) lo = mid; else hi = mid; }
                var a = rows[lo]; var b = rows[hi]; double f = (tt - a[T]) / Math.Max(1e-12, b[T] - a[T]); var o = new double[NK];
                for (int k = 0; k < NK; k++) o[k] = a[k] + f * (b[k] - a[k]);
                double dh = b[Head] - a[Head]; while (dh > 180) dh -= 360; while (dh < -180) dh += 360; o[Head] = a[Head] + f * dh;
                if (!double.IsNaN(LapLength) && Math.Abs(b[Dist] - a[Dist]) > 0.5 * LapLength) o[Dist] = b[Dist];
                return o;
            }
        }

        /// <summary>Race time at which the car first reached distance d on the lap (NaN if not yet), for the gap between cars.</summary>
        public double TimeAt(double d)
        {
            lock (gate)
            {
                double t0 = !double.IsNaN(T0) ? T0 : rows.Count > 0 ? rows[0][T] : 0; bool started = double.IsNaN(T0) ? true : false;
                for (int i = 1; i < rows.Count; i++)
                {
                    var a = rows[i - 1]; var b = rows[i];
                    if (!started) { if (b[T] >= t0) started = true; else continue; }
                    if (a[Dist] <= d && b[Dist] >= d && b[Dist] - a[Dist] < 50) { double f = (d - a[Dist]) / Math.Max(1e-9, b[Dist] - a[Dist]); return a[T] + f * (b[T] - a[T]) - t0; }
                }
                return double.NaN;
            }
        }

        /// <summary>Rows between two race times, every step-th (for trails and the g-g trace).</summary>
        public List<double[]> Between(double t0, double t1, int step = 1)
        {
            var o = new List<double[]>();
            lock (gate)
            {
                double z = !double.IsNaN(T0) ? T0 : rows.Count > 0 ? rows[0][T] : 0;
                int n = rows.Count; if (n == 0) return o; double a = t0 + z, b = t1 + z;
                int lo = 0, hi = n - 1; while (hi - lo > 1) { int mid = (lo + hi) / 2; if (rows[mid][T] <= a) lo = mid; else hi = mid; }
                for (int i = lo; i < n && rows[i][T] <= b; i += Math.Max(1, step)) o.Add(rows[i]);
            }
            return o;
        }

        /// <summary>Speed (km/h) against lap distance after the start line, decimated, for the speed strip.</summary>
        public (float[] d, float[] v) SpeedTrace(int maxPoints = 1500)
        {
            var d = new List<float>(); var v = new List<float>();
            lock (gate)
            {
                double z = !double.IsNaN(T0) ? T0 : double.NegativeInfinity; int step = Math.Max(1, rows.Count / maxPoints);
                for (int i = 0; i < rows.Count; i += step)
                {
                    var r = rows[i]; if (r[T] < z || double.IsNaN(r[Dist]) || double.IsNaN(r[U])) continue;
                    if (d.Count > 0 && r[Dist] < d[d.Count - 1] - 50) break;   // wrapped past the line: the lap is done
                    d.Add((float)r[Dist]); v.Add((float)(r[U] * 3.6));
                }
            }
            return (d.ToArray(), v.ToArray());
        }
    }
}
