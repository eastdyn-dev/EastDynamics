// EastDynamics - peak member loads of a multibody run (kerb strike, rough road, kerbed lap) for the suspension design
// load cases: maximum tension and compression of every link per corner, when it happened, and the wheel load with it.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;
using EastLap.Dynamics;

namespace EastLap.Chrono
{
    public sealed class PeakLoad
    {
        public string Member = "", Corner = "", Unit = "N";
        public double MaxTension = double.NaN, MaxCompression = double.NaN, TimeTension = double.NaN, TimeCompression = double.NaN, FzAtTension = double.NaN, FzAtCompression = double.NaN;
        public double Peak => Math.Max(Abs(MaxTension), Abs(MaxCompression));
        static double Abs(double v) => double.IsNaN(v) ? 0 : Math.Abs(v);
    }

    public static class PeakLoads
    {
        /// <summary>Every load_&lt;member&gt;_&lt;corner&gt; channel (+ = tension) and the wheel loads Fz_&lt;corner&gt;.</summary>
        public static List<PeakLoad> From(SimResult r)
        {
            var list = new List<PeakLoad>(); if (r == null) return list;
            var t = r["time"];
            foreach (var name in r.Names.ToList())
            {
                bool load = name.StartsWith("load_"), fz = name.StartsWith("Fz_") && name.Length == 5;
                if (!load && !fz) continue;
                var y = r[name]; if (y == null || y.Length == 0) continue;
                string corner = name.Substring(name.Length - 2), member = load ? name.Substring(5, name.Length - 8) : "wheel load (Fz)";
                if (!KernelA.Corners.Contains(corner)) continue;
                var fzc = r["Fz_" + corner];
                var p = new PeakLoad { Member = member.Replace('_', ' '), Corner = corner, Unit = r.Units.TryGetValue(name, out var u) && u != "" ? u : "N" };
                int iMax = -1, iMin = -1;
                for (int i = 0; i < y.Length; i++)
                {
                    if (double.IsNaN(y[i])) continue;
                    if (iMax < 0 || y[i] > y[iMax]) iMax = i;
                    if (iMin < 0 || y[i] < y[iMin]) iMin = i;
                }
                if (iMax < 0) continue;
                if (fz) { p.MaxCompression = y[iMax]; p.TimeCompression = t != null ? t[iMax] : iMax; p.MaxTension = y[iMin]; p.TimeTension = t != null ? t[iMin] : iMin; }  // max and min wheel load
                else
                {
                    p.MaxTension = Math.Max(0, y[iMax]); p.TimeTension = t != null ? t[iMax] : iMax; p.FzAtTension = fzc != null ? fzc[iMax] : double.NaN;
                    p.MaxCompression = Math.Min(0, y[iMin]); p.TimeCompression = t != null ? t[iMin] : iMin; p.FzAtCompression = fzc != null ? fzc[iMin] : double.NaN;
                }
                list.Add(p);
            }
            return list.OrderBy(p => p.Member == "wheel load (Fz)" ? 0 : 1).ThenBy(p => p.Member).ThenBy(p => Array.IndexOf(KernelA.Corners, p.Corner)).ToList();
        }

        /// <summary>CSV for the FEA load cases (N, s).</summary>
        public static string Csv(IEnumerable<PeakLoad> rows, string run)
        {
            var C = CultureInfo.InvariantCulture; var sb = new StringBuilder();
            sb.AppendLine("# EastDynamics peak member loads, run: " + run + " (+ = tension; for the wheel load: max and min Fz)");
            sb.AppendLine("member,corner,max_tension_N,time_s,Fz_at_N,max_compression_N,time_s,Fz_at_N");
            string F(double v) => double.IsNaN(v) ? "" : v.ToString("G6", C);
            foreach (var p in rows) sb.AppendLine($"{p.Member},{p.Corner},{F(p.MaxTension)},{F(p.TimeTension)},{F(p.FzAtTension)},{F(p.MaxCompression)},{F(p.TimeCompression)},{F(p.FzAtCompression)}");
            return sb.ToString();
        }
    }
}
