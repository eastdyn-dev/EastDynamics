// EastDynamics - tyre test data for the Magic Formula fitter: one sample per row, converted to SI and to one axis convention.
// Reads delimited text (comma, tab, semicolon or spaces) with a row of channel names, optionally a row of units under it,
// and any title lines above. Channels are found by common names (FZ, FY, SA, IA, ...); units come from the units row or
// from explicit overrides, and an unrecognised unit is an error rather than a silent guess. Data recorded with z down
// (negative vertical load, SAE-style axes) is turned into the z-up convention the fitter and PAC2002 use: Fz, Fy and Mz
// change sign, slip angle, slip ratio and inclination keep theirs.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;

namespace EastLap.Tyres.Fitting
{
    /// <summary>One measurement in SI and the fitter's convention: Fz &gt; 0, angles in rad, slip ratio as a fraction, pressure in kPa, speed in m/s.</summary>
    public struct TyreSample
    {
        public double T, V, P, Fz, Alpha, Kappa, Gamma, Fx, Fy, Mz;
    }

    public enum TyreChannel { Time, Speed, Pressure, Fz, Alpha, Kappa, Gamma, Fx, Fy, Mz }

    public sealed class TyreData
    {
        public string Name = "";
        public List<TyreSample> Samples = new List<TyreSample>();
        public HashSet<TyreChannel> Channels = new HashSet<TyreChannel>();
        /// <summary>What the import did that the user should know: conversions, guesses, dropped rows.</summary>
        public List<string> Notes = new List<string>();
        public bool Has(TyreChannel c) => Channels.Contains(c);

        /// <summary>Column names recognised for each channel, case-insensitive, first match wins.</summary>
        public static readonly Dictionary<TyreChannel, string[]> Aliases = new Dictionary<TyreChannel, string[]>
        {
            { TyreChannel.Time, new[] { "ET", "TIME", "T" } },
            { TyreChannel.Speed, new[] { "V", "VX", "SPEED" } },
            { TyreChannel.Pressure, new[] { "P", "PRESSURE", "PI" } },
            { TyreChannel.Fz, new[] { "FZ", "LOAD" } },
            { TyreChannel.Alpha, new[] { "SA", "ALPHA", "SLIP_ANGLE", "SLIPANGLE" } },
            // slip ratio: generic names, then SL (from the effective rolling radius: the textbook slip ratio, zero slip gives zero
            // Fx), then SR (from the loaded radius, used by some machines for control: offset, zero SR does not give zero Fx)
            { TyreChannel.Kappa, new[] { "KAPPA", "SLIP_RATIO", "SLIPRATIO", "SL", "SR" } },
            { TyreChannel.Gamma, new[] { "IA", "GAMMA", "CAMBER", "INCLINATION" } },
            { TyreChannel.Fx, new[] { "FX" } },
            { TyreChannel.Fy, new[] { "FY" } },
            { TyreChannel.Mz, new[] { "MZ" } },
        };

        /// <summary>Default unit per channel when the file has no units row (angles are then checked against their range).</summary>
        static readonly Dictionary<TyreChannel, string> SiUnit = new Dictionary<TyreChannel, string>
        {
            { TyreChannel.Time, "s" }, { TyreChannel.Speed, "m/s" }, { TyreChannel.Pressure, "kPa" }, { TyreChannel.Fz, "N" },
            { TyreChannel.Alpha, "rad" }, { TyreChannel.Kappa, "-" }, { TyreChannel.Gamma, "rad" }, { TyreChannel.Fx, "N" }, { TyreChannel.Fy, "N" }, { TyreChannel.Mz, "N-m" },
        };

        /// <summary>Factor to SI for a unit of a channel, or NaN if the unit is not known for that channel.</summary>
        public static double UnitFactor(TyreChannel c, string unit)
        {
            string u = (unit ?? "").Trim().ToLowerInvariant().Replace(" ", "").Replace("[", "").Replace("]", "");
            switch (c)
            {
                case TyreChannel.Time: return u == "s" || u == "sec" || u == "" ? 1 : u == "ms" ? 1e-3 : double.NaN;
                case TyreChannel.Speed: return u == "m/s" || u == "mps" ? 1 : u == "kph" || u == "km/h" || u == "kmh" ? 1 / 3.6 : u == "mph" ? 0.44704 : double.NaN;
                case TyreChannel.Pressure: return u == "kpa" ? 1 : u == "psi" ? 6.894757 : u == "bar" ? 100 : u == "pa" ? 1e-3 : double.NaN;
                case TyreChannel.Fz: case TyreChannel.Fx: case TyreChannel.Fy:
                    return u == "n" ? 1 : u == "kn" ? 1000 : u == "lb" || u == "lbf" || u == "lbs" ? 4.4482216 : double.NaN;
                case TyreChannel.Mz:
                    return u == "n-m" || u == "nm" || u == "n.m" || u == "n*m" ? 1 : u == "ft-lb" || u == "ft-lbf" || u == "lb-ft" || u == "lbf-ft" ? 1.3558179
                        : u == "in-lb" || u == "lb-in" || u == "in-lbf" || u == "lbf-in" ? 0.11298483 : double.NaN;
                case TyreChannel.Alpha: case TyreChannel.Gamma:
                    return u == "rad" ? 1 : u == "deg" || u == "degree" || u == "degrees" || u == "°" ? Math.PI / 180 : double.NaN;
                case TyreChannel.Kappa: return u == "-" || u == "" || u == "1" || u == "ratio" || u == "none" || u == "unitless" || u == "sae" ? 1 : u == "%" ? 0.01 : double.NaN;
            }
            return double.NaN;
        }

        public static TyreData Load(string path, IDictionary<TyreChannel, string> unitOverrides = null) => Parse(File.ReadAllText(path), Path.GetFileName(path), unitOverrides);

        /// <summary>Reads delimited text. Throws FormatException with a readable message when the file cannot be used.</summary>
        public static TyreData Parse(string text, string name = "", IDictionary<TyreChannel, string> unitOverrides = null)
        {
            var lines = (text ?? "").Replace("\r", "").Split('\n');
            // the names row: the first row in which at least three tokens are known channel names (title lines above it are skipped)
            int head = -1; char sep = ' '; string[] names = null;
            for (int i = 0; i < Math.Min(lines.Length, 50) && head < 0; i++)
            {
                var s = Sep(lines[i]); var tok = Split(lines[i], s);
                if (tok.Count(t => Aliases.Values.Any(a => a.Contains(t.ToUpperInvariant()))) >= 3) { head = i; sep = s; names = tok; }
            }
            if (head < 0) throw new FormatException("No row of channel names found (expected names such as FZ, FY, SA, IA in the first 50 rows).");
            // optional units row: the row under the names when most of its tokens are not numbers
            string[] units = null; int first = head + 1;
            if (first < lines.Length)
            {
                var tok = Split(lines[first], sep);
                if (tok.Length > 0 && tok.Count(t => !IsNumber(t)) * 2 > tok.Length) { units = tok; first++; }
            }
            var cols = new List<double>[names.Length];
            for (int k = 0; k < cols.Length; k++) cols[k] = new List<double>();
            int bad = 0;
            for (int i = first; i < lines.Length; i++)
            {
                if (string.IsNullOrWhiteSpace(lines[i])) continue;
                var tok = Split(lines[i], sep);
                if (tok.Length < names.Length) { bad++; continue; }
                var row = new double[names.Length]; bool ok = true;
                for (int k = 0; k < names.Length && ok; k++) ok = double.TryParse(tok[k], NumberStyles.Float, CultureInfo.InvariantCulture, out row[k]);
                if (!ok) { bad++; continue; }
                for (int k = 0; k < names.Length; k++) cols[k].Add(row[k]);
            }
            var d = FromColumns(names, units, cols.Select(c => c.ToArray()).ToArray(), name, unitOverrides);
            if (bad > 0) d.Notes.Insert(0, $"{bad} rows that are not all numbers were skipped.");
            return d;
        }

        /// <summary>
        /// Reads a MATLAB .mat file holding one column vector per channel (FZ, FY, SA, ...). Units come from a struct with cell
        /// arrays name and units (as tyre test data is often distributed), or from the overrides.
        /// </summary>
        public static TyreData LoadMat(string path, IDictionary<TyreChannel, string> unitOverrides = null) => FromMat(MatFile.Load(path), Path.GetFileName(path), unitOverrides);

        public static TyreData FromMat(Dictionary<string, MatVar> vars, string name = "", IDictionary<TyreChannel, string> unitOverrides = null)
        {
            var unitOf = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);
            foreach (var v in vars.Values)
            {
                if (v.Fields == null) continue;
                var fn = v.Fields.Values.FirstOrDefault(f => f.Name.Equals("name", StringComparison.OrdinalIgnoreCase) || f.Name.Equals("names", StringComparison.OrdinalIgnoreCase));
                var fu = v.Fields.Values.FirstOrDefault(f => f.Name.Equals("units", StringComparison.OrdinalIgnoreCase) || f.Name.Equals("unit", StringComparison.OrdinalIgnoreCase));
                if (fn?.Cells == null || fu?.Cells == null) continue;
                for (int i = 0; i < Math.Min(fn.Cells.Count, fu.Cells.Count); i++) if (fn.Cells[i].Text != null) unitOf[fn.Cells[i].Text.Trim()] = fu.Cells[i].Text ?? "";
            }
            var numeric = vars.Values.Where(v => v.Data != null && v.Data.Length > 1).ToList();
            if (numeric.Count == 0) throw new FormatException("The .mat file holds no channel vectors.");
            int n = numeric.GroupBy(v => v.Data.Length).OrderByDescending(g => g.Count()).First().Key;
            numeric = numeric.Where(v => v.Data.Length == n).ToList();
            var names = numeric.Select(v => v.Name).ToArray();
            string[] units = unitOf.Count > 0 ? names.Select(x => unitOf.TryGetValue(x, out var u) ? u : null).ToArray() : null;
            return FromColumns(names, units, numeric.Select(v => v.Data).ToArray(), name, unitOverrides);
        }

        /// <summary>
        /// Builds the data set from named columns. units: one per column (null entries or a null array = not given).
        /// The slip ratio channel is the first alias with plausible values: test machines often log a slip ratio of -1 or huge
        /// values when the wheel is free-rolling, and that would hide every pure-lateral sample.
        /// </summary>
        public static TyreData FromColumns(string[] names, string[] units, double[][] cols, string name = "", IDictionary<TyreChannel, string> unitOverrides = null)
        {
            var d = new TyreData { Name = name };
            int n = cols.Length == 0 ? 0 : cols[0].Length;
            var col = new Dictionary<TyreChannel, int>();
            foreach (var kv in Aliases)
            {
                if (kv.Key == TyreChannel.Kappa) continue;
                foreach (var alias in kv.Value)
                {
                    int k = Array.FindIndex(names, t => string.Equals(t, alias, StringComparison.OrdinalIgnoreCase));
                    if (k >= 0) { col[kv.Key] = k; break; }
                }
            }
            if (!col.ContainsKey(TyreChannel.Fz)) throw new FormatException("No vertical load column (FZ).");
            if (!col.ContainsKey(TyreChannel.Fx) && !col.ContainsKey(TyreChannel.Fy)) throw new FormatException("No force column (FX or FY).");
            string UnitFor(TyreChannel c, int k, out bool given)
            {
                given = true;
                if (unitOverrides != null && unitOverrides.TryGetValue(c, out var o)) return o;
                if (units != null && k < units.Length && units[k] != null) return units[k];
                given = false; return SiUnit[c];
            }
            var factor = new Dictionary<TyreChannel, double>();
            var unitGiven = new Dictionary<TyreChannel, bool>();
            foreach (var kv in col)
            {
                string u = UnitFor(kv.Key, kv.Value, out bool given);
                double f = UnitFactor(kv.Key, u);
                if (double.IsNaN(f)) throw new FormatException($"Unknown unit \"{u}\" for {names[kv.Value]} ({kv.Key}). Give the unit explicitly.");
                factor[kv.Key] = f; unitGiven[kv.Key] = given;
                if (!given && kv.Key != TyreChannel.Alpha && kv.Key != TyreChannel.Gamma) d.Notes.Add($"{names[kv.Value]}: no unit in the file, read as {u}.");
                d.Channels.Add(kv.Key);
            }
            // slip ratio: the first candidate (in alias order) with plausible values that vary; failing that, the first plausible one
            var rejected = new List<string>(); var flat = new List<string>();
            int bestK = -1; double bestSpread = 0, bestF = 1; bool bestGiven = false;
            foreach (var alias in Aliases[TyreChannel.Kappa])
            {
                int k = Array.FindIndex(names, t => string.Equals(t, alias, StringComparison.OrdinalIgnoreCase));
                if (k < 0) continue;
                string u = UnitFor(TyreChannel.Kappa, k, out bool given); double f = UnitFactor(TyreChannel.Kappa, u);
                if (double.IsNaN(f)) throw new FormatException($"Unknown unit \"{u}\" for {names[k]} (slip ratio). Give the unit explicitly.");
                var v = cols[k];
                if (!given && v.Length > 0 && v.Max(x => Math.Abs(x)) > 1.5 && v.Count(x => Math.Abs(x) <= 50) > 0.9 * v.Length && v.Count(x => Math.Abs(x) <= 0.5) < 0.9 * v.Length) f = 0.01;
                int plausible = v.Count(x => Math.Abs(x * f) <= 0.5);
                if (plausible < 0.9 * v.Length) { rejected.Add(names[k]); continue; }
                double mean = v.Average() * f, spread = Math.Sqrt(v.Average(x => (x * f - mean) * (x * f - mean)));
                if (spread <= 1e-4) { flat.Add(names[k]); if (bestK < 0) { bestK = k; bestF = f; bestGiven = given; bestSpread = spread; } continue; }
                bestK = k; bestF = f; bestGiven = given; bestSpread = spread; break;
            }
            // a slip ratio that does not drive Fx is not a slip ratio sweep (a free-rolling run logging a control signal): ignore it,
            // or every slip angle sweep would be taken for combined slip
            if (bestK >= 0 && bestSpread > 1e-4 && col.TryGetValue(TyreChannel.Fx, out int fxk) && col.TryGetValue(TyreChannel.Fz, out int fzk))
            {
                // a slip ratio sweep drives |Fx| to a good share of the load; a free-rolling run (slip angle sweeps) never does
                var share = Enumerable.Range(0, n).Where(i => Math.Abs(cols[fzk][i]) > 50).Select(i => Math.Abs(cols[fxk][i] / cols[fzk][i])).OrderBy(x => x).ToList();
                double p95 = share.Count > 0 ? share[(int)(0.95 * (share.Count - 1))] : 0, r = Corr(cols[bestK], cols[fxk]);
                if (p95 < 0.3 || Math.Abs(r) < 0.3)
                {
                    d.Notes.Add($"Slip ratio channel {names[bestK]} varies but Fx does not follow it (95 % of |Fx| below {p95:0.00} x Fz, correlation {r:0.00}): a free-rolling run, read as pure lateral (slip ratio 0).");
                    bestK = -1; rejected.Clear();
                }
            }
            if (bestK >= 0 && bestSpread > 1e-4 && string.Equals(names[bestK], "SR", StringComparison.OrdinalIgnoreCase) && flat.Count > 0)
                d.Notes.Add($"Slip ratio read from SR ({string.Join(", ", flat)} does not vary). SR is often the loaded-radius slip ratio, offset from the textbook one; the fit absorbs a constant offset in PHX1.");
            if (rejected.Count > 0)
                d.Notes.Add($"Slip ratio channel {string.Join(", ", rejected)} holds implausible values (for example -1 or huge numbers while the wheel rolls freely) and was ignored.");
            if (bestK >= 0)
            {
                col[TyreChannel.Kappa] = bestK; factor[TyreChannel.Kappa] = bestF; unitGiven[TyreChannel.Kappa] = bestGiven;
                if (bestSpread > 1e-4) d.Channels.Add(TyreChannel.Kappa);
                if (!bestGiven && bestF == 0.01) d.Notes.Add($"{names[bestK]}: no unit in the file; values above 1.5 read as percent.");
            }
            else if (rejected.Count > 0) d.Notes.Add("No usable slip ratio: the data is read as pure lateral (slip ratio 0).");
            double Get(TyreChannel c, int i) => col.TryGetValue(c, out int k) ? cols[k][i] * factor[c] : 0;
            int bad = 0;
            for (int i = 0; i < n; i++)
            {
                var s = new TyreSample
                {
                    T = Get(TyreChannel.Time, i), V = Get(TyreChannel.Speed, i), P = Get(TyreChannel.Pressure, i), Fz = Get(TyreChannel.Fz, i),
                    Alpha = Get(TyreChannel.Alpha, i), Kappa = Get(TyreChannel.Kappa, i), Gamma = Get(TyreChannel.Gamma, i), Fx = Get(TyreChannel.Fx, i), Fy = Get(TyreChannel.Fy, i), Mz = Get(TyreChannel.Mz, i)
                };
                double sum = s.T + s.V + s.P + s.Fz + s.Alpha + s.Kappa + s.Gamma + s.Fx + s.Fy + s.Mz;
                if (double.IsNaN(sum) || double.IsInfinity(sum)) { bad++; continue; }
                d.Samples.Add(s);
            }
            if (bad > 0) d.Notes.Add($"{bad} samples with missing values were skipped.");
            if (d.Samples.Count < 20) throw new FormatException($"Only {d.Samples.Count} samples: not enough to fit.");
            // angles without a unit are checked against their plausible range and the reading is reported
            foreach (var c in new[] { TyreChannel.Alpha, TyreChannel.Gamma })
            {
                if (!col.ContainsKey(c) || unitGiven[c]) continue;
                double max = d.Samples.Max(x => Math.Abs(c == TyreChannel.Alpha ? x.Alpha : x.Gamma));
                bool deg = max > (c == TyreChannel.Alpha ? 0.7 : 0.3);
                if (deg) d.Scale(c, Math.PI / 180);
                d.Notes.Add($"{names[col[c]]}: no unit in the file; values up to {max:0.##} read as {(deg ? "degrees" : "radians")}. Set the unit if that is wrong.");
            }
            // z-down data (negative load): turn into z-up
            var fz = d.Samples.Select(x => x.Fz).OrderBy(x => x).ToList();
            if (fz[fz.Count / 2] < 0)
            {
                for (int i = 0; i < d.Samples.Count; i++) { var s = d.Samples[i]; s.Fz = -s.Fz; s.Fy = -s.Fy; s.Mz = -s.Mz; d.Samples[i] = s; }
                d.Notes.Add("Vertical load is negative (z-down axes, SAE style): converted to z-up by changing the sign of FZ, FY and MZ.");
            }
            return d;
        }

        /// <summary>Loads .mat or delimited text by extension.</summary>
        public static TyreData LoadAny(string path, IDictionary<TyreChannel, string> unitOverrides = null) =>
            Path.GetExtension(path).Equals(".mat", StringComparison.OrdinalIgnoreCase) ? LoadMat(path, unitOverrides) : Load(path, unitOverrides);

        void Scale(TyreChannel c, double f)
        {
            for (int i = 0; i < Samples.Count; i++)
            {
                var s = Samples[i];
                if (c == TyreChannel.Alpha) s.Alpha *= f; else if (c == TyreChannel.Gamma) s.Gamma *= f; else if (c == TyreChannel.Kappa) s.Kappa *= f;
                Samples[i] = s;
            }
        }

        /// <summary>Several files (for example a cornering run and a drive/brake run) as one data set.</summary>
        public static TyreData Merge(IEnumerable<TyreData> parts)
        {
            var d = new TyreData(); var list = parts.ToList();
            d.Name = string.Join(" + ", list.Select(p => p.Name));
            foreach (var p in list)
            {
                d.Samples.AddRange(p.Samples);
                foreach (var c in p.Channels) d.Channels.Add(c);
                foreach (var n in p.Notes) d.Notes.Add(list.Count > 1 ? p.Name + ": " + n : n);
            }
            return d;
        }

        static double Corr(double[] x, double[] y)
        {
            int n = Math.Min(x.Length, y.Length); if (n < 3) return 0;
            double mx = 0, my = 0; for (int i = 0; i < n; i++) { mx += x[i]; my += y[i]; } mx /= n; my /= n;
            double sxy = 0, sxx = 0, syy = 0;
            for (int i = 0; i < n; i++) { double a = x[i] - mx, b = y[i] - my; sxy += a * b; sxx += a * a; syy += b * b; }
            return sxx > 0 && syy > 0 ? sxy / Math.Sqrt(sxx * syy) : 0;
        }

        static char Sep(string line)
        {
            if (line.Contains('\t')) return '\t';
            if (line.Contains(',')) return ',';
            if (line.Contains(';')) return ';';
            return ' ';
        }
        static string[] Split(string line, char sep) =>
            (sep == ' ' ? line.Split(new[] { ' ', '\t' }, StringSplitOptions.RemoveEmptyEntries) : line.Split(sep)).Select(t => t.Trim().Trim('"')).ToArray();
        static bool IsNumber(string t) => double.TryParse(t, NumberStyles.Float, CultureInfo.InvariantCulture, out _);
    }
}
