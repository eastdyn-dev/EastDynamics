// EastDynamics - steady-state separation of tyre test data for the fitter.
// Test runs are time series: the machine holds load, inclination and pressure at set levels while it sweeps slip, and moves
// between levels in between. The set levels are found as peaks in the density of each channel; samples away from every level
// (transitions, warm-up, settling) are dropped. Inside each condition the slip sweep is averaged in narrow slip bins, which
// removes noise and averages the up and down sweeps, so sweep hysteresis does not bias the fit. Three kinds of points come
// out: pure lateral (slip ratio near zero), pure longitudinal (slip angle near zero) and combined (both slips set).
using System;
using System.Collections.Generic;
using System.Linq;

namespace EastLap.Tyres.Fitting
{
    public sealed class SteadyStateOptions
    {
        /// <summary>Half-widths around a set level: load in N or as a fraction of the level (the larger), inclination in rad, pressure in kPa.</summary>
        public double LoadTolN = 60, LoadTolFrac = 0.08, GammaTol = 0.35 * Math.PI / 180, PressureTol = 4, AlphaLevelTol = 0.6 * Math.PI / 180;
        /// <summary>A level needs at least this share of the samples (rejects dwell points in transitions).</summary>
        public double MinShare = 0.02;
        /// <summary>Slip ratio below which a point counts as pure lateral, and slip angle below which it counts as pure longitudinal.</summary>
        public double PureKappa = 0.015, PureAlpha = 0.6 * Math.PI / 180;
        /// <summary>Bin widths for averaging along the sweep.</summary>
        public double AlphaBin = 0.25 * Math.PI / 180, KappaBin = 0.004;
        /// <summary>Samples slower than this are dropped (standstill, run-up); ignored when the data has no speed channel.</summary>
        public double MinSpeed = 2.0;
        /// <summary>A pure lateral sweep must reach this slip angle on both sides (rad); a slip ratio sweep must span this much.</summary>
        public double MinSweepAlpha = 4 * Math.PI / 180, MinSweepKappa = 0.08;
        /// <summary>Pressure level to keep (kPa); NaN = the level with the most samples.</summary>
        public double Pressure = double.NaN;
        /// <summary>Road speed level to keep (m/s); NaN = the level with the most samples. Half-width of a speed level (m/s).</summary>
        public double Speed = double.NaN, SpeedTol = 1.0;
    }

    /// <summary>One averaged point: the mean of the samples in a slip bin of one condition, with their count.</summary>
    public struct TyrePoint
    {
        public double Fz, Alpha, Kappa, Gamma, Fx, Fy, Mz;
        public int Count;
        /// <summary>Set level of load (N) and inclination (rad) the point belongs to.</summary>
        public double FzLevel, GammaLevel;
    }

    public sealed class TyreBins
    {
        public List<TyrePoint> Lateral = new List<TyrePoint>(), Longitudinal = new List<TyrePoint>(), Combined = new List<TyrePoint>();
        public double[] LoadLevels = new double[0], GammaLevels = new double[0], PressureLevels = new double[0], SpeedLevels = new double[0];
        public double Pressure = double.NaN, Speed = double.NaN;
        public bool HasFx, HasFy, HasMz;
        public List<string> Notes = new List<string>();
        public int Used, Dropped;
    }

    public static class SteadyState
    {
        /// <summary>
        /// Set levels of a channel: peaks of the sample density within +-tol(x), each holding at least minShare of the samples,
        /// at least two tolerances apart; each level is the mean of the samples within its tolerance.
        /// </summary>
        public static double[] Levels(IList<double> values, Func<double, double> tol, double minShare)
        {
            int n = values.Count; if (n == 0) return new double[0];
            var v = values.OrderBy(x => x).ToArray();
            var dens = new int[n]; int lo = 0, hi = 0;
            for (int i = 0; i < n; i++)
            {
                double t = tol(v[i]);
                while (v[lo] < v[i] - t) lo++;
                if (hi < i) hi = i;
                while (hi + 1 < n && v[hi + 1] <= v[i] + t) hi++;
                dens[i] = hi - lo + 1;
            }
            var order = Enumerable.Range(0, n).OrderByDescending(i => dens[i]).ToArray();
            var centres = new List<double>(); int need = Math.Max(3, (int)(minShare * n));
            foreach (int i in order)
            {
                if (dens[i] < need) break;
                double x = v[i], t = tol(x);
                if (centres.Any(c => Math.Abs(c - x) < 2 * Math.Max(t, tol(c)))) continue;
                centres.Add(x);
            }
            // refine: mean of the samples within the tolerance of each centre
            var refined = new List<double>();
            foreach (var c in centres)
            {
                double t = tol(c), s = 0; int k = 0;
                foreach (var x in v) if (Math.Abs(x - c) <= t) { s += x; k++; }
                refined.Add(k > 0 ? s / k : c);
            }
            refined.Sort();
            return refined.ToArray();
        }

        static int Nearest(double[] levels, double x, Func<double, double> tol)
        {
            int best = -1; double bd = double.MaxValue;
            for (int i = 0; i < levels.Length; i++) { double d = Math.Abs(x - levels[i]); if (d <= tol(levels[i]) && d < bd) { bd = d; best = i; } }
            return best;
        }

        public static TyreBins Separate(TyreData data, SteadyStateOptions o = null)
        {
            o = o ?? new SteadyStateOptions();
            var b = new TyreBins { HasFx = data.Has(TyreChannel.Fx), HasFy = data.Has(TyreChannel.Fy), HasMz = data.Has(TyreChannel.Mz) };
            IEnumerable<TyreSample> all = data.Samples;
            if (data.Has(TyreChannel.Speed))
            {
                int before = data.Samples.Count; all = all.Where(s => Math.Abs(s.V) >= o.MinSpeed).ToList();
                int slow = before - all.Count(); if (slow > 0) b.Notes.Add($"{slow} samples below {o.MinSpeed:0.#} m/s dropped (standstill, run-up).");
            }
            var list = all.Where(s => s.Fz > 10).ToList();
            // pressure: fit one level at a time (PAC2002 has no pressure terms)
            if (data.Has(TyreChannel.Pressure))
            {
                Func<double, double> pt = x => o.PressureTol;
                b.PressureLevels = Levels(list.Select(s => s.P).ToList(), pt, o.MinShare);
                if (b.PressureLevels.Length > 0)
                {
                    double keep = !double.IsNaN(o.Pressure) ? o.Pressure
                        : b.PressureLevels.OrderByDescending(l => list.Count(s => Math.Abs(s.P - l) <= o.PressureTol)).First();
                    b.Pressure = keep;
                    list = list.Where(s => Math.Abs(s.P - keep) <= o.PressureTol).ToList();
                    if (b.PressureLevels.Length > 1)
                        b.Notes.Add($"The data has {b.PressureLevels.Length} pressures ({string.Join(", ", b.PressureLevels.Select(p => p.ToString("0")))} kPa). PAC2002 has no pressure terms, so only {keep:0} kPa is fitted; fit each pressure separately for the others.");
                }
            }
            // road speed: grip and stiffness change with speed, so runs that repeat sweeps at other speeds are fitted at one speed
            if (data.Has(TyreChannel.Speed) && list.Count > 0)
            {
                Func<double, double> vt = x => o.SpeedTol;
                b.SpeedLevels = Levels(list.Select(s => Math.Abs(s.V)).ToList(), vt, o.MinShare);
                if (b.SpeedLevels.Length > 1)
                {
                    double keep = !double.IsNaN(o.Speed) ? o.Speed : b.SpeedLevels.OrderByDescending(l => list.Count(s => Math.Abs(Math.Abs(s.V) - l) <= o.SpeedTol)).First();
                    int before = list.Count;
                    list = list.Where(s => Math.Abs(Math.Abs(s.V) - keep) <= o.SpeedTol).ToList();
                    b.Notes.Add($"The data has {b.SpeedLevels.Length} road speeds ({string.Join(", ", b.SpeedLevels.Select(v => (v * 3.6).ToString("0")))} km/h): only {keep * 3.6:0} km/h is fitted ({before - list.Count} samples at other speeds left out).");
                }
            }
            Func<double, double> lt = x => Math.Max(o.LoadTolN, o.LoadTolFrac * Math.Abs(x));
            Func<double, double> gt = x => o.GammaTol;
            b.LoadLevels = Levels(list.Select(s => s.Fz).ToList(), lt, o.MinShare);
            b.GammaLevels = data.Has(TyreChannel.Gamma) ? Levels(list.Select(s => s.Gamma).ToList(), gt, o.MinShare) : new[] { 0.0 };
            if (b.LoadLevels.Length == 0) { b.Notes.Add("No steady load levels found."); return b; }
            if (b.GammaLevels.Length == 0) b.GammaLevels = new[] { 0.0 };
            // assign each sample to a condition (load level, inclination level); samples between levels are transitions
            var groups = new Dictionary<(int, int), List<TyreSample>>();
            int dropped = 0;
            foreach (var s in list)
            {
                int i = Nearest(b.LoadLevels, s.Fz, lt), j = data.Has(TyreChannel.Gamma) ? Nearest(b.GammaLevels, s.Gamma, gt) : 0;
                if (i < 0 || j < 0) { dropped++; continue; }
                if (!groups.TryGetValue((i, j), out var g)) groups[(i, j)] = g = new List<TyreSample>();
                g.Add(s);
            }
            b.Dropped = dropped + (data.Samples.Count - list.Count); b.Used = list.Count - dropped;
            if (dropped > 0) b.Notes.Add($"{dropped} samples between set loads or inclinations dropped (transitions).");
            b.Speed = list.Count > 0 && data.Has(TyreChannel.Speed) ? list.Average(s => Math.Abs(s.V)) : double.NaN;
            foreach (var kv in groups)
            {
                double fzL = b.LoadLevels[kv.Key.Item1], gL = b.GammaLevels[kv.Key.Item2];
                var g = kv.Value;
                // pure lateral: slip ratio near zero (or no slip ratio channel), binned by slip angle
                var lat = g.Where(s => Math.Abs(s.Kappa) <= o.PureKappa).ToList();
                b.Lateral.AddRange(Bin(lat, s => s.Alpha, o.AlphaBin, fzL, gL));
                if (data.Has(TyreChannel.Kappa))
                {
                    var lon = g.Where(s => Math.Abs(s.Alpha) <= o.PureAlpha && Math.Abs(s.Kappa) > 1e-9).ToList();
                    b.Longitudinal.AddRange(Bin(lon, s => s.Kappa, o.KappaBin, fzL, gL));
                    // combined: slip ratio swept at set slip angles
                    var com = g.Where(s => Math.Abs(s.Alpha) > o.PureAlpha && Math.Abs(s.Kappa) > o.PureKappa).ToList();
                    if (com.Count > 0)
                    {
                        Func<double, double> at = x => o.AlphaLevelTol;
                        var aLev = Levels(com.Select(s => s.Alpha).ToList(), at, 0.1);
                        foreach (var a in aLev) b.Combined.AddRange(Bin(com.Where(s => Math.Abs(s.Alpha - a) <= o.AlphaLevelTol).ToList(), s => s.Kappa, o.KappaBin, fzL, gL));
                    }
                }
            }
            // keep only real sweeps: a lateral sweep must reach the slip angle given on both sides, a slip ratio sweep must span the
            // slip ratio given. Otherwise the zero-slip-ratio crossings of combined sweeps (or the zero-slip-angle crossings of
            // cornering sweeps) pass for pure-slip data, and a fit to a handful of such points is meaningless.
            b.Lateral = Sweeps(b.Lateral.Where(p => p.Count >= 2), p => (p.FzLevel, p.GammaLevel, 0.0), p => p.Alpha, pts => pts.Count >= 8 && pts.Min(p => p.Alpha) <= -o.MinSweepAlpha && pts.Max(p => p.Alpha) >= o.MinSweepAlpha, out int dl);
            b.Longitudinal = Sweeps(b.Longitudinal.Where(p => p.Count >= 2), p => (p.FzLevel, p.GammaLevel, 0.0), p => p.Kappa, pts => pts.Count >= 8 && pts.Max(p => p.Kappa) - pts.Min(p => p.Kappa) >= o.MinSweepKappa, out int dx);
            b.Combined = Sweeps(b.Combined.Where(p => p.Count >= 2), p => (p.FzLevel, p.GammaLevel, Math.Round(p.Alpha / o.AlphaLevelTol / 2)), p => p.Kappa, pts => pts.Count >= 8 && pts.Max(p => p.Kappa) - pts.Min(p => p.Kappa) >= o.MinSweepKappa, out int dc);
            if (dl > 0) b.Notes.Add($"{dl} lateral points left out: their slip angle sweep does not reach +-{o.MinSweepAlpha * 180 / Math.PI:0} deg (crossings of other runs, partial sweeps).");
            if (dx > 0) b.Notes.Add($"{dx} longitudinal points left out: their slip ratio sweep spans less than {o.MinSweepKappa:0.##}.");
            if (dc > 0) b.Notes.Add($"{dc} combined points left out: their slip ratio sweep spans less than {o.MinSweepKappa:0.##}.");
            return b;
        }

        static List<TyrePoint> Sweeps(IEnumerable<TyrePoint> pts, Func<TyrePoint, (double, double, double)> key, Func<TyrePoint, double> slip, Func<List<TyrePoint>, bool> ok, out int dropped)
        {
            var keep = new List<TyrePoint>(); dropped = 0;
            foreach (var g in pts.GroupBy(key))
            {
                var l = g.OrderBy(slip).ToList();
                if (ok(l)) keep.AddRange(l); else dropped += l.Count;
            }
            return keep;
        }

        static IEnumerable<TyrePoint> Bin(List<TyreSample> s, Func<TyreSample, double> key, double width, double fzL, double gL)
        {
            foreach (var g in s.GroupBy(x => (long)Math.Floor(key(x) / width)))
            {
                var p = new TyrePoint { FzLevel = fzL, GammaLevel = gL, Count = g.Count() };
                foreach (var x in g) { p.Fz += x.Fz; p.Alpha += x.Alpha; p.Kappa += x.Kappa; p.Gamma += x.Gamma; p.Fx += x.Fx; p.Fy += x.Fy; p.Mz += x.Mz; }
                double k = p.Count;
                p.Fz /= k; p.Alpha /= k; p.Kappa /= k; p.Gamma /= k; p.Fx /= k; p.Fy /= k; p.Mz /= k;
                yield return p;
            }
        }
    }
}
