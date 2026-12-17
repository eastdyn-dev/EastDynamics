// EastDynamics tyre fitter validation: made-up tyre data only. A made-up PAC2002 tyre (the example car's tyre, MIT) generates
// test-machine-like time series: z-down axes, degrees and kph, load steps with transitions, up/down slip sweeps with
// hysteresis, noise, a second pressure, a free-rolling slip ratio channel that reads -1. The fitter must import it, find the
// steady states and recover the tyre: its curves within a few percent and its main coefficients closely.
// Run: EastLapTests tyrefit
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Text;
using EastLap.Model;
using EastLap.Tyres;
using EastLap.Tyres.Fitting;

public static class TyreFitTests
{
    static int fails;
    static void Ok(bool c, string what) { Console.WriteLine((c ? "  ok   " : "  FAIL ") + what); if (!c) fails++; }
    static readonly CultureInfo C = CultureInfo.InvariantCulture;
    const double Deg = Math.PI / 180;

    /// <summary>The made-up truth tyre (coefficients of the example car's made-up tyre, docs/VALIDATION.md).</summary>
    public const string TruthTir = @"[MODEL]
PROPERTY_FILE_FORMAT = 'PAC2002'
[DIMENSION]
UNLOADED_RADIUS = 0.2045
[VERTICAL]
FNOMIN = 1000
[LONGITUDINAL_COEFFICIENTS]
PCX1 = 1.55
PDX1 = 2.35
PDX2 = -0.22
PDX3 = 4.0
PEX1 = 0.35
PEX2 = -0.10
PEX3 = 0.05
PEX4 = 0.0
PKX1 = 58.0
PKX2 = 5.0
PKX3 = -0.30
RBX1 = 12.0
RBX2 = -9.0
RCX1 = 1.05
[LATERAL_COEFFICIENTS]
PCY1 = 1.45
PDY1 = 2.30
PDY2 = -0.25
PDY3 = 3.0
PEY1 = 0.15
PEY2 = -0.30
PEY3 = 0.08
PEY4 = -2.0
PKY1 = -45.0
PKY2 = 1.60
PKY3 = 0.50
PHY1 = 0.001
PHY3 = 0.02
PVY1 = 0.01
PVY3 = -0.30
RBY1 = 10.0
RBY2 = 8.0
RCY1 = 1.05
[ALIGNING_COEFFICIENTS]
QBZ1 = 9.0
QBZ2 = -1.5
QBZ4 = 0.20
QBZ5 = -0.10
QCZ1 = 1.20
QDZ1 = 0.14
QDZ2 = -0.008
QDZ3 = 0.30
QDZ8 = -0.10
QEZ1 = -2.0
QEZ2 = 0.50
QEZ4 = 0.20
QHZ3 = 0.05
";

    /// <summary>tyrefit-data &lt;dir&gt;: writes the synthetic made-up-tyre runs (cornering and drive/brake) to try the fitter with.</summary>
    public static int WriteData(string[] args)
    {
        var dir = args.Length > 1 ? args[1] : "."; Directory.CreateDirectory(dir);
        var truth = new Pac2002(TirFile.Parse(TruthTir, "truth")); var rnd = new Random(11);
        File.WriteAllText(Path.Combine(dir, "made_up_tyre_cornering.txt"), Csv(Cornering(truth, rnd, 83)));
        File.WriteAllText(Path.Combine(dir, "made_up_tyre_drive_brake.txt"), Csv(DriveBrake(truth, rnd, 83)));
        Console.WriteLine("wrote made_up_tyre_cornering.txt and made_up_tyre_drive_brake.txt to " + dir);
        return 0;
    }

    public static int Run(string[] args)
    {
        fails = 0;
        Console.WriteLine("Least-squares solver");
        Solver();
        Console.WriteLine("Set levels in time series");
        LevelsTest();
        Console.WriteLine("Import: units, axes, slip ratio channel");
        Import();
        Console.WriteLine("MATLAB .mat reader");
        Mat();
        Console.WriteLine("Fit recovers a made-up tyre");
        Recover();
        Console.WriteLine(fails == 0 ? "TYRE FIT TESTS PASS" : $"TYRE FIT TESTS: {fails} FAILED");
        return fails == 0 ? 0 : 1;
    }

    static void Solver()
    {
        // Rosenbrock as residuals: minimum (1, 1)
        Func<double[], double[], bool> rosen = (x, r) => { r[0] = 10 * (x[1] - x[0] * x[0]); r[1] = 1 - x[0]; return true; };
        var a = LevenbergMarquardt.Solve(rosen, 2, new[] { -1.2, 1.0 }, new[] { -5.0, -5.0 }, new[] { 5.0, 5.0 });
        Ok(Math.Abs(a.X[0] - 1) < 1e-6 && Math.Abs(a.X[1] - 1) < 1e-6, $"finds the Rosenbrock minimum (1, 1): ({a.X[0]:0.000000}, {a.X[1]:0.000000}) in {a.Iterations} iterations");
        // with x0 <= 0.5 the constrained minimum lies on that bound
        var b = LevenbergMarquardt.Solve(rosen, 2, new[] { -1.2, 1.0 }, new[] { -5.0, -5.0 }, new[] { 0.5, 5.0 });
        Ok(Math.Abs(b.X[0] - 0.5) < 1e-9 && Math.Abs(b.X[1] - 0.25) < 1e-4, $"stays in the box and ends on the active bound: ({b.X[0]:0.0000}, {b.X[1]:0.0000})");
        // a line fit: standard errors match the closed form
        var rnd = new Random(3); int n = 200; var xs = Enumerable.Range(0, n).Select(i => i / 20.0).ToArray(); var ys = xs.Select(x => 2 + 0.5 * x + Gauss(rnd) * 0.1).ToArray();
        var c = LevenbergMarquardt.Solve((p, r) => { for (int i = 0; i < n; i++) r[i] = p[0] + p[1] * xs[i] - ys[i]; return true; }, n, new[] { 0.0, 0.0 }, new[] { -10.0, -10.0 }, new[] { 10.0, 10.0 });
        double mx = xs.Average(), sxx = xs.Sum(x => (x - mx) * (x - mx)), s2 = 2 * c.Cost / (n - 2), seB = Math.Sqrt(s2 / sxx);
        Ok(Math.Abs(c.StdErr[1] - seB) < 0.02 * seB, $"slope standard error {c.StdErr[1]:0.00000} matches the closed form {seB:0.00000}");
    }

    static void LevelsTest()
    {
        var rnd = new Random(5); var v = new List<double>();
        double prev = 0;
        foreach (var lvl in new[] { 220.0, 660, 1100, 1550, 660 })
        {
            for (int i = 0; i < 40; i++) v.Add(prev + (lvl - prev) * i / 40.0);     // ramp
            for (int i = 0; i < 500; i++) v.Add(lvl + Gauss(rnd) * 15);              // dwell
            prev = lvl;
        }
        var l = SteadyState.Levels(v, x => Math.Max(60, 0.08 * x), 0.02);
        Ok(l.Length == 4, $"four load levels in steps with ramps and noise: {string.Join(", ", l.Select(x => x.ToString("0")))}");
        Ok(l.Length == 4 && Math.Abs(l[0] - 220) < 5 && Math.Abs(l[3] - 1550) < 5, "levels are at the set loads within 5 N");
    }

    static void Import()
    {
        var text = "Title line of a test machine export\nET\tV\tSA\tIA\tP\tFX\tFY\tFZ\tMZ\tSR\nsec\tmph\tdeg\tdeg\tpsi\tlb\tlbf\tlb\tft-lb\t%\n";
        var sb = new StringBuilder(text);
        for (int i = 0; i < 50; i++) sb.Append($"{i * 0.1}\t25\t{(i - 25) * 0.4}\t2\t12\t{(i - 25) * 10}\t-100\t-150\t5\t{(i - 25) * 0.4}\n");
        var d = TyreData.Parse(sb.ToString(), "imperial.txt");
        var s = d.Samples[30];
        Ok(Math.Abs(s.V - 25 * 0.44704) < 1e-9 && Math.Abs(s.P - 12 * 6.894757) < 1e-6, "mph and psi converted to m/s and kPa");
        Ok(Math.Abs(s.Fz - 150 * 4.4482216) < 1e-6 && Math.Abs(s.Fy - 100 * 4.4482216) < 1e-6 && Math.Abs(s.Mz + 5 * 1.3558179) < 1e-6, "z-down lbf / ft-lb converted to z-up N / N m (Fz, Fy, Mz change sign)");
        Ok(Math.Abs(s.Alpha - 2 * Deg) < 1e-12 && Math.Abs(s.Gamma - 2 * Deg) < 1e-12 && Math.Abs(s.Kappa - 0.02) < 1e-12, "degrees to radians, percent slip ratio to a fraction; slip angle and inclination keep their sign");
        Ok(d.Notes.Any(n => n.Contains("z-down")), "the axis conversion is reported");
        // a free-rolling slip ratio that reads -1 must not hide the lateral data
        var t2 = new StringBuilder("FZ,FY,SA,SR,SL\nN,N,deg,none,none\n");
        for (int i = 0; i < 40; i++) t2.Append($"-600,{(i - 20) * 30},{(i - 20) * 0.5},-1,0\n");
        var d2 = TyreData.Parse(t2.ToString(), "free-rolling.csv");
        Ok(d2.Samples.All(x => x.Kappa == 0) && !d2.Has(TyreChannel.Kappa), "a slip ratio channel stuck at -1 is ignored (pure lateral data)");
        Ok(d2.Notes.Any(n => n.Contains("SR") && n.Contains("implausible")), "and that is reported");
        // a slip ratio that wanders while the wheel rolls freely (Fx does not follow it) is not a slip ratio sweep
        var t4 = new StringBuilder("FZ,FX,FY,SA,SR\nN,N,N,deg,none\n"); var rw = new Random(2);
        for (int i = 0; i < 60; i++) t4.Append($"-600,{Gauss(rw) * 10:0.0},{(i - 30) * 30},{(i - 30) * 0.4},{0.03 + Gauss(rw) * 0.02:0.0000}\n");
        var d4 = TyreData.Parse(t4.ToString(), "free-rolling2.csv");
        Ok(d4.Samples.All(x => x.Kappa == 0) && d4.Notes.Any(n => n.Contains("does not follow")), "a free-rolling slip ratio that Fx does not follow is ignored, and that is reported");
        // an unknown unit is an error, not a guess
        bool threw = false;
        try { TyreData.Parse("FZ,FY,SA\nfurlongs,N,deg\n" + string.Concat(Enumerable.Repeat("1,2,3\n", 30))); } catch (FormatException) { threw = true; }
        Ok(threw, "an unknown unit stops the import with a message");
        // no units row: angle unit read from the range and reported
        var t3 = new StringBuilder("FZ FY SA IA\n");
        for (int i = 0; i < 40; i++) t3.Append($"800 {(i - 20) * 30} {(i - 20) * 0.6} 0\n");
        var d3 = TyreData.Parse(t3.ToString());
        Ok(Math.Abs(d3.Samples.Max(x => x.Alpha) - 11.4 * Deg) < 1e-9 && d3.Notes.Any(n => n.Contains("read as degrees")), "without units, slip angles up to 12 are read as degrees and that is reported");
    }

    static void Mat()
    {
        var names = new[] { "FZ", "FY", "SA", "IA" }; var units = new[] { "N", "N", "deg", "deg" };
        int n = 30;
        var cols = new[] { Enumerable.Repeat(-700.0, n).ToArray(), Enumerable.Range(0, n).Select(i => (i - 15) * 50.0).ToArray(), Enumerable.Range(0, n).Select(i => (i - 15) * 0.5).ToArray(), Enumerable.Repeat(2.0, n).ToArray() };
        foreach (bool compress in new[] { false, true })
        {
            var bytes = MatWriter.Build(names, units, cols, compress);
            var vars = MatFile.Read(bytes);
            Ok(vars.ContainsKey("FZ") && vars["FZ"].Data.Length == n && vars["FY"].Data[0] == -750, $"{(compress ? "compressed" : "uncompressed")} numeric vectors read");
            Ok(vars.ContainsKey("channel") && vars["channel"].Fields["units"].Cells[2].Text == "deg", $"{(compress ? "compressed" : "uncompressed")} struct of cell arrays read (channel units)");
            var d = TyreData.FromMat(vars, "t.mat");
            Ok(Math.Abs(d.Samples[0].Alpha + 7.5 * Deg) < 1e-12 && d.Samples[0].Fz == 700, "units from the channel struct applied, z-down converted");
            // damaged files: truncated or with flipped bytes they must read or fail with a FormatException, never crash
            var rng = new Random(7); string other = null;
            for (int t = 0; t < 600 && other == null; t++)
            {
                var bad = (byte[])bytes.Clone();
                if (t < 100) Array.Resize(ref bad, 128 + rng.Next(bad.Length - 128));
                else for (int k = 0; k < 1 + t % 4; k++) bad[128 + rng.Next(bad.Length - 128)] = (byte)rng.Next(256);
                try { TyreData.FromMat(MatFile.Read(bad), "bad.mat"); } catch (FormatException) { } catch (Exception ex) { other = ex.GetType().Name + ": " + ex.Message; }
            }
            Ok(other == null, $"{(compress ? "compressed" : "uncompressed")} damaged files give a clear error" + (other != null ? " (got " + other + ")" : ""));
        }
        string deep = null;
        try { MatFile.Read(MatWriter.Nested(5000)); } catch (FormatException ex) { deep = ex.Message; }
        Ok(deep != null && deep.Contains("nested"), "cells nested thousands deep are refused instead of overflowing the stack");
    }

    // ------------------------------------------------------------------ synthetic test-machine data
    sealed class Rec { public double T, V, P, Fz, Sa, Ia, Sr, Fx, Fy, Mz; }

    static double Gauss(Random r) { double u1 = 1 - r.NextDouble(), u2 = r.NextDouble(); return Math.Sqrt(-2 * Math.Log(u1)) * Math.Cos(2 * Math.PI * u2); }

    static readonly double[] Loads = { 250, 650, 1100, 1550 }, Cambers = { 0, 2, 4 };

    /// <summary>Cornering run: load steps with ramps, three inclinations, slip angle swept 0 -> +12 -> -12 -> 0 deg with lag; free-rolling SR = -1.</summary>
    static List<Rec> Cornering(Pac2002 truth, Random rnd, double pressure)
    {
        var l = new List<Rec>(); double t = 0, fzPrev = 0;
        foreach (var ia in Cambers)
            foreach (var fz in Loads)
            {
                for (int i = 0; i < 30; i++) { double f = fzPrev + (fz - fzPrev) * i / 30.0; l.Add(Sample(truth, rnd, t += 0.01, pressure, f, 0, ia, double.NaN)); }
                fzPrev = fz;
                int n = 480;
                for (int i = 0; i < n; i++)
                {
                    double ph = (double)i / n, sa = ph < 0.25 ? 48 * ph : ph < 0.75 ? 12 - 48 * (ph - 0.25) : -12 + 48 * (ph - 0.75);
                    double lag = (ph > 0.25 && ph < 0.75 ? 1 : -1) * 0.25;   // sweep hysteresis: force lags the slip angle
                    l.Add(Sample(truth, rnd, t += 0.01, pressure, fz + Gauss(rnd) * 10, sa, ia + Gauss(rnd) * 0.02, double.NaN, lag));
                }
            }
        return l;
    }

    /// <summary>Drive/brake run: slip ratio swept 0 -> 0.2 -> -0.2 -> 0 at slip angles 0, -3, -6 deg.</summary>
    static List<Rec> DriveBrake(Pac2002 truth, Random rnd, double pressure)
    {
        var l = new List<Rec>(); double t = 100, fzPrev = 0;
        foreach (var ia in new[] { 0.0, 2 })
            foreach (var sa in new[] { 0.0, -3, -6 })
                foreach (var fz in Loads)
                {
                    for (int i = 0; i < 30; i++) { double f = fzPrev + (fz - fzPrev) * i / 30.0; l.Add(Sample(truth, rnd, t += 0.01, pressure, f, sa, ia, 0)); }
                    fzPrev = fz;
                    int n = 400;
                    for (int i = 0; i < n; i++)
                    {
                        double ph = (double)i / n, sr = ph < 0.25 ? 0.8 * ph : ph < 0.75 ? 0.2 - 0.8 * (ph - 0.25) : -0.2 + 0.8 * (ph - 0.75);
                        l.Add(Sample(truth, rnd, t += 0.01, pressure, fz + Gauss(rnd) * 10, sa + Gauss(rnd) * 0.02, ia + Gauss(rnd) * 0.02, sr));
                    }
                }
        return l;
    }

    /// <summary>One sample in the machine's z-down axes: Fz, Fy and Mz have the opposite sign of the (z-up) truth.</summary>
    static Rec Sample(Pac2002 truth, Random rnd, double t, double p, double fz, double saDeg, double iaDeg, double sr, double lagDeg = 0)
    {
        double a = (saDeg - lagDeg) * Deg, g = iaDeg * Deg, k = double.IsNaN(sr) ? 0 : sr;
        truth.Method = CombinedSlip.MagicFormula;
        truth.Combined(k, a, g, fz, out double fx, out double fy, out double mz);
        if (k == 0) { fy = truth.Fy0(a, g, fz); mz = truth.Mz0(a, g, fz); }
        return new Rec
        {
            T = t, V = 40 + Gauss(rnd) * 0.1, P = p + Gauss(rnd) * 0.5, Fz = -fz, Sa = saDeg + Gauss(rnd) * 0.01, Ia = iaDeg, Sr = double.IsNaN(sr) ? -1 : sr + Gauss(rnd) * 0.001,
            Fx = fx + Gauss(rnd) * 0.008 * fz, Fy = -(fy + Gauss(rnd) * 0.008 * fz), Mz = -(mz + Gauss(rnd) * 0.4),
        };
    }

    static string Csv(List<Rec> l)
    {
        var sb = new StringBuilder("Made-up tyre, synthetic test-machine run\nET\tV\tP\tSA\tIA\tSR\tFX\tFY\tFZ\tMZ\nsec\tkph\tkPa\tdeg\tdeg\tnone\tN\tN\tN\tN-m\n");
        foreach (var r in l) sb.Append(string.Join("\t", new[] { r.T, r.V, r.P, r.Sa, r.Ia, r.Sr, r.Fx, r.Fy, r.Fz, r.Mz }.Select(x => x.ToString("0.####", C)))).Append('\n');
        return sb.ToString();
    }

    static void Recover()
    {
        var truth = new Pac2002(TirFile.Parse(TruthTir, "truth"));
        var rnd = new Random(11);
        // the cornering run also holds a sweep set at a second pressure, which must be left out
        var corner = Cornering(truth, rnd, 83); var other = Cornering(truth, rnd, 69).Take(3000).ToList();
        foreach (var r in other) { r.Fy *= 0.9; r.T += 1000; }
        // and sweeps repeated at a higher road speed with less grip, which must be left out too
        var fast = Cornering(truth, rnd, 83).Take(2500).ToList();
        foreach (var r in fast) { r.Fy *= 0.93; r.V += 32; r.T += 2000; }
        other.AddRange(fast);
        var db = DriveBrake(truth, rnd, 83);
        var data = TyreData.Merge(new[] { TyreData.Parse(Csv(corner.Concat(other).ToList()), "cornering.txt"), TyreData.Parse(Csv(db), "drivebrake.txt") });
        var bins = SteadyState.Separate(data);
        Ok(bins.LoadLevels.Length == 4 && bins.GammaLevels.Length == 3, $"steady states found: loads {string.Join(", ", bins.LoadLevels.Select(x => x.ToString("0")))} N, inclinations {string.Join(", ", bins.GammaLevels.Select(x => (x / Deg).ToString("0.0")))} deg");
        Ok(Math.Abs(bins.Pressure - 83) < 1 && bins.PressureLevels.Length == 2, $"one pressure fitted ({bins.Pressure:0} kPa) of two in the data");
        Ok(bins.SpeedLevels.Length == 2 && Math.Abs(bins.Speed * 3.6 - 40) < 1, $"one road speed fitted ({bins.Speed * 3.6:0} km/h) of two in the data");
        Ok(bins.Lateral.Count > 300 && bins.Longitudinal.Count > 100 && bins.Combined.Count > 200, $"pure lateral, pure longitudinal and combined points: {bins.Lateral.Count}, {bins.Longitudinal.Count}, {bins.Combined.Count}");
        var sw = System.Diagnostics.Stopwatch.StartNew();
        var fit = TyreFitter.Fit(bins, new TyreFitOptions { UnloadedRadius = 0.2045, Starts = 3, Source = "synthetic" });
        Console.WriteLine($"       (fit took {sw.Elapsed.TotalSeconds:0.0} s)");
        foreach (var st in fit.Stages) Console.WriteLine($"       {st.Name}: RMS {st.Rms:0.0} ({st.RmsPercent:0.0} % of peak)");
        var m = fit.Model;
        Ok(m.HasLongitudinal && m.HasCombined, "the written file loads in the app with its longitudinal and combined-slip fits active");
        Ok(!fit.Warnings.Any(w => w.Contains("written file")), "the written file reproduces the fit (no precision lost)");
        Ok(m.SignC == truth.SignC, "the fit keeps the data's cornering-stiffness sign");

        // curves against the truth over the tested range
        double worstFy = 0, worstMz = 0, worstFx = 0, worstCx = 0, worstCy = 0;
        truth.Method = CombinedSlip.MagicFormula; m.Method = CombinedSlip.MagicFormula;
        foreach (var fz in Loads)
            foreach (var ia in Cambers)
            {
                double g = ia * Deg, peakY = 0, peakZ = 0, eY = 0, eZ = 0;
                for (double sa = -12; sa <= 12; sa += 0.5)
                {
                    double a = sa * Deg, ty = truth.Fy0(a, g, fz), tz = truth.Mz0(a, g, fz);
                    peakY = Math.Max(peakY, Math.Abs(ty)); peakZ = Math.Max(peakZ, Math.Abs(tz));
                    eY = Math.Max(eY, Math.Abs(m.Fy0(a, g, fz) - ty)); eZ = Math.Max(eZ, Math.Abs(m.Mz0(a, g, fz) - tz));
                }
                worstFy = Math.Max(worstFy, eY / peakY); worstMz = Math.Max(worstMz, eZ / peakZ);
                if (ia > 2) continue;
                double peakX = 0, eX = 0;
                for (double sr = -0.2; sr <= 0.2; sr += 0.01) { double tx = truth.Fx0(sr, g, fz); peakX = Math.Max(peakX, Math.Abs(tx)); eX = Math.Max(eX, Math.Abs(m.Fx0(sr, g, fz) - tx)); }
                worstFx = Math.Max(worstFx, eX / peakX);
                foreach (var sa in new[] { -3.0, -6 })
                {
                    double pX = 0, pY = 0, cX = 0, cY = 0;
                    for (double sr = -0.2; sr <= 0.2; sr += 0.01)
                    {
                        truth.Combined(sr, sa * Deg, g, fz, out double tx, out double ty, out _); m.Combined(sr, sa * Deg, g, fz, out double mx, out double my, out _);
                        pX = Math.Max(pX, Math.Abs(tx)); pY = Math.Max(pY, Math.Abs(ty)); cX = Math.Max(cX, Math.Abs(mx - tx)); cY = Math.Max(cY, Math.Abs(my - ty));
                    }
                    worstCx = Math.Max(worstCx, cX / pX); worstCy = Math.Max(worstCy, cY / pY);
                }
            }
        Ok(worstFy < 0.03, $"pure Fy within 3 % of peak everywhere tested (worst {100 * worstFy:0.0} %)");
        Ok(worstMz < 0.08, $"pure Mz within 8 % of peak everywhere tested (worst {100 * worstMz:0.0} %)");
        Ok(worstFx < 0.03, $"pure Fx within 3 % of peak everywhere tested (worst {100 * worstFx:0.0} %)");
        Ok(worstCx < 0.05 && worstCy < 0.05, $"combined Fx and Fy within 5 % of peak (worst {100 * worstCx:0.0} %, {100 * worstCy:0.0} %)");
        // the well-determined coefficients themselves (FNOMIN differs from the truth's, so compare the load-free quantities)
        double fn = 1000;
        Ok(Rel(m.MuY(0, fn), truth.MuY(0, fn)) < 0.02, $"peak mu_y at 1000 N: {m.MuY(0, fn):0.000} vs {truth.MuY(0, fn):0.000}");
        Ok(Rel(m.Kya(0, fn), truth.Kya(0, fn)) < 0.03, $"cornering stiffness at 1000 N: {m.Kya(0, fn) * Deg:0} vs {truth.Kya(0, fn) * Deg:0} N/deg");
        Ok(Rel(m.MuX(0, fn), truth.MuX(0, fn)) < 0.02, $"peak mu_x at 1000 N: {m.MuX(0, fn):0.000} vs {truth.MuX(0, fn):0.000}");
        Ok(Rel(m.Kx(0, fn), truth.Kx(0, fn)) < 0.03, $"slip stiffness at 1000 N: {m.Kx(0, fn):0} vs {truth.Kx(0, fn):0} N");
        // the same data at FNOMIN = 1000 N gives the truth's own coefficients (the shape factor C trades off against the curvature
        // E when the sweep stops not far past the peak, so it is checked loosely; the curves above are the real test)
        var fit2 = TyreFitter.Fit(bins, new TyreFitOptions { UnloadedRadius = 0.2045, Fnomin = 1000, Starts = 2, FitCombined = false, FitMz = false });
        var v = fit2.Values;
        Ok(Rel(v["PDY1"], 2.30) < 0.02 && Rel(v["PKY1"], -45) < 0.03 && Rel(v["PCY1"], 1.45) < 0.1, $"with FNOMIN 1000 N: PDY1 {v["PDY1"]:0.000} (2.30), PKY1 {v["PKY1"]:0.0} (-45), PCY1 {v["PCY1"]:0.000} (1.45)");
        Ok(Rel(v["PDX1"], 2.35) < 0.02 && Rel(v["PKX1"], 58) < 0.03 && Rel(v["PCX1"], 1.55) < 0.15, $"with FNOMIN 1000 N: PDX1 {v["PDX1"]:0.000} (2.35), PKX1 {v["PKX1"]:0.0} (58), PCX1 {v["PCX1"]:0.000} (1.55)");
        // the written file is a complete PAC2002 file with all scaling factors 1
        var t = fit.Tir;
        Ok(t.Get("LMUY") == 1 && t.Get("LKY") == 1 && t.Get("LMUX") == 1 && t.Has("QDZ1") && t.Has("RBY1") && t.Missing().Count == 0, "the written file has every coefficient and all scaling factors 1");
        // a single load level: load terms held, and said so
        var one = new TyreBins { LoadLevels = new[] { 650.0 }, GammaLevels = new[] { 0.0 }, HasFy = true, HasMz = true, HasFx = true,
            Lateral = bins.Lateral.Where(p => p.FzLevel == bins.LoadLevels[1] && Math.Abs(p.GammaLevel) < Deg).ToList() };
        var f1 = TyreFitter.Fit(one, new TyreFitOptions { UnloadedRadius = 0.2045, Starts = 1, FitMz = false });
        Ok(f1.Stages.Count == 1 && f1.Stages[0].Held.Contains("PDY2") && f1.Stages[0].Held.Contains("PKY3") && f1.Warnings.Any(w => w.Contains("one load level")), "one load and one inclination: load and camber terms held and reported");
        Ok(f1.Stages.Count == 1 && f1.Stages[0].RmsPercent < 3, $"and the single condition still fits ({f1.Stages[0].RmsPercent:0.0} % of peak)");
    }

    static double Rel(double a, double b) => Math.Abs(a - b) / Math.Max(1e-9, Math.Abs(b));
}

/// <summary>Writes small MATLAB level 5 files for the reader test (numeric columns plus a channel struct of cell arrays).</summary>
static class MatWriter
{
    public static byte[] Build(string[] names, string[] units, double[][] cols, bool compress)
    {
        var ms = new MemoryStream();
        var head = Encoding.ASCII.GetBytes("MATLAB 5.0 MAT-file, written by the EastDynamics tests".PadRight(116));
        ms.Write(head, 0, 116); ms.Write(new byte[8], 0, 8);
        ms.Write(BitConverter.GetBytes((short)0x0100), 0, 2); ms.Write(Encoding.ASCII.GetBytes("IM"), 0, 2);
        for (int i = 0; i < names.Length; i++) Var(ms, Double(names[i], cols[i]), compress);
        // channel struct: fields name and units, each a 1xN cell of char rows
        var body = new MemoryStream();
        Flags(body, 2); Dims(body, 1, 1); Name(body, "channel");
        Element(body, 5, BitConverter.GetBytes(32));
        var fn = new byte[64]; Encoding.ASCII.GetBytes("name").CopyTo(fn, 0); Encoding.ASCII.GetBytes("units").CopyTo(fn, 32);
        Element(body, 1, fn);
        foreach (var list in new[] { names, units })
        {
            var cell = new MemoryStream(); Flags(cell, 1); Dims(cell, 1, list.Length); Name(cell, "");
            foreach (var s in list) Element(cell, 14, Char(s));
            Element(body, 14, cell.ToArray());
        }
        Var(ms, body.ToArray(), compress);
        return ms.ToArray();
    }
    /// <summary>A file whose one variable is a cell holding a cell holding ... depth levels deep.</summary>
    public static byte[] Nested(int depth)
    {
        byte[] body = null;
        for (int i = 0; i < depth; i++)
        {
            var c = new MemoryStream(); Flags(c, 1); Dims(c, 1, body == null ? 0 : 1); Name(c, i == depth - 1 ? "deep" : "");
            if (body != null) Element(c, 14, body);
            body = c.ToArray();
        }
        var ms = new MemoryStream();
        ms.Write(Encoding.ASCII.GetBytes("MATLAB 5.0 MAT-file".PadRight(116)), 0, 116); ms.Write(new byte[8], 0, 8);
        ms.Write(BitConverter.GetBytes((short)0x0100), 0, 2); ms.Write(Encoding.ASCII.GetBytes("IM"), 0, 2);
        Element(ms, 14, body); return ms.ToArray();
    }
    static byte[] Double(string name, double[] v)
    {
        var b = new MemoryStream(); Flags(b, 6); Dims(b, v.Length, 1); Name(b, name);
        var d = new byte[v.Length * 8]; for (int i = 0; i < v.Length; i++) BitConverter.GetBytes(v[i]).CopyTo(d, 8 * i);
        Element(b, 9, d); return b.ToArray();
    }
    static byte[] Char(string s)
    {
        var b = new MemoryStream(); Flags(b, 4); Dims(b, 1, s.Length); Name(b, "");
        Element(b, 4, Encoding.Unicode.GetBytes(s)); return b.ToArray();
    }
    static void Var(Stream s, byte[] matrixBody, bool compress)
    {
        if (!compress) { Element(s, 14, matrixBody); return; }
        var inner = new MemoryStream(); Element(inner, 14, matrixBody);
        var z = new MemoryStream(); z.WriteByte(0x78); z.WriteByte(0x9C);
        using (var d = new DeflateStream(z, CompressionLevel.Optimal, true)) d.Write(inner.ToArray(), 0, (int)inner.Length);
        z.Write(new byte[4], 0, 4);    // Adler-32 (not checked by the reader)
        var data = z.ToArray();
        s.Write(BitConverter.GetBytes(15), 0, 4); s.Write(BitConverter.GetBytes(data.Length), 0, 4); s.Write(data, 0, data.Length);
    }
    static void Flags(Stream s, int cls) { var f = new byte[8]; f[0] = (byte)cls; Element(s, 6, f); }
    static void Dims(Stream s, int r, int c) { var d = new byte[8]; BitConverter.GetBytes(r).CopyTo(d, 0); BitConverter.GetBytes(c).CopyTo(d, 4); Element(s, 5, d); }
    static void Name(Stream s, string n) => Element(s, 1, Encoding.ASCII.GetBytes(n));
    static void Element(Stream s, int type, byte[] data)
    {
        s.Write(BitConverter.GetBytes(type), 0, 4); s.Write(BitConverter.GetBytes(data.Length), 0, 4); s.Write(data, 0, data.Length);
        int pad = (8 - data.Length % 8) % 8; s.Write(new byte[pad], 0, pad);
    }
}
