// EastDynamics - Magic Formula (PAC2002) tyre fitter.
// Fits the coefficients of the app's own PAC2002 model (src/Tyres/Pac2002.cs) to steady-state test data, so the fitted file
// reproduces the data through exactly the equations every simulation uses. Stages, each on the data it needs:
//   1. pure lateral force Fy0 (first at zero inclination, then everything),  2. aligning moment Mz0 with Fy0 held,
//   3. pure longitudinal force Fx0,  4. combined slip: Fx reduced by slip angle, Fy reduced by slip ratio.
// Coefficients the data cannot determine are held at neutral values and reported (load terms with one load level, camber
// terms with one inclination, second-order load terms with fewer than three loads). Residuals are force / Fz (moment /
// (Fz R0)), so every load counts the same. Each stage starts from data-based guesses and several perturbed starts, keeps the
// best, and reports RMS error and coefficients the data barely determine. Written for EastDynamics from the published
// PAC2002 equations; no code from other fitting tools.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;
using System.Threading;
using EastLap.Model;

namespace EastLap.Tyres.Fitting
{
    public sealed class TyreFitOptions
    {
        /// <summary>Nominal load FNOMIN (N); 0 = the tested load level nearest the middle of the tested loads.</summary>
        public double Fnomin = 0;
        /// <summary>Free tyre radius (m), used by the aligning moment; 0 = from the template file, else 0.2045 m.</summary>
        public double UnloadedRadius = 0;
        public bool FitFy = true, FitMz = true, FitFx = true, FitCombined = true;
        /// <summary>Extra randomly perturbed starts per stage besides the data-based guess.</summary>
        public int Starts = 4;
        public int Seed = 1;
        /// <summary>Existing .tir text to copy dimensions, stiffness and descriptive keys from (coefficients are never copied).</summary>
        public string TemplateTir;
        /// <summary>Text for the header comment (for example the data file names).</summary>
        public string Source = "";
    }

    public sealed class FitStage
    {
        public string Name = "";
        public int Points;
        /// <summary>RMS of the residual in N (Nm for Mz), and as a percentage of the largest measured |force| in the stage.</summary>
        public double Rms, RmsPercent;
        public List<(string key, double value, double stdErr)> Fitted = new List<(string, double, double)>();
        public List<string> Held = new List<string>();
        public List<string> Notes = new List<string>();
        public string Solver = "";
    }

    public sealed class TyreFitResult
    {
        public string TirText = "";
        public TirFile Tir;
        public Dictionary<string, double> Values = new Dictionary<string, double>(StringComparer.OrdinalIgnoreCase);
        public List<FitStage> Stages = new List<FitStage>();
        public List<string> Warnings = new List<string>();
        public TyreBins Bins;
        /// <summary>A Pac2002 built from the written file (what the app will use).</summary>
        public Pac2002 Model;
    }

    public static class TyreFitter
    {
        /// <summary>Coefficient: neutral value, bounds, typical size, and what variation in the data it needs.</summary>
        sealed class Spec
        {
            public string Key; public double Init, Lo, Hi, Typ; public Need Need;
            public Spec(string k, double init, double lo, double hi, double typ, Need need = Need.None) { Key = k; Init = init; Lo = lo; Hi = hi; Typ = typ; Need = need; }
        }
        [Flags] enum Need { None = 0, Load = 1, Load3 = 2, Camber = 4, CamberBothSigns = 8 }

        // pure lateral (PKY1 / PDY1 signs are set from the data)
        static readonly Spec[] FySpec =
        {
            new Spec("PCY1", 1.4, 0.8, 2.5, 1), new Spec("PDY1", 2.0, 0.2, 6, 1), new Spec("PDY2", -0.1, -1.5, 1, 0.1, Need.Load), new Spec("PDY3", 0, -30, 50, 1, Need.Camber),
            new Spec("PEY1", 0, -10, 0.98, 0.5), new Spec("PEY2", 0, -5, 5, 0.3, Need.Load), new Spec("PEY3", 0, -1, 1, 0.1), new Spec("PEY4", 0, -50, 50, 1, Need.Camber),
            new Spec("PKY1", 50, 1, 500, 20), new Spec("PKY2", 1.5, 0.3, 10, 1, Need.Load), new Spec("PKY3", 0, -5, 5, 0.3, Need.Camber),
            new Spec("PHY1", 0, -0.05, 0.05, 0.005), new Spec("PHY2", 0, -0.05, 0.05, 0.005, Need.Load), new Spec("PHY3", 0, -1, 1, 0.05, Need.Camber),
            new Spec("PVY1", 0, -0.5, 0.5, 0.02), new Spec("PVY2", 0, -0.5, 0.5, 0.02, Need.Load), new Spec("PVY3", 0, -5, 5, 0.2, Need.Camber), new Spec("PVY4", 0, -5, 5, 0.2, Need.Load | Need.Camber),
        };
        static readonly Spec[] MzSpec =
        {
            new Spec("QBZ1", 8, 0.5, 40, 3), new Spec("QBZ2", 0, -20, 20, 1, Need.Load), new Spec("QBZ3", 0, -20, 20, 1, Need.Load3), new Spec("QBZ4", 0, -10, 10, 0.3, Need.Camber), new Spec("QBZ5", 0, -10, 10, 0.3, Need.Camber | Need.CamberBothSigns),
            new Spec("QBZ9", 0, 0, 100, 3), new Spec("QBZ10", 0, -3, 3, 0.3),
            new Spec("QCZ1", 1.2, 0.8, 2.5, 0.3),
            new Spec("QDZ1", 0.1, -1, 1, 0.05), new Spec("QDZ2", 0, -1, 1, 0.02, Need.Load), new Spec("QDZ3", 0, -20, 20, 0.5, Need.Camber), new Spec("QDZ4", 0, -50, 50, 1, Need.Camber),
            new Spec("QDZ6", 0, -0.2, 0.2, 0.005), new Spec("QDZ7", 0, -0.2, 0.2, 0.005, Need.Load), new Spec("QDZ8", 0, -10, 10, 0.05, Need.Camber), new Spec("QDZ9", 0, -10, 10, 0.05, Need.Load | Need.Camber),
            new Spec("QEZ1", 0, -20, 0.98, 1), new Spec("QEZ2", 0, -20, 20, 1, Need.Load), new Spec("QEZ3", 0, -20, 20, 1, Need.Load3), new Spec("QEZ4", 0, -2, 2, 0.2), new Spec("QEZ5", 0, -50, 50, 1, Need.Camber),
            new Spec("QHZ1", 0, -0.1, 0.1, 0.005), new Spec("QHZ2", 0, -0.1, 0.1, 0.005, Need.Load), new Spec("QHZ3", 0, -5, 5, 0.05, Need.Camber), new Spec("QHZ4", 0, -5, 5, 0.05, Need.Load | Need.Camber),
        };
        static readonly Spec[] FxSpec =
        {
            new Spec("PCX1", 1.6, 0.8, 2.5, 1), new Spec("PDX1", 2.0, 0.25, 6, 1), new Spec("PDX2", -0.1, -1.5, 1, 0.1, Need.Load), new Spec("PDX3", 0, -50, 50, 1, Need.Camber),
            new Spec("PEX1", 0, -10, 0.98, 0.5), new Spec("PEX2", 0, -5, 5, 0.3, Need.Load), new Spec("PEX3", 0, -5, 5, 0.3, Need.Load3), new Spec("PEX4", 0, -0.99, 0.99, 0.1),
            new Spec("PKX1", 40, 1, 500, 20), new Spec("PKX2", 0, -50, 50, 2, Need.Load), new Spec("PKX3", 0, -5, 5, 0.3, Need.Load),
            new Spec("PHX1", 0, -0.03, 0.03, 0.002), new Spec("PHX2", 0, -0.03, 0.03, 0.002, Need.Load),
            new Spec("PVX1", 0, -0.3, 0.3, 0.02), new Spec("PVX2", 0, -0.3, 0.3, 0.02, Need.Load),
        };
        static readonly Spec[] CxSpec =
        {
            new Spec("RBX1", 12, 1, 300, 5), new Spec("RBX2", 8, -300, 300, 5), new Spec("RCX1", 1.0, 0.5, 2, 0.2), new Spec("REX1", 0, -10, 0.98, 0.5), new Spec("REX2", 0, -10, 10, 0.5, Need.Load), new Spec("RHX1", 0, -0.05, 0.05, 0.005),
        };
        static readonly Spec[] CySpec =
        {
            new Spec("RBY1", 10, 1, 300, 5), new Spec("RBY2", 8, -300, 300, 5), new Spec("RBY3", 0, -0.3, 0.3, 0.02), new Spec("RCY1", 1.0, 0.5, 2, 0.2),
            new Spec("REY1", 0, -10, 0.98, 0.5), new Spec("REY2", 0, -10, 10, 0.5, Need.Load), new Spec("RHY1", 0, -0.1, 0.1, 0.005), new Spec("RHY2", 0, -0.1, 0.1, 0.005, Need.Load),
            new Spec("RVY1", 0, -1, 1, 0.05), new Spec("RVY2", 0, -1, 1, 0.05, Need.Load), new Spec("RVY3", 0, -5, 5, 0.2, Need.Camber),
        };
        /// <summary>Combined-slip side terms held at neutral values (they only act when RVY1..3 are non-zero).</summary>
        static readonly (string, double)[] CyFixed = { ("RVY4", 0), ("RVY5", 1.9), ("RVY6", 10) };

        public static TyreFitResult Fit(TyreBins bins, TyreFitOptions o = null, IProgress<string> progress = null, CancellationToken ct = default(CancellationToken))
        {
            o = o ?? new TyreFitOptions();
            var res = new TyreFitResult { Bins = bins };
            var tmpl = string.IsNullOrWhiteSpace(o.TemplateTir) ? null : TirFile.Parse(o.TemplateTir);
            var P = res.Values;
            // neutral starting file: every coefficient of every stage at its neutral value, all scaling factors 1
            foreach (var s in FySpec.Concat(MzSpec).Concat(FxSpec).Concat(CxSpec).Concat(CySpec)) P[s.Key] = 0;
            foreach (var kv in CyFixed) P[kv.Item1] = 0;
            foreach (var k in ScalingKeys) P[k] = 1;
            if (tmpl != null && ScalingKeys.Any(k => tmpl.Has(k) && Math.Abs(tmpl.Get(k) - 1) > 1e-9))
                res.Warnings.Add("The template file has scaling factors other than 1. The fitted file has every scaling factor at 1, so the coefficients mean what was fitted; put grip scaling in the project's tyre scaling instead.");
            double r0 = o.UnloadedRadius > 0 ? o.UnloadedRadius : tmpl != null && tmpl.Has("UNLOADED_RADIUS") ? tmpl.Get("UNLOADED_RADIUS") : 0.2045;
            if (o.UnloadedRadius <= 0 && (tmpl == null || !tmpl.Has("UNLOADED_RADIUS"))) res.Warnings.Add($"No unloaded radius given: {r0} m assumed (it scales the aligning moment's trail coefficients).");
            P["UNLOADED_RADIUS"] = r0;
            if (bins.LoadLevels.Length == 0) { res.Warnings.Add("No steady-state data: nothing was fitted."); return res; }
            double fnom = o.Fnomin > 0 ? o.Fnomin : NominalLoad(bins.LoadLevels);
            P["FNOMIN"] = fnom;
            int nLoads = bins.LoadLevels.Length, nCamber = bins.GammaLevels.Length;
            bool bothSigns = bins.GammaLevels.Any(g => g < -0.25 * Math.PI / 180) && bins.GammaLevels.Any(g => g > 0.25 * Math.PI / 180);
            Need have = (nLoads >= 2 ? Need.Load : 0) | (nLoads >= 3 ? Need.Load3 : 0) | (nCamber >= 2 ? Need.Camber : 0) | (bothSigns ? Need.CamberBothSigns : 0);
            if (nLoads < 2) res.Warnings.Add("Only one load level: load sensitivity (PDY2, PKY2, ...) is not fitted, so the model will not change grip with load.");
            if (nCamber < 2) res.Warnings.Add("Only one inclination level: camber terms are not fitted.");
            var rng = new Random(o.Seed);

            // 1. pure lateral
            var lat = bins.Lateral;
            if (o.FitFy && bins.HasFy && lat.Count >= 10)
            {
                progress?.Report("Fitting pure lateral force...");
                double sign = Slope(lat, p => p.Alpha, p => p.Fy, 2 * Math.PI / 180) >= 0 ? 1 : -1;
                var guess = new Dictionary<string, double>(StringComparer.OrdinalIgnoreCase)
                {
                    ["PCY1"] = 1.4, ["PDY1"] = Math.Max(0.3, PeakMu(lat, fnom, p => p.Fy)), ["PEY1"] = -0.5, ["PKY2"] = 1.5,
                };
                // Kya = PKY1 Fz0 sin(2 atan(Fz / (PKY2 Fz0))): at Fz = Fz0 and PKY2 = 1.5 that is PKY1 Fz0 sin(2 atan(1 / 1.5))
                double k0 = Math.Abs(Slope(lat.Where(p => Math.Abs(p.FzLevel - fnom) < 1).ToList(), p => p.Alpha, p => p.Fy, 2 * Math.PI / 180));
                guess["PKY1"] = sign * Clamp(k0 / (fnom * Math.Sin(2 * Math.Atan(1 / 1.5))), 2, 400);
                var spec = Signed(FySpec, "PKY1", sign);
                // first on zero-inclination data without camber terms, then all data and all terms
                var g0 = lat.Where(p => Math.Abs(p.GammaLevel) < 0.5 * Math.PI / 180).ToList();
                if (g0.Count >= 10 && nCamber >= 2)
                    Stage(res, "Pure lateral force, zero inclination", g0, spec.Where(s => (s.Need & Need.Camber) == 0).ToArray(), have, guess, P, Kind.Fy, o, rng, ct, report: false);
                Stage(res, "Pure lateral force Fy0", lat, spec, have, guess, P, Kind.Fy, o, rng, ct);
                // 2. aligning moment
                if (o.FitMz && bins.HasMz)
                {
                    progress?.Report("Fitting aligning moment...");
                    double corr = lat.Sum(p => p.Mz * p.Fy);
                    var gz = new Dictionary<string, double>(StringComparer.OrdinalIgnoreCase) { ["QDZ1"] = corr <= 0 ? 0.1 : -0.1, ["QBZ1"] = 8, ["QCZ1"] = 1.2, ["QEZ1"] = -1 };
                    Stage(res, "Aligning moment Mz0", lat, MzSpec, have, gz, P, Kind.Mz, o, rng, ct);
                }
            }
            else if (o.FitFy) res.Warnings.Add("No pure lateral data (slip angle sweeps at zero slip ratio): Fy and Mz were not fitted. Add a cornering run.");

            // 3. pure longitudinal
            var lon = bins.Longitudinal;
            if (o.FitFx && bins.HasFx && lon.Count >= 10)
            {
                progress?.Report("Fitting pure longitudinal force...");
                double sign = Slope(lon, p => p.Kappa, p => p.Fx, 0.02) >= 0 ? 1 : -1;
                if (sign < 0) res.Warnings.Add("Fx falls with slip ratio in this data (braking positive?). The fit follows the data; check the slip ratio sign convention.");
                double kx = Math.Abs(Slope(lon.Where(p => Math.Abs(p.FzLevel - fnom) < 1).ToList(), p => p.Kappa, p => p.Fx, 0.02));
                var guess = new Dictionary<string, double>(StringComparer.OrdinalIgnoreCase)
                {
                    ["PCX1"] = 1.6, ["PDX1"] = Math.Max(0.3, PeakMu(lon, fnom, p => p.Fx)), ["PEX1"] = 0, ["PKX1"] = sign * Clamp(kx / fnom, 2, 400),
                };
                Stage(res, "Pure longitudinal force Fx0", lon, Signed(FxSpec, "PKX1", sign), have, guess, P, Kind.Fx, o, rng, ct);
            }
            else if (o.FitFx && bins.HasFx) res.Warnings.Add("No pure longitudinal data (slip ratio sweeps at zero slip angle): Fx was not fitted, so the app will use its similarity fallback for Fx.");

            // 4. combined slip
            var com = bins.Combined;
            bool fxFitted = res.Stages.Any(s => s.Name.StartsWith("Pure longitudinal"));
            bool fyFitted = res.Stages.Any(s => s.Name.StartsWith("Pure lateral force Fy0"));
            if (o.FitCombined && com.Count >= 10 && fxFitted && fyFitted)
            {
                progress?.Report("Fitting combined slip...");
                foreach (var kv in CyFixed) P[kv.Item1] = kv.Item2;
                Stage(res, "Combined: Fx with slip angle", com, CxSpec, have, null, P, Kind.CombinedFx, o, rng, ct);
                Stage(res, "Combined: Fy with slip ratio", com, CySpec, have, null, P, Kind.CombinedFy, o, rng, ct);
            }
            else if (o.FitCombined && com.Count >= 10) res.Warnings.Add("Combined slip needs both pure fits first (a cornering run for Fy and a drive/brake run for Fx, of the same tyre and pressure): combined slip was not fitted.");
            else if (o.FitCombined) res.Warnings.Add("No combined-slip data (slip ratio sweeps at set slip angles): the app will use its friction-ellipse combined model.");

            // ranges and conditions from the data
            var all = lat.Concat(lon).Concat(com).ToList();
            if (all.Count > 0)
            {
                P["FZMIN"] = Math.Floor(all.Min(p => p.Fz) / 10) * 10; P["FZMAX"] = Math.Ceiling(all.Max(p => p.Fz) / 10) * 10;
                P["CAMMIN"] = Round(all.Min(p => p.Gamma), 4); P["CAMMAX"] = Round(all.Max(p => p.Gamma), 4);
            }
            if (lat.Count > 0) { P["ALPMIN"] = Round(lat.Min(p => p.Alpha), 4); P["ALPMAX"] = Round(lat.Max(p => p.Alpha), 4); }
            if (lon.Count > 0) { P["KPUMIN"] = Round(lon.Min(p => p.Kappa), 4); P["KPUMAX"] = Round(lon.Max(p => p.Kappa), 4); }
            if (!double.IsNaN(bins.Speed)) P["LONGVL"] = Round(bins.Speed, 3);
            if (!double.IsNaN(bins.Pressure)) P["NOMPRES"] = Round(bins.Pressure * 1000, 0);
            res.Warnings.InsertRange(0, bins.Notes);

            res.TirText = Write(P, tmpl, o, res);
            res.Tir = TirFile.Parse(res.TirText, "fitted.tir");
            res.Model = new Pac2002(res.Tir);
            Check(res, fxFitted, com.Count >= 10 && fxFitted && fyFitted);
            return res;
        }

        static readonly string[] ScalingKeys = { "LFZO", "LCX", "LMUX", "LEX", "LKX", "LHX", "LVX", "LGAX", "LCY", "LMUY", "LEY", "LKY", "LHY", "LVY", "LGAY", "LTR", "LRES", "LGAZ", "LXAL", "LYKA", "LVYKA", "LS", "LSGKP", "LSGAL", "LGYR", "LMX", "LVMX", "LMY", "LKYG" };

        /// <summary>The written file must load in the app as fitted: the longitudinal and combined fits must pass Pac2002's checks, and the file must reproduce the stage errors.</summary>
        static void Check(TyreFitResult res, bool fx, bool combined)
        {
            var m = res.Model;
            if (fx && !m.HasLongitudinal) res.Warnings.Add("The fitted Fx coefficients do not pass the app's check for a longitudinal fit (|PDX1| > 0.2, |PCX1| > 0.1, PKX1 non-zero): the app will use its fallback.");
            if (combined && !m.HasCombined) res.Warnings.Add("The fitted combined-slip coefficients do not pass the app's check (RBX1, RCX1, RBY1, RCY1 non-zero): the app will use the friction ellipse.");
            foreach (var st in res.Stages)
            {
                var kind = KindOf(st.Name); if (kind == null) continue;
                var pts = PointsFor(res.Bins, kind.Value);
                double rms = Rms(m, pts, kind.Value);
                if (Math.Abs(rms - st.Rms) > 0.01 * Math.Max(1, st.Rms) + 1e-6)
                    res.Warnings.Add($"{st.Name}: the written file gives an RMS error of {rms:0.0} against {st.Rms:0.0} while fitting (precision lost on writing?).");
            }
        }

        /// <summary>
        /// RMS error of another .tir on the same points as each fitted stage, for comparing with an existing fit. Files differ in
        /// axis convention (a fit to z-down data predicts Fy and Mz with the opposite sign, and some tools also flip inclination),
        /// so the four orientations are tried and the best kept for each stage.
        /// </summary>
        public static List<(string stage, double rms, string orientation)> Compare(TyreFitResult r, TirFile other)
        {
            var list = new List<(string, double, string)>();
            var m = new Pac2002(other);
            foreach (var st in r.Stages)
            {
                var k = KindOf(st.Name); if (k == null) continue;
                var pts = PointsFor(r.Bins, k.Value);
                double best = double.MaxValue; string how = "";
                foreach (var fy in new[] { 1, -1 })
                    foreach (var g in new[] { 1, -1 })
                    {
                        var q = pts.Select(p => { var x = p; x.Fy *= fy; x.Mz *= fy; x.Gamma *= g; return x; }).ToList();
                        double e = Rms(m, q, k.Value);
                        if (e < best) { best = e; how = (fy > 0 ? "same Fy/Mz sign" : "opposite Fy/Mz sign") + (g > 0 ? "" : ", opposite inclination"); }
                    }
                list.Add((st.Name, best, how));
            }
            return list;
        }

        public static Kind? KindOf(string stage) =>
            stage.StartsWith("Pure lateral force Fy0") ? Kind.Fy : stage.StartsWith("Aligning") ? Kind.Mz : stage.StartsWith("Pure longitudinal") ? Kind.Fx
            : stage.StartsWith("Combined: Fx") ? Kind.CombinedFx : stage.StartsWith("Combined: Fy") ? Kind.CombinedFy : (Kind?)null;
        public static List<TyrePoint> PointsFor(TyreBins b, Kind k) => k == Kind.Fy || k == Kind.Mz ? b.Lateral : k == Kind.Fx ? b.Longitudinal : b.Combined;

        /// <summary>The quantity a stage fits.</summary>
        public enum Kind { Fy, Mz, Fx, CombinedFx, CombinedFy }

        /// <summary>Model value for a point, in the fitter's convention (Fx positive for positive slip ratio in the data's own sense).</summary>
        public static double Model(Pac2002 m, TyrePoint p, Kind k)
        {
            switch (k)
            {
                case Kind.Fy: return m.Fy0(p.Alpha, p.Gamma, p.Fz);
                case Kind.Mz: return m.Mz0(p.Alpha, p.Gamma, p.Fz);
                case Kind.Fx: return m.Fx0(p.Kappa, p.Gamma, p.Fz);
                default:
                    {
                        m.Method = CombinedSlip.MagicFormula;
                        m.Combined(m.SignX * p.Kappa, p.Alpha, p.Gamma, p.Fz, out double fx, out double fy, out _);
                        return k == Kind.CombinedFx ? m.SignX * fx : fy;
                    }
            }
        }
        public static double Measured(TyrePoint p, Kind k) => k == Kind.Fy || k == Kind.CombinedFy ? p.Fy : k == Kind.Mz ? p.Mz : p.Fx;

        public static double Rms(Pac2002 m, IList<TyrePoint> pts, Kind k)
        {
            if (pts.Count == 0) return 0;
            double s = 0; foreach (var p in pts) { double e = Model(m, p, k) - Measured(p, k); s += e * e; }
            return Math.Sqrt(s / pts.Count);
        }

        static void Stage(TyreFitResult res, string name, List<TyrePoint> pts, Spec[] spec, Need have, Dictionary<string, double> guess, Dictionary<string, double> P,
            Kind kind, TyreFitOptions o, Random rng, CancellationToken ct, bool report = true)
        {
            var free = spec.Where(s => (s.Need & ~have) == 0).ToArray();
            var held = spec.Where(s => (s.Need & ~have) != 0).ToArray();
            foreach (var s in held) P[s.Key] = s.Key == "PKY2" ? 1.5 : s.Init;  // with one load level PKY2 and PKY1 trade off: hold PKY2
            int n = free.Length, m = pts.Count;
            double r0 = P["UNLOADED_RADIUS"];
            // one residual function per start (each with its own working file), so the starts run in parallel
            Func<TirFile, Func<double[], double[], bool>> make = tf => (x, r) =>
            {
                for (int j = 0; j < n; j++) tf.P[free[j].Key] = x[j];
                Pac2002 mod;
                try { mod = new Pac2002(tf); } catch { return false; }
                for (int i = 0; i < m; i++)
                {
                    var p = pts[i];
                    double scale = kind == Kind.Mz ? Math.Max(50, p.Fz) * r0 : Math.Max(50, p.Fz);
                    r[i] = (Model(mod, p, kind) - Measured(p, kind)) / scale;
                }
                return true;
            };
            var lo = free.Select(s => s.Lo).ToArray(); var hi = free.Select(s => s.Hi).ToArray(); var typ = free.Select(s => s.Typ).ToArray();
            var x0 = free.Select(s => guess != null && guess.ContainsKey(s.Key) ? guess[s.Key] : P.ContainsKey(s.Key) && P[s.Key] != 0 ? P[s.Key] : s.Init).ToArray();
            for (int j = 0; j < n; j++) x0[j] = Clamp(x0[j], lo[j], hi[j]);
            var starts = new List<double[]> { x0 };
            for (int k = 1; k <= o.Starts; k++)
            {
                var xs = (double[])x0.Clone();
                for (int j = 0; j < n; j++) xs[j] = Clamp(xs[j] + (rng.NextDouble() * 2 - 1) * 0.5 * Math.Max(Math.Abs(xs[j]), typ[j]), lo[j], hi[j]);
                starts.Add(xs);
            }
            var runs = new LmResult[starts.Count];
            System.Threading.Tasks.Parallel.For(0, starts.Count, new System.Threading.Tasks.ParallelOptions { CancellationToken = ct }, k =>
            {
                var tf = new TirFile { P = new Dictionary<string, double>(P, StringComparer.OrdinalIgnoreCase) };
                runs[k] = LevenbergMarquardt.Solve(make(tf), m, starts[k], lo, hi, typ, new LmOptions { MaxIterations = 400 }, ct);
            });
            LmResult best = runs.OrderBy(r => r.Cost).First();
            var tir = new TirFile { P = new Dictionary<string, double>(P, StringComparer.OrdinalIgnoreCase) };
            for (int j = 0; j < n; j++) P[free[j].Key] = best.X[j];
            if (!report) return;
            var st = new FitStage { Name = name, Points = m, Solver = $"{best.Message}, {best.Iterations} iterations, best of {o.Starts + 1} starts" };
            for (int j = 0; j < n; j++) tir.P[free[j].Key] = best.X[j];
            var model = new Pac2002(tir);
            st.Rms = Rms(model, pts, kind);
            double peak = pts.Max(p => Math.Abs(Measured(p, kind)));
            st.RmsPercent = peak > 0 ? 100 * st.Rms / peak : 0;
            for (int j = 0; j < n; j++)
            {
                st.Fitted.Add((free[j].Key, best.X[j], best.StdErr[j]));
                bool atBound = best.X[j] <= lo[j] + 1e-9 * typ[j] || best.X[j] >= hi[j] - 1e-9 * typ[j];
                if (atBound) st.Notes.Add($"{free[j].Key} ended on its bound ({best.X[j].ToString("G4", CultureInfo.InvariantCulture)}).");
                else if (double.IsNaN(best.StdErr[j]) || best.StdErr[j] > 2 * Math.Max(Math.Abs(best.X[j]), 0.1 * typ[j]))
                    st.Notes.Add($"{free[j].Key} is barely determined by the data.");
            }
            foreach (var s in held) st.Held.Add(s.Key);
            res.Stages.Add(st);
        }

        static Spec[] Signed(Spec[] spec, string key, double sign) => spec.Select(s =>
            s.Key != key || sign > 0 ? s : new Spec(s.Key, -s.Init, -s.Hi, -s.Lo, s.Typ, s.Need)).ToArray();

        /// <summary>The tested load nearest the middle of the tested range, rounded to 10 N.</summary>
        static double NominalLoad(double[] levels)
        {
            double mid = 0.5 * (levels.Min() + levels.Max());
            return Math.Round(levels.OrderBy(l => Math.Abs(l - mid)).First() / 10) * 10;
        }

        /// <summary>Least-squares slope of y on x through the points with |x| below lim.</summary>
        static double Slope(IList<TyrePoint> pts, Func<TyrePoint, double> x, Func<TyrePoint, double> y, double lim)
        {
            var s = pts.Where(p => Math.Abs(x(p)) <= lim).ToList();
            if (s.Count < 3) s = pts.OrderBy(p => Math.Abs(x(p))).Take(Math.Min(pts.Count, 10)).ToList();
            if (s.Count < 2) return 0;
            double mx = s.Average(x), my = s.Average(y), sxx = s.Sum(p => (x(p) - mx) * (x(p) - mx)), sxy = s.Sum(p => (x(p) - mx) * (y(p) - my));
            return sxx > 0 ? sxy / sxx : 0;
        }

        /// <summary>Peak |force| / Fz at the load level nearest the nominal load (both sides averaged).</summary>
        static double PeakMu(IList<TyrePoint> pts, double fnom, Func<TyrePoint, double> f)
        {
            var lvl = pts.Select(p => p.FzLevel).Distinct().OrderBy(l => Math.Abs(l - fnom)).First();
            var s = pts.Where(p => p.FzLevel == lvl && Math.Abs(p.GammaLevel) < 0.5 * Math.PI / 180).ToList();
            if (s.Count == 0) s = pts.Where(p => p.FzLevel == lvl).ToList();
            double pos = s.Select(p => f(p) / p.Fz).DefaultIfEmpty(0).Max(), neg = -s.Select(p => f(p) / p.Fz).DefaultIfEmpty(0).Min();
            return pos > 0 && neg > 0 ? 0.5 * (pos + neg) : Math.Max(pos, neg);
        }

        static double Clamp(double v, double lo, double hi) => v < lo ? lo : v > hi ? hi : v;
        static double Round(double v, int d) => Math.Round(v, d);

        // ------------------------------------------------------------------ .tir writing
        /// <summary>
        /// Writes a complete PAC2002 file: every coefficient (fitted or held) is written, so nothing stale from a template
        /// survives; only dimensions, vertical stiffness and similar descriptive keys are copied from the template.
        /// </summary>
        static string Write(Dictionary<string, double> P, TirFile tmpl, TyreFitOptions o, TyreFitResult res)
        {
            double T(string k, double def) => tmpl != null && tmpl.Has(k) ? tmpl.Get(k) : def;
            var sb = new StringBuilder();
            string V(double v) => v.ToString("G10", CultureInfo.InvariantCulture);
            void Line(string k, double v, string c = null) => sb.Append(k.PadRight(25)).Append("= ").Append(V(v).PadRight(20)).Append(c != null ? " $" + c : "").Append('\n');
            void Sec(string s) => sb.Append("$").Append(new string('-', 60)).Append(s.ToLowerInvariant()).Append('\n').Append('[').Append(s).Append("]\n");
            sb.Append("[MDI_HEADER]\nFILE_TYPE                = 'tir'\nFILE_VERSION             = 3.0\nFILE_FORMAT              = 'ASCII'\n");
            sb.Append("! PAC2002 fit made with the EastDynamics tyre fitter on ").Append(DateTime.Now.ToString("yyyy-MM-dd", CultureInfo.InvariantCulture)).Append('\n');
            if (!string.IsNullOrWhiteSpace(o.Source)) sb.Append("! Data: ").Append(o.Source.Replace("\n", " ")).Append('\n');
            foreach (var st in res.Stages) sb.Append("! ").Append(st.Name).Append(": ").Append(st.Points).Append(" points, RMS error ").Append(st.Rms.ToString("0.0", CultureInfo.InvariantCulture)).Append(Kind0(st) ).Append(" (").Append(st.RmsPercent.ToString("0.0", CultureInfo.InvariantCulture)).Append(" % of peak)\n");
            if (res.Stages.Count > 0)
            {
                var held = res.Stages.SelectMany(s => s.Held).Distinct().ToList();
                if (held.Count > 0) sb.Append("! Held (not determined by the data): ").Append(string.Join(" ", held)).Append('\n');
            }
            Sec("UNITS");
            sb.Append("LENGTH                   = 'meter'\nFORCE                    = 'newton'\nANGLE                    = 'radians'\nMASS                     = 'kg'\nTIME                     = 'second'\n");
            Sec("MODEL");
            sb.Append("PROPERTY_FILE_FORMAT     = 'PAC2002'\n");
            bool fx = res.Stages.Any(s => s.Name.StartsWith("Pure longitudinal")), com = res.Stages.Any(s => s.Name.StartsWith("Combined"));
            Line("USE_MODE", com ? 4 : fx ? 3 : 2, "4 = combined slip, 3 = uncombined, 2 = lateral only");
            Line("VXLOW", 1);
            Line("LONGVL", P.TryGetValue("LONGVL", out var vl) ? vl : T("LONGVL", 11.1), "Measurement speed (m/s)");
            Sec("DIMENSION");
            Line("UNLOADED_RADIUS", P["UNLOADED_RADIUS"], "Free tyre radius");
            foreach (var k in new[] { "WIDTH", "ASPECT_RATIO", "RIM_RADIUS", "RIM_WIDTH" }) if (tmpl != null && tmpl.Has(k)) Line(k, tmpl.Get(k));
            Sec("VERTICAL");
            Line("FNOMIN", P["FNOMIN"], "Nominal wheel load");
            Line("VERTICAL_STIFFNESS", T("VERTICAL_STIFFNESS", 100000), tmpl != null && tmpl.Has("VERTICAL_STIFFNESS") ? null : "not fitted: placeholder");
            Line("VERTICAL_DAMPING", T("VERTICAL_DAMPING", 100));
            foreach (var k in new[] { "BREFF", "DREFF", "FREFF" }) if (tmpl != null && tmpl.Has(k)) Line(k, tmpl.Get(k));
            if (P.ContainsKey("NOMPRES")) Line("NOMPRES", P["NOMPRES"], "Test pressure (Pa)");
            Sec("LONG_SLIP_RANGE");
            Line("KPUMIN", P.TryGetValue("KPUMIN", out var a1) ? a1 : -0.25); Line("KPUMAX", P.TryGetValue("KPUMAX", out var a2) ? a2 : 0.25);
            Sec("SLIP_ANGLE_RANGE");
            Line("ALPMIN", P.TryGetValue("ALPMIN", out var b1) ? b1 : -0.2618); Line("ALPMAX", P.TryGetValue("ALPMAX", out var b2) ? b2 : 0.2618);
            Sec("INCLINATION_ANGLE_RANGE");
            Line("CAMMIN", P.TryGetValue("CAMMIN", out var c1) ? c1 : -0.07); Line("CAMMAX", P.TryGetValue("CAMMAX", out var c2) ? c2 : 0.07);
            Sec("VERTICAL_FORCE_RANGE");
            Line("FZMIN", P.TryGetValue("FZMIN", out var d1) ? d1 : 100); Line("FZMAX", P.TryGetValue("FZMAX", out var d2) ? d2 : 2000);
            Sec("SCALING_COEFFICIENTS");
            foreach (var k in ScalingKeys) Line(k, 1);
            Sec("LONGITUDINAL_COEFFICIENTS");
            foreach (var s in FxSpec.Concat(CxSpec)) Line(s.Key, P[s.Key]);
            Sec("LATERAL_COEFFICIENTS");
            foreach (var s in FySpec.Concat(CySpec)) Line(s.Key, P[s.Key]);
            foreach (var kv in CyFixed) Line(kv.Item1, P[kv.Item1]);
            Sec("ALIGNING_COEFFICIENTS");
            foreach (var s in MzSpec) Line(s.Key, P[s.Key]);
            return sb.ToString();
        }
        static string Kind0(FitStage st) => st.Name.StartsWith("Aligning") ? " Nm" : " N";

        /// <summary>A readable summary of the fit (for the CLI and the fit dialog).</summary>
        public static string Report(TyreFitResult r)
        {
            var sb = new StringBuilder();
            var b = r.Bins;
            sb.AppendLine($"Data: {b.Used} samples in {b.LoadLevels.Length} loads ({string.Join(", ", b.LoadLevels.Select(l => l.ToString("0")))} N) x {b.GammaLevels.Length} inclinations ({string.Join(", ", b.GammaLevels.Select(g => (g * 180 / Math.PI).ToString("0.0")))} deg)"
                + (double.IsNaN(b.Pressure) ? "" : $", {b.Pressure:0} kPa") + $"; {b.Lateral.Count} lateral, {b.Longitudinal.Count} longitudinal, {b.Combined.Count} combined points.");
            sb.AppendLine($"FNOMIN {r.Values["FNOMIN"]:0} N, unloaded radius {r.Values["UNLOADED_RADIUS"]:0.####} m");
            foreach (var st in r.Stages)
            {
                sb.AppendLine();
                sb.AppendLine($"{st.Name}: {st.Points} points, RMS {st.Rms:0.0}{Kind0(st)} ({st.RmsPercent:0.0} % of peak). {st.Solver}.");
                foreach (var (k, v, e) in st.Fitted) sb.AppendLine($"  {k,-6} = {v,12:G6}   +- {(double.IsNaN(e) ? "?" : e.ToString("G2", CultureInfo.InvariantCulture))}");
                if (st.Held.Count > 0) sb.AppendLine("  held: " + string.Join(" ", st.Held));
                foreach (var n in st.Notes) sb.AppendLine("  note: " + n);
            }
            if (r.Warnings.Count > 0) { sb.AppendLine(); foreach (var w in r.Warnings) sb.AppendLine("! " + w); }
            return sb.ToString();
        }
    }
}
