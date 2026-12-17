// EastDynamics - PAC2002 tyre model.
// Fy and Mz are line-for-line ports of the validated src/tire_model/tire_model.py (pac2002_Fy / pac2002_Mz).
// Fx (pure) and the combined-slip weighting functions follow the standard PAC2002 formulation. A tyre can take Fy / Mz
// from one .tir and Fx from another (e.g. a lateral fit plus a separate Fx model), with user scaling
// factors on top and a choice of combined-slip model: Magic Formula G-functions, friction ellipse in normalised slip,
// friction-ellipse force limit, or independent. Without any Fx fit a documented similarity fallback is used.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.RegularExpressions;
using EastLap.Core;
using EastLap.Model;

namespace EastLap.Tyres
{
    public sealed class TirFile
    {
        public string Name = "";
        public Dictionary<string, double> P = new Dictionary<string, double>(StringComparer.OrdinalIgnoreCase);
        public string Text = "";
        static readonly Regex Line = new Regex(@"^\s*([A-Za-z_][A-Za-z_0-9]*)\s*=\s*([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)", RegexOptions.Compiled);

        public static TirFile Parse(string text, string name = "")
        {
            var t = new TirFile { Name = name, Text = text ?? "" };
            foreach (var raw in t.Text.Replace("\r", "").Split('\n'))
            {
                var line = raw.Trim();
                if (line.Length == 0 || line[0] == '!' || line[0] == '$' || line[0] == '[') continue;
                var m = Line.Match(line);
                if (m.Success)
                {
                    double v; if (double.TryParse(m.Groups[2].Value, NumberStyles.Float, CultureInfo.InvariantCulture, out v)) t.P[m.Groups[1].Value.ToUpperInvariant()] = v;
                }
            }
            return t;
        }
        public static TirFile Load(string path) => Parse(File.ReadAllText(path), Path.GetFileName(path));
        public double Get(string k, double def = 0) { double v; return P.TryGetValue(k, out v) ? v : def; }
        public bool Has(string k) => P.ContainsKey(k);
        public static readonly string[] Required = { "FNOMIN", "PCY1", "PDY1", "PDY2", "PEY1", "PKY1", "PKY2" };
        public List<string> Missing() { var l = new List<string>(); foreach (var k in Required) if (!P.ContainsKey(k)) l.Add(k); return l; }

        /// <summary>Copy with coefficient edits applied. Edits are keyed "prefix:NAME" (prefix Y = lateral file, X = longitudinal file).</summary>
        public TirFile WithEdits(IDictionary<string, double> edits, string prefix)
        {
            var t = new TirFile { Name = Name, Text = Text, P = new Dictionary<string, double>(P, StringComparer.OrdinalIgnoreCase) };
            if (edits != null) foreach (var kv in edits) if (kv.Key.StartsWith(prefix + ":", StringComparison.OrdinalIgnoreCase)) t.P[kv.Key.Substring(prefix.Length + 1).ToUpperInvariant()] = kv.Value;
            return t;
        }

        /// <summary>Replaces (or adds) KEY = value in .tir text, keeping the line's comment. Missing keys are added to the given section.</summary>
        public static string SetInText(string text, string key, double value, string section = null)
        {
            var lines = new List<string>((text ?? "").Replace("\r", "").Split('\n'));
            var rx = new Regex(@"^(\s*)" + Regex.Escape(key) + @"(\s*=\s*)([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)(.*)$", RegexOptions.IgnoreCase);
            string val = value.ToString("G9", CultureInfo.InvariantCulture);
            for (int i = 0; i < lines.Count; i++)
            {
                var m = rx.Match(lines[i]); if (!m.Success) continue;
                string pad = m.Groups[3].Value.Length > val.Length ? new string(' ', m.Groups[3].Value.Length - val.Length) : "";
                lines[i] = m.Groups[1].Value + key + m.Groups[2].Value + val + pad + m.Groups[4].Value; return string.Join("\n", lines);
            }
            string add = key.PadRight(25) + "=  " + val;
            int at = -1;
            if (section != null) for (int i = 0; i < lines.Count; i++) if (lines[i].Trim().StartsWith("[" + section + "]", StringComparison.OrdinalIgnoreCase)) { at = i + 1; break; }
            if (at < 0) lines.Add(add); else lines.Insert(at, add);
            return string.Join("\n", lines);
        }

        /// <summary>Section a PAC2002 coefficient normally lives in (for adding missing keys on export).</summary>
        public static string SectionOf(string k)
        {
            k = k.ToUpperInvariant();
            if (k.StartsWith("L")) return "SCALING_COEFFICIENTS";
            if (k.StartsWith("KPU")) return "LONG_SLIP_RANGE";
            if (k.EndsWith("X1") || k.EndsWith("X2") || k.EndsWith("X3") || k.EndsWith("X4")) { if (k.StartsWith("P") || k.StartsWith("R")) return "LONGITUDINAL_COEFFICIENTS"; }
            if (k.StartsWith("PCY") || k.StartsWith("PDY") || k.StartsWith("PEY") || k.StartsWith("PKY") || k.StartsWith("PHY") || k.StartsWith("PVY") || k.StartsWith("RBY") || k.StartsWith("RCY") || k.StartsWith("REY") || k.StartsWith("RHY") || k.StartsWith("RVY")) return "LATERAL_COEFFICIENTS";
            if (k.StartsWith("Q") && k.Contains("Z")) return "ALIGNING_COEFFICIENTS";
            return null;
        }

        /// <summary>Longitudinal keys taken from the Fx source when Fy and Fx come from different files.</summary>
        public static readonly string[] LongKeys = { "PCX1", "PDX1", "PDX2", "PDX3", "PEX1", "PEX2", "PEX3", "PEX4", "PKX1", "PKX2", "PKX3", "PHX1", "PHX2", "PVX1", "PVX2", "RBX1", "RBX2", "RCX1", "REX1", "REX2", "RHX1", "KPUMIN", "KPUMAX" };
        public static readonly string[] LongScaleKeys = { "LCX", "LMUX", "LEX", "LKX", "LHX", "LVX", "LXAL", "LGAX" };
    }

    /// <summary>Fallback settings for .tir files without longitudinal / combined data.</summary>
    public sealed class TyreFallback
    {
        /// <summary>Peak longitudinal friction as a fraction of the peak lateral friction at the same load (Fx from Fy similarity).</summary>
        public double MuXOverMuY = 0.95;
        /// <summary>Slip ratio at peak longitudinal force (sets the slip stiffness).</summary>
        public double PeakSlipRatio = 0.12;
        public double Cx = 1.6;
        public double Ex = 0.0;
    }

    public sealed class Pac2002
    {
        public readonly string Name;
        /// <summary>Source files: lateral (Fy, Mz) and longitudinal (Fx). LongName is "" when Fx comes from the lateral file or the fallback.</summary>
        public readonly string LatName, LongName;
        // scaling
        public double LFZO = 1, LFZOX = 1, LCX = 1, LMUX = 1, LEX = 1, LKX = 1, LHX = 1, LVX = 1, LXAL = 1, LCY = 1, LMUY = 1, LEY = 1, LKY = 1, LHY = 1, LVY = 1, LGAY = 1, LKYG = 1, LTR = 1, LRES = 1, LYKA = 1, LVYKA = 1;
        // lateral
        double PCY1, PDY1, PDY2, PDY3, PEY1, PEY2, PEY3, PEY4, PKY1, PKY2, PKY3, PHY1, PHY2, PHY3, PVY1, PVY2, PVY3, PVY4;
        // aligning
        double QBZ1, QBZ2, QBZ3, QBZ4, QBZ5, QBZ9, QBZ10, QCZ1, QDZ1, QDZ2, QDZ3, QDZ4, QDZ6, QDZ7, QDZ8, QDZ9, QEZ1, QEZ2, QEZ3, QEZ4, QEZ5, QHZ1, QHZ2, QHZ3, QHZ4;
        // longitudinal
        double PCX1, PDX1, PDX2, PDX3, PEX1, PEX2, PEX3, PEX4, PKX1, PKX2, PKX3, PHX1, PHX2, PVX1, PVX2;
        // combined
        double RBX1, RBX2, RCX1, REX1, REX2, RHX1, RBY1, RBY2, RBY3, RCY1, REY1, REY2, RHY1, RHY2, RVY1, RVY2, RVY3, RVY4, RVY5, RVY6;
        public double FNOMIN, FNOMINX, UnloadedRadius, VerticalStiffness, VerticalDamping, FZMIN, FZMAX, CAMMIN, CAMMAX, ALPMIN, ALPMAX, KPUMIN, KPUMAX;
        /// <summary>HasLongitudinal: a PAC2002 Fx fit is used. HasCombinedX / Y: Fx-with-slip-angle / Fy-with-slip-ratio reduction terms exist.</summary>
        public bool HasLongitudinal, HasCombinedX, HasCombinedY;
        public bool HasCombined => HasCombinedX && HasCombinedY;
        public TyreFallback Fallback = new TyreFallback();
        /// <summary>Combined-slip method, friction-ellipse exponent and reference slips (0 = automatic).</summary>
        public CombinedSlip Method = CombinedSlip.Auto;
        public double EllipseN = 2.0, RefKappaOverride = 0, RefAlphaOverride = 0;
        /// <summary>+1 if the Fx fit gives positive force for positive slip ratio (driving).</summary>
        public int SignX = 1;

        public Pac2002(TirFile t) : this(t, null, null, false) { }

        /// <summary>
        /// Composite tyre: lateral force and aligning moment from <paramref name="lat"/>, longitudinal force (and its combined-slip terms)
        /// from <paramref name="lon"/> (null = the lateral file's own Fx). User scaling multiplies the files' own L-factors.
        /// </summary>
        public Pac2002(TirFile lat, TirFile lon, TyreScaling sc, bool forceFallback)
        {
            var t = lat; var x = lon ?? lat;
            Name = lat.Name; LatName = lat.Name; LongName = lon != null && lon.Name != lat.Name ? lon.Name : "";
            Func<string, double> g = k => t.Get(k, 0); Func<string, double> s = k => t.Get(k, 1);
            Func<string, double> gx = k => x.Get(k, 0); Func<string, double> sx = k => x.Get(k, 1);
            LFZO = s("LFZO"); LFZOX = sx("LFZO");
            LCX = sx("LCX"); LMUX = sx("LMUX"); LEX = sx("LEX"); LKX = sx("LKX"); LHX = sx("LHX"); LVX = sx("LVX"); LXAL = sx("LXAL");
            LCY = s("LCY"); LMUY = s("LMUY"); LEY = s("LEY"); LKY = s("LKY"); LHY = s("LHY"); LVY = s("LVY"); LGAY = s("LGAY"); LKYG = s("LKYG"); LTR = s("LTR"); LRES = s("LRES"); LYKA = s("LYKA"); LVYKA = s("LVYKA");
            PCY1 = g("PCY1"); PDY1 = g("PDY1"); PDY2 = g("PDY2"); PDY3 = g("PDY3"); PEY1 = g("PEY1"); PEY2 = g("PEY2"); PEY3 = g("PEY3"); PEY4 = g("PEY4");
            PKY1 = g("PKY1"); PKY2 = g("PKY2"); PKY3 = g("PKY3"); PHY1 = g("PHY1"); PHY2 = g("PHY2"); PHY3 = g("PHY3"); PVY1 = g("PVY1"); PVY2 = g("PVY2"); PVY3 = g("PVY3"); PVY4 = g("PVY4");
            QBZ1 = g("QBZ1"); QBZ2 = g("QBZ2"); QBZ3 = g("QBZ3"); QBZ4 = g("QBZ4"); QBZ5 = g("QBZ5"); QBZ9 = g("QBZ9"); QBZ10 = g("QBZ10"); QCZ1 = g("QCZ1");
            QDZ1 = g("QDZ1"); QDZ2 = g("QDZ2"); QDZ3 = g("QDZ3"); QDZ4 = g("QDZ4"); QDZ6 = g("QDZ6"); QDZ7 = g("QDZ7"); QDZ8 = g("QDZ8"); QDZ9 = g("QDZ9");
            QEZ1 = g("QEZ1"); QEZ2 = g("QEZ2"); QEZ3 = g("QEZ3"); QEZ4 = g("QEZ4"); QEZ5 = g("QEZ5"); QHZ1 = g("QHZ1"); QHZ2 = g("QHZ2"); QHZ3 = g("QHZ3"); QHZ4 = g("QHZ4");
            PCX1 = gx("PCX1"); PDX1 = gx("PDX1"); PDX2 = gx("PDX2"); PDX3 = gx("PDX3"); PEX1 = gx("PEX1"); PEX2 = gx("PEX2"); PEX3 = gx("PEX3"); PEX4 = gx("PEX4");
            PKX1 = gx("PKX1"); PKX2 = gx("PKX2"); PKX3 = gx("PKX3"); PHX1 = gx("PHX1"); PHX2 = gx("PHX2"); PVX1 = gx("PVX1"); PVX2 = gx("PVX2");
            RBX1 = gx("RBX1"); RBX2 = gx("RBX2"); RCX1 = gx("RCX1"); REX1 = gx("REX1"); REX2 = gx("REX2"); RHX1 = gx("RHX1");
            // Fy-with-kappa terms: from whichever file carries them (lateral preferred)
            var y = Math.Abs(t.Get("RBY1")) > 1e-9 || Math.Abs(x.Get("RBY1")) < 1e-9 ? t : x;
            RBY1 = y.Get("RBY1"); RBY2 = y.Get("RBY2"); RBY3 = y.Get("RBY3"); RCY1 = y.Get("RCY1"); REY1 = y.Get("REY1"); REY2 = y.Get("REY2"); RHY1 = y.Get("RHY1"); RHY2 = y.Get("RHY2");
            RVY1 = y.Get("RVY1"); RVY2 = y.Get("RVY2"); RVY3 = y.Get("RVY3"); RVY4 = y.Get("RVY4"); RVY5 = y.Get("RVY5"); RVY6 = y.Get("RVY6");
            FNOMIN = t.Get("FNOMIN", 650); FNOMINX = x.Get("FNOMIN", FNOMIN);
            UnloadedRadius = t.Get("UNLOADED_RADIUS", 0.2042); VerticalStiffness = t.Get("VERTICAL_STIFFNESS", 90000); VerticalDamping = t.Get("VERTICAL_DAMPING", 100);
            FZMIN = t.Get("FZMIN", 100); FZMAX = t.Get("FZMAX", 2000); CAMMIN = t.Get("CAMMIN", 0); CAMMAX = t.Get("CAMMAX", 0.07);
            ALPMIN = t.Get("ALPMIN", -15 * Geo.Deg); ALPMAX = t.Get("ALPMAX", 15 * Geo.Deg); KPUMIN = x.Get("KPUMIN", -0.15); KPUMAX = x.Get("KPUMAX", 0.15);
            if (sc != null)
            {
                LFZO *= sc.LFZO; LFZOX *= sc.LFZO;
                LMUY *= sc.LMUY; LKY *= sc.LKY; LCY *= sc.LCY; LEY *= sc.LEY; LHY *= sc.LHY; LVY *= sc.LVY; LGAY *= sc.LGAY; LKYG *= sc.LKYG;
                LMUX *= sc.LMUX; LKX *= sc.LKX; LCX *= sc.LCX; LEX *= sc.LEX; LHX *= sc.LHX; LVX *= sc.LVX;
                LXAL *= sc.LXAL; LYKA *= sc.LYKA; LVYKA *= sc.LVYKA; LTR *= sc.LTR; LRES *= sc.LRES;
            }
            HasLongitudinal = !forceFallback && Math.Abs(PDX1) > 0.2 && Math.Abs(PCX1) > 0.1 && Math.Abs(PKX1) > 1e-6;
            HasCombinedX = HasLongitudinal && Math.Abs(RBX1) > 1e-9 && Math.Abs(RCX1) > 1e-9;
            HasCombinedY = Math.Abs(RBY1) > 1e-9 && Math.Abs(RCY1) > 1e-9;
            // Orientation of the fit relative to the vehicle (y left, z up): sign of cornering stiffness and of camber thrust.
            double h = 1e-3;
            SignC = Math.Sign(Fy0(h, 0, FNOMIN) - Fy0(-h, 0, FNOMIN)); if (SignC == 0) SignC = 1;
            double thrust = Fy0(0, 2 * Geo.Deg, FNOMIN) - Fy0(0, 0, FNOMIN);
            CamberT = Math.Sign(thrust) == SignC || thrust == 0 ? 1 : -1;
            if (HasLongitudinal) { SignX = Math.Sign(Fx0(0.05, 0, FNOMINX) - Fx0(-0.05, 0, FNOMINX)); if (SignX == 0) SignX = 1; }
        }

        /// <summary>Coefficients for the C++ core, in the order of ED_TYRE_FIELDS (native/src/tyre.hpp).</summary>
        internal double[] NativeCoefficients() => new double[]
        {
            LFZO, LFZOX, LCX, LMUX, LEX, LKX, LHX, LVX, LXAL, LCY, LMUY, LEY, LKY, LHY, LVY, LGAY, LKYG, LTR, LRES, LYKA, LVYKA,
            PCY1, PDY1, PDY2, PDY3, PEY1, PEY2, PEY3, PEY4, PKY1, PKY2, PKY3, PHY1, PHY2, PHY3, PVY1, PVY2, PVY3, PVY4,
            QBZ1, QBZ2, QBZ3, QBZ4, QBZ5, QBZ9, QBZ10, QCZ1, QDZ1, QDZ2, QDZ3, QDZ4, QDZ6, QDZ7, QDZ8, QDZ9,
            QEZ1, QEZ2, QEZ3, QEZ4, QEZ5, QHZ1, QHZ2, QHZ3, QHZ4,
            PCX1, PDX1, PDX2, PDX3, PEX1, PEX2, PEX3, PEX4, PKX1, PKX2, PKX3, PHX1, PHX2, PVX1, PVX2,
            RBX1, RBX2, RCX1, REX1, REX2, RHX1, RBY1, RBY2, RBY3, RCY1, REY1, REY2, RHY1, RHY2,
            RVY1, RVY2, RVY3, RVY4, RVY5, RVY6,
            FNOMIN, FNOMINX, UnloadedRadius,
            HasLongitudinal ? 1 : 0, HasCombinedX ? 1 : 0, HasCombinedY ? 1 : 0,
            Fallback.MuXOverMuY, Fallback.PeakSlipRatio, Fallback.Cx, Fallback.Ex,
            (int)EffectiveMethod, EllipseN, SignX, SignC, CamberT, GripScale, AlphaRef, KappaRef
        };

        /// <summary>+1 if the fit gives positive Fy for positive slip angle (ISO-like), -1 if negative (SAE-like, e.g. TTC/SES files).</summary>
        public readonly int SignC;
        /// <summary>+1 if positive inclination in the fit means top leaning toward the cornering force at positive slip.</summary>
        public readonly int CamberT;

        /// <summary>The combined-slip method actually used (Auto resolved against the available coefficients).</summary>
        public CombinedSlip EffectiveMethod => Method == CombinedSlip.Auto ? (HasLongitudinal && HasCombined ? CombinedSlip.MagicFormula : CombinedSlip.EllipseSlip)
            : Method == CombinedSlip.MagicFormula && !HasCombinedX && !HasCombinedY ? CombinedSlip.EllipseSlip : Method;

        /// <summary>
        /// Forces in the vehicle wheel frame (x along wheel heading, y left, z up) for a LEFT or RIGHT wheel.
        /// alphaIso = atan(-Vy/|Vx|); camberVeh in rad, negative = top inboard (vehicle convention).
        /// The fit is treated as the canonical right tyre and mirrored for the left wheel.
        /// </summary>
        public void VehicleForces(bool left, double kappa, double alphaIso, double camberVeh, double Fz, out double fx, out double fy, out double mz)
        {
            double gTir = -CamberT * camberVeh;
            double a = left ? -alphaIso : alphaIso;
            double Fx, Fy, Mz; Combined(kappa, a, gTir, Fz, out Fx, out Fy, out Mz);
            fx = Fx; fy = SignC * Fy; mz = SignC * Mz;
            if (left) { fy = -fy; mz = -mz; }
        }

        /// <summary>Global friction scaling (track correlation) applied to both directions.</summary>
        public double GripScale = 1.0;

        /// <summary>PAC2002 lateral force; port of pac2002_Fy (with LFZO). alpha, gamma in rad; Fz in N. gamma follows the .tir convention.</summary>
        public double Fy0(double alpha, double gamma, double Fz)
        {
            double Fz0 = FNOMIN * LFZO, dfz = (Fz - Fz0) / Fz0;
            double Cy = PCY1 * LCY;
            double muy = (PDY1 + PDY2 * dfz) * (1 - PDY3 * gamma * gamma) * LMUY;
            double Dy = muy * Fz;
            double Ey = (PEY1 + PEY2 * dfz) * (1 - (PEY3 + PEY4 * gamma) * Math.Sign(alpha)) * LEY;
            if (Ey > 1.0) Ey = 1.0;
            double Kya = PKY1 * Fz0 * Math.Sin(2 * Math.Atan(Fz / (PKY2 * Fz0 + 1e-9))) * (1 - PKY3 * Math.Abs(gamma)) * LKY;
            double By = Kya / (Cy * Dy + 1e-9);
            double Shy = (PHY1 + PHY2 * dfz) * LHY + PHY3 * gamma * LKYG;
            double Svy = Fz * ((PVY1 + PVY2 * dfz) * LVY + (PVY3 + PVY4 * dfz) * gamma * LGAY);
            double ay = alpha + Shy, Ba = By * ay;
            return Dy * Math.Sin(Cy * Math.Atan(Ba - Ey * (Ba - Math.Atan(Ba)))) + Svy;
        }

        /// <summary>Cornering stiffness BCD (N/rad, .tir sign) at a load and inclination.</summary>
        public double Kya(double gamma, double Fz) { double Fz0 = FNOMIN * LFZO; return PKY1 * Fz0 * Math.Sin(2 * Math.Atan(Fz / (PKY2 * Fz0 + 1e-9))) * (1 - PKY3 * Math.Abs(gamma)) * LKY; }

        /// <summary>Peak lateral friction coefficient (Dy/Fz, .tir sign) used by combined-slip weighting.</summary>
        public double MuY(double gamma, double Fz) { double dfz = (Fz - FNOMIN * LFZO) / (FNOMIN * LFZO); return (PDY1 + PDY2 * dfz) * (1 - PDY3 * gamma * gamma) * LMUY; }

        /// <summary>Peak longitudinal friction coefficient (positive) of the PAC2002 fit or the similarity fallback.</summary>
        public double MuX(double gamma, double Fz)
        {
            if (!HasLongitudinal) return Math.Abs(MuY(0, Fz)) * Fallback.MuXOverMuY * LMUX;
            double Fz0 = FNOMINX * LFZOX, dfz = (Fz - Fz0) / Fz0;
            return Math.Abs((PDX1 + PDX2 * dfz) * (1 - PDX3 * gamma * gamma) * LMUX);
        }

        /// <summary>PAC2002 aligning moment, pure lateral; port of pac2002_Mz.</summary>
        public double Mz0(double alpha, double gamma, double Fz)
        {
            double Fz0 = FNOMIN * LFZO, R0 = UnloadedRadius, dfz = (Fz - Fz0) / Fz0;
            double Cy = PCY1 * LCY, muy = (PDY1 + PDY2 * dfz) * (1 - PDY3 * gamma * gamma) * LMUY, Dy = muy * Fz;
            double Kya = PKY1 * Fz0 * Math.Sin(2 * Math.Atan(Fz / (PKY2 * Fz0 + 1e-9))) * (1 - PKY3 * Math.Abs(gamma)) * LKY;
            double By = Kya / (Cy * Dy + 1e-9);
            double Shy = (PHY1 + PHY2 * dfz) * LHY + PHY3 * gamma * LKYG;
            double fy0 = Fy0(alpha, gamma, Fz);
            double SHt = QHZ1 + QHZ2 * dfz + (QHZ3 + QHZ4 * dfz) * gamma, alphat = alpha + SHt;
            double Bt = (QBZ1 + QBZ2 * dfz + QBZ3 * dfz * dfz) * (1 + QBZ4 * gamma + QBZ5 * Math.Abs(gamma));
            double Ct = QCZ1 * LTR;
            double Dt = R0 * (Fz / Fz0) * (QDZ1 + QDZ2 * dfz) * (1 + (QDZ3 + QDZ4 * gamma) * gamma) * LTR;
            double Et = (QEZ1 + QEZ2 * dfz + QEZ3 * dfz * dfz) * (1 + (QEZ4 + QEZ5 * gamma) * (2 / Math.PI) * Math.Atan(Bt * Ct * alphat));
            if (Et > 1) Et = 1;
            double trail = Dt * Math.Cos(Ct * Math.Atan(Bt * alphat - Et * (Bt * alphat - Math.Atan(Bt * alphat)))) * Math.Cos(alpha);
            double Br = QBZ9 * LKY / LMUY + QBZ10 * By * Cy;
            double alphar = alpha + Shy;
            double Dr = Fz * R0 * ((QDZ6 + QDZ7 * dfz) + (QDZ8 + QDZ9 * dfz) * gamma) * LRES;
            double Mzr = Dr * Math.Cos(Math.Atan(Br * alphar));
            return -trail * fy0 + Mzr;
        }

        /// <summary>Pure longitudinal force in the file's own slip convention. Uses PAC2002 coefficients when present, otherwise the similarity fallback.</summary>
        public double Fx0(double kappa, double gamma, double Fz)
        {
            if (HasLongitudinal)
            {
                double Fz0 = FNOMINX * LFZOX, dfz = (Fz - Fz0) / Fz0;
                double Cx = PCX1 * LCX, mux = (PDX1 + PDX2 * dfz) * (1 - PDX3 * gamma * gamma) * LMUX, Dx = mux * Fz;
                double Kx = Fz * (PKX1 + PKX2 * dfz) * Math.Exp(PKX3 * dfz) * LKX;
                double Bx = Kx / (Cx * Dx + 1e-9);
                double SHx = (PHX1 + PHX2 * dfz) * LHX, SVx = Fz * (PVX1 + PVX2 * dfz) * LVX * LMUX;
                double kx = kappa + SHx;
                double Ex = (PEX1 + PEX2 * dfz + PEX3 * dfz * dfz) * (1 - PEX4 * Math.Sign(kx)) * LEX; if (Ex > 1) Ex = 1;
                double b = Bx * kx;
                return Dx * Math.Sin(Cx * Math.Atan(b - Ex * (b - Math.Atan(b)))) + SVx;
            }
            else
            {
                var f = Fallback; double mux = Math.Abs(MuY(0, Fz)) * f.MuXOverMuY * LMUX, Dx = mux * Fz, Cx = f.Cx * LCX;
                double Ex = Math.Min(f.Ex * LEX, 1);
                double Bx = Math.Tan(Math.PI / (2 * f.Cx)) / Math.Max(1e-3, f.PeakSlipRatio) * LKX / LCX, b = Bx * kappa;
                return Dx * Math.Sin(Cx * Math.Atan(b - Ex * (b - Math.Atan(b))));
            }
        }

        /// <summary>Pure longitudinal force in the vehicle convention (positive slip ratio = driving = positive Fx).</summary>
        public double FxPure(double kappa, double gamma, double Fz) => SignX > 0 ? Fx0(kappa, gamma, Fz) : -Fx0(-kappa, gamma, Fz);

        /// <summary>Longitudinal slip stiffness dFx/dkappa at zero slip (vehicle convention, N per unit slip).</summary>
        public double Kx(double gamma, double Fz)
        {
            double h = 1e-4; return (FxPure(h, gamma, Fz) - FxPure(-h, gamma, Fz)) / (2 * h);
        }

        double refAlpha = double.NaN, refKappa = double.NaN;
        /// <summary>Slip angle (rad) that normalises the slip ellipse: the override, or where |Fy| first reaches 99 % of its peak within the fitted range at nominal load.</summary>
        public double AlphaRef
        {
            get
            {
                if (RefAlphaOverride > 0) return RefAlphaOverride;
                if (double.IsNaN(refAlpha))
                {
                    double amax = Stats.Clamp(Math.Max(Math.Abs(ALPMIN), Math.Abs(ALPMAX)), 8 * Geo.Deg, 25 * Geo.Deg); int n = 250;
                    var f = new double[n + 1]; double best = 0;
                    for (int i = 1; i <= n; i++) { double a = amax * i / n; f[i] = 0.5 * (Math.Abs(Fy0(a, 0, FNOMIN)) + Math.Abs(Fy0(-a, 0, FNOMIN))); best = Math.Max(best, f[i]); }
                    refAlpha = amax; for (int i = 1; i <= n; i++) if (f[i] >= 0.99 * best) { refAlpha = amax * i / n; break; }
                }
                return refAlpha;
            }
        }
        /// <summary>
        /// Slip ratio that normalises the slip ellipse: the override, or the brush-model value tan(AlphaRef) x (Dx / Kx) / (Dy / Ky)
        /// at nominal load, i.e. both slips are measured in units of "slip to saturate at the initial stiffness". Only the ratio
        /// KappaRef / tan(AlphaRef) changes the combined result, so this keeps the interaction tied to the measured stiffnesses.
        /// </summary>
        public double KappaRef
        {
            get
            {
                if (RefKappaOverride > 0) return RefKappaOverride;
                if (double.IsNaN(refKappa))
                {
                    double fx = HasLongitudinal ? FNOMINX : FNOMIN, fy = FNOMIN;
                    double kx = Math.Abs(Kx(0, fx)), ky = Math.Abs(Kya(0, fy)), dx = MuX(0, fx) * fx, dy = Math.Abs(MuY(0, fy)) * fy;
                    refKappa = kx > 1e-6 && ky > 1e-6 && dy > 1e-6 ? Math.Tan(AlphaRef) * (dx / kx) / (dy / ky) : 0.12;
                    refKappa = Stats.Clamp(refKappa, 0.02, 0.5);
                }
                return refKappa;
            }
        }
        /// <summary>Slip ratio where |Fx| first reaches 99 % of its peak within the fitted range at nominal load (for display).</summary>
        public double KappaPeak
        {
            get
            {
                double kmax = Stats.Clamp(Math.Max(Math.Abs(KPUMIN), Math.Abs(KPUMAX)), 0.1, 0.4); int n = 250; double fz = HasLongitudinal ? FNOMINX : FNOMIN;
                var f = new double[n + 1]; double best = 0;
                for (int i = 1; i <= n; i++) { double k = kmax * i / n; f[i] = 0.5 * (Math.Abs(FxPure(k, 0, fz)) + Math.Abs(FxPure(-k, 0, fz))); best = Math.Max(best, f[i]); }
                for (int i = 1; i <= n; i++) if (f[i] >= 0.99 * best) return kmax * i / n;
                return kmax;
            }
        }
        /// <summary>Kept for compatibility: the ellipse reference slips.</summary>
        public double PeakAlpha => AlphaRef;
        public double PeakKappa => KappaRef;

        /// <summary>Slip angle where the pure lateral force is zero (camber thrust / conicity offset), one Newton step from zero.</summary>
        double AlphaZero(double gamma, double Fz)
        {
            double k = Kya(gamma, Fz); if (Math.Abs(k) < 1e-6) return 0;
            double a = -Fy0(0, gamma, Fz) / k; a -= Fy0(a, gamma, Fz) / k;
            return Math.Abs(a) < 0.2 ? a : 0;
        }
        double KappaZero(double gamma, double Fz)
        {
            double k = Kx(gamma, Fz); if (Math.Abs(k) < 1e-6) return 0;
            double x = -FxPure(0, gamma, Fz) / k; x -= FxPure(x, gamma, Fz) / k;
            return Math.Abs(x) < 0.1 ? x : 0;
        }

        static double Pow(double x, double n) => n == 2 ? x * x : Math.Pow(x, n);
        static double Root(double x, double n) => n == 2 ? Math.Sqrt(x) : Math.Pow(x, 1 / n);
        /// <summary>Share left in one direction when the other uses fraction r of its peak: (1 - r^n)^(1/n).</summary>
        double Left(double r, double n) { r = Math.Min(1, Math.Abs(r)); return Root(Math.Max(0, 1 - Pow(r, n)), n); }

        /// <summary>
        /// Combined forces in the tyre's own (.tir) lateral convention with Fx in the vehicle convention (positive = driving).
        /// kappa: slip ratio; alpha: slip angle (rad); gamma: inclination (rad). GripScale is applied to Fx and Fy.
        /// </summary>
        public void Combined(double kappa, double alpha, double gamma, double Fz, out double Fx, out double Fy, out double Mz)
        {
            if (Fz <= 0) { Fx = Fy = Mz = 0; return; }
            double n = Math.Max(1.0, EllipseN);
            switch (EffectiveMethod)
            {
                case CombinedSlip.Independent:
                    Fx = FxPure(kappa, gamma, Fz) * GripScale; Fy = Fy0(alpha, gamma, Fz) * GripScale; Mz = Mz0(alpha, gamma, Fz); return;
                case CombinedSlip.EllipseForce:
                    {
                        double fx = FxPure(kappa, gamma, Fz), fy = Fy0(alpha, gamma, Fz);
                        double dx = Math.Max(1e-6, MuX(gamma, Fz) * Fz), dy = Math.Max(1e-6, Math.Abs(MuY(gamma, Fz)) * Fz);
                        double r = Root(Pow(Math.Abs(fx) / dx, n) + Pow(Math.Abs(fy) / dy, n), n), sc = r > 1 ? 1 / r : 1;
                        Fx = fx * sc * GripScale; Fy = fy * sc * GripScale; Mz = Mz0(alpha, gamma, Fz) * sc; return;
                    }
                case CombinedSlip.MagicFormula:
                    {
                        double fx0 = FxPure(kappa, gamma, Fz), fy0 = Fy0(alpha, gamma, Fz);
                        double fxc, fyc, mzf;
                        if (HasCombinedX)
                        {
                            double dfzx = (Fz - FNOMINX * LFZOX) / (FNOMINX * LFZOX), kf = SignX * kappa;
                            double Bxa = RBX1 * Math.Cos(Math.Atan(RBX2 * kf)) * LXAL, Cxa = RCX1, Exa = Math.Min(1, REX1 + REX2 * dfzx), SHxa = RHX1, as_ = alpha + SHxa;
                            double Gxa = Math.Cos(Cxa * Math.Atan(Bxa * as_ - Exa * (Bxa * as_ - Math.Atan(Bxa * as_)))) / Math.Cos(Cxa * Math.Atan(Bxa * SHxa - Exa * (Bxa * SHxa - Math.Atan(Bxa * SHxa))));
                            fxc = Math.Max(0, Gxa) * fx0;
                        }
                        else fxc = fx0 * Left(fy0 / Math.Max(1e-6, Math.Abs(MuY(gamma, Fz)) * Fz), n);
                        if (HasCombinedY)
                        {
                            double dfz = (Fz - FNOMIN * LFZO) / (FNOMIN * LFZO), kf = SignX * kappa;
                            double Byk = RBY1 * Math.Cos(Math.Atan(RBY2 * (alpha - RBY3))) * LYKA, Cyk = RCY1, Eyk = Math.Min(1, REY1 + REY2 * dfz), SHyk = RHY1 + RHY2 * dfz, ks = kf + SHyk;
                            double Gyk = Math.Cos(Cyk * Math.Atan(Byk * ks - Eyk * (Byk * ks - Math.Atan(Byk * ks)))) / Math.Cos(Cyk * Math.Atan(Byk * SHyk - Eyk * (Byk * SHyk - Math.Atan(Byk * SHyk))));
                            double DVyk = MuY(gamma, Fz) * Fz * (RVY1 + RVY2 * dfz + RVY3 * gamma) * Math.Cos(Math.Atan(RVY4 * alpha));
                            double SVyk = DVyk * Math.Sin(RVY5 * Math.Atan(RVY6 * kf)) * LVYKA;
                            fyc = Math.Max(0, Gyk) * fy0 + SVyk; mzf = Math.Abs(Gyk);
                        }
                        else { double l = Left(fxc / Math.Max(1e-6, MuX(gamma, Fz) * Fz), n); fyc = fy0 * l; mzf = l; }
                        Fx = fxc * GripScale; Fy = fyc * GripScale; Mz = Mz0(alpha, gamma, Fz) * mzf; return;
                    }
                default:
                    {
                        // Friction ellipse in normalised slip (similarity). Slips are measured from the zero-force slips (camber
                        // thrust, conicity, Svx) so pure-slip behaviour is reproduced exactly and the force is continuous at zero slip.
                        // rho = (|sx|^n + |sy|^n)^(1/n); each pure curve is evaluated at the combined slip and weighted by its share,
                        // so at the limit (Fx / Dx)^n + (Fy / Dy)^n = 1.
                        double a0 = AlphaZero(gamma, Fz), k0 = KappaZero(gamma, Fz);
                        double ap = AlphaRef, kp = KappaRef;
                        double ks = kappa - k0, as_ = alpha - a0;
                        double sx = Math.Abs(ks) / kp, sy = Math.Abs(Math.Tan(as_)) / Math.Tan(ap);
                        if (sx < 1e-12 || sy < 1e-12) { Fx = FxPure(kappa, gamma, Fz) * GripScale; Fy = Fy0(alpha, gamma, Fz) * GripScale; Mz = Mz0(alpha, gamma, Fz); return; }
                        double rho = Root(Pow(sx, n) + Pow(sy, n), n);
                        double kEq = k0 + Math.Sign(ks) * rho * kp;
                        double aEq = a0 + Math.Sign(as_) * Math.Atan(rho * Math.Tan(ap));
                        double wx = sx / rho, wy = sy / rho;
                        Fx = FxPure(kEq, gamma, Fz) * wx * GripScale;
                        Fy = Fy0(aEq, gamma, Fz) * wy * GripScale;
                        Mz = Mz0(aEq, gamma, Fz) * wy;
                        return;
                    }
            }
        }

        /// <summary>Peak |Fy| over the declared slip range at a load and inclination.</summary>
        public double PeakFy(double gamma, double Fz, out double alphaAtPeak, int n = 301)
        {
            double best = 0; alphaAtPeak = 0;
            for (int i = 0; i < n; i++)
            {
                double a = ALPMIN + (ALPMAX - ALPMIN) * i / (n - 1);
                double f = Math.Abs(Fy0(a, gamma, Fz)); if (f > best) { best = f; alphaAtPeak = a; }
            }
            return best;
        }

        /// <summary>One-line description of the sources and the combined method actually used.</summary>
        public string Describe()
        {
            string lon = HasLongitudinal ? (LongName != "" ? "PAC2002 Fx from " + LongName : "PAC2002 Fx from the same file") : $"similarity fallback (mu_x = {Fallback.MuXOverMuY:F2} x mu_y, peak at slip {Fallback.PeakSlipRatio:F2})";
            string m = EffectiveMethod == CombinedSlip.MagicFormula ? "Magic Formula combined slip" + (HasCombinedX && HasCombinedY ? "" : HasCombinedX ? " for Fx, ellipse for Fy (no RBY terms)" : " for Fy, ellipse for Fx (no RBX terms)")
                : EffectiveMethod == CombinedSlip.EllipseSlip ? $"friction ellipse in normalised slip, n = {EllipseN:G3}" : EffectiveMethod == CombinedSlip.EllipseForce ? $"friction ellipse force limit, n = {EllipseN:G3}" : "independent (no interaction)";
            return $"Fy/Mz: {LatName}; Fx: {lon}; combined: {m}";
        }
    }

    /// <summary>Builds the composite tyre models of a vehicle from its tyre setup (lateral file, longitudinal file, edits, scaling, method).</summary>
    public static class TyreFactory
    {
        public static string DefaultText(string text, string fallbackResource) => string.IsNullOrEmpty(text) ? (string.IsNullOrEmpty(fallbackResource) ? "" : Res.Text(fallbackResource) ?? "") : text;
        /// <summary>The vehicle has no lateral .tir for an axle (no tyre is built in).</summary>
        public static string NoTyre(bool front) => $"No tyre model for the {(front ? "front" : "rear")} tyres: load a .tir file (the Tyres editor: Load .tir).";
        /// <summary>True when the axle's tyres have a lateral .tir.</summary>
        public static bool HasModel(TyreSetup t, bool front) => t != null && !string.IsNullOrWhiteSpace(front || !t.RearOwnModel ? t.FrontTirText : t.RearTirText);

        /// <summary>Builds an axle's model; defaultTir names an embedded .tir to use when the setup has none (null in the app: no tyre
        /// is built in, so a vehicle without a .tir gets a clear error instead of a silent stand-in).</summary>
        public static Pac2002 Build(TyreSetup t, bool front, string defaultTir)
        {
            bool f = front || !t.RearOwnModel;
            string latName = f ? t.FrontTirName : t.RearTirName, latText = f ? t.FrontTirText : t.RearTirText;
            string lonName = f ? t.FrontFxTirName : t.RearFxTirName, lonText = f ? t.FrontFxTirText : t.RearFxTirText;
            bool fb = f ? t.FrontFxFallback : t.RearFxFallback;
            var edits = f ? t.FrontEdits : t.RearEdits; var sc = f ? t.FrontScaling : t.RearScaling;
            if (string.IsNullOrEmpty(latText) && !string.IsNullOrEmpty(defaultTir)) { latText = Res.Text(defaultTir) ?? ""; if (string.IsNullOrEmpty(latName)) latName = defaultTir; }
            if (string.IsNullOrWhiteSpace(latText)) throw new InvalidOperationException(NoTyre(f));
            var lat = TirFile.Parse(latText, latName).WithEdits(edits, "Y");
            TirFile lon = null;
            if (!string.IsNullOrEmpty(lonText)) lon = TirFile.Parse(lonText, lonName).WithEdits(edits, "X");
            else if (edits != null && edits.Keys.Any(k => k.StartsWith("X:"))) lon = TirFile.Parse(latText, latName).WithEdits(edits, "X");
            var p = new Pac2002(lat, lon, sc, fb) { GripScale = t.GripScale, Method = t.Combined, EllipseN = t.TyreEllipseExponent, RefKappaOverride = t.RefSlipRatio, RefAlphaOverride = t.RefSlipAngleDeg * Geo.Deg };
            p.Fallback.MuXOverMuY = t.MuXOverMuY; p.Fallback.PeakSlipRatio = t.PeakSlipRatio;
            return p;
        }

        /// <summary>
        /// One PAC2002 .tir that reproduces the composite: the lateral file's text with the longitudinal coefficients of the Fx source,
        /// all coefficient edits, and the user scaling multiplied into the L-factors. notes receives warnings (e.g. different FNOMIN).
        /// </summary>
        public static string ExportCombined(TyreSetup t, bool front, string defaultTir, List<string> notes)
        {
            bool f = front || !t.RearOwnModel;
            string latName = f ? t.FrontTirName : t.RearTirName, latText = f ? t.FrontTirText : t.RearTirText;
            string lonName = f ? t.FrontFxTirName : t.RearFxTirName, lonText = f ? t.FrontFxTirText : t.RearFxTirText;
            var edits = f ? t.FrontEdits : t.RearEdits; var sc = f ? t.FrontScaling : t.RearScaling;
            if (string.IsNullOrEmpty(latText) && !string.IsNullOrEmpty(defaultTir)) { latText = Res.Text(defaultTir) ?? ""; latName = defaultTir; }
            if (string.IsNullOrWhiteSpace(latText)) throw new InvalidOperationException(NoTyre(f));
            var lat = TirFile.Parse(latText, latName).WithEdits(edits, "Y");
            var lon = string.IsNullOrEmpty(lonText) ? TirFile.Parse(latText, latName).WithEdits(edits, "X") : TirFile.Parse(lonText, lonName).WithEdits(edits, "X");
            string txt = latText.Replace("\r", "");
            bool hasFx = Math.Abs(lon.Get("PDX1")) > 0.2 && Math.Abs(lon.Get("PCX1")) > 0.1 && Math.Abs(lon.Get("PKX1")) > 1e-6;
            if (hasFx && Math.Abs(lon.Get("FNOMIN", 1) - lat.Get("FNOMIN", 1)) > 0.01 * Math.Abs(lat.Get("FNOMIN", 1)))
                notes?.Add($"FNOMIN differs ({lat.Get("FNOMIN"):F0} N lateral vs {lon.Get("FNOMIN"):F0} N longitudinal): the exported Fx coefficients are relative to {lat.Get("FNOMIN"):F0} N, so Fx away from nominal load will differ slightly from the app.");
            foreach (var k in TirFile.LongKeys) if (lon.Has(k)) txt = TirFile.SetInText(txt, k, lon.Get(k), TirFile.SectionOf(k));
            foreach (var k in TirFile.LongScaleKeys) if (lon.Has(k)) txt = TirFile.SetInText(txt, k, lon.Get(k), "SCALING_COEFFICIENTS");
            foreach (var kv in edits ?? new Dictionary<string, double>()) if (kv.Key.StartsWith("Y:")) txt = TirFile.SetInText(txt, kv.Key.Substring(2), kv.Value, TirFile.SectionOf(kv.Key.Substring(2)));
            foreach (var k in TyreScaling.Keys)
            {
                bool isLong = Array.IndexOf(TirFile.LongScaleKeys, k) >= 0;
                double fileV = (isLong ? lon : lat).Get(k, 1), v = fileV * sc[k];
                if (Math.Abs(v - 1) > 1e-12 || (isLong ? lon : lat).Has(k)) txt = TirFile.SetInText(txt, k, v, "SCALING_COEFFICIENTS");
            }
            if (hasFx) txt = TirFile.SetInText(txt, "USE_MODE", 4, "MODEL");
            var head = new System.Text.StringBuilder();
            head.AppendLine("! Exported by EastDynamics " + DateTime.Now.ToString("yyyy-MM-dd HH:mm", CultureInfo.InvariantCulture));
            head.AppendLine("! Lateral (Fy, Mz): " + latName);
            head.AppendLine("! Longitudinal (Fx): " + (string.IsNullOrEmpty(lonText) ? latName + " (same file)" : lonName));
            if (edits != null && edits.Count > 0) head.AppendLine("! Coefficient edits: " + string.Join(", ", edits.Select(kv => kv.Key + "=" + kv.Value.ToString("G6", CultureInfo.InvariantCulture))));
            if (!sc.IsIdentity) head.AppendLine("! User scaling multiplied into the L-factors: " + string.Join(", ", TyreScaling.Keys.Where(k => Math.Abs(sc[k] - 1) > 1e-12).Select(k => k + " x" + sc[k].ToString("G4", CultureInfo.InvariantCulture))));
            head.AppendLine($"! Combined-slip method in the app: {t.Combined}, ellipse exponent {t.TyreEllipseExponent:G3}. Grip scale {t.GripScale:G3} is NOT written (track correlation).");
            int at = txt.IndexOf('\n'); // keep [MDI_HEADER] as the first line
            return at > 0 && txt.TrimStart().StartsWith("[") ? txt.Substring(0, at + 1) + head + txt.Substring(at + 1) : head + txt;
        }
    }

    /// <summary>Tyre characterisation helpers: optimum inclination, peak slip, point-mass inputs.</summary>
    public static class TyreAnalysis
    {
        public const string VALID = "VALID_INTERIOR_PEAK", BOUNDARY = "PEAK_AT_SWEEP_BOUNDARY";

        public sealed class Requirement
        {
            public double Fz, OptimumIaDeg, Ia99LowerDeg, Ia99UpperDeg, PeakFyRaw, PeakFyScaled, PeakMuRaw, PeakMuScaled, PeakAlphaDeg = double.NaN;
            public string PeakAlphaStatus = BOUNDARY;
            public double[] GammaDeg, PeakByGamma, AlphaByGamma;
            public bool Extrapolated;
        }

        /// <summary>Port of tyre_requirement_at_load: IA 0..4 deg (81) x alpha ALPMIN..ALPMAX (601).</summary>
        public static Requirement AtLoad(Pac2002 t, double fz, double gripScale = 0.65, int nGamma = 81, int nAlpha = 601)
        {
            var r = new Requirement { Fz = fz, GammaDeg = Interp.Linspace(0, 4, nGamma), PeakByGamma = new double[nGamma], AlphaByGamma = new double[nGamma] };
            double amin = t.ALPMIN * Geo.Rad, amax = t.ALPMAX * Geo.Rad;
            var status = new string[nGamma]; int best = 0;
            for (int gi = 0; gi < nGamma; gi++)
            {
                double gam = r.GammaDeg[gi] * Geo.Deg, bf = -1, ba = 0; int bi = 0;
                for (int ai = 0; ai < nAlpha; ai++)
                {
                    double a = amin + (amax - amin) * ai / (nAlpha - 1);
                    double f = Math.Abs(t.Fy0(a * Geo.Deg, gam, fz)); if (f > bf) { bf = f; ba = a; bi = ai; }
                }
                r.PeakByGamma[gi] = bf; r.AlphaByGamma[gi] = ba; status[gi] = bi > 0 && bi < nAlpha - 1 ? VALID : BOUNDARY;
                if (bf > r.PeakByGamma[best]) best = gi;
            }
            double max = r.PeakByGamma[best]; double lo = double.MaxValue, hi = double.MinValue;
            for (int gi = 0; gi < nGamma; gi++) if (r.PeakByGamma[gi] >= 0.99 * max) { lo = Math.Min(lo, r.GammaDeg[gi]); hi = Math.Max(hi, r.GammaDeg[gi]); }
            r.OptimumIaDeg = r.GammaDeg[best]; r.Ia99LowerDeg = lo; r.Ia99UpperDeg = hi;
            r.PeakFyRaw = max; r.PeakFyScaled = max * gripScale; r.PeakMuRaw = max / fz; r.PeakMuScaled = r.PeakFyScaled / fz;
            r.PeakAlphaStatus = status[best]; if (status[best] == VALID) r.PeakAlphaDeg = r.AlphaByGamma[best];
            r.Extrapolated = fz > t.FZMAX || fz < t.FZMIN;
            return r;
        }

        /// <summary>Peak lateral mu at a load (symmetric half-range of max minus min), as in the point-mass app.</summary>
        public static double PeakMuY(Pac2002 t, double fz)
        {
            double mx = double.NegativeInfinity, mn = double.PositiveInfinity;
            for (int i = 0; i <= 700; i++) { double f = t.Fy0(-0.35 + i * 0.001, 0, fz); if (f > mx) mx = f; if (f < mn) mn = f; }
            return 0.5 * (mx - mn) / fz;
        }

        /// <summary>Point-mass inputs at a static tyre load: mu and normal-load sensitivity (central difference).</summary>
        public static (double muy, double nlsy, double mux, double nlsx) PointMassInputs(Pac2002 t, double fz)
        {
            double d = Math.Max(fz * 0.15, 20), muy = PeakMuY(t, fz), nls = (PeakMuY(t, fz + d) - PeakMuY(t, fz - d)) / (2 * d);
            Func<double, double> mx = f => { double b = 0; for (int i = 1; i <= 300; i++) b = Math.Max(b, Math.Abs(t.FxPure(i * 0.001, 0, f))); return b / f; };
            double mux = mx(fz), nlsx = (mx(fz + d) - mx(fz - d)) / (2 * d);
            return (muy, nls, mux, nlsx);
        }

        /// <summary>Cornering stiffness dFy/dalpha at alpha=0 (N/rad).</summary>
        public static double CorneringStiffness(Pac2002 t, double fz, double gamma = 0)
        {
            double h = 1e-4; return (t.Fy0(h, gamma, fz) - t.Fy0(-h, gamma, fz)) / (2 * h);
        }
    }
}
