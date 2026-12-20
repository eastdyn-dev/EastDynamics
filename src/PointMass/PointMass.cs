// EastDynamics - point-mass event simulator and points estimator.
// Ported from the EastLapSim "Point estimator" (point-mass sim with the same inputs as the team sheet, and the dynamic-event
// scoring reverse-engineered from the mock-competition sheet, which reproduces all 15 teams' points).
using System;
using System.Collections.Generic;
using System.Linq;
using EastLap.Core;
using EastLap.IO;

namespace EastLap.PointMass
{
    public sealed class PmCar
    {
        public string Name = "Car"; public bool Reference; public bool InCompetition = true;
        public Dictionary<string, double> P = new Dictionary<string, double>();
        public double this[string k] { get => P.TryGetValue(k, out var v) ? v : (PmModel.DefaultCar.TryGetValue(k, out var d) ? d : 0); set => P[k] = value; }
        public PmCar Clone() => new PmCar { Name = Name, Reference = Reference, InCompetition = InCompetition, P = new Dictionary<string, double>(P) };
    }

    public sealed class FieldRow
    {
        public string Name = ""; public double Acc, Skid, Auto, End, E;
        /// <summary>Points from the team sheet (acc, skid, auto, end, eff, total), informational.</summary>
        public double[] Sheet = new double[0];
        /// <summary>When true and the team's stand-in car exists, its simulated times replace the sheet times.</summary>
        public bool Simulate;
        /// <summary>Reference car that stands in for this team when simulated (blank = the car with the team's name).</summary>
        public string Car = "";
        /// <summary>Share of the endurance completed, for a DNF's laps points (0 to 1). 0 = from the endurance time: finished
        /// with a time, none without.</summary>
        public double EndShare;
        public double EndFraction() => EndShare > 0 ? EndShare : double.NaN;
    }

    public sealed class PmOptions
    {
        public double Rr = 0.015, SkidR = 7.625, EnduranceM = 21000, EnergyScale = 1.0, MassPerKwh = 5.6, EfMin = 0.263, Rho = 1.225, AccelDist = 75, Regen = 0;
        public bool Drag = false, DragEnergy = true, DrsAccel = true, AutoStanding = false, DfOn = true, PowerEta = false;
        public string Gg = "ellipse", ColdMode = "cold", AxleMode = "sum", EtaMode = "div";
    }

    public sealed class PmState
    {
        public List<PmCar> Cars = new List<PmCar>();
        public List<FieldRow> Field = new List<FieldRow>();
        public PmOptions Options = new PmOptions();
        public string Baseline = "";
        public double SensPct = 10;
        /// <summary>An empty points estimator: no cars and no field (they come from the project file or an Excel import).</summary>
        public static PmState Default() => new PmState();
    }

    public static class PmData
    {
        public static readonly string[] Keys = { "m", "L", "T", "h", "rwb", "muy", "mux", "r", "nlsy", "nlsx", "cold", "Tmax", "G", "Pmax", "Vacc", "cap", "awd", "eta", "vlim", "CLA", "CdA", "aerobias", "drs", "lltd" };
        /// <summary>Each parameter's full name (shown in the app and used as the Excel header), unit, help text, edit step and group.
        /// The short keys are internal (project files and scripts).</summary>
        public static readonly Dictionary<string, (string label, string unit, string hint, double step, string group)> Info = new Dictionary<string, (string, string, string, double, string)>
        {
            {"m",("Mass (car and driver)","kg","Total mass including the driver",1,"Overall")},
            {"L",("Wheelbase","m","",0.005,"Overall")},
            {"T",("Track width","m","Average of the front and rear track widths",0.01,"Overall")},
            {"h",("Centre of gravity height","m","Height of the centre of gravity above the ground",0.005,"Overall")},
            {"rwb",("Rear weight distribution","-","Share of the static weight on the rear axle: 0 = all on the front, 1 = all on the rear",0.005,"Overall")},
            {"muy",("Lateral tyre friction coefficient","-","Lateral friction coefficient at the static wheel load",0.01,"Tyres")},
            {"mux",("Longitudinal tyre friction coefficient","-","Longitudinal friction coefficient at the static wheel load",0.01,"Tyres")},
            {"r",("Tyre radius","m","",0.005,"Tyres")},
            {"nlsy",("Lateral friction load sensitivity","1/N","Change in the lateral friction coefficient per newton of wheel load",0.00001,"Tyres")},
            {"nlsx",("Longitudinal friction load sensitivity","1/N","Change in the longitudinal friction coefficient per newton of wheel load",0.00001,"Tyres")},
            {"cold",("Cold tyre grip factor","-","Share of the friction available on cold tyres (skidpad)",0.01,"Tyres")},
            {"Tmax",("Maximum motor torque (all motors)","Nm","Total motor torque before the gearing",1,"Driveline")},
            {"G",("Gear ratio (motor to wheel)","-","",0.05,"Driveline")},
            {"Pmax",("Maximum power","W","The lowest power limit (accumulator, rules or motors)",1000,"Driveline")},
            {"Vacc",("Accumulator voltage","V","Not used by this simulation",1,"Driveline")},
            {"cap",("Accumulator capacity","kWh","",0.1,"Driveline")},
            {"awd",("Four-wheel drive","0 or 1","0 = rear-wheel drive, 1 = four-wheel drive",1,"Driveline")},
            {"eta",("Driveline efficiency","-","",0.01,"Driveline")},
            {"vlim",("Endurance speed limit","m/s","Top speed the car is held to in endurance",0.5,"Driveline")},
            {"CLA",("Downforce coefficient times frontal area","m2","Lift coefficient times the reference area (ClA)",0.05,"Aero")},
            {"CdA",("Drag coefficient times frontal area","m2","Drag coefficient times the reference area (CdA)",0.05,"Aero")},
            {"aerobias",("Aero balance (rear share of downforce)","-","Share of the downforce on the rear axle",0.01,"Aero")},
            {"drs",("Drag reduction system: drag area reduction","m2","Drop in drag coefficient times frontal area with the drag reduction system open (acceleration event only)",0.05,"Aero")},
            {"lltd",("Lateral load transfer distribution (rear share)","-","Share of the lateral load transfer taken by the rear axle (roll stiffness distribution)",0.01,"Suspension")},
        };
        /// <summary>Parameter name with its unit, as used for Excel headers: "Mass (car and driver) [kg]".</summary>
        public static string Header(string k) { var i = Info[k]; return i.unit == "-" ? i.label : $"{i.label} [{i.unit}]"; }
        /// <summary>Names used before 4.3.1 (still accepted as Excel headers).</summary>
        public static readonly Dictionary<string, string[]> OldLabels = new Dictionary<string, string[]>
        {
            {"m",new[]{"Mass"}},{"T",new[]{"Trackwidth"}},{"h",new[]{"CoG height"}},{"rwb",new[]{"Rear weight bias"}},{"muy",new[]{"MuY (static weight)","MuY"}},{"mux",new[]{"MuX (static weight)","MuX"}},
            {"nlsy",new[]{"MuY load sensitivity"}},{"nlsx",new[]{"MuX load sensitivity"}},{"cold",new[]{"Cold tyre factor"}},{"Tmax",new[]{"Max torque (all motors)"}},{"G",new[]{"Gear ratio"}},
            {"Pmax",new[]{"Max power"}},{"awd",new[]{"4WD"}},{"CLA",new[]{"ClA"}},{"CdA",new[]{"CdA"}},{"aerobias",new[]{"Aero bias (rear)"}},{"drs",new[]{"DRS CdA reduction"}},{"lltd",new[]{"LLTD (rear share)","LLTD"}},
        };
        /// <summary>Sensitivity order with short (but spelled-out) labels for the chart.</summary>
        public static readonly (string key, string label)[] SensOrder = { ("m", "Mass"), ("L", "Wheelbase"), ("T", "Track width"), ("h", "Centre of gravity height"), ("rwb", "Rear weight distribution"), ("muy", "Lateral friction"), ("mux", "Longitudinal friction"), ("nlsy", "Lateral load sensitivity"), ("nlsx", "Longitudinal load sensitivity"), ("cold", "Cold tyre grip"), ("G", "Gear ratio"), ("Pmax", "Power"), ("cap", "Accumulator capacity"), ("eta", "Driveline efficiency"), ("vlim", "Endurance speed limit"), ("CLA", "Downforce"), ("CdA", "Drag"), ("aerobias", "Aero balance"), ("drs", "Drag reduction system"), ("lltd", "Load transfer distribution") };
    }

    public sealed class PmTrack
    {
        public double[] S, Ds, K, X, Y; public double L;
        /// <summary>Port of PM.parseTrack: columns x, y, z, curvature, ds; resampled at 1 m with 5-point curvature smoothing.</summary>
        public static PmTrack Parse(string text)
        {
            var rows = new List<double[]>();
            foreach (var raw in text.Replace("\r", "").Split('\n'))
            {
                var l = raw.Trim(); if (l.StartsWith("cones", StringComparison.OrdinalIgnoreCase)) break; if (l.Length == 0 || char.IsLetter(l[0]) || l[0] == '#') continue;
                var parts = l.Split(new[] { ',', ';', '\t' }); var v = parts.Select(p => Fmt.Parse(p)).ToArray();
                if (v.Length < 5 || v.Take(5).Any(double.IsNaN)) throw new FormatException("track CSV needs numeric columns: x, y, z, curvature, ds, ...");
                rows.Add(v);
            }
            if (rows.Count < 10) throw new FormatException("track CSV is too short");
            int n0 = rows.Count; var x = rows.Select(r => r[0]).ToArray(); var y = rows.Select(r => r[1]).ToArray();
            var s = new List<double> { 0 }; for (int i = 1; i < n0; i++) s.Add(s[s.Count - 1] + rows[i][4]);
            var k = rows.Skip(1).Select(r => r[3]).Concat(new[] { rows[0][3] }).ToArray();
            double L = s[n0 - 1] + Math.Sqrt(Math.Pow(x[n0 - 1] - x[0], 2) + Math.Pow(y[n0 - 1] - y[0], 2));
            int n = (int)Math.Ceiling(L - 1e-12); var sn = Enumerable.Range(0, n).Select(i => (double)i).ToArray(); var sc = s.Concat(new[] { L }).ToArray();
            Func<double[], double[]> wrap = a => { var aa = a.Concat(new[] { a[0] }).ToArray(); return sn.Select(v => Interp.Lin(v, sc, aa)).ToArray(); };
            var kk = wrap(k); var ks = new double[n];
            for (int i = 0; i < n; i++) { double t = 0; for (int j = -2; j <= 2; j++) t += kk[((i + j) % n + n) % n]; ks[i] = t / 5; }
            return new PmTrack { S = sn, Ds = sn.Select((v, i) => i < n - 1 ? sn[i + 1] - v : L - sn[n - 1]).ToArray(), K = ks, X = wrap(x), Y = wrap(y), L = L };
        }
    }

    public static class PmTrackTools
    {
        /// <summary>Point-mass track from a driving line (curvature 5-point smoothed at 1 m, as Parse does).</summary>
        public static PmTrack FromLine(Dynamics.Track line)
        {
            double L = line.Length; int n = Math.Max(10, (int)Math.Ceiling(L - 1e-9)); double h = L / n;
            var S = Enumerable.Range(0, n).Select(i => i * h).ToArray(); var k = S.Select(line.KAt).ToArray(); var ks = new double[n];
            for (int i = 0; i < n; i++) { double t = 0; for (int j = -2; j <= 2; j++) t += k[((i + j) % n + n) % n]; ks[i] = t / 5; }
            return new PmTrack { S = S, Ds = S.Select(_ => h).ToArray(), K = ks, X = S.Select(line.XAt).ToArray(), Y = S.Select(line.YAt).ToArray(), L = L };
        }
        /// <summary>The point-mass track for a project track: a track with cone boundaries uses its minimum-curvature line inside them;
        /// a file with its own curvature and ds columns (x, y, z, curvature, ds, like the built-in Calder Park track) is used as it
        /// is; any other line (for example a walked line with x, y, z, width) gets its curvature from the line itself.</summary>
        public static PmTrack For(string csv, double width, double edgeMargin)
        {
            var text = string.IsNullOrWhiteSpace(csv) ? Model.Examples.DefaultTrack() : csv;
            var t = Dynamics.Track.FromCsv(text, width, 1.0, "track");
            if (t.HasEdges) return FromLine(Dynamics.CorridorPlanner.WithinEdges(t, edgeMargin));
            var first = text.Replace("\r", "").Split('\n').Select(l => l.Trim()).FirstOrDefault(l => l.Length > 0) ?? "";
            bool header = first.Length > 0 && char.IsLetter(first[0]);
            var hc = first.Split(new[] { ',', ';', '\t' }).Select(h => h.Trim().ToLowerInvariant()).ToArray();
            if (!header || (hc.Length > 4 && hc[3].StartsWith("curv")))
                try { return PmTrack.Parse(text); } catch (FormatException) { }   // no curvature columns after all: use the line
            return FromLine(t);
        }
    }

    public sealed class PmEvents { public double Acc, AccV, Skid, Auto, AutoE, End, E, LapT, Laps; public double[] LapV; }

    public static class PmModel
    {
        public const double G = 9.81;
        public static readonly Dictionary<string, double> DefaultCar = new Dictionary<string, double> { { "m", 250 }, { "L", 1.55 }, { "T", 1.2 }, { "h", 0.28 }, { "rwb", 0.5 }, { "muy", 1.5 }, { "mux", 1.5 }, { "r", 0.23 }, { "nlsy", -0.00015 }, { "nlsx", -0.00015 }, { "cold", 0.8 }, { "Tmax", 60 }, { "G", 10 }, { "Pmax", 80000 }, { "Vacc", 400 }, { "cap", 6 }, { "awd", 0 }, { "eta", 0.9 }, { "vlim", 20 }, { "CLA", 2 }, { "CdA", 1 }, { "aerobias", 0.5 }, { "drs", 0 }, { "lltd", 0.55 } };

        static double[] AxleLoads(PmCar p, double v, double ax, PmOptions o)
        {
            double m = p["m"], q = 0.5 * o.Rho * v * v, DF = o.DfOn ? q * p["CLA"] : 0, dl = m * ax * p["h"] / p["L"];
            return new[] { m * G * (1 - p["rwb"]) + DF * (1 - p["aerobias"]) - dl, m * G * p["rwb"] + DF * p["aerobias"] + dl };
        }
        static double MuT(double mu0, double nls, double Wt, double Ws) => Math.Max(mu0 + nls * (Wt - Ws), 0.2);

        public static double AyMax(PmCar p, double v, PmOptions o, double cold = 1)
        {
            double m = p["m"], Ws = m * G / 4; var W = AxleLoads(p, v, 0, o); double sf = W[0] / (W[0] + W[1]);
            Func<double, double[]> caps = ay =>
            {
                double tot = m * ay * p["h"] / p["T"], dr = tot * p["lltd"], df = tot - dr; var c = new double[2];
                var pairs = new[] { (W[0], df), (W[1], dr) };
                for (int k = 0; k < 2; k++) { var (Wa, d) = pairs[k]; foreach (var Wt in new[] { Wa / 2 + d, Math.Max(Wa / 2 - d, 0) }) c[k] += MuT(p["muy"], p["nlsy"], Wt, Ws) * Wt * cold; }
                return c;
            };
            if (o.AxleMode == "min")
            {
                double lo = 0, hi = 4 * G; for (int it = 0; it < 40; it++) { double ay = 0.5 * (lo + hi); var c = caps(ay); if (c[0] >= m * ay * sf && c[1] >= m * ay * (1 - sf)) lo = ay; else hi = ay; }
                return lo;
            }
            double a = p["muy"] * G, outv = a;
            for (int it = 0; it < 40; it++) { var c = caps(a); outv = (c[0] + c[1]) / m; if (Math.Abs(outv - a) < 1e-4) break; a = 0.5 * a + 0.5 * outv; }
            return outv;
        }
        public static double[] AxDrive(PmCar p, double v, double ax, PmOptions o, double cda)
        {
            double m = p["m"], Ws = m * G / 4; var W = AxleLoads(p, v, ax, o);
            Func<double, double> Ft = Wa => MuT(p["mux"], p["nlsx"], Wa / 2, Ws) * Wa;
            double Ftrac = Ft(W[1]) + (p["awd"] > 0.5 ? Ft(W[0]) : 0), Fm = p["Tmax"] * p["G"] / p["r"], Fp = p["Pmax"] * (o.PowerEta ? p["eta"] : 1) / Math.Max(v, 0.1), F = Math.Min(Math.Min(Fm, Fp), Ftrac);
            double D = o.Drag ? 0.5 * o.Rho * v * v * cda : 0; return new[] { (F - D - o.Rr * m * G) / m, F };
        }
        public static double AxBrake(PmCar p, double v, PmOptions o)
        {
            double m = p["m"], Ws = m * G / 4; var W = AxleLoads(p, v, -8, o);
            double Fb = MuT(p["mux"], p["nlsx"], W[0] / 2, Ws) * W[0] + MuT(p["mux"], p["nlsx"], W[1] / 2, Ws) * W[1];
            double D = o.Drag ? 0.5 * o.Rho * v * v * p["CdA"] : 0; return (Fb + D + o.Rr * m * G) / m;
        }
        public static (double t, double v, double E) AccelRun(PmCar p, PmOptions o, double dist = 0)
        {
            if (dist <= 0) dist = o.AccelDist; double cda = p["CdA"] - (o.DrsAccel ? p["drs"] : 0), dt = 0.002, v = 0, x = 0, t = 0, a = 0, E = 0;
            while (x < dist && t < 60) { var r = AxDrive(p, v, a, o, cda); a = r[0]; double F = r[1]; v += a * dt; x += v * dt; t += dt; E += Math.Max(F, 0) * v * dt; }
            return (t, v, E / p["eta"] / 3.6e6);
        }
        static double ColdFactor(PmCar p, PmOptions o) => o.ColdMode == "none" ? 1 : o.ColdMode == "cold" ? p["cold"] : o.ColdMode == "sqrt" ? Math.Sqrt(p["cold"]) : (1 + p["cold"]) / 2;
        public static (double t, double v, double ay) Skidpad(PmCar p, PmOptions o)
        {
            double R = o.SkidR, c = ColdFactor(p, o), lo = 3, hi = 25;
            for (int i = 0; i < 50; i++) { double v = 0.5 * (lo + hi); if (v * v / R < AyMax(p, v, o, c)) lo = v; else hi = v; }
            return (2 * Math.PI * R / lo, lo, lo * lo / R);
        }
        static readonly double[] VG = Enumerable.Range(0, 77).Select(i => 2 + 0.5 * i).ToArray();

        public static (double t, double[] v, double E) Lap(PmCar p, PmTrack tr, PmOptions o, double vcap = 0, bool standing = false)
        {
            var K = tr.K.Select(Math.Abs).ToArray(); var DS = tr.Ds; int n = K.Length;
            var ayt = VG.Select(v => AyMax(p, v, o)).ToArray(); var axt = VG.Select(v => AxDrive(p, v, 0, o, p["CdA"])[0]).ToArray(); var brt = VG.Select(v => AxBrake(p, v, o)).ToArray();
            var vlim = Enumerable.Repeat(60.0, n).ToArray();
            for (int i = 0; i < n; i++)
            {
                if (K[i] < 1e-4) continue; double kk = Math.Max(K[i], 1e-9); int j = -1;
                for (int q = 0; q < VG.Length; q++) if (VG[q] * VG[q] - ayt[q] / kk > 0) { j = q; break; }
                if (j < 0) continue; if (j == 0) { vlim[i] = VG[0]; continue; }
                double a = VG[j - 1] * VG[j - 1] - ayt[j - 1] / kk, b = VG[j] * VG[j] - ayt[j] / kk;
                vlim[i] = Math.Min(vlim[i], VG[j - 1] + (VG[j] - VG[j - 1]) * (-a) / (b - a));
            }
            if (vcap > 0) for (int i = 0; i < n; i++) vlim[i] = Math.Min(vlim[i], vcap);
            Func<double, double, double> ell = (v, k) => { double r = v * v * k / Interp.Lin(v, VG, ayt); return o.Gg == "diamond" ? Math.Max(1 - Math.Abs(r), 0) : Math.Sqrt(Math.Min(Math.Max(1 - r * r, 0), 1)); };
            int reps = standing ? 1 : 3, NN = n * reps; var vf = new double[NN]; vf[0] = standing ? 0 : vlim[0];
            for (int i = 0; i < NN - 1; i++) { double a = Interp.Lin(vf[i], VG, axt) * ell(vf[i], K[i % n]); vf[i + 1] = Math.Min(Math.Sqrt(Math.Max(vf[i] * vf[i] + 2 * a * DS[i % n], 0)), vlim[(i + 1) % n]); }
            var vb = new double[NN]; vb[NN - 1] = vf[NN - 1];
            for (int i = NN - 1; i > 0; i--) { double d = Interp.Lin(vb[i], VG, brt) * ell(vb[i], K[i % n]); vb[i - 1] = Math.Min(Math.Sqrt(vb[i] * vb[i] + 2 * d * DS[(i - 1) % n]), vlim[(i - 1) % n]); }
            var vv = new double[n]; for (int i = 0; i < n; i++) vv[i] = Math.Min(vf[(reps - 1) * n + i], vb[(reps - 1) * n + i]);
            double t = 0, Ep = 0, En = 0;
            for (int i = 0; i < n; i++)
            {
                double vn = standing ? (i < n - 1 ? vv[i + 1] : vv[i]) : vv[(i + 1) % n], vm = 0.5 * (vv[i] + vn), dt = DS[i] / Math.Max(vm, 0.05); t += dt;
                double ax = (vn * vn - vv[i] * vv[i]) / (2 * DS[i]), F = p["m"] * ax + ((o.Drag || o.DragEnergy) ? 0.5 * o.Rho * vm * vm * p["CdA"] : 0) + o.Rr * p["m"] * G;
                if (F > 0) Ep += F * vm * dt; else En += -F * vm * dt;
            }
            double E = (o.EtaMode == "none" ? Ep - o.Regen * En : Ep / p["eta"] - o.Regen * En * p["eta"]) / 3.6e6;
            return (t, vv, E);
        }

        public static PmEvents Events(PmCar p, PmTrack tr, PmOptions o)
        {
            var acc = AccelRun(p, o); var skid = Skidpad(p, o); var auto = Lap(p, tr, o, 0, o.AutoStanding); var fl = Lap(p, tr, o, p["vlim"]);
            double laps = o.EnduranceM / tr.L;
            return new PmEvents { Acc = acc.t, AccV = acc.v, Skid = skid.t, Auto = auto.t, AutoE = auto.E, End = fl.t * laps, E = fl.E * laps * o.EnergyScale, LapT = fl.t, Laps = laps, LapV = auto.v };
        }
    }

    public sealed class ScoreRow
    {
        public string Name; public bool Mine; public double Acc, Skid, Auto, End, E;
        /// <summary>Share of the endurance distance completed, 0 to 1, for the 25 laps points. NaN (the default) means 1 when
        /// the row has an endurance time and 0 when it has none (DNF).</summary>
        public double EndFraction = double.NaN;
        public double PAcc, PSkid, PAuto, PEnd, PEff, Ef, Total;
        public double[] Parts => new[] { PAcc, PSkid, PAuto, PEnd, PEff };
    }

    /// <summary>Dynamic-event points per the FSAE 2027 rules, D.9.4 to D.13.4. A time that is zero, negative or not a number
    /// means no valid run (DNF or did not run): no points, and it is left out of Tmin.</summary>
    public static class Scoring
    {
        /// <summary>Tmax as a multiple of Tmin: acceleration 150 %, skidpad 125 %, autocross 145 %, endurance 145 %.</summary>
        public static readonly double TkAcc = 1.5, TkSkid = 1.25, TkAuto = 1.45, TkEnd = 1.45;
        public const double AccMax = 100, SkidMax = 75, AutoMax = 125, EndTimeMax = 250, EndLapsMax = 25, EffMax = 100;
        public static bool Valid(double t) => t > 0 && !double.IsNaN(t) && !double.IsInfinity(t);

        /// <summary>Acceleration (D.9.4): 95.5 on the time ratio plus 4.5 for any valid run (also over Tmax).</summary>
        public static double Acceleration(double t, double tmin) => !Valid(t) || !Valid(tmin) ? 0 : Math.Max(95.5 * (TkAcc * tmin / t - 1) / (TkAcc - 1), 0) + 4.5;
        /// <summary>Skidpad (D.10.4): 71.5 on the squared time ratio plus 3.5 for any valid run.</summary>
        public static double Skidpad(double t, double tmin) => !Valid(t) || !Valid(tmin) ? 0 : Math.Max(71.5 * (Math.Pow(TkSkid * tmin / t, 2) - 1) / (TkSkid * TkSkid - 1), 0) + 3.5;
        /// <summary>Autocross (D.11.4): 118.5 on the time ratio plus 6.5 for any valid run.</summary>
        public static double Autocross(double t, double tmin) => !Valid(t) || !Valid(tmin) ? 0 : Math.Max(118.5 * (TkAuto * tmin / t - 1) / (TkAuto - 1), 0) + 6.5;
        /// <summary>Endurance time points (D.12.13.2): only for a completed endurance, 0 over Tmax.</summary>
        public static double EnduranceTime(double t, double tmin) => !Valid(t) || !Valid(tmin) ? 0 : Math.Max(250 * (TkEnd * tmin / t - 1) / (TkEnd - 1), 0);
        /// <summary>Endurance laps points (D.12.13.3): up to 25, in proportion to the distance completed.</summary>
        public static double EnduranceLaps(double fraction) => double.IsNaN(fraction) ? 0 : EndLapsMax * Math.Min(Math.Max(fraction, 0), 1);

        public static (List<ScoreRow> rows, double minAcc, double minSkid, double minAuto, double minEnd, double minE, double efMax) Score(List<ScoreRow> rows, double efMin = 0.263)
        {
            double Min(IEnumerable<double> ts) { var v = ts.Where(Valid).ToList(); return v.Count > 0 ? v.Min() : double.NaN; }
            double Frac(ScoreRow r) => double.IsNaN(r.EndFraction) ? (Valid(r.End) ? 1 : 0) : r.EndFraction;
            bool Finished(ScoreRow r) => Frac(r) >= 1 && Valid(r.End);
            // only a completed endurance sets Tmin (D.12.13.2)
            double mAcc = Min(rows.Select(r => r.Acc)), mSkid = Min(rows.Select(r => r.Skid)), mAuto = Min(rows.Select(r => r.Auto)), mEnd = Min(rows.Where(Finished).Select(r => r.End));
            // efficiency (D.13.3): only a finished endurance within 1.45 Tmin, with a measured energy, is eligible
            bool Eligible(ScoreRow r) => Finished(r) && Valid(r.E) && r.End <= TkEnd * mEnd + 1e-9;
            var elig = rows.Where(Eligible).ToList();
            double mE = elig.Count > 0 ? elig.Min(r => r.E) : double.NaN, mEndEff = elig.Count > 0 ? elig.Min(r => r.End) : double.NaN;
            foreach (var r in rows)
            {
                r.PAcc = Acceleration(r.Acc, mAcc); r.PSkid = Skidpad(r.Skid, mSkid); r.PAuto = Autocross(r.Auto, mAuto);
                r.PEnd = (Finished(r) ? EnduranceTime(r.End, mEnd) : 0) + EnduranceLaps(Frac(r));
                r.Ef = Eligible(r) ? (mEndEff / r.End) * (mE / r.E) : 0;
            }
            double efMax = elig.Count > 0 ? elig.Max(r => r.Ef) : 0;
            foreach (var r in rows)
            {
                r.PEff = Eligible(r) && efMax > efMin ? Math.Min(Math.Max(100 * (r.Ef - efMin) / (efMax - efMin), 0), 100) : 0;
                r.Total = r.PAcc + r.PSkid + r.PAuto + r.PEnd + r.PEff;
            }
            return (rows, mAcc, mSkid, mAuto, mEnd, mE, efMax);
        }
    }

    /// <summary>Event times for a car from any simulator (point-mass or transient).</summary>
    public sealed class EventTimes { public double Acc, Skid, Auto, End, E; public string Source = "point mass"; }

    public static class PmStudies
    {
        public static EventTimes Simulate(PmCar p, PmTrack tr, PmOptions o)
        {
            var e = PmModel.Events(p, tr, o); return new EventTimes { Acc = e.Acc, Skid = e.Skid, Auto = e.Auto, End = e.End, E = e.E };
        }

        public static List<ScoreRow> CompetitionRows(PmState st, PmTrack tr, Func<PmCar, EventTimes> sim = null)
        {
            sim = sim ?? (c => Simulate(c, tr, st.Options));
            var rows = new List<ScoreRow>();
            foreach (var f in st.Field)
            {
                var car = StandIn(st, f);
                if (f.Simulate && car != null) { var s = sim(car); rows.Add(new ScoreRow { Name = f.Name, Acc = s.Acc, Skid = s.Skid, Auto = s.Auto, End = s.End, E = s.E }); }
                else rows.Add(new ScoreRow { Name = f.Name, Acc = f.Acc, Skid = f.Skid, Auto = f.Auto, End = f.End, E = f.E, EndFraction = f.EndFraction() });
            }
            foreach (var c in st.Cars.Where(c => !c.Reference && c.InCompetition)) { var s = sim(c); rows.Add(new ScoreRow { Name = c.Name, Mine = true, Acc = s.Acc, Skid = s.Skid, Auto = s.Auto, End = s.End, E = s.E }); }
            return rows;
        }

        /// <summary>The reference car standing in for a field team (explicit link, else the car with the team's name).</summary>
        public static PmCar StandIn(PmState st, FieldRow f)
        {
            var key = string.IsNullOrWhiteSpace(f.Car) ? f.Name : f.Car;
            return st.Cars.FirstOrDefault(c => c.Reference && c.Name == key);
        }

        /// <summary>Unique car name (adds " 2", " 3" ... when taken by another car).</summary>
        public static string UniqueName(PmState st, string name, PmCar except = null)
        {
            name = string.IsNullOrWhiteSpace(name) ? "Car" : name.Trim(); string s = name; int i = 2;
            while (st.Cars.Any(c => c != except && c.Name == s)) s = $"{name} {i++}";
            return s;
        }

        /// <summary>Renames a car and keeps every link to it (field stand-ins, baseline). Returns the name actually used.</summary>
        public static string RenameCar(PmState st, PmCar car, string newName)
        {
            string old = car.Name; newName = UniqueName(st, newName, car); if (newName == old) return old;
            foreach (var f in st.Field)
            {
                bool linked = f.Car == old || (string.IsNullOrWhiteSpace(f.Car) && f.Name == old);
                if (linked) f.Car = f.Name == newName ? "" : newName;
            }
            car.Name = newName; if (st.Baseline == old) st.Baseline = newName;
            return newName;
        }

        /// <summary>Renames a field team; its stand-in car link is kept.</summary>
        public static void RenameTeam(PmState st, FieldRow f, string newName)
        {
            if (string.IsNullOrWhiteSpace(newName) || newName == f.Name) return;
            if (string.IsNullOrWhiteSpace(f.Car) && st.Cars.Any(c => c.Reference && c.Name == f.Name)) f.Car = f.Name;
            f.Name = newName.Trim(); if (f.Car == f.Name) f.Car = "";
        }

        /// <summary>Season roll-over helper: text replacement in every car and team name (e.g. "24" -> "25"), links kept.</summary>
        public static int RenameEverywhere(PmState st, string find, string replace)
        {
            if (string.IsNullOrEmpty(find)) return 0; int n = 0;
            foreach (var f in st.Field) if (string.IsNullOrWhiteSpace(f.Car) && st.Cars.Any(c => c.Reference && c.Name == f.Name)) f.Car = f.Name;
            foreach (var c in st.Cars.ToList()) if (c.Name.Contains(find)) { RenameCar(st, c, c.Name.Replace(find, replace)); n++; }
            foreach (var f in st.Field) if (f.Name.Contains(find)) { f.Name = f.Name.Replace(find, replace); n++; }
            foreach (var f in st.Field) if (f.Car == f.Name) f.Car = "";
            return n;
        }

        /// <summary>Points for one set of event times against a field (all other rows fixed).</summary>
        public static ScoreRow PointsFor(EventTimes t, List<ScoreRow> others, double efMin)
        {
            var rows = others.Select(o => new ScoreRow { Name = o.Name, Acc = o.Acc, Skid = o.Skid, Auto = o.Auto, End = o.End, E = o.E, EndFraction = o.EndFraction }).ToList();
            var me = new ScoreRow { Name = "__me", Acc = t.Acc, Skid = t.Skid, Auto = t.Auto, End = t.End, E = t.E }; rows.Add(me);
            Scoring.Score(rows, efMin); return me;
        }

        public static List<ScoreRow> FieldExcept(PmState st, string name) => st.Field.Where(f => f.Name != name).Select(f => new ScoreRow { Name = f.Name, Acc = f.Acc, Skid = f.Skid, Auto = f.Auto, End = f.End, E = f.E, EndFraction = f.EndFraction() }).ToList();

        public static PmCar Perturb(PmCar p, string k, double pct, double massPerKwh)
        {
            var q = p.Clone(); q[k] = p[k] * (1 + pct / 100); if (k == "cap") q["m"] = p["m"] + (q["cap"] - p["cap"]) * massPerKwh; return q;
        }

        public sealed class SensRow { public string Key, Label; public double Total; public double[] Parts = new double[5]; public double Step; }
        public sealed class SensResult { public string Name, Engine; public double Pct; public ScoreRow Base; public List<SensRow> Rows = new List<SensRow>(); public EventTimes BaseTimes; }

        public static SensResult Sensitivity(PmState st, PmCar baseCar, PmTrack tr, double pct, Func<PmCar, EventTimes> sim = null, Action<string, double> progress = null)
        {
            sim = sim ?? (c => Simulate(c, tr, st.Options));
            var others = FieldExcept(st, baseCar.Name); var bt = sim(baseCar); var b0 = PointsFor(bt, others, st.Options.EfMin);
            var res = new SensResult { Name = baseCar.Name, Pct = pct, Base = b0, BaseTimes = bt, Engine = "point mass" };
            var keys = PmData.SensOrder; var rows = new SensRow[keys.Length];
            System.Threading.Tasks.Parallel.For(0, keys.Length, i =>
            {
                var (k, label) = keys[i]; var r = PointsFor(sim(Perturb(baseCar, k, pct, st.Options.MassPerKwh)), others, st.Options.EfMin);
                rows[i] = new SensRow { Key = k, Label = label, Total = r.Total - b0.Total, Parts = new[] { r.PAcc - b0.PAcc, r.PSkid - b0.PSkid, r.PAuto - b0.PAuto, r.PEnd - b0.PEnd, r.PEff - b0.PEff } };
                progress?.Invoke(label, (i + 1.0) / keys.Length);
            });
            res.Rows.AddRange(rows); return res;
        }

        public sealed class MapResult { public string X, Y; public double[] Xs, Ys; public Dictionary<string, double[,]> Z = new Dictionary<string, double[,]>(); }
        public static readonly Dictionary<string, string> MapMetrics = new Dictionary<string, string> { { "dPoints", "Points delta vs baseline" }, { "total", "Total dynamic points" }, { "acc", "Acceleration time [s]" }, { "skid", "Skidpad time [s]" }, { "auto", "Autocross lap time [s]" }, { "end", "Endurance time [s]" }, { "E", "Energy usage [kWh]" } };

        public static MapResult Map(PmState st, PmCar baseCar, PmTrack tr, string xk, string yk, double xr, double yr, int n, IEnumerable<string> metrics, Func<PmCar, EventTimes> sim = null, Action<double> progress = null)
        {
            sim = sim ?? (c => Simulate(c, tr, st.Options));
            var others = FieldExcept(st, baseCar.Name); var b0 = PointsFor(sim(baseCar), others, st.Options.EfMin);
            var res = new MapResult { X = xk, Y = yk, Xs = new double[n], Ys = new double[n] };
            for (int i = 0; i < n; i++) { double t = -1 + 2.0 * i / (n - 1); res.Xs[i] = baseCar[xk] * (1 + t * xr / 100); res.Ys[i] = baseCar[yk] * (1 + t * yr / 100); }
            foreach (var m in metrics) res.Z[m] = new double[n, n];
            int done = 0;
            System.Threading.Tasks.Parallel.For(0, n * n, idx =>
            {
                int j = idx / n, i = idx % n; var q = baseCar.Clone(); q[xk] = res.Xs[i]; q[yk] = res.Ys[j];
                if (xk == "cap") q["m"] += (res.Xs[i] - baseCar["cap"]) * st.Options.MassPerKwh; if (yk == "cap") q["m"] += (res.Ys[j] - baseCar["cap"]) * st.Options.MassPerKwh;
                var s = sim(q); var r = PointsFor(s, others, st.Options.EfMin);
                var val = new Dictionary<string, double> { { "dPoints", r.Total - b0.Total }, { "total", r.Total }, { "acc", s.Acc }, { "skid", s.Skid }, { "auto", s.Auto }, { "end", s.End }, { "E", s.E } };
                lock (res) { foreach (var m in res.Z.Keys) res.Z[m][j, i] = val[m]; done++; }
                progress?.Invoke(done / (double)(n * n));
            });
            return res;
        }

        // ------------------------------------------------------------------ spreadsheet import/export
        public static List<Sheet> ToSheets(PmState st)
        {
            var cars = new Sheet("Cars"); cars.SetRow(0, new object[] { "Name", "Reference" }.Concat(PmData.Keys.Select(k => (object)PmData.Header(k))).ToArray());
            int r = 1; foreach (var c in st.Cars) cars.SetRow(r++, new object[] { c.Name, c.Reference ? 1.0 : 0.0 }.Concat(PmData.Keys.Select(k => (object)c[k])).ToArray());
            var field = new Sheet("Field"); field.SetRow(0, "Team", "Acceleration [s]", "Skidpad [s]", "Autocross [s]", "Endurance [s]", "Endurance energy [kWh]", "Simulate (1 = yes, 0 = no)", "Stand-in car", "Endurance share completed (0 = from the time)");
            r = 1; foreach (var f in st.Field) field.SetRow(r++, f.Name, f.Acc, f.Skid, f.Auto, f.End, f.E, f.Simulate ? 1.0 : 0.0, string.IsNullOrWhiteSpace(f.Car) ? "" : f.Car, f.EndShare);
            var units = new Sheet("Parameter help"); units.SetRow(0, "Parameter", "Unit", "Notes");
            r = 1; foreach (var k in PmData.Keys) { var i = PmData.Info[k]; units.SetRow(r++, i.label, i.unit, i.hint); }
            return new List<Sheet> { cars, field, units };
        }

        /// <summary>Mass import: a "Cars" sheet (Name + parameter names as headers, with or without the unit; the short keys and the
        /// names used before 4.3.1 also work) and/or a "Field" sheet.</summary>
        public static string FromSheets(PmState st, List<Sheet> sheets, bool replace)
        {
            var notes = new List<string>(); int nc = 0, nf = 0;
            foreach (var sh in sheets)
            {
                var rows = sh.ToRows(); if (rows.Count < 2) continue;
                var head = rows[0].Select(h => h.Trim()).ToArray();
                Func<string, int> col = name => Array.FindIndex(head, h => string.Equals(h, name, StringComparison.OrdinalIgnoreCase));
                var keyCols = new Dictionary<string, int>();
                foreach (var k in PmData.Keys)
                {
                    int c = col(PmData.Header(k)); if (c < 0) c = col(PmData.Info[k].label); if (c < 0) c = col(k);
                    if (c < 0 && PmData.OldLabels.TryGetValue(k, out var old)) foreach (var o in old) { c = col(o); if (c >= 0) break; }
                    if (c >= 0) keyCols[k] = c;
                }
                Func<string[], int> any = names => names.Select(col).Where(c => c >= 0).DefaultIfEmpty(-1).First();
                int fA = any(new[] { "Acceleration [s]", "Accel s", "acc" }), fS = any(new[] { "Skidpad [s]", "Skidpad s", "skid" }), fU = any(new[] { "Autocross [s]", "Autocross s", "auto" }),
                    fE = any(new[] { "Endurance [s]", "Endurance s", "end" }), fK = any(new[] { "Endurance energy [kWh]", "Energy kWh", "E" }), fSim = any(new[] { "Simulate (1 = yes, 0 = no)", "Simulate (1/0)" });
                bool isField = fA >= 0 || sh.Name.ToLower().Contains("field");
                if (keyCols.Count >= 3)
                {
                    if (replace) st.Cars.RemoveAll(c => !c.Reference);
                    int nameCol = Math.Max(0, col("Name")); int refCol = col("Reference");
                    foreach (var row in rows.Skip(1))
                    {
                        if (row.Length <= nameCol || string.IsNullOrWhiteSpace(row[nameCol])) continue;
                        var existing = st.Cars.FirstOrDefault(c => c.Name == row[nameCol]);
                        var car = existing ?? new PmCar { Name = row[nameCol] };
                        foreach (var kv in keyCols) { double v = kv.Value < row.Length ? Fmt.Parse(row[kv.Value]) : double.NaN; if (Stats.Finite(v)) car.P[kv.Key] = v; }
                        if (refCol >= 0 && refCol < row.Length) car.Reference = Fmt.Parse(row[refCol], 0) > 0.5;
                        if (existing == null) st.Cars.Add(car); nc++;
                    }
                }
                else if (isField)
                {
                    if (replace) st.Field.Clear();
                    int cN = Math.Max(0, col("Team") >= 0 ? col("Team") : col("Name"));
                    int cA = fA, cS = fS, cU = fU, cE = fE, cK = fK, cSim = fSim, cCar = col("Stand-in car"), cShare = any(new[] { "Endurance share completed (0 = from the time)", "Endurance share completed" });
                    foreach (var row in rows.Skip(1))
                    {
                        if (row.Length <= cN || string.IsNullOrWhiteSpace(row[cN])) continue;
                        var f = st.Field.FirstOrDefault(x => x.Name == row[cN]) ?? new FieldRow { Name = row[cN] };
                        Func<int, double, double> g = (c, d) => c >= 0 && c < row.Length ? Fmt.Parse(row[c], d) : d;
                        f.Acc = g(cA, f.Acc); f.Skid = g(cS, f.Skid); f.Auto = g(cU, f.Auto); f.End = g(cE, f.End); f.E = g(cK, f.E); f.Simulate = g(cSim, f.Simulate ? 1 : 0) > 0.5; if (cCar >= 0 && cCar < row.Length) f.Car = row[cCar].Trim(); { double share = g(cShare, f.EndShare); f.EndShare = Stats.Finite(share) ? Math.Min(Math.Max(share, 0), 1) : 0; }
                        if (!st.Field.Contains(f)) st.Field.Add(f); nf++;
                    }
                }
            }
            return $"Imported {nc} car row(s) and {nf} field row(s).";
        }
    }
}
