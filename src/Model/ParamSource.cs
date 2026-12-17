// EastDynamics - a setup input that is a configurable function of the variables its owner supplies (a spring rate of
// travel, the brake bias of speed, aero coefficients of ride heights and yaw, a bump stop force of compression, the pad
// friction of disc temperature, a friction map of track position): a constant (the owner's value), a linear coefficient,
// a 1-D table (linear, step or spline interpolation; flat, linear or looped extrapolation), a 2-D table of two variables,
// or an expression. Tables and coefficients take an input gain and offset (x' = gain x + offset) and an output gain and
// offset (y = gain f(x') + offset), as configurable functions do in multibody vehicle packages.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using EastLap.Core;

namespace EastLap.Model
{
    public enum SourceMode { Value, Map1D, Expression, Coefficient, Map2D }
    public enum InterpKind { Linear, Step, Spline }
    public enum ExtrapKind { Flat, Linear, Loop }

    public sealed class ParamSource
    {
        public SourceMode Mode = SourceMode.Value;
        /// <summary>1-D map: X (the owner's input variable) and Y (the parameter), X strictly increasing. 2-D map: X are the columns
        /// (first variable), Rows the second variable, Z the values row by row (Rows.Length x X.Length).</summary>
        public double[] X = new double[0], Y = new double[0];
        public double[] Rows = new double[0], Z = new double[0];
        /// <summary>Interpolation between table points and what happens beyond the ends (Flat: held, as before).</summary>
        public InterpKind Interp = InterpKind.Linear; public ExtrapKind Extrap = ExtrapKind.Flat;
        /// <summary>Linear coefficient mode: y = Coefficient x' (x' after the input gain and offset).</summary>
        public double Coefficient = 0;
        /// <summary>Input transform x' = InGain x + InOffset and output transform y = OutGain f(x') + OutOffset (tables and coefficient).</summary>
        public double InGain = 1, InOffset = 0, OutGain = 1, OutOffset = 0;
        /// <summary>Expression of the owner's variables (see the field's help for their names and units).</summary>
        public string Expression = "";

        Expr parsed; string parsedText;
        double[] splineM; string splineKey;
        /// <summary>The parsed expression (null when not an expression or invalid), for the C++ core.</summary>
        internal Expr CompiledExpr => Compiled();
        public bool Active
        {
            get
            {
                switch (Mode)
                {
                    case SourceMode.Map1D: return X != null && Y != null && X.Length >= 2 && Y.Length == X.Length;
                    case SourceMode.Expression: return Compiled() != null;
                    case SourceMode.Coefficient: return true;
                    case SourceMode.Map2D: return X != null && Rows != null && Z != null && X.Length >= 2 && Rows.Length >= 2 && Z.Length == X.Length * Rows.Length;
                }
                return false;
            }
        }
        Expr Compiled()
        {
            if (Mode != SourceMode.Expression || string.IsNullOrWhiteSpace(Expression)) return null;
            if (parsedText != Expression) { parsedText = Expression; Expr.TryParse(Expression, out parsed, out _); }
            return parsed;
        }
        /// <summary>Problem with the source, or null.</summary>
        public string Error(IEnumerable<string> allowedVars)
        {
            if (Mode == SourceMode.Map1D)
            {
                if (X == null || Y == null || X.Length < 2) return "the map needs at least two rows";
                if (Y.Length != X.Length) return "the map's columns differ in length";
                for (int i = 1; i < X.Length; i++) if (!(X[i] > X[i - 1])) return $"map X values must increase (row {i + 1})";
                if (X.Concat(Y).Any(v => double.IsNaN(v) || double.IsInfinity(v))) return "the map has an empty or invalid cell";
            }
            else if (Mode == SourceMode.Map2D)
            {
                if (X == null || Rows == null || X.Length < 2 || Rows.Length < 2) return "the 2-D map needs at least two columns and two rows";
                if (Z == null || Z.Length != X.Length * Rows.Length) return "the 2-D map needs a value for every row and column";
                for (int i = 1; i < X.Length; i++) if (!(X[i] > X[i - 1])) return "2-D map column values must increase";
                for (int i = 1; i < Rows.Length; i++) if (!(Rows[i] > Rows[i - 1])) return "2-D map row values must increase";
            }
            else if (Mode == SourceMode.Expression)
            {
                if (!Expr.TryParse(Expression, out var e, out var err)) return "expression: " + err;
                var allowed = new HashSet<string>(allowedVars ?? new string[0]);
                var bad = e.Variables().Where(v => !allowed.Contains(v)).ToList(); if (bad.Count > 0) return $"expression uses unknown name{(bad.Count > 1 ? "s" : "")} {string.Join(", ", bad)} (allowed: {string.Join(", ", allowed)})";
                var fn = e.Calls().ToList(); if (fn.Count > 0) return $"unknown function {string.Join(", ", fn)}";
            }
            if (Math.Abs(InGain) < 1e-300 && (Mode == SourceMode.Map1D || Mode == SourceMode.Map2D)) return "the input gain is zero";
            return null;
        }

        /// <summary>Natural cubic spline second derivatives of the 1-D map (cached; the C++ core receives them).</summary>
        internal double[] SplineM()
        {
            if (Mode != SourceMode.Map1D || Interp != InterpKind.Spline || !Active) return new double[0];
            string key = string.Join(",", X) + "|" + string.Join(",", Y);
            if (splineM != null && key == splineKey) return splineM;
            int n = X.Length; var M = new double[n]; var c = new double[n]; var d = new double[n];
            // tridiagonal for M[1..n-2], M[0] = M[n-1] = 0
            for (int i = 1; i < n - 1; i++)
            {
                double h0 = X[i] - X[i - 1], h1 = X[i + 1] - X[i];
                double a = h0 / 6, b = (h0 + h1) / 3, cc = h1 / 6, r = (Y[i + 1] - Y[i]) / h1 - (Y[i] - Y[i - 1]) / h0;
                if (i == 1) { c[i] = cc / b; d[i] = r / b; }
                else { double m = b - a * c[i - 1]; c[i] = cc / m; d[i] = (r - a * d[i - 1]) / m; }
            }
            for (int i = n - 2; i >= 1; i--) M[i] = d[i] - c[i] * M[i + 1];
            splineM = M; splineKey = key; return M;
        }

        /// <summary>The 1-D table at x' (after the input transform), with the chosen interpolation and extrapolation.</summary>
        public double Table(double x)
        {
            int n = X.Length; double x0 = X[0], x1 = X[n - 1];
            if (Extrap == ExtrapKind.Loop && x1 > x0) { double w = x1 - x0; x = x0 + ((x - x0) % w + w) % w; }
            if (x <= x0 || x >= x1)
            {
                if (Extrap == ExtrapKind.Linear)
                {
                    int i = x <= x0 ? 0 : n - 2; double slope = Interp == InterpKind.Step ? 0 : (Y[i + 1] - Y[i]) / (X[i + 1] - X[i]);
                    return x <= x0 ? Y[0] + (x - x0) * slope : Y[n - 1] + (x - x1) * slope;
                }
                return x <= x0 ? Y[0] : Y[n - 1];
            }
            int k = EastLap.Core.Interp.Bracket(X, x); double h = X[k + 1] - X[k], t = (x - X[k]) / h;
            switch (Interp)
            {
                case InterpKind.Step: return Y[k];
                case InterpKind.Spline:
                    {
                        var M = SplineM(); double a = 1 - t;
                        return a * Y[k] + t * Y[k + 1] + ((a * a * a - a) * M[k] + (t * t * t - t) * M[k + 1]) * h * h / 6;
                    }
                default: return Y[k] + (Y[k + 1] - Y[k]) * t;
            }
        }
        /// <summary>The 2-D table at (x', y), bilinear, held at the edges.</summary>
        public double Table2(double x, double y)
        {
            int nc = X.Length, nr = Rows.Length;
            double cx = Math.Max(X[0], Math.Min(X[nc - 1], x)), cy = Math.Max(Rows[0], Math.Min(Rows[nr - 1], y));
            int i = EastLap.Core.Interp.Bracket(X, cx), j = EastLap.Core.Interp.Bracket(Rows, cy);
            double tx = (cx - X[i]) / (X[i + 1] - X[i]), ty = (cy - Rows[j]) / (Rows[j + 1] - Rows[j]);
            double z00 = Z[j * nc + i], z01 = Z[j * nc + i + 1], z10 = Z[(j + 1) * nc + i], z11 = Z[(j + 1) * nc + i + 1];
            return (z00 * (1 - tx) + z01 * tx) * (1 - ty) + (z10 * (1 - tx) + z11 * tx) * ty;
        }

        /// <summary>The parameter for this input: the table or coefficient at x (the owner's first variable; a 2-D table reads
        /// its second variable, yName, from vars), or the expression of vars; fallback in value mode or when invalid.</summary>
        public double Eval(double fallback, string xName, double x, Func<string, double> vars = null, string yName = null)
        {
            switch (Mode)
            {
                case SourceMode.Map1D: if (!Active) return fallback; return OutGain * Table(InGain * x + InOffset) + OutOffset;
                case SourceMode.Coefficient: return OutGain * (Coefficient * (InGain * x + InOffset)) + OutOffset;
                case SourceMode.Map2D:
                    {
                        if (!Active) return fallback; double y = yName != null && vars != null ? vars(yName) : double.NaN; if (double.IsNaN(y)) y = 0;
                        return OutGain * Table2(InGain * x + InOffset, y) + OutOffset;
                    }
                case SourceMode.Expression:
                    {
                        var e = Compiled(); if (e == null) return fallback;
                        double r = e.Eval(k => k == xName ? x : vars != null ? vars(k) : double.NaN);
                        return double.IsNaN(r) || double.IsInfinity(r) ? fallback : r;
                    }
            }
            return fallback;
        }
        public string Summary(string unit = "")
        {
            string tr = (InGain != 1 || InOffset != 0 || OutGain != 1 || OutOffset != 0) ? ", scaled" : "";
            if (Mode == SourceMode.Map1D) return X == null || X.Length < 2 ? "Map (empty)" : $"Map, {X.Length} points" + (Interp != InterpKind.Linear ? ", " + Interp.ToString().ToLowerInvariant() : "") + (Extrap != ExtrapKind.Flat ? ", " + Extrap.ToString().ToLowerInvariant() + " ends" : "") + tr;
            if (Mode == SourceMode.Map2D) return X == null || Rows == null ? "2-D map (empty)" : $"2-D map, {Rows.Length} x {X.Length}" + tr;
            if (Mode == SourceMode.Coefficient) return $"Coefficient {Coefficient:G4}" + tr;
            if (Mode == SourceMode.Expression) return string.IsNullOrWhiteSpace(Expression) ? "Expression (empty)" : "= " + Expression;
            return "Value";
        }
        public ParamSource Clone() => new ParamSource
        {
            Mode = Mode, X = (double[])(X ?? new double[0]).Clone(), Y = (double[])(Y ?? new double[0]).Clone(), Rows = (double[])(Rows ?? new double[0]).Clone(), Z = (double[])(Z ?? new double[0]).Clone(),
            Interp = Interp, Extrap = Extrap, Coefficient = Coefficient, InGain = InGain, InOffset = InOffset, OutGain = OutGain, OutOffset = OutOffset, Expression = Expression
        };
        public override string ToString() => Summary();
    }

    /// <summary>Which variables each sourced input reads, their units, and its value-mode field.</summary>
    public static class SourcedInputs
    {
        public sealed class Info { public string Key, Label, Unit, XName, XLabel, XUnit, Help; public string[] Vars; }
        public static readonly Info Spring = new Info { Label = "Spring rate", Unit = "N/mm", XName = "x", XLabel = "Element travel", XUnit = "mm", Vars = new[] { "x" },
            Help = "Rate of the spring element (N/mm) as a function of its travel x (mm, + = compression from the static position). A map gives a progressive or digressive spring; the force is the integral of the rate. Value mode uses the linear rate." };
        public static readonly Info BrakeBias = new Info { Label = "Brake bias (front)", Unit = "fraction", XName = "v", XLabel = "Speed", XUnit = "km/h", Vars = new[] { "v" },
            Help = "Front share of the hydraulic brake torque as a function of speed v (km/h), e.g. a bias-adjuster or brake-by-wire map. Value mode uses Bias Front." };
        public static readonly Info AeroClA = new Info { Label = "ClA", Unit = "m2", XName = "v", XLabel = "Speed", XUnit = "km/h", Vars = new[] { "v", "hf", "hr", "yaw" },
            Help = "Downforce coefficient x area (m2) of speed v (km/h), live front / rear ride heights hf, hr (mm, CFD convention) and body slip yaw (deg). Overrides the fixed value or package when set." };
        public static readonly Info AeroCdA = new Info { Label = "CdA", Unit = "m2", XName = "v", XLabel = "Speed", XUnit = "km/h", Vars = new[] { "v", "hf", "hr", "yaw" },
            Help = "Drag coefficient x area (m2) of v (km/h), hf, hr (mm) and yaw (deg)." };
        public static readonly Info BumpStop = new Info { Label = "Bump stop force", Unit = "N", XName = "x", XLabel = "Bump stop compression", XUnit = "mm", Vars = new[] { "x" },
            Help = "Force of the bump stop (N) as a function of its compression x (mm) past the engagement travel. Value mode uses the rate and its progressive term." };
        public static readonly Info PadMu = new Info { Label = "Pad friction factor", Unit = "-", XName = "T", XLabel = "Disc temperature", XUnit = "deg C", Vars = new[] { "T" },
            Help = "Multiplier on the pad friction coefficient (1 = the nominal pad mu) as a function of the disc temperature T (deg C): brake fade. Used with Thermal on." };
        public static readonly Info Relaxation = new Info { Label = "Relaxation length", Unit = "m", XName = "Fz", XLabel = "Wheel load", XUnit = "N", Vars = new[] { "Fz" },
            Help = "Lateral relaxation length (m) as a function of the wheel load Fz (N). Value mode uses Relaxation Length." };
        public static readonly Info Assist = new Info { Label = "Steering assist gain", Unit = "-", XName = "v", XLabel = "Speed", XUnit = "km/h", Vars = new[] { "v" },
            Help = "Power steering assist: torque added at the pinion per unit of the driver's column torque, as a function of speed v (km/h). Value mode uses Assist Gain." };
        public static readonly Info AeroSide = new Info { Label = "Side force area", Unit = "m2", XName = "yaw", XLabel = "Aero yaw", XUnit = "deg", Vars = new[] { "yaw" },
            Help = "Side force coefficient x area CyA (m2) of the aerodynamic yaw angle (deg, + = air from the left of the nose); the force acts at the centre of pressure, + to the left." };
        public static readonly Info AeroYaw = new Info { Label = "Yaw moment volume", Unit = "m3", XName = "yaw", XLabel = "Aero yaw", XUnit = "deg", Vars = new[] { "yaw" },
            Help = "Yaw moment coefficient x area x length (m3) of the aero yaw angle (deg): the aero yaw moment about the CG is q times this (+ = nose left), on top of the side force at the centre of pressure." };
        public static readonly Info AeroRoll = new Info { Label = "Roll moment volume", Unit = "m3", XName = "yaw", XLabel = "Aero yaw", XUnit = "deg", Vars = new[] { "yaw" },
            Help = "Roll moment coefficient x area x length (m3) of the aero yaw angle (deg): the aero roll moment on the sprung mass is q times this (+ = left side down)." };
        public static readonly Info Friction = new Info { Label = "Road friction", Unit = "-", XName = "s", XLabel = "Distance along the track", XUnit = "m", Vars = new[] { "s", "n" },
            Help = "Road friction multiplier (1 = the tyre data) as a function of the distance along the track s (m) and, as a 2-D map, the lateral offset from the centre line n (m, + left). Applied with the similarity method: the tyres' cornering stiffness stays, their limit scales." };
        public static readonly Info WindSpeed = new Info { Label = "Wind speed", Unit = "km/h", XName = "t", XLabel = "Time", XUnit = "s", Vars = new[] { "t", "s" },
            Help = "Wind speed (km/h) as a function of time t (s) or, in an expression, distance s (m). Value mode uses Wind Kmh." };
        public static readonly Info WindDir = new Info { Label = "Wind direction", Unit = "deg", XName = "t", XLabel = "Time", XUnit = "s", Vars = new[] { "t", "s" },
            Help = "Direction the wind comes from (deg, track-map frame) as a function of time t (s) or distance s (m). Value mode uses Wind From Deg." };
        public static readonly Info AeroBalance = new Info { Label = "Front share", Unit = "fraction", XName = "v", XLabel = "Speed", XUnit = "km/h", Vars = new[] { "v", "hf", "hr", "yaw" },
            Help = "Front share of the downforce (0-1) of v (km/h), hf, hr (mm) and yaw (deg)." };
    }

    /// <summary>Spring force from a sourced rate: F(x) = integral of k over travel (pre-tabulated for speed).</summary>
    public sealed class SpringCurve
    {
        readonly double[] xs, fs; public readonly bool Linear; readonly double k0;
        internal double K0 => k0; internal double[] Xs => xs; internal double[] Fs => fs;
        public SpringCurve(ParamSource src, double linearK, double range = 120, double step = 0.5)
        {
            k0 = linearK; Linear = src == null || !src.Active;
            if (Linear) return;
            int n = (int)Math.Round(2 * range / step) + 1; xs = new double[n]; fs = new double[n]; int mid = n / 2;
            for (int i = 0; i < n; i++) xs[i] = -range + i * step;
            double K(double x) { double k = src.Eval(linearK, "x", x); return double.IsNaN(k) ? linearK : Math.Max(0, k); }
            fs[mid] = 0;
            for (int i = mid + 1; i < n; i++) fs[i] = fs[i - 1] + 0.5 * (K(xs[i - 1]) + K(xs[i])) * step;
            for (int i = mid - 1; i >= 0; i--) fs[i] = fs[i + 1] - 0.5 * (K(xs[i + 1]) + K(xs[i])) * step;
        }
        /// <summary>Spring force (N, + = pushing the ends apart) at compression x (mm).</summary>
        public double Force(double xMm)
        {
            if (Linear) return k0 * xMm;
            int n = xs.Length;
            if (xMm <= xs[0]) return fs[0] + (xMm - xs[0]) * (fs[1] - fs[0]) / (xs[1] - xs[0]);
            if (xMm >= xs[n - 1]) return fs[n - 1] + (xMm - xs[n - 1]) * (fs[n - 1] - fs[n - 2]) / (xs[n - 1] - xs[n - 2]);
            double t = (xMm - xs[0]) / (xs[1] - xs[0]); int i = (int)t; double f = t - i;
            return fs[i] + f * (fs[i + 1] - fs[i]);
        }
    }
}
