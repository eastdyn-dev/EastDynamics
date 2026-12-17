// EastDynamics - math channels: expressions evaluated over a run's channels sample by sample, with reducers that turn
// a channel into one number (a metric), series functions (integral, derivative, smoothing), lookups at a distance, time
// or channel value (speed_kmh[distance = 250 m], ay[speed_kmh = 80 km/h]), run metrics (metrics.lap_time) and vehicle
// parameters (vehicle.FrontSprings.HeaveK). Also the time difference between runs at equal distance and the standard run
// metrics used by the results library and the metrics tables.
using System;
using System.Collections.Generic;
using System.Linq;
using EastLap.Core;
using EastLap.Dynamics;

namespace EastLap.Analysis
{
    public static class ChannelMath
    {
        /// <summary>A series (one value per sample) or a single number.</summary>
        public struct Val
        {
            public double[] S; public double K;
            public bool IsSeries => S != null;
            public static Val Of(double k) => new Val { K = k };
            public static Val Of(double[] s) => new Val { S = s, K = double.NaN };
            public double At(int i) => S != null ? (i < S.Length ? S[i] : double.NaN) : K;
        }
        public static readonly string[] Reducers = { "sum", "mean", "max", "min", "std", "rms", "median", "mode", "first", "last", "range", "count" };
        public static readonly string[] SeriesFunctions = { "integral", "cumsum", "derivative", "dds", "smooth", "abs" };
        public static readonly string Help =
            "Channels by name (speed_kmh, ay, throttle ...), x = distance [m], t = time [s], dt = time step [s].\n" +
            "Operators + - * / ** (or ^) % < <= > >= == != && || !, and 'a when cond otherwise b', if(c, a, b).\n" +
            "Point functions: sqrt exp log log10 sin cos tan asin acos atan atan2 abs sign min max clamp pow floor ceil round ifBetween.\n" +
            "Reducers give one number per run: sum mean max min std rms median mode first last range count - e.g. max(speed_kmh); with a distance window: mean(speed_kmh, 100, 300).\n" +
            "Series functions: integral(ch) (cumulative over time), cumsum(ch), derivative(ch) (d/dt), dds(ch) (d/d distance), smooth(ch, n).\n" +
            "Lookups: speed_kmh[distance = 250 m], speed_kmh[t = 12 s], ay[speed_kmh = 80 km/h] (first sample at that value), speed_kmh[250] (distance).\n" +
            "Run numbers: metrics.lap_time, metrics.<scalar or math metric>. Vehicle parameters: vehicle.<field path>, e.g. vehicle.FrontSprings.HeaveK.";

        /// <summary>Evaluates an expression on a run. param resolves 'vehicle.' paths (NaN if unknown).</summary>
        public static Val Eval(Expr e, SimResult r, Func<string, double> param = null, IDictionary<string, double> metrics = null)
            => new Ctx { R = r, Param = param, Metrics = metrics ?? Standard(r) }.Ev(e.Root);

        sealed class Ctx
        {
            public SimResult R; public Func<string, double> Param; public IDictionary<string, double> Metrics;
            int N => R.Length;
            double[] dtCache;
            public double[] Ch(string name, int pos)
            {
                var c = R[name]; if (c != null) return c;
                if (name == "x") { c = R["distance"]; if (c != null) return c; }
                if (name == "t") { c = R["time"]; if (c != null) return c; }
                if (name == "dt") return Dt();
                return null;
            }
            double[] Dt()
            {
                if (dtCache != null) return dtCache; var t = R["time"]; int n = N; dtCache = new double[n]; if (t == null) return dtCache;
                for (int i = 0; i < n; i++) dtCache[i] = i + 1 < n ? t[i + 1] - t[i] : (i > 0 ? t[i] - t[i - 1] : 0);
                return dtCache;
            }
            public Val Ev(ExprNode n)
            {
                switch (n)
                {
                    case NumNode k: return Val.Of(k.V);
                    case IdentNode id:
                        {
                            if (id.Name == "pi") return Val.Of(Math.PI); if (id.Name == "e") return Val.Of(Math.E); if (id.Name == "true") return Val.Of(1); if (id.Name == "false") return Val.Of(0);
                            if (id.Name.StartsWith("metrics.")) { var k = id.Name.Substring(8); if (Metrics != null && Metrics.TryGetValue(k, out var mv)) return Val.Of(mv); if (R.Scalars.TryGetValue(k, out var sv)) return Val.Of(sv); throw new ExprError($"No metric '{k}' in this run", id.Pos); }
                            if (id.Name.StartsWith("vehicle.") || id.Name.StartsWith("param.")) { double v = Param?.Invoke(id.Name) ?? double.NaN; if (double.IsNaN(v)) throw new ExprError($"Unknown parameter '{id.Name}'", id.Pos); return Val.Of(v); }
                            var c = Ch(id.Name, id.Pos); if (c != null) return Val.Of(c);
                            if (R.Scalars.TryGetValue(id.Name, out var s2)) return Val.Of(s2);
                            throw new ExprError($"No channel '{id.Name}' in this run", id.Pos);
                        }
                    case UnaryNode u: { var a = Ev(u.A); return Map(a, v => u.Op == "-" ? -v : u.Op == "!" ? (Expr.Truth(v) ? 0 : 1) : v); }
                    case BinaryNode b:
                        {
                            var a = Ev(b.A); var c = Ev(b.B);
                            if (b.Op == "&&") return Zip(a, c, (x, y) => double.IsNaN(x) ? double.NaN : !Expr.Truth(x) ? 0 : Expr.Truth(y) ? 1 : 0);
                            if (b.Op == "||") return Zip(a, c, (x, y) => double.IsNaN(x) ? double.NaN : Expr.Truth(x) ? 1 : Expr.Truth(y) ? 1 : 0);
                            return Zip(a, c, (x, y) => Expr.Bin(b.Op, x, y));
                        }
                    case CondNode cn:
                        {
                            var t = Ev(cn.Cond); var th = Ev(cn.Then); var el = cn.Else != null ? Ev(cn.Else) : Val.Of(double.NaN);
                            if (!t.IsSeries && !th.IsSeries && !el.IsSeries) return Val.Of(double.IsNaN(t.K) ? double.NaN : Expr.Truth(t.K) ? th.K : el.K);
                            int n2 = N; var o = new double[n2];
                            for (int i = 0; i < n2; i++) { double tv = t.At(i); o[i] = double.IsNaN(tv) ? double.NaN : Expr.Truth(tv) ? th.At(i) : el.At(i); }
                            return Val.Of(o);
                        }
                    case IndexNode ix: return Lookup(ix);
                    case CallNode call: return Call(call);
                }
                return Val.Of(double.NaN);
            }
            Val Map(Val a, Func<double, double> f) { if (!a.IsSeries) return Val.Of(f(a.K)); var o = new double[a.S.Length]; for (int i = 0; i < o.Length; i++) o[i] = f(a.S[i]); return Val.Of(o); }
            Val Zip(Val a, Val b, Func<double, double, double> f)
            {
                if (!a.IsSeries && !b.IsSeries) return Val.Of(f(a.K, b.K));
                int n = Math.Max(a.IsSeries ? a.S.Length : 0, b.IsSeries ? b.S.Length : 0); var o = new double[n];
                for (int i = 0; i < n; i++) o[i] = f(a.At(i), b.At(i)); return Val.Of(o);
            }
            Val Call(CallNode c)
            {
                var name = c.Name;
                // channel(x) / channel(t): ARD-style explicit channel reference
                if (c.Args.Count == 1 && c.Args[0] is IdentNode ax && (ax.Name == "x" || ax.Name == "t") && Ch(name, c.Pos) != null) return Val.Of(Ch(name, c.Pos));
                if (name == "if" && c.Args.Count == 3) return Ev(new CondNode { Cond = c.Args[0], Then = c.Args[1], Else = c.Args[2], Pos = c.Pos });
                var args = c.Args.Select(Ev).ToList();
                bool anySeries = args.Any(a => a.IsSeries);
                if (Reducers.Contains(name) && args.Count >= 1 && args[0].IsSeries && (args.Count == 1 || args.Count == 3 && !args[1].IsSeries && !args[2].IsSeries))
                    return Val.Of(Reduce(name, args[0].S, args.Count == 3 ? args[1].K : double.NaN, args.Count == 3 ? args[2].K : double.NaN, c.Pos));
                if (Reducers.Contains(name) && !(name == "min" || name == "max") && !anySeries) return Val.Of(args.Count == 1 ? args[0].K : double.NaN);
                switch (name)
                {
                    case "integral": { Need(c, args, 1); var y = Series(args[0]); var t = R["time"] ?? Ch("x", c.Pos); return Val.Of(Cumulative(y, t)); }
                    case "cumsum": { Need(c, args, 1); var y = Series(args[0]); var o = new double[y.Length]; double s = 0; for (int i = 0; i < y.Length; i++) { if (Stats.Finite(y[i])) s += y[i]; o[i] = s; } return Val.Of(o); }
                    case "derivative": { Need(c, args, 1); return Val.Of(Deriv(Series(args[0]), R["time"])); }
                    case "dds": { Need(c, args, 1); return Val.Of(Deriv(Series(args[0]), R["distance"])); }
                    case "smooth": { if (args.Count != 2) throw new ExprError("smooth(channel, samples) takes 2 arguments", c.Pos); return Val.Of(Smooth(Series(args[0]), (int)Math.Max(1, Math.Round(args[1].K)))); }
                }
                if (Expr.Functions.Contains(name))
                {
                    if (!anySeries) return Val.Of(Expr.Fn(name, args.Select(a => a.K).ToArray(), c.Pos));
                    int n = args.Where(a => a.IsSeries).Max(a => a.S.Length); var o = new double[n]; var buf = new double[args.Count];
                    for (int i = 0; i < n; i++) { for (int j = 0; j < args.Count; j++) buf[j] = args[j].At(i); o[i] = Expr.Fn(name, buf, c.Pos); }
                    return Val.Of(o);
                }
                throw new ExprError($"Unknown function '{name}'", c.Pos);
            }
            static void Need(CallNode c, List<Val> a, int n) { if (a.Count != n) throw new ExprError($"{c.Name}() takes {n} argument{(n == 1 ? "" : "s")}", c.Pos); }
            double[] Series(Val v) { if (v.IsSeries) return v.S; var o = new double[N]; for (int i = 0; i < o.Length; i++) o[i] = v.K; return o; }
            double Reduce(string name, double[] y, double from, double to, int pos)
            {
                IEnumerable<int> idx = Enumerable.Range(0, y.Length);
                if (!double.IsNaN(from) || !double.IsNaN(to))
                {
                    var x = R["distance"] ?? throw new ExprError("A distance window needs a 'distance' channel", pos);
                    double a = double.IsNaN(from) ? double.NegativeInfinity : from, b = double.IsNaN(to) ? double.PositiveInfinity : to; if (a > b) { var tmp = a; a = b; b = tmp; }
                    idx = idx.Where(i => i < x.Length && x[i] >= a && x[i] <= b);
                }
                var v = idx.Select(i => y[i]).Where(Stats.Finite).ToArray();
                if (v.Length == 0) return name == "count" || name == "sum" ? 0 : double.NaN;
                switch (name)
                {
                    case "sum": return v.Sum(); case "mean": return v.Average(); case "max": return v.Max(); case "min": return v.Min(); case "range": return v.Max() - v.Min();
                    case "count": return v.Length; case "first": return v.First(); case "last": return v.Last();
                    case "rms": return Math.Sqrt(v.Select(q => q * q).Average());
                    case "std": { double m = v.Average(); return Math.Sqrt(v.Select(q => (q - m) * (q - m)).Sum() / Math.Max(1, v.Length - 1)); }
                    case "median": { var s = v.OrderBy(q => q).ToArray(); return s.Length % 2 == 1 ? s[s.Length / 2] : 0.5 * (s[s.Length / 2 - 1] + s[s.Length / 2]); }
                    case "mode": { double lo = v.Min(), hi = v.Max(); if (hi - lo < 1e-12) return lo; int nb = 50; var h = new int[nb]; foreach (var q in v) h[Math.Min(nb - 1, (int)((q - lo) / (hi - lo) * nb))]++; int k = Array.IndexOf(h, h.Max()); return lo + (k + 0.5) * (hi - lo) / nb; }
                }
                return double.NaN;
            }
            Val Lookup(IndexNode ix)
            {
                var y = Ch(ix.Name, ix.Pos) ?? throw new ExprError($"No channel '{ix.Name}' in this run", ix.Pos);
                var at = Ev(ix.At); if (at.IsSeries) throw new ExprError("The lookup value must be a single number", ix.Pos);
                string axis = string.IsNullOrEmpty(ix.Axis) ? "distance" : ix.Axis == "x" ? "distance" : ix.Axis == "t" ? "time" : ix.Axis;
                var xa = Ch(axis, ix.Pos) ?? throw new ExprError($"No channel '{axis}' to look up against", ix.Pos);
                double v = at.K;
                if (!string.IsNullOrEmpty(ix.Unit))
                {
                    string cu = R.Units.TryGetValue(axis, out var u) && !string.IsNullOrEmpty(u) ? u : axis == "distance" ? "m" : axis == "time" ? "s" : "";
                    if (cu != "" && Units.Find(cu) != null && Units.Find(ix.Unit) != null) v = Units.Convert(v, ix.Unit, cu);
                }
                bool monotone = axis == "distance" || axis == "time";
                if (monotone)
                {
                    var (xs, ys) = Mono(xa, y); if (xs.Length < 2) return Val.Of(double.NaN);
                    if (v < xs[0] - 1e-9 || v > xs[xs.Length - 1] + 1e-9) return Val.Of(double.NaN);
                    return Val.Of(Interp.Lin(v, xs, ys));
                }
                for (int i = 1; i < Math.Min(xa.Length, y.Length); i++)
                {
                    double a = xa[i - 1], b = xa[i]; if (!Stats.Finite(a) || !Stats.Finite(b)) continue;
                    if ((a - v) * (b - v) <= 0 && a != b) { double f = (v - a) / (b - a); return Val.Of(y[i - 1] + f * (y[i] - y[i - 1])); }
                }
                return Val.Of(double.NaN);
            }
        }

        public static double[] Cumulative(double[] y, double[] t)
        {
            var o = new double[y.Length]; double s = 0;
            for (int i = 1; i < y.Length; i++)
            {
                double dt = t != null && i < t.Length ? t[i] - t[i - 1] : 1; double a = y[i - 1], b = y[i];
                if (Stats.Finite(a) && Stats.Finite(b) && Stats.Finite(dt)) s += 0.5 * (a + b) * dt; o[i] = s;
            }
            return o;
        }
        public static double[] Deriv(double[] y, double[] x)
        {
            int n = y.Length; var o = new double[n]; if (x == null || n < 2) return o;
            for (int i = 0; i < n; i++)
            {
                int a = Math.Max(0, i - 1), b = Math.Min(n - 1, i + 1); double dx = x[b] - x[a];
                o[i] = Math.Abs(dx) > 1e-12 ? (y[b] - y[a]) / dx : (i > 0 ? o[i - 1] : 0);
            }
            return o;
        }
        public static double[] Smooth(double[] y, int w)
        {
            int n = y.Length, h = w / 2; var o = new double[n];
            for (int i = 0; i < n; i++) { double s = 0; int c = 0; for (int j = Math.Max(0, i - h); j <= Math.Min(n - 1, i + h); j++) if (Stats.Finite(y[j])) { s += y[j]; c++; } o[i] = c > 0 ? s / c : double.NaN; }
            return o;
        }
        public static (double[] x, double[] y) Mono(double[] x, double[] y)
        {
            var xs = new List<double>(); var ys = new List<double>(); double last = double.NegativeInfinity;
            for (int i = 0; i < Math.Min(x.Length, y.Length); i++) if (Stats.Finite(x[i]) && Stats.Finite(y[i]) && x[i] > last) { xs.Add(x[i]); ys.Add(y[i]); last = x[i]; }
            return (xs.ToArray(), ys.ToArray());
        }
        /// <summary>Time difference to the reference at equal distance (+ = slower than the reference), at the given distances.</summary>
        public static double[] DeltaTime(SimResult r, SimResult rf, double[] at)
        {
            var d = r["distance"]; var t = r["time"]; var d0 = rf["distance"]; var t0 = rf["time"]; if (d == null || t == null || d0 == null || t0 == null) return null;
            var dd = Mono(d, t); var dr = Mono(d0, t0); if (dd.x.Length < 2 || dr.x.Length < 2) return null;
            double t00 = dd.y[0], t01 = dr.y[0];
            return at.Select(x => x < dd.x[0] || x > dd.x[dd.x.Length - 1] || x < dr.x[0] || x > dr.x[dr.x.Length - 1] ? double.NaN : (Interp.Lin(x, dd.x, dd.y) - t00) - (Interp.Lin(x, dr.x, dr.y) - t01)).ToArray();
        }

        /// <summary>Standard numbers of a run: lap time, speeds, accelerations, energy, distance.</summary>
        public static Dictionary<string, double> Standard(SimResult r)
        {
            var m = new Dictionary<string, double>();
            foreach (var kv in r.Scalars) m[kv.Key] = kv.Value;
            double lt = RunStore.LapTimeOf(r); if (lt > 0) m["lap_time"] = lt;
            void Agg(string ch, string key, Func<double[], double> f) { var c = r[ch]; if (c == null) return; var v = c.Where(Stats.Finite).ToArray(); if (v.Length > 0) m[key] = f(v); }
            Agg("speed_kmh", "max_speed_kmh", v => v.Max()); Agg("speed_kmh", "min_speed_kmh", v => v.Min());
            var d = r["distance"]; if (d != null && lt > 0) { var dv = d.Where(Stats.Finite).ToArray(); if (dv.Length > 1) { m["distance"] = dv.Max() - dv.Min(); m["mean_speed_kmh"] = (dv.Max() - dv.Min()) / lt * 3.6; } }
            Agg("ay", "max_lat_g", v => v.Max(q => Math.Abs(q)) / 9.81); Agg("ax", "max_accel_g", v => v.Max() / 9.81); Agg("ax", "max_brake_g", v => -v.Min() / 9.81);
            Agg("energy", "energy", v => v.Max() - v.Min()); Agg("power_elec", "max_power_elec", v => v.Max());
            var th = r["throttle"]; var t = r["time"];
            if (th != null && t != null && lt > 0) { double s = 0; for (int i = 1; i < Math.Min(th.Length, t.Length); i++) if (th[i] > 0.98) s += t[i] - t[i - 1]; m["full_throttle_pct"] = 100 * s / lt; }
            return m;
        }
        public static string UnitOfMetric(string k)
        {
            switch (k)
            {
                case "lap_time": return "s"; case "max_speed_kmh": case "min_speed_kmh": case "mean_speed_kmh": return "km/h"; case "distance": return "m";
                case "max_lat_g": case "max_accel_g": case "max_brake_g": return "g"; case "full_throttle_pct": return "%";
            }
            return "";
        }

        /// <summary>A copy of the run with the math channels added (series as channels, single numbers as scalars). Errors per channel are returned.</summary>
        public static SimResult WithMath(SimResult r, IEnumerable<MathChannel> math, out Dictionary<string, string> errors, Func<string, double> param = null)
        {
            errors = new Dictionary<string, string>();
            var o = new SimResult { Name = r.Name, RunId = r.RunId };
            foreach (var kv in r.Ch) o.Ch[kv.Key] = kv.Value; foreach (var kv in r.Units) o.Units[kv.Key] = kv.Value; foreach (var kv in r.Scalars) o.Scalars[kv.Key] = kv.Value; o.Notes.AddRange(r.Notes);
            var metrics = Standard(r);
            foreach (var mc in math ?? Enumerable.Empty<MathChannel>())
            {
                if (mc == null || !mc.Enabled || string.IsNullOrWhiteSpace(mc.Name) || string.IsNullOrWhiteSpace(mc.Expression)) continue;
                try
                {
                    var v = Eval(Expr.Parse(mc.Expression), o, param, metrics);
                    if (v.IsSeries) { o.Ch[mc.Name] = v.S.Length == o.Length ? v.S : Fit(v.S, o.Length); o.Units[mc.Name] = mc.Unit ?? ""; }
                    else { o.Scalars[mc.Name] = v.K; metrics[mc.Name] = v.K; }
                }
                catch (Exception ex) { errors[mc.Name] = ex.Message; }
            }
            return o;
        }
        static double[] Fit(double[] a, int n) { var o = new double[n]; for (int i = 0; i < n; i++) o[i] = i < a.Length ? a[i] : double.NaN; return o; }
    }
}
