// EastDynamics - sweep studies (ARD-style): a registry of vehicle parameters, full-factorial combinations of up to
// several dimensions (linked dimensions step together), categorical dimensions for aero packages and saved setups, runs
// in parallel through the 15-DOF event pipeline, competition points against the field, and one-at-a-time sensitivities.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.IO;
using EastLap.Model;
using EastLap.PointMass;

namespace EastLap.Analysis
{
    public sealed class SweepParam
    {
        public string Key, Label, Unit, Group; public int Decimals = 2;
        public bool Geometry, Categorical;
        public Func<Vehicle, double> Get; public Action<Vehicle, Vehicle, double> Set; // (vehicle, base vehicle, value)
        public Func<Project, List<string>> Choices; public Func<Project, Vehicle, string, Vehicle> Choose;
        /// <summary>Default sensitivity step (absolute, in Unit).</summary>
        public double Step;
        public override string ToString() => Unit == "" ? Label : $"{Label} [{Unit}]";
    }

    public static class SweepParams
    {
        static VehicleDerived D(Vehicle v) => VehicleDerived.Compute(v);
        static double CopFront(Vehicle v) { var d = D(v); return d.WheelbaseMm > 0 ? 1 - (d.XFront - v.CoP.X) / d.WheelbaseMm : 0.5; }
        static AxleSprings Sp(Vehicle v, int a) => a == 0 ? v.FrontSprings : v.RearSprings;
        static bool Corner(Vehicle v, int a) => (a == 0 ? v.Front : v.Rear).Layout.Springs == SpringLayout.Corner;
        static void ScaleDamper(DamperCurve c, DamperCurve b, double k)
        {
            c.LowSpeedBump = b.LowSpeedBump * k; c.HighSpeedBump = b.HighSpeedBump * k; c.LowSpeedRebound = b.LowSpeedRebound * k; c.HighSpeedRebound = b.HighSpeedRebound * k;
            if (b.TableF != null && b.TableF.Length == c.TableF.Length) c.TableF = b.TableF.Select(f => f * k).ToArray();
        }

        public static readonly List<SweepParam> All = new List<SweepParam>
        {
            // setups and packages first: they replace data the other parameters then modify
            new SweepParam { Key = "setup", Label = "Saved setup", Unit = "", Group = "Setups", Categorical = true, Geometry = true,
                Choices = p => new[] { "(current car)" }.Concat(p.Variants.Select(x => x.Name)).ToList(),
                Choose = (p, v, c) => c == "(current car)" ? v : Json.Clone(p.Variants.FirstOrDefault(x => x.Name == c) ?? v) },
            new SweepParam { Key = "aero_package", Label = "Aero package", Unit = "", Group = "Aero", Categorical = true,
                Choices = p => new[] { "(fixed coefficients)" }.Concat(p.Vehicle.Aero.Packages.Select(x => x.Name)).ToList(),
                Choose = (p, v, c) => { v.Aero.ActivePackage = c == "(fixed coefficients)" ? "" : c; return v; } },
            // geometry
            new SweepParam { Key = "wheelbase", Label = "Wheelbase", Unit = "mm", Group = "Geometry", Geometry = true, Decimals = 0, Step = 25, Get = v => D(v).WheelbaseMm,
                Set = (v, b, x) => TransientEventSim.ShiftAxle(v.Rear, new Vec3(-(x - D(v).WheelbaseMm), 0, 0)) },
            new SweepParam { Key = "track_f", Label = "Front track", Unit = "mm", Group = "Geometry", Geometry = true, Decimals = 0, Step = 25, Get = v => D(v).FrontTrackMm,
                Set = (v, b, x) => TransientEventSim.WidenAxle(v.Front, 0.5 * (x - D(v).FrontTrackMm)) },
            new SweepParam { Key = "track_r", Label = "Rear track", Unit = "mm", Group = "Geometry", Geometry = true, Decimals = 0, Step = 25, Get = v => D(v).RearTrackMm,
                Set = (v, b, x) => TransientEventSim.WidenAxle(v.Rear, 0.5 * (x - D(v).RearTrackMm)) },
            // mass
            new SweepParam { Key = "mass", Label = "Vehicle mass", Unit = "kg", Group = "Mass", Decimals = 1, Step = 5, Get = v => D(v).TotalMass, Set = (v, b, x) => v.ChassisMass += x - D(v).TotalMass },
            new SweepParam { Key = "cg_h", Label = "CG height", Unit = "mm", Group = "Mass", Decimals = 0, Step = 10, Get = v => D(v).CG.Z,
                Set = (v, b, x) => { var d = D(v); v.ChassisCoG = v.ChassisCoG + new Vec3(0, 0, (x - d.CG.Z) * d.TotalMass / Math.Max(1, v.ChassisMass)); } },
            new SweepParam { Key = "front_weight", Label = "Front weight", Unit = "%", Group = "Mass", Decimals = 1, Step = 2, Get = v => 100 * (1 - D(v).RearWeightFraction),
                Set = (v, b, x) => { var d = D(v); double dx = (x / 100 - (1 - d.RearWeightFraction)) * d.WheelbaseMm * d.TotalMass / Math.Max(1, v.ChassisMass); v.ChassisCoG = v.ChassisCoG + new Vec3(dx, 0, 0); } },
            new SweepParam { Key = "izz", Label = "Yaw inertia scale", Unit = "%", Group = "Mass", Decimals = 0, Step = 10, Get = v => 100,
                Set = (v, b, x) => v.ChassisIzz = b.ChassisIzz * x / 100 },
            // aero
            new SweepParam { Key = "cla", Label = "ClA", Unit = "m²", Group = "Aero", Decimals = 2, Step = 0.3, Get = v => v.Aero.Nominal(CopFront(v)).ClA,
                Set = (v, b, x) => { double c = v.Aero.Nominal(CopFront(v)).ClA; if (c > 1e-6) v.Aero.ClAScale *= x / c; else { v.Aero.FixAtNominal(CopFront(v)); v.Aero.ClA = x; } } },
            new SweepParam { Key = "cda", Label = "CdA", Unit = "m²", Group = "Aero", Decimals = 2, Step = 0.15, Get = v => v.Aero.Nominal(CopFront(v)).CdA,
                Set = (v, b, x) => { double c = v.Aero.Nominal(CopFront(v)).CdA; if (c > 1e-6) v.Aero.CdAScale *= x / c; else { v.Aero.FixAtNominal(CopFront(v)); v.Aero.CdA = x; } } },
            new SweepParam { Key = "aero_front", Label = "Aero balance front", Unit = "%", Group = "Aero", Decimals = 1, Step = 5, Get = v => 100 * v.Aero.Nominal(CopFront(v)).FrontShare,
                Set = (v, b, x) => { v.Aero.FixAtNominal(CopFront(v)); v.Aero.FrontShare = Stats.Clamp(x / 100, 0, 1); } },
            new SweepParam { Key = "rh_f", Label = "Static front ride height (aero map)", Unit = "mm", Group = "Aero", Decimals = 1, Step = 5, Get = v => v.Aero.RefFrontRH, Set = (v, b, x) => v.Aero.StaticFrontRH = x },
            new SweepParam { Key = "rh_r", Label = "Static rear ride height (aero map)", Unit = "mm", Group = "Aero", Decimals = 1, Step = 5, Get = v => v.Aero.RefRearRH, Set = (v, b, x) => v.Aero.StaticRearRH = x },
            // springs and dampers
            new SweepParam { Key = "spring_f", Label = "Front spring (heave or coil-over)", Unit = "N/mm", Group = "Suspension", Decimals = 1, Step = 10, Get = v => Corner(v, 0) ? v.FrontSprings.CornerK : v.FrontSprings.HeaveK,
                Set = (v, b, x) => { if (Corner(v, 0)) v.FrontSprings.CornerK = x; else v.FrontSprings.HeaveK = x; } },
            new SweepParam { Key = "spring_r", Label = "Rear spring (heave or coil-over)", Unit = "N/mm", Group = "Suspension", Decimals = 1, Step = 10, Get = v => Corner(v, 1) ? v.RearSprings.CornerK : v.RearSprings.HeaveK,
                Set = (v, b, x) => { if (Corner(v, 1)) v.RearSprings.CornerK = x; else v.RearSprings.HeaveK = x; } },
            new SweepParam { Key = "roll_f", Label = "Front roll spring", Unit = "N/mm", Group = "Suspension", Decimals = 1, Step = 10, Get = v => v.FrontSprings.RollK, Set = (v, b, x) => v.FrontSprings.RollK = x },
            new SweepParam { Key = "roll_r", Label = "Rear roll spring", Unit = "N/mm", Group = "Suspension", Decimals = 1, Step = 10, Get = v => v.RearSprings.RollK, Set = (v, b, x) => v.RearSprings.RollK = x },
            new SweepParam { Key = "arb_f", Label = "Front ARB (at wheel)", Unit = "N/mm", Group = "Suspension", Decimals = 1, Step = 5, Get = v => v.FrontSprings.ArbWheelRate, Set = (v, b, x) => v.FrontSprings.ArbWheelRate = Math.Max(0, x) },
            new SweepParam { Key = "arb_r", Label = "Rear ARB (at wheel)", Unit = "N/mm", Group = "Suspension", Decimals = 1, Step = 5, Get = v => v.RearSprings.ArbWheelRate, Set = (v, b, x) => v.RearSprings.ArbWheelRate = Math.Max(0, x) },
            new SweepParam { Key = "damp_f", Label = "Front damping scale", Unit = "%", Group = "Suspension", Decimals = 0, Step = 20, Get = v => 100,
                Set = (v, b, x) => { var s = v.FrontSprings; var o = b.FrontSprings; ScaleDamper(s.HeaveDamper, o.HeaveDamper, x / 100); ScaleDamper(s.RollDamper, o.RollDamper, x / 100); ScaleDamper(s.CornerDamper, o.CornerDamper, x / 100); } },
            new SweepParam { Key = "damp_r", Label = "Rear damping scale", Unit = "%", Group = "Suspension", Decimals = 0, Step = 20, Get = v => 100,
                Set = (v, b, x) => { var s = v.RearSprings; var o = b.RearSprings; ScaleDamper(s.HeaveDamper, o.HeaveDamper, x / 100); ScaleDamper(s.RollDamper, o.RollDamper, x / 100); ScaleDamper(s.CornerDamper, o.CornerDamper, x / 100); } },
            // tyres
            new SweepParam { Key = "grip", Label = "Tyre grip scale", Unit = "", Group = "Tyres", Decimals = 3, Step = 0.03, Get = v => v.Tyres.GripScale, Set = (v, b, x) => v.Tyres.GripScale = x },
            new SweepParam { Key = "lmuy", Label = "Tyre lateral friction scale LMUY", Unit = "", Group = "Tyres", Decimals = 3, Step = 0.05, Get = v => v.Tyres.FrontScaling.LMUY, Set = (v, b, x) => { v.Tyres.FrontScaling.LMUY = x; v.Tyres.RearScaling.LMUY = x; } },
            new SweepParam { Key = "lmux", Label = "Tyre longitudinal friction scale LMUX", Unit = "", Group = "Tyres", Decimals = 3, Step = 0.05, Get = v => v.Tyres.FrontScaling.LMUX, Set = (v, b, x) => { v.Tyres.FrontScaling.LMUX = x; v.Tyres.RearScaling.LMUX = x; } },
            new SweepParam { Key = "lky", Label = "Tyre cornering stiffness scale LKY", Unit = "", Group = "Tyres", Decimals = 3, Step = 0.1, Get = v => v.Tyres.FrontScaling.LKY, Set = (v, b, x) => { v.Tyres.FrontScaling.LKY = x; v.Tyres.RearScaling.LKY = x; } },
            new SweepParam { Key = "lkx", Label = "Tyre slip stiffness scale LKX", Unit = "", Group = "Tyres", Decimals = 3, Step = 0.1, Get = v => v.Tyres.FrontScaling.LKX, Set = (v, b, x) => { v.Tyres.FrontScaling.LKX = x; v.Tyres.RearScaling.LKX = x; } },
            new SweepParam { Key = "ellipse", Label = "Friction ellipse exponent", Unit = "", Group = "Tyres", Decimals = 2, Step = 0.5, Get = v => v.Tyres.TyreEllipseExponent, Set = (v, b, x) => v.Tyres.TyreEllipseExponent = Math.Max(1, x) },
            new SweepParam { Key = "relax", Label = "Tyre relaxation length", Unit = "m", Group = "Tyres", Decimals = 3, Step = 0.05, Get = v => v.Tyres.RelaxationLength, Set = (v, b, x) => v.Tyres.RelaxationLength = Math.Max(0, x) },
            // powertrain / brakes
            new SweepParam { Key = "ratio", Label = "Final drive ratio", Unit = "", Group = "Powertrain", Decimals = 2, Step = 0.5, Get = v => v.Powertrain.Ratio, Set = (v, b, x) => v.Powertrain.Ratio = x },
            new SweepParam { Key = "power", Label = "Power limit", Unit = "kW", Group = "Powertrain", Decimals = 0, Step = 5, Get = v => v.Powertrain.PowerLimitKw, Set = (v, b, x) => v.Powertrain.PowerLimitKw = x },
            new SweepParam { Key = "torque", Label = "Motor torque scale", Unit = "%", Group = "Powertrain", Decimals = 0, Step = 10, Get = v => 100,
                Set = (v, b, x) => v.Powertrain.TorqueNm = b.Powertrain.TorqueNm.Select(t => t * x / 100).ToArray() },
            new SweepParam { Key = "bias", Label = "Brake bias front", Unit = "%", Group = "Brakes", Decimals = 1, Step = 3, Get = v => 100 * v.Brakes.BiasFront, Set = (v, b, x) => v.Brakes.BiasFront = Stats.Clamp(x / 100, 0, 1) },
        };
        public static SweepParam Get(string key) => All.FirstOrDefault(p => p.Key == key) ?? Dynamic(key);
        /// <summary>Order of application: saved vehicles, then part versions, then the registry, then field paths.</summary>
        public static int Order(string key) { int i = All.FindIndex(p => p.Key == key); if (i >= 0) return i; if (key == "vehicle") return -2; if (key != null && key.StartsWith("part:")) return -1; return 100000; }

        // ---------------------------------------------------------------- dynamic parameters: any field path, part versions, vehicle versions
        static readonly System.Collections.Concurrent.ConcurrentDictionary<string, SweepParam> dyn = new System.Collections.Concurrent.ConcurrentDictionary<string, SweepParam>();
        static SweepParam Dynamic(string key)
        {
            if (string.IsNullOrEmpty(key)) return null; if (dyn.TryGetValue(key, out var cached)) return cached;
            if (key.StartsWith("path:")) return PathValid(key.Substring(5)) ? dyn.GetOrAdd(key, k => PathParam(k.Substring(5))) : null;
            if (key.StartsWith("part:") && Enum.TryParse<PartKind>(key.Substring(5), out var kind) && kind != PartKind.Track) return dyn.GetOrAdd(key, k => PartParam(kind));
            if (key == "vehicle") return dyn.GetOrAdd(key, k => VehicleParam());
            return null;
        }
        /// <summary>A numeric field of the vehicle by path (FrontSprings.HeaveK, Aero.ClA, Brakes.BiasFront, ChassisCoG.Z ...).</summary>
        public static bool PathValid(string path) { try { var v = new Vehicle(); return Stats.Finite(ReadPath(v, path)) || ReadPathType(path) != null; } catch { return false; } }
        static Type ReadPathType(string path)
        {
            Type t = typeof(Vehicle);
            foreach (var part in path.Split('.')) { var f = t.GetField(part); if (f != null) { t = f.FieldType; continue; } var pr = t.GetProperty(part); if (pr == null) return null; t = pr.PropertyType; }
            return t == typeof(double) || t == typeof(int) || t == typeof(float) ? t : null;
        }
        public static double ReadPath(object o, string path)
        {
            foreach (var part in path.Split('.'))
            {
                if (o == null) return double.NaN; var t = o.GetType(); var f = t.GetField(part);
                if (f != null) { o = f.GetValue(o); continue; }
                var pr = t.GetProperty(part); if (pr == null || pr.GetIndexParameters().Length > 0) return double.NaN; o = pr.GetValue(o, null);
            }
            return o is double d ? d : o is int i ? i : o is float fl ? fl : double.NaN;
        }
        /// <summary>Writes a numeric field by path (structs on the way, such as Vec3, are written back).</summary>
        public static bool WritePath(object root, string path, double x)
        {
            var parts = path.Split('.'); var chain = new List<(object owner, System.Reflection.FieldInfo f)>(); object o = root;
            for (int i = 0; i < parts.Length; i++)
            {
                var f = o?.GetType().GetField(parts[i]); if (f == null) return false;
                chain.Add((o, f)); if (i < parts.Length - 1) o = f.GetValue(o);
            }
            var last = chain[chain.Count - 1]; object val = last.f.FieldType == typeof(int) ? (object)(int)Math.Round(x) : last.f.FieldType == typeof(float) ? (object)(float)x : x;
            last.f.SetValue(last.owner, val);
            // write value types back up the chain
            for (int i = chain.Count - 1; i > 0; i--) { if (!chain[i].owner.GetType().IsValueType) break; chain[i - 1].f.SetValue(chain[i - 1].owner, chain[i].owner); }
            return true;
        }
        static SweepParam PathParam(string path)
        {
            var v0 = new Vehicle(); double x0 = ReadPath(v0, path);   // the template value only sets the step size
            return new SweepParam { Key = "path:" + path, Label = path, Unit = "", Group = "Any field", Decimals = 4, Step = Stats.Finite(x0) && Math.Abs(x0) > 1e-9 ? Math.Abs(x0) * 0.1 : 1,
                Geometry = path.StartsWith("Front.") || path.StartsWith("Rear.") || path.StartsWith("Steering."),
                Get = v => ReadPath(v, path), Set = (v, b, x) => WritePath(v, path, x) };
        }
        static Vehicle ApplyPart(Project p, Vehicle v, PartKind k, string data)
        {
            var tmp = new Project { Vehicle = Json.Clone(v) }; tmp.Sim = p.Sim; Parts.Apply(tmp, k, data); return tmp.Vehicle;
        }
        static SweepParam PartParam(PartKind k) => new SweepParam
        {
            Key = "part:" + k, Label = Parts.Label(k) + " version", Unit = "", Group = "Parts", Categorical = true, Geometry = k == PartKind.Chassis || k == PartKind.KinematicsFront || k == PartKind.KinematicsRear,
            Choices = p => new[] { "(current)" }.Concat(Parts.Lib(p).Parts.Where(q => q.Kind == k).OrderBy(q => q.Name).ThenBy(q => q.Version).Select(q => q.Label)).ToList(),
            Choose = (p, v, c) => { var pv = Parts.Lib(p).Parts.FirstOrDefault(q => q.Kind == k && q.Label == c); return pv == null ? v : ApplyPart(p, v, k, pv.Data); }
        };
        static SweepParam VehicleParam() => new SweepParam
        {
            Key = "vehicle", Label = "Saved vehicle", Unit = "", Group = "Parts", Categorical = true, Geometry = true,
            Choices = p => new[] { "(current car)" }.Concat(Parts.Lib(p).Vehicles.OrderBy(q => q.Name).ThenBy(q => q.Version).Select(q => q.Label)).ToList(),
            Choose = (p, v, c) =>
            {
                var vv = Parts.Lib(p).Vehicles.FirstOrDefault(q => q.Label == c); if (vv == null) return v;
                foreach (var k in Parts.All) { if (k == PartKind.Track) continue; var r = vv.Ref(k); var pv = r == null ? null : Parts.Find(p, k, r.Name, r.Version); if (pv != null) v = ApplyPart(p, v, k, pv.Data); }
                v.Name = vv.Name; return v;
            }
        };
    }

    public sealed class SweepDim
    {
        public string Key = "mass"; public double Min, Max; public int Steps = 3;
        /// <summary>Steps together with the previous dimension (same number of steps) instead of multiplying the grid.</summary>
        public bool Linked;
        public List<string> Choices = new List<string>();
        public SweepParam P => SweepParams.Get(Key);
        public List<object> Values()
        {
            var p = P; if (p == null) return new List<object>();
            if (p.Categorical) return Choices.Cast<object>().ToList();
            int n = Math.Max(1, Steps); return Enumerable.Range(0, n).Select(i => (object)(n == 1 ? Min : Min + (Max - Min) * i / (n - 1))).ToList();
        }
    }

    public enum SweepMetricKind { LowIsGood, HighIsGood }
    public sealed class SweepMetric { public string Key, Label, Unit; public bool HighIsGood; }

    public sealed class SweepSettings
    {
        public List<SweepDim> Dims = new List<SweepDim>();
        public EventEngine Engine = EventEngine.Envelope14Dof;
        public int MaxRuns = 400;
        /// <summary>Conditions every combination must meet, else it is marked DNF: expressions of the metrics (lap, accel, skid, end, energy, points),
        /// numeric sweep dimensions by key, and vehicle.&lt;field path&gt; of the combination's car, e.g. "energy &lt;= 6.5", "vehicle.Aero.ClA / vehicle.Aero.CdA &gt; 2".</summary>
        public List<string> Constraints = new List<string>();
    }

    public sealed class SweepRun
    {
        public int Index; public Dictionary<string, object> Values = new Dictionary<string, object>(); public Dictionary<string, double> M = new Dictionary<string, double>();
        public string Error; public EventTimes Times;
        public string Describe() => string.Join(", ", Values.Select(kv => { var p = SweepParams.Get(kv.Key); if (p == null) return $"{kv.Key}: {kv.Value}"; return kv.Value is double d ? $"{p.Label} {Fmt.F(d, p.Decimals)}{(p.Unit == "" ? "" : " " + p.Unit)}" : $"{p.Label}: {kv.Value}"; }));
    }

    public sealed class StudyResult
    {
        public List<string> DimKeys = new List<string>(); public List<SweepRun> Runs = new List<SweepRun>(); public SweepRun Baseline; public string Engine = ""; public double Seconds;
        public List<string> Notes = new List<string>();
    }

    public sealed class SensitivityParam
    {
        public string Key = ""; public double Step; public bool Use = true;
        public static List<SensitivityParam> Defaults() => new[] { "mass", "cg_h", "front_weight", "cla", "cda", "aero_front", "grip", "spring_f", "spring_r", "roll_f", "roll_r", "arb_f", "arb_r", "damp_f", "damp_r", "ratio", "bias", "wheelbase", "track_f", "track_r" }
            .Select(k => new SensitivityParam { Key = k, Step = SweepParams.Get(k).Step, Use = !new[] { "wheelbase", "track_f", "track_r", "damp_f", "damp_r", "arb_f", "arb_r" }.Contains(k) }).ToList();
    }

    public sealed class TornadoRow { public string Key, Label, Unit; public double Base, Step; public Dictionary<string, double> Minus = new Dictionary<string, double>(), Plus = new Dictionary<string, double>(); }

    public static class Sweep
    {
        public static readonly List<SweepMetric> Metrics = new List<SweepMetric>
        {
            new SweepMetric { Key = "lap", Label = "Autocross lap", Unit = "s" }, new SweepMetric { Key = "dlap", Label = "Δ lap vs baseline", Unit = "s" },
            new SweepMetric { Key = "points", Label = "Dynamic points", Unit = "pts", HighIsGood = true }, new SweepMetric { Key = "dpoints", Label = "Δ points vs baseline", Unit = "pts", HighIsGood = true },
            new SweepMetric { Key = "accel", Label = "Acceleration", Unit = "s" }, new SweepMetric { Key = "skid", Label = "Skidpad", Unit = "s" },
            new SweepMetric { Key = "end", Label = "Endurance", Unit = "s" }, new SweepMetric { Key = "energy", Label = "Endurance energy", Unit = "kWh" },
        };
        public static SweepMetric Metric(string k) => Metrics.FirstOrDefault(m => m.Key == k);

        /// <summary>All combinations (full factorial over groups of linked dimensions).</summary>
        public static List<Dictionary<string, object>> Combinations(List<SweepDim> dims)
        {
            var groups = new List<List<SweepDim>>();
            foreach (var d in dims.Where(d => d.P != null)) { if (d.Linked && groups.Count > 0) groups.Last().Add(d); else groups.Add(new List<SweepDim> { d }); }
            var res = new List<Dictionary<string, object>> { new Dictionary<string, object>() };
            foreach (var g in groups)
            {
                int n = g[0].Values().Count; var next = new List<Dictionary<string, object>>();
                foreach (var r in res)
                    for (int i = 0; i < n; i++)
                    {
                        var c = new Dictionary<string, object>(r);
                        foreach (var d in g) { var vals = d.Values(); if (vals.Count == 0) continue; c[d.Key] = vals[Math.Min(i, vals.Count - 1)]; }
                        next.Add(c);
                    }
                res = next;
            }
            return res;
        }

        /// <summary>Applies one combination to a copy of the base vehicle (setups and packages first, then the registry order).</summary>
        public static Vehicle Apply(Project p, Vehicle baseV, Dictionary<string, object> values)
        {
            var v = Json.Clone(baseV);
            foreach (var kv in values.OrderBy(k => SweepParams.Order(k.Key)))
            {
                var prm = SweepParams.Get(kv.Key); if (prm == null) continue;
                if (prm.Categorical) v = prm.Choose(p, v, kv.Value as string ?? "");
                else prm.Set(v, baseV, Convert.ToDouble(kv.Value));
            }
            return v;
        }

        static bool NeedsTables(IEnumerable<string> keys) => keys.Any(k => SweepParams.Get(k)?.Geometry == true);

        static readonly string[] MetricKeys = { "lap", "accel", "skid", "end", "energy", "points" };
        /// <summary>The first constraint the combination breaks (null = all met). Constraints naming a metric wait until the metrics exist.</summary>
        public static string Broken(IEnumerable<string> constraints, Vehicle v, Dictionary<string, object> values, Dictionary<string, double> metrics, bool before)
        {
            foreach (var c in constraints ?? Enumerable.Empty<string>())
            {
                if (string.IsNullOrWhiteSpace(c)) continue; var e = Expr.Parse(c);
                bool usesMetric = e.Variables().Any(n => MetricKeys.Contains(n)); if (before == usesMetric) continue;
                double r = e.Eval(n =>
                {
                    if (n.StartsWith("vehicle.")) return SweepParams.ReadPath(v, n.Substring(8));
                    if (metrics != null && metrics.TryGetValue(n, out var mv)) return mv;
                    if (values != null && values.TryGetValue(n, out var dv) && dv is double d) return d;
                    var prm = SweepParams.Get(n); if (prm != null && !prm.Categorical) return prm.Get(v);
                    throw new ExprError($"Unknown name '{n}' in the constraint", 0);
                });
                if (!Expr.Truth(r)) return c;
            }
            return null;
        }
        public static SweepRun Evaluate(Project p, Vehicle baseV, Dictionary<string, object> values, Track auto, Track line, EventEngine engine, VehicleTables shared, List<ScoreRow> field, double efMin, CancellationToken ct, List<string> constraints = null)
        {
            var run = new SweepRun { Values = values };
            try
            {
                var v = Apply(p, baseV, values);
                var pre = Broken(constraints, v, values, null, true); if (pre != null) { run.Error = "DNF: " + pre; return run; }
                var t = TransientEventSim.Events(v, p.Sim, auto, line, engine, v.Name, NeedsTables(values.Keys) ? null : shared, ct);
                run.Times = t; run.M["lap"] = t.Auto; run.M["accel"] = t.Acc; run.M["skid"] = t.Skid; run.M["end"] = t.End; run.M["energy"] = t.E;
                if (field != null && field.Count > 0 && new[] { t.Acc, t.Skid, t.Auto, t.End, t.E }.All(Stats.Finite)) run.M["points"] = PmStudies.PointsFor(t, field, efMin).Total;
                var post = Broken(constraints, v, values, run.M, false); if (post != null) run.Error = "DNF: " + post;
            }
            catch (OperationCanceledException) { throw; }
            catch (Exception ex) { run.Error = ex.Message; }
            return run;
        }

        public static StudyResult Run(Project p, Track auto, Track line, SweepSettings s, Action<string, double> progress, CancellationToken ct)
        {
            var sw = System.Diagnostics.Stopwatch.StartNew();
            var combos = Combinations(s.Dims); if (combos.Count > s.MaxRuns) throw new InvalidOperationException($"{combos.Count} combinations - reduce the steps (limit {s.MaxRuns}).");
            var res = new StudyResult { DimKeys = s.Dims.Where(d => d.P != null).Select(d => d.Key).ToList(), Engine = s.Engine == EventEngine.FullTransient ? "15-DOF lap (driver)" : "15-DOF envelope + speed plan on the line" };
            var baseV = Json.Clone(p.Vehicle); var shared = VehicleTables.Build(baseV);
            var field = PmStudies.FieldExcept(p.PointEstimator, baseV.Name); double efMin = p.PointEstimator.Options.EfMin;
            progress?.Invoke("baseline", 0);
            res.Baseline = Evaluate(p, baseV, new Dictionary<string, object>(), auto, line, s.Engine, shared, field, efMin, ct);
            var runs = new SweepRun[combos.Count]; int done = 0;
            var po = new ParallelOptions { CancellationToken = ct, MaxDegreeOfParallelism = Math.Max(1, Environment.ProcessorCount - 1) };
            Parallel.For(0, combos.Count, po, i =>
            {
                runs[i] = Evaluate(p, baseV, combos[i], auto, line, s.Engine, shared, field, efMin, ct, s.Constraints); runs[i].Index = i + 1;
                int k = Interlocked.Increment(ref done); progress?.Invoke($"{k} / {combos.Count}", (double)k / combos.Count);
            });
            res.Runs = runs.ToList();
            foreach (var r in res.Runs.Concat(new[] { res.Baseline }))
            {
                if (r.M.TryGetValue("lap", out var l) && res.Baseline.M.TryGetValue("lap", out var l0)) r.M["dlap"] = l - l0;
                if (r.M.TryGetValue("points", out var q) && res.Baseline.M.TryGetValue("points", out var q0)) r.M["dpoints"] = q - q0;
            }
            int dnf = res.Runs.Count(r => r.Error != null && r.Error.StartsWith("DNF: ")); if (dnf > 0) res.Notes.Add($"{dnf} combination(s) broke a constraint (DNF), e.g. {res.Runs.First(r => r.Error != null && r.Error.StartsWith("DNF: ")).Error.Substring(5)}.");
            int bad = res.Runs.Count(r => r.Error != null && !r.Error.StartsWith("DNF: ")); if (bad > 0) res.Notes.Add($"{bad} combination(s) failed (marked DNF): {res.Runs.First(r => r.Error != null && !r.Error.StartsWith("DNF: ")).Error}");
            if (line == null) res.Notes.Add("No racing line yet: laps use the track centreline. Run a lap first for the planned line.");
            res.Seconds = sw.Elapsed.TotalSeconds; return res;
        }

        /// <summary>One-at-a-time sensitivity: each parameter -step and +step from the current car.</summary>
        public static (SweepRun baseRun, List<TornadoRow> rows) Tornado(Project p, Track auto, Track line, List<(string key, double step)> prms, EventEngine engine, Action<string, double> progress, CancellationToken ct)
        {
            var baseV = Json.Clone(p.Vehicle); var shared = VehicleTables.Build(baseV);
            var field = PmStudies.FieldExcept(p.PointEstimator, baseV.Name); double efMin = p.PointEstimator.Options.EfMin;
            var b = Evaluate(p, baseV, new Dictionary<string, object>(), auto, line, engine, shared, field, efMin, ct);
            var jobs = new List<(int row, int sign, Dictionary<string, object> vals)>(); var rows = new List<TornadoRow>();
            foreach (var (key, step) in prms)
            {
                var prm = SweepParams.Get(key); if (prm == null || prm.Categorical) continue; double x0 = prm.Get(baseV);
                rows.Add(new TornadoRow { Key = key, Label = prm.Label, Unit = prm.Unit, Base = x0, Step = step });
                jobs.Add((rows.Count - 1, -1, new Dictionary<string, object> { { key, x0 - step } })); jobs.Add((rows.Count - 1, 1, new Dictionary<string, object> { { key, x0 + step } }));
            }
            var outp = new SweepRun[jobs.Count]; int done = 0;
            var po = new ParallelOptions { CancellationToken = ct, MaxDegreeOfParallelism = Math.Max(1, Environment.ProcessorCount - 1) };
            Parallel.For(0, jobs.Count, po, i => { outp[i] = Evaluate(p, baseV, jobs[i].vals, auto, line, engine, shared, field, efMin, ct); int k = Interlocked.Increment(ref done); progress?.Invoke(rows[jobs[i].row].Label, (double)k / jobs.Count); });
            for (int i = 0; i < jobs.Count; i++)
            {
                var r = rows[jobs[i].row]; var d = jobs[i].sign < 0 ? r.Minus : r.Plus;
                foreach (var kv in outp[i].M) if (b.M.TryGetValue(kv.Key, out var bv)) d[kv.Key] = kv.Value - bv;
            }
            return (b, rows);
        }
    }
}
