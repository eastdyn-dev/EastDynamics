// EastDynamics command line (EastDynamicsCli.exe): every simulation of the app without the UI, for scripts, batch runs
// and the Python package (python/eastdynamics). Output is JSON on stdout (or --out file); channels go to --csv.
//
//   EastDynamicsCli <command> --project file.eastlap [--set Path=Value ...] [options]   (no car is built in: the project file
//                                                  carries the vehicle; log-info and export-ld need none)
//
//   info                         car summary, engines available
//   characteristics              ride / roll / steady-state characteristics (the Car page)
//   lap [--nmpc] [--multibody]   a lap of the project's track (15-DOF; --multibody also drives the plan in Chrono)
//   sweep --param P --values a,b,c [--metric lap_time]
//   mb <type> [--spec '{json}'] [key=value ...]    multibody run: settle, kc, step_steer, sine_steer, freq_sweep,
//                                                  constant_radius, straight, kerb, road
//   compare-step [--speed 50] [--rack 6]           the 15-DOF and multibody step steer, channel means side by side
//   log-info <file.ld|.csv>                        channels, the detected mapping and laps
//   log-compare <file> [--lap n] [--multibody] [--match 3]   the log against a simulated lap on the logged path (the
//                                                  driver's line matched so the path it drives is the logged one)
//   log-fit <file> [--lap n] [--aero] [--power] [--passes 5] [--save fitted.eastlap]
//   export-chrono <dir>                            model.blob + geometry.json for the ctypes binding (python)
//   export-ld <in.csv> <out.ld>                    a run's channels (CSV) as a MoTeC .ld for i2
//
//   run <step|torque_step|release|coast> [--speed 60] [--sw 40] [--torque 4] [--duration 4] [--script s.txt] [--csv out.csv] [--channels a,b]
//   linearise [--speed 60] [--ay 0] [--matrices dir]   trim, A B C D, modes (frequency, damping, motion)
//   outputs                                        every output channel of the model with its unit and meaning
//   params export [--file f.edpar] | params check f.edpar      the project as a parameter file / a file's problems
//   fmu [--file car.fmu] [--speed 60]              the vehicle as an FMI 2.0 co-simulation FMU
//   --par a.edpar[,b.edpar]                        parameter files applied to the project before --set
//   --set Vehicle.Tyres.GripScale=0.7  --set Sim.Multibody.Dt=0.001  --set "Vehicle.Front.Points[uwb_o].L.Z=290"
using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using EastLap.Analysis;
using EastLap.Chrono;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.IO;
using EastLap.Model;

static class Cli
{
    static readonly CultureInfo C = CultureInfo.InvariantCulture;
    static Dictionary<string, string> opts = new Dictionary<string, string>(); static List<string> pos = new List<string>(); static List<string> sets = new List<string>();
    static bool Flag(string k) => opts.ContainsKey(k);
    static string Opt(string k, string d = null) => opts.TryGetValue(k, out var v) ? v : d;
    static double OptD(string k, double d) => opts.TryGetValue(k, out var v) && double.TryParse(v, NumberStyles.Float, CultureInfo.InvariantCulture, out var x) ? x : d;
    static double Num(string k, double d) => opts.TryGetValue(k, out var v) ? double.Parse(v, C) : d;

    static int Main(string[] args)
    {
        for (int i = 0; i < args.Length; i++)
        {
            var a = args[i];
            if (a == "--set" && i + 1 < args.Length) { sets.Add(args[++i]); continue; }
            if (a.StartsWith("--")) { var k = a.Substring(2); if (i + 1 < args.Length && !args[i + 1].StartsWith("--") && !IsBool(k)) opts[k] = args[++i]; else opts[k] = "true"; continue; }
            pos.Add(a);
        }
        if (pos.Count == 0) { Console.Error.WriteLine("usage: EastDynamicsCli <info|characteristics|lap|sweep|run|points|linearise|outputs|params|fmu|update|mb|compare-step|log-info|log-compare|log-fit|export-chrono|export-ld|fit-tyre> [--project p] [--par file.edpar] [--set Path=Value]"); return 2; }
        try
        {
            var result = Dispatch(pos[0]);
            var json = Json.Write(result, true);
            var outp = Opt("out"); if (outp != null) File.WriteAllText(outp, json); else Console.WriteLine(json);
            return 0;
        }
        catch (Exception ex) { Console.Error.WriteLine("error: " + ex.Message); if (Flag("trace")) Console.Error.WriteLine(ex); return 1; }
    }
    static bool IsBool(string k) => k == "no-combined" || k == "report" || k == "nmpc" || k == "multibody" || k == "aero" || k == "power" || k == "trace" || k == "strict";

    // ------------------------------------------------------------------ project and overrides
    static Project LoadProject()
    {
        var p = Opt("project"); Project pr;
        if (p == null) throw new ArgumentException("--project <car file.eastlap> is required: EastDynamics has no built-in car");
        pr = Project.FromJson(File.ReadAllText(p));
        if (pr.Vehicle.IsBlank()) throw new ArgumentException($"{Path.GetFileName(p)} has no vehicle (no hardpoints): open it in EastDynamics and load or import one first");
        // parameter files (--par a.edpar[,b.edpar]) before the --set overrides
        var par = Opt("par");
        if (par != null)
            foreach (var f in par.Split(',').Select(q => q.Trim()).Where(q => q.Length > 0))
            {
                var rr = ParamFile.Read(f, pr.Vehicle, pr.Sim); foreach (var m in rr.Messages) Console.Error.WriteLine("warning: " + m);
                if (rr.Messages.Count > 0 && Flag("strict")) throw new ArgumentException($"{rr.Messages.Count} problems in {f}");
            }
        foreach (var s in sets) Apply(pr, s);
        return pr;
    }

    /// <summary>Sets a field by path ("Vehicle.Tyres.GripScale", "Vehicle.Front.Points[uwb_o].L.Z") on the project.</summary>
    public static void Apply(object root, string assignment)
    {
        int eq = assignment.IndexOf('='); if (eq < 0) throw new ArgumentException("--set needs Path=Value: " + assignment);
        string path = assignment.Substring(0, eq).Trim(), value = assignment.Substring(eq + 1).Trim();
        var parts = Tokens(path); object cur = root;
        for (int i = 0; i < parts.Count - 1; i++) cur = Get(cur, parts[i]) ?? throw new ArgumentException($"'{path}': '{parts[i]}' is null");
        Set(cur, parts[parts.Count - 1], value, path);
    }
    static List<string> Tokens(string path)
    {
        var l = new List<string>();
        foreach (var seg in path.Split('.'))
        {
            int b = seg.IndexOf('[');
            if (b < 0) { l.Add(seg); continue; }
            if (b > 0) l.Add(seg.Substring(0, b));
            foreach (var k in seg.Substring(b).Split(new[] { '[', ']' }, StringSplitOptions.RemoveEmptyEntries)) l.Add("[" + k + "]");
        }
        return l;
    }
    static object Get(object o, string name)
    {
        if (name.StartsWith("["))
        {
            var key = name.Trim('[', ']');
            if (o is IDictionary d) { foreach (var k in d.Keys) if (k.ToString() == key) return d[k]; throw new ArgumentException("no key " + key); }
            if (o is IList l) return l[int.Parse(key, C)];
            throw new ArgumentException("not indexable: " + name);
        }
        var t = o.GetType(); var f = t.GetField(name, BindingFlags.Public | BindingFlags.Instance | BindingFlags.IgnoreCase);
        if (f != null) return f.GetValue(o);
        var p = t.GetProperty(name, BindingFlags.Public | BindingFlags.Instance | BindingFlags.IgnoreCase);
        if (p != null) return p.GetValue(o);
        throw new ArgumentException($"{t.Name} has no field '{name}'");
    }
    static void Set(object o, string name, string value, string path)
    {
        if (name.StartsWith("["))
        {
            var key = name.Trim('[', ']');
            if (o is IDictionary d) { var vt = d.GetType().GetGenericArguments().Last(); d[key] = Conv(value, vt); return; }
            if (o is IList l) { var et = l.GetType().IsArray ? l.GetType().GetElementType() : l.GetType().GetGenericArguments()[0]; l[int.Parse(key, C)] = Conv(value, et); return; }
        }
        var t = o.GetType(); var f = t.GetField(name, BindingFlags.Public | BindingFlags.Instance | BindingFlags.IgnoreCase);
        if (f != null) { f.SetValue(o, Conv(value, f.FieldType)); return; }
        var p = t.GetProperty(name, BindingFlags.Public | BindingFlags.Instance | BindingFlags.IgnoreCase);
        if (p != null && p.CanWrite) { p.SetValue(o, Conv(value, p.PropertyType)); return; }
        throw new ArgumentException($"'{path}': {t.Name} has no settable field '{name}'");
    }
    static object Conv(string v, Type t)
    {
        if (t == typeof(string)) return v;
        if (t == typeof(double)) return double.Parse(v, C);
        if (t == typeof(int)) return int.Parse(v, C);
        if (t == typeof(bool)) return v == "1" || v.Equals("true", StringComparison.OrdinalIgnoreCase);
        if (t.IsEnum) return Enum.Parse(t, v, true);
        if (t == typeof(double[])) return v.Split(',').Select(x => double.Parse(x, C)).ToArray();
        if (t == typeof(Vec3)) { var a = v.Trim('(', ')').Split(',').Select(x => double.Parse(x, C)).ToArray(); return new Vec3(a[0], a[1], a[2]); }
        return Json.FromTree(t, Json.Parse(v), null);
    }

    static VehicleModel Model(Project p) => new VehicleModel(p.Vehicle, VehicleTables.Build(p.Vehicle), p.Sim);
    static Track TrackOf(Project p) => Track.FromCsv(string.IsNullOrWhiteSpace(p.Sim.TrackCsv) ? Examples.DefaultTrack() : p.Sim.TrackCsv, p.Sim, p.Sim.TrackName);
    static void SaveCsv(SimResult r, string path)
    {
        if (path == null || r == null) return;
        var names = r.Names.ToList(); int n = r.Length;
        using (var w = new StreamWriter(path))
        {
            w.WriteLine(string.Join(",", names.Select(k => $"{k} [{(r.Units.TryGetValue(k, out var u) ? u : "")}]")));
            for (int i = 0; i < n; i++) w.WriteLine(string.Join(",", names.Select(k => r.Ch[k].Length > i ? r.Ch[k][i].ToString("G9", C) : "")));
        }
    }
    static Dictionary<string, object> D(params (string k, object v)[] kv) { var d = new Dictionary<string, object>(); foreach (var (k, v) in kv) d[k] = v is double x && !Stats.Finite(x) ? null : v; return d; }

    // ------------------------------------------------------------------ tyre fitting
    /// <summary>
    /// fit-tyre data1 [data2 ...] --tir out.tir [--template old.tir] [--compare other.tir] [--fnomin N] [--radius m] [--pressure kPa] [--no-combined] [--report]
    /// Fits a PAC2002 .tir to steady-state test data (.mat or delimited text with FZ, FY, SA, ... columns).
    /// </summary>
    static object FitTyre()
    {
        var files = pos.Skip(1).ToList();
        if (files.Count == 0) throw new ArgumentException("fit-tyre needs one or more data files (.mat, .csv, .dat, .txt)");
        var data = EastLap.Tyres.Fitting.TyreData.Merge(files.Select(f => EastLap.Tyres.Fitting.TyreData.LoadAny(f)));
        var ss = new EastLap.Tyres.Fitting.SteadyStateOptions { Pressure = OptD("pressure", double.NaN) };
        var bins = EastLap.Tyres.Fitting.SteadyState.Separate(data, ss);
        bins.Notes.InsertRange(0, data.Notes);
        var o = new EastLap.Tyres.Fitting.TyreFitOptions
        {
            Fnomin = OptD("fnomin", 0), UnloadedRadius = OptD("radius", 0), FitCombined = !Flag("no-combined"),
            TemplateTir = Opt("template") != null ? File.ReadAllText(Opt("template")) : null, Source = string.Join(", ", files.Select(Path.GetFileName)),
        };
        var r = EastLap.Tyres.Fitting.TyreFitter.Fit(bins, o, new Progress<string>(m => Console.Error.WriteLine(m)));
        var tir = Opt("tir");
        if (tir != null) File.WriteAllText(tir, r.TirText);
        if (Flag("report")) Console.Error.WriteLine(EastLap.Tyres.Fitting.TyreFitter.Report(r));
        var cmp = Opt("compare") == null ? null : EastLap.Tyres.Fitting.TyreFitter.Compare(r, EastLap.Tyres.TirFile.Load(Opt("compare")));
        return D(("tir", tir), ("fnomin", r.Values["FNOMIN"]), ("loads", bins.LoadLevels), ("inclinations_deg", bins.GammaLevels.Select(g => g * 180 / Math.PI).ToArray()),
            ("pressure_kpa", bins.Pressure), ("points", D(("lateral", bins.Lateral.Count), ("longitudinal", bins.Longitudinal.Count), ("combined", bins.Combined.Count))),
            ("stages", r.Stages.Select(st => D(("name", st.Name), ("points", st.Points), ("rms", st.Rms), ("rms_percent", st.RmsPercent),
                ("coefficients", st.Fitted.ToDictionary(f => f.key, f => (object)D(("value", f.value), ("std_err", f.stdErr)))), ("held", st.Held), ("notes", st.Notes))).ToList()),
            ("compare", cmp?.Select(c => D(("stage", c.stage), ("rms", c.rms), ("orientation", c.orientation))).ToList()),
            ("warnings", r.Warnings));
    }

    // ------------------------------------------------------------------ commands
    static object Dispatch(string cmd)
    {
        switch (cmd)
        {
            case "info": return Info();
            case "characteristics": { var p = LoadProject(); var c = CarCharacteristics.Compute(p.Vehicle, p.Sim); return Json.ToTree(c); }
            case "lap": return Lap();
            case "sweep": return Sweep();
            case "mb": return Multibody();
            case "compare-step": return CompareStep();
            case "log-info": return LogInfo();
            case "log-compare": return LogCompareCmd();
            case "log-fit": return LogFit();
            case "export-chrono": return ExportChrono();
            case "export-ac": return ExportAc();
            case "export-ld": return ExportLd();
            case "fit-tyre": return FitTyre();
            case "params": return Params();
            case "linearise": case "linearize": return Linearise();
            case "fmu": return Fmu();
            case "outputs": { var p = LoadProject(); return OutputCatalog.For(Model(p)).Select(v => D(("name", v.Name), ("unit", v.Unit), ("category", v.Category), ("description", v.Description))).ToList(); }
            case "run": return RunEvent();
            case "points": return Points();
            case "update": return Update();
            default: throw new ArgumentException("unknown command " + cmd);
        }
    }

    /// <summary>params export [--file out.edpar] | params check &lt;file&gt;: the project's settings as a parameter file, or a file's problems.</summary>
    static object Params()
    {
        var sub = pos.Count > 1 ? pos[1] : "export"; var p = LoadProject();
        if (sub == "export") { var text = ParamFile.Write(p.Vehicle, p.Sim, p.Vehicle.Name); var f = Opt("file"); if (f != null) { File.WriteAllText(f, text); return D(("file", f), ("lines", text.Split('\n').Length)); } Console.Write(text); Environment.Exit(0); }
        if (sub == "check") { if (pos.Count < 3) throw new ArgumentException("params check <file>"); var r = ParamFile.Read(pos[2], p.Vehicle, p.Sim); return D(("values_set", r.Set), ("files", r.Files), ("problems", r.Messages)); }
        throw new ArgumentException("params export [--file out.edpar] | params check <file>");
    }
    /// <summary>linearise [--speed 60] [--ay 0] [--matrices dir]: modes, steady gains and optionally A, B, C, D files.</summary>
    static object Linearise()
    {
        var p = LoadProject(); var m = Model(p); double v = OptD("speed", 60), ay = OptD("ay", 0);
        var lm = LinearAnalysis.Linearise(m, v, ay); var r = LinearAnalysis.Result(lm, "linear");
        var files = Opt("matrices") != null ? LinearAnalysis.Export(lm, Opt("matrices"), p.Vehicle.Name) : new List<string>();
        var modes = new List<object>();
        for (int i = 0; i < lm.Eigen.Length; i++) { var l = lm.Eigen[i]; if (l.Imaginary < -1e-9) continue; modes.Add(D(("real", l.Real), ("imag_hz", l.Imaginary / (2 * Math.PI)), ("frequency_hz", l.Magnitude / (2 * Math.PI)), ("damping", l.Magnitude > 0 ? -l.Real / l.Magnitude : double.NaN), ("motion", lm.ModeNames[i]))); }
        return D(("speed_kmh", v), ("ay_g", lm.AyG), ("states", lm.StateNames), ("inputs", lm.InputNames), ("outputs", lm.OutputNames), ("modes", modes), ("scalars", Obj(r.Scalars)), ("files", files));
    }
    /// <summary>fmu --file car.fmu [--speed 60]: the vehicle as an FMI 2.0 co-simulation FMU.</summary>
    static object Fmu()
    {
        var p = LoadProject(); var f = Opt("file") ?? (p.Vehicle.Name + ".fmu"); var dir = FmuExport.BinariesDir(AppDomain.CurrentDomain.BaseDirectory);
        var notes = FmuExport.Write(Model(p), OptD("speed", 60), dir, f, p.Vehicle.Name); return D(("file", Path.GetFullPath(f)), ("platforms", notes), ("outputs", FmuExport.Outputs.Select(o => o.name).ToArray()));
    }
    /// <summary>run &lt;step|torque_step|release|coast&gt; [--speed 60] [--sw 40] [--torque 4] [--duration 4] [--script file.txt] [--csv out.csv]:
    /// an open-loop 15-DOF event with the project's run setup (integrator, script, imported channels).</summary>
    static object RunEvent()
    {
        var p = LoadProject(); if (Opt("script") != null) p.Sim.Script = File.ReadAllText(Opt("script")); var m = Model(p); string type = pos.Count > 1 ? pos[1] : "step";
        double v = OptD("speed", 60), sw = OptD("sw", 40), dur = OptD("duration", 4), perRev = p.Vehicle.Steering.RackMmPerRev > 0 ? p.Vehicle.Steering.RackMmPerRev : 87.9, sg = Math.Sign(m.RackFor(0.02) - m.RackFor(0)); if (sg == 0) sg = 1;
        RunScript.Last = null; SimResult r;
        if (type == "torque_step" || type == "release") r = TorqueSteer.Run(m, type == "release" ? 1 : 0, v, OptD("torque", 4), sw, OptD("rise", 0.1), dur, sg * perRev / 360);
        else if (type == "step" || type == "coast") r = EngineCompare.Run15Dof(m, type == "coast" ? "step_steer" : "step_steer", v, type == "coast" ? 0 : sg * sw / 360 * perRev, dur);
        else throw new ArgumentException("run step|torque_step|release|coast");
        RunScript.Last?.MergeInto(r); var ls = RunScript.LastSim; if (ls?.LastX != null) RunScript.SaveFinalState(r, ls, ls.LastX);
        var csv = Opt("csv"); if (csv != null) { var os = p.Sim; if (Opt("channels") != null) os.OutputChannels = Opt("channels").Split(',').Select(q => q.Trim()).ToList(); var tmp = OutputWriter.Write(r, os, Path.GetDirectoryName(Path.GetFullPath(csv))); if (!string.Equals(Path.GetFullPath(tmp), Path.GetFullPath(csv), StringComparison.OrdinalIgnoreCase)) { if (File.Exists(csv)) File.Delete(csv); File.Move(tmp, csv); } }
        return D(("type", type), ("samples", r.Length), ("scalars", Obj(r.Scalars.Where(kv => !kv.Key.StartsWith("state:")))), ("notes", r.Notes), ("final", Obj(r.Names.Select(n => new KeyValuePair<string, double>(n, r[n].Length > 0 ? r[n][r[n].Length - 1] : double.NaN)))));
    }

    /// <summary>points --field results.csv [--engine driver|envelope] [--laps N] [--times acc,skid,auto,end]: the car's dynamic-event
    /// points (FSAE 2027 rules, EastLap.PointMass.Scoring) against a field of real results. The field CSV has a header row, then one row per
    /// team: Team, Acceleration [s], Skidpad [s], Autocross [s], Endurance [s], and optionally the share of endurance completed
    /// (0 to 1, blank = 1 with an endurance time, 0 without). A blank or non-numeric time is no valid run. --laps sets the
    /// endurance laps that count for the car (default: endurance distance / lap length); --times skips the simulation.</summary>
    static object Points()
    {
        var path = Opt("field") ?? throw new ArgumentException("points --field results.csv [--engine driver|envelope] [--laps N]");
        var field = ReadField(path); EastLap.PointMass.EventTimes t; string source; double perLap = double.NaN, laps = double.NaN;
        if (Opt("times") != null)
        {
            var v = Opt("times").Split(',').Select(x => double.Parse(x, CultureInfo.InvariantCulture)).ToArray();
            if (v.Length != 4) throw new ArgumentException("--times acc,skid,auto,end");
            t = new EastLap.PointMass.EventTimes { Acc = v[0], Skid = v[1], Auto = v[2], End = v[3] }; source = "given times";
        }
        else
        {
            var p = LoadProject(); var track = TrackOf(p);
            var engine = Opt("engine", "driver") == "envelope" ? EventEngine.Envelope14Dof : EventEngine.FullTransient;
            t = TransientEventSim.Events(p.Vehicle, p.Sim, track, null, engine, p.Vehicle.Name); source = t.Source;
            double simLaps = Math.Max(1, p.Sim.EnduranceDistance / Math.Max(1, track.Length)); perLap = t.End / simLaps;
            laps = OptD("laps", simLaps); t.End = perLap * laps;
        }
        var me = new EastLap.PointMass.ScoreRow { Name = Opt("name", "This car"), Mine = true, Acc = t.Acc, Skid = t.Skid, Auto = t.Auto, End = t.End, E = double.NaN };
        var rows = field.Concat(new[] { me }).ToList(); EastLap.PointMass.Scoring.Score(rows);
        object N(double x) => EastLap.PointMass.Scoring.Valid(x) || x == 0 ? (object)Math.Round(x, 4) : null;
        int Rank(Func<EastLap.PointMass.ScoreRow, double> f) => rows.Count(r => f(r) > f(me) + 1e-9) + 1;
        var table = rows.OrderByDescending(r => r.PAcc + r.PSkid + r.PAuto + r.PEnd).Select(r => D(("team", r.Name), ("acceleration", N(r.PAcc)), ("skidpad", N(r.PSkid)), ("autocross", N(r.PAuto)), ("endurance", N(r.PEnd)), ("total", N(r.PAcc + r.PSkid + r.PAuto + r.PEnd)))).ToList();
        return D(("car", me.Name), ("source", source), ("times", D(("acceleration_s", N(t.Acc)), ("skidpad_s", N(t.Skid)), ("autocross_s", N(t.Auto)), ("endurance_s", N(t.End)), ("endurance_lap_s", N(perLap)), ("endurance_laps", N(laps)))),
                 ("points", D(("acceleration", N(me.PAcc)), ("skidpad", N(me.PSkid)), ("autocross", N(me.PAuto)), ("endurance", N(me.PEnd)), ("total", N(me.PAcc + me.PSkid + me.PAuto + me.PEnd)))),
                 ("rank", D(("acceleration", Rank(r => r.PAcc)), ("skidpad", Rank(r => r.PSkid)), ("autocross", Rank(r => r.PAuto)), ("endurance", Rank(r => r.PEnd)), ("total", Rank(r => r.PAcc + r.PSkid + r.PAuto + r.PEnd)), ("teams", rows.Count))),
                 ("note", "Efficiency is not scored: the field has no energy data."), ("field", table));
    }

    static List<EastLap.PointMass.ScoreRow> ReadField(string path)
    {
        double V(string[] c, int i) => i < c.Length && double.TryParse(c[i].Trim(), NumberStyles.Float, CultureInfo.InvariantCulture, out var x) ? x : double.NaN;
        var rows = new List<EastLap.PointMass.ScoreRow>();
        foreach (var line in File.ReadAllLines(path).Skip(1))
        {
            if (string.IsNullOrWhiteSpace(line) || line.TrimStart().StartsWith("#")) continue;
            var c = line.Split(','); if (c[0].Trim().Length == 0) continue;
            rows.Add(new EastLap.PointMass.ScoreRow { Name = c[0].Trim(), Acc = V(c, 1), Skid = V(c, 2), Auto = V(c, 3), End = V(c, 4), EndFraction = V(c, 5), E = double.NaN });
        }
        if (rows.Count == 0) throw new ArgumentException(path + " has no teams (a header row, then Team, Acceleration, Skidpad, Autocross, Endurance[, share of endurance completed])");
        return rows;
    }

    static Dictionary<string, object> Obj(IEnumerable<KeyValuePair<string, double>> kv) { var d = new Dictionary<string, object>(); foreach (var q in kv) d[q.Key] = Stats.Finite(q.Value) ? (object)q.Value : null; return d; }

    /// <summary>update check [--url U]: reads the signed update manifest and reports whether a newer version is offered.</summary>
    static object Update()
    {
        string url = Opt("url") ?? Updater.DefaultUrl; var r = Updater.Check(url);
        var d = new Dictionary<string, object> { ["url"] = url, ["state"] = r.State.ToString(), ["current"] = AppInfo.Version };
        if (r.State == UpdateState.Error) d["error"] = r.Error;
        else { d["message"] = r.Message; if (r.Manifest != null) { d["available"] = r.Manifest.Version; d["mandatory"] = r.Mandatory; d["download"] = r.Manifest.Url; d["sha256"] = r.Manifest.Sha256; d["notes"] = r.Manifest.NotesText; } }
        return d;
    }

    static object Info()
    {
        var p = LoadProject(); var d = VehicleDerived.Compute(p.Vehicle);
        return D(("name", p.Vehicle.Name), ("mass_kg", d.TotalMass), ("cg_mm", new[] { d.CG.X, d.CG.Y, d.CG.Z }), ("wheelbase_mm", d.WheelbaseMm), ("track_front_mm", d.FrontTrackMm),
                 ("track_rear_mm", d.RearTrackMm), ("front_weight", 1 - d.RearWeightFraction), ("native_core", EastLap.Native.NativeCore.Active), ("multibody", ChronoEngine.Available),
                 ("multibody_info", ChronoEngine.Available ? ChronoEngine.BuildInfo : ChronoEngine.LastError), ("issues", d.Issues));
    }

    static object Lap()
    {
        var p = LoadProject(); var m = Model(p); var track = TrackOf(p);
        var lap = LapSim.Run(m, track, p.Sim, new LapOptions { Name = p.Vehicle.Name, Controller = Flag("nmpc") });
        SaveCsv(lap.Transient, Opt("csv"));
        var res = D(("lap_time", lap.LapTime), ("cones_struck", lap.Cones?.Hits.Count), ("lap_time_penalised", lap.PenalisedLapTime), ("transient_lap_time", lap.TransientLapTime), ("plan_lap_time", lap.PlanLapTime), ("qss_lap_time", lap.QssLapTime), ("energy_kwh", lap.EnergyKWh),
                    ("controller", lap.Controller), ("notes", lap.Notes));
        if (Flag("multibody"))
        {
            using (var car = new ChronoCar(m))
            {
                var r = car.Run(ChronoSpecs.Lap(p.Sim, lap.Plan.Line, lap.Plan.LineV, lap.Plan.LineAx));
                res["multibody"] = r.Numbers.ToDictionary(kv => kv.Key, kv => Stats.Finite(kv.Value) ? (object)kv.Value : null);
                SaveCsv(r.Channels, Opt("mb-csv"));
            }
        }
        return res;
    }

    static object Sweep()
    {
        var param = Opt("param") ?? throw new ArgumentException("--param Path needed"); var values = (Opt("values") ?? "").Split(',').Where(x => x.Length > 0).ToArray();
        var metric = Opt("metric", "lap_time"); var rows = new List<object>();
        foreach (var v in values)
        {
            var p = LoadProject(); Apply(p, param + "=" + v); var m = Model(p);
            double val;
            if (metric == "lap_time" || metric == "qss_lap_time" || metric == "energy_kwh")
            {
                var lap = LapSim.Run(m, TrackOf(p), p.Sim, new LapOptions { Name = v, Transient = metric != "qss_lap_time", Controller = Flag("nmpc") });
                val = metric == "lap_time" ? lap.LapTime : metric == "qss_lap_time" ? lap.QssLapTime : lap.EnergyKWh;
            }
            else
            {
                var c = CarCharacteristics.Compute(p.Vehicle, p.Sim); var f = typeof(CarCharacteristics).GetField(metric, BindingFlags.Public | BindingFlags.Instance | BindingFlags.IgnoreCase);
                if (f == null) throw new ArgumentException("unknown metric " + metric + " (lap_time, qss_lap_time, energy_kwh or a CarCharacteristics field)");
                val = Convert.ToDouble(f.GetValue(c));
            }
            rows.Add(D(("value", v), (metric, val))); Console.Error.WriteLine($"{param} = {v}: {metric} = {val:G6}");
        }
        return D(("param", param), ("metric", metric), ("rows", rows));
    }

    static object Multibody()
    {
        if (pos.Count < 2) throw new ArgumentException("mb <type>: settle, kc, step_steer, sine_steer, freq_sweep, constant_radius, straight, kerb, road");
        var p = LoadProject(); var m = Model(p); string type = pos[1];
        string spec = Opt("spec");
        if (spec == null)
        {
            // key=value pairs after the type, numbers or strings
            var parts = new List<string> { "\"type\":\"" + type + "\"", "\"dt\":" + p.Sim.Multibody.Dt.ToString("R", C), "\"sample_hz\":" + p.Sim.Multibody.SampleHz.ToString("R", C) };
            foreach (var kv in pos.Skip(2))
            {
                int e = kv.IndexOf('='); if (e < 0) continue; var k = kv.Substring(0, e); var v = kv.Substring(e + 1);
                parts.Add($"\"{k}\":" + (double.TryParse(v, NumberStyles.Float, C, out _) || v == "true" || v == "false" || v.StartsWith("{") || v.StartsWith("[") ? v : "\"" + v + "\""));
            }
            if (type == "road" && !pos.Any(x => x.StartsWith("zl=")))
            {
                double dist = pos.Where(x => x.StartsWith("distance=")).Select(x => double.Parse(x.Substring(9), C)).DefaultIfEmpty(200).First();
                int cls = pos.Where(x => x.StartsWith("class=")).Select(x => " ABCD".IndexOf(x.Substring(6).ToUpperInvariant()[0])).DefaultIfEmpty(2).First();
                int seed = pos.Where(x => x.StartsWith("seed=")).Select(x => int.Parse(x.Substring(5), C)).DefaultIfEmpty(1).First();
                var prof = new RoadProfile(Math.Max(1, cls), dist + 80, seed);
                parts.Add("\"zl\":[" + string.Join(",", prof.Left.Select(z => (z * 1000).ToString("G6", C))) + "],\"zr\":[" + string.Join(",", prof.Right.Select(z => (z * 1000).ToString("G6", C))) + "],\"dx\":" + prof.Dx.ToString("R", C));
            }
            spec = "{" + string.Join(",", parts) + "}";
        }
        using (var car = new ChronoCar(m))
        {
            var r = car.Run(spec, f => { Console.Error.Write($"\r{type} {100 * f:F0} %   "); return true; });
            Console.Error.WriteLine();
            SaveCsv(r.Channels, Opt("csv"));
            var d = new Dictionary<string, object> { ["type"] = r.Type, ["wall_seconds"] = r.WallSeconds };
            foreach (var kv in r.Numbers) d[kv.Key] = Stats.Finite(kv.Value) ? (object)kv.Value : null;
            foreach (var kv in r.Arrays) d[kv.Key] = kv.Value;
            return d;
        }
    }

    static object CompareStep()
    {
        var p = LoadProject(); var m = Model(p); double v = Num("speed", 50), rack = Num("rack", 6), dur = Num("duration", 3.5);
        var a = EngineCompare.Run15Dof(m, "step_steer", v, rack, dur);
        ChronoResult b; using (var car = new ChronoCar(m)) b = car.Run(ChronoSpecs.Steer("step_steer", p.Sim, v, rack, dur));
        var rows = EngineCompare.Means(a, b.Channels, dur, dur + 1).Select(r => D(("channel", r.channel), ("unit", r.unit), ("dof15", r.a), ("multibody", r.b))).ToList();
        SaveCsv(a, Opt("csv15")); SaveCsv(b.Channels, Opt("csv"));
        return D(("speed_kmh", v), ("rack_mm", rack), ("rows", rows));
    }

    static (MotecLog log, ChannelMap map, List<LoggedLap> laps) OpenLog()
    {
        if (pos.Count < 2) throw new ArgumentException("log file needed");
        var log = MotecLog.Load(pos[1]); var map = ChannelMap.Detect(log);
        foreach (var s in sets.Where(x => x.StartsWith("map."))) { var e = s.IndexOf('='); map.Map[s.Substring(4, e - 4)] = s.Substring(e + 1); }
        return (log, map, LogCorrelation.SplitLaps(log, map));
    }

    static object LogInfo()
    {
        var (log, map, laps) = OpenLog();
        return D(("source", log.Source), ("venue", log.Venue), ("driver", log.Driver), ("vehicle", log.Vehicle), ("duration_s", log.Duration),
                 ("channels", log.Channels.Select(c => D(("name", c.Name), ("unit", c.Unit), ("hz", c.Freq), ("samples", c.Data.Length))).ToList()),
                 ("mapping", map.Map), ("laps", laps.Select(l => D(("lap", l.Number), ("t0", l.T0), ("t1", l.T1), ("time", l.Time), ("complete", l.Complete))).ToList()), ("notes", log.Notes));
    }

    static LoggedLap PickLap(List<LoggedLap> laps)
    {
        var n = Opt("lap"); if (n != null) return laps.First(l => l.Number == int.Parse(n, C));
        var full = laps.Where(l => l.Complete).ToList(); return (full.Count > 0 ? full : laps).OrderBy(l => l.Time).First();  // fastest complete lap
    }

    static object LogCompareCmd()
    {
        var (log, map, laps) = OpenLog(); var lap = PickLap(laps); var p = LoadProject(); var m = Model(p);
        var logLap = LogCorrelation.ToRun(log, map, 50, lap.T0, lap.T1);
        var logged = LogCorrelation.LineFromLog(logLap, p.Sim.TrackWidth);
        var pm = LogCorrelation.MatchPath(m, p.Sim, logged, (int)Num("match", 3), (msg, f) => Console.Error.Write($"\r{msg}   "));
        Console.Error.WriteLine();
        var sim = pm.Lap; var line = pm.Target;
        var cmp = LogCorrelation.Compare(sim.Transient, logLap);
        SaveCsv(logLap, Opt("log-csv")); SaveCsv(sim.Transient, Opt("csv"));
        var res = D(("lap", lap.Number), ("log_lap_time", cmp.LogLapTime), ("sim_lap_time", cmp.SimLapTime), ("distance_scale", cmp.DistanceScale),
                    ("rows", cmp.Rows.Select(r => D(("channel", r.Channel), ("unit", r.Unit), ("rms", r.Rms), ("bias", r.Bias), ("r", r.R), ("sim_mean", r.SimMean), ("log_mean", r.LogMean))).ToList()),
                    ("time_slip_end", cmp.TimeSlip.Length > 0 ? cmp.TimeSlip.Last() : double.NaN), ("path_match_rms_m", pm.Rms), ("path_match_max_m", pm.MaxOffset));
        if (Flag("multibody"))
            using (var car = new ChronoCar(m))
            {
                var r = car.Run(ChronoSpecs.Lap(p.Sim, line, sim.Plan != null ? sim.Plan.LineV : QssProfile.Speed(line, EnvelopeBuilder.Build(m, p.Sim), 0), null));
                var c2 = LogCorrelation.Compare(r.Channels, logLap);
                res["multibody"] = D(("sim_lap_time", c2.SimLapTime), ("rows", c2.Rows.Select(x => D(("channel", x.Channel), ("rms", x.Rms), ("bias", x.Bias), ("r", x.R))).ToList()));
            }
        return res;
    }

    static object LogFit()
    {
        var (log, map, laps) = OpenLog(); var lap = PickLap(laps); var p = LoadProject();
        var logLap = LogCorrelation.ToRun(log, map, 50, lap.T0, lap.T1);
        var logged = LogCorrelation.LineFromLog(logLap, p.Sim.TrackWidth);
        var fit = LogCorrelation.FitMatched(p.Vehicle, p.Sim, logged, logLap, Flag("aero"), Flag("power"), (int)Num("passes", 5), (msg, f) => Console.Error.Write($"\r{msg}   "));
        var pm = fit.Match;
        Console.Error.WriteLine();
        var save = Opt("save"); double gripBefore = p.Vehicle.Tyres.GripScale;
        if (save != null) { p.Vehicle = fit.Fitted; p.Sim = fit.FittedSim; File.WriteAllText(save, p.ToJson()); }
        return D(("lap", lap.Number), ("log_lap_time", fit.LogLap), ("grip_scale", fit.GripScale), ("cla_scale", fit.ClAScale), ("cda_scale", fit.CdAScale), ("power_scale_pct", fit.PowerScale),
                 ("rms_before", fit.RmsBefore), ("rms_after", fit.RmsAfter), ("lap_before", fit.LapBefore), ("lap_after", fit.LapAfter), ("evaluations", fit.Evaluations), ("notes", fit.Notes), ("saved", save),
                 ("grip_scale_before", gripBefore), ("path_match_rms_m", pm.Rms));
    }

    static object ExportChrono()
    {
        var dir = pos.Count > 1 ? pos[1] : "chrono_model"; Directory.CreateDirectory(dir);
        var p = LoadProject(); var m = Model(p); var blob = m.PackNative();
        using (var f = new BinaryWriter(File.Create(Path.Combine(dir, "model.blob")))) foreach (var d in blob) f.Write(d);
        File.WriteAllText(Path.Combine(dir, "geometry.json"), ChronoEngine.GeometryJson(m));
        return D(("dir", Path.GetFullPath(dir)), ("doubles", blob.Length), ("model_abi", EastLap.Native.NativeCore.AbiVersion));
    }

    static object ExportAc()
    {
        var p = LoadProject(); var name = Opt("name") ?? (string.IsNullOrWhiteSpace(p.Vehicle.Name) ? "EastDynamics car" : p.Vehicle.Name);
        var dir = pos.Count > 1 ? pos[1] : "eastdynamics_car"; var e = AcExport.Write(p, dir, name);
        return D(("dir", Path.GetFullPath(dir)), ("files", e.Files.Count + e.Extra.Count), ("checks", e.Checks.Select(c => D(("name", c.name), ("eastdynamics", c.ed), ("assetto_corsa", c.ac), ("unit", c.unit))).ToList()), ("notes", e.Notes));
    }

    static object ExportLd()
    {
        if (pos.Count < 3) throw new ArgumentException("export-ld <in.csv> <out.ld>");
        var r = ChronoCar.ReadCsv(pos[1]); var t = r["time"] ?? throw new ArgumentException("the CSV needs a time column");
        double hz = Math.Round((t.Length - 1) / Math.Max(1e-9, t.Last() - t[0]));
        var log = new MotecLog { Driver = "EastDynamics", Vehicle = "sim", Venue = Opt("venue", "") };
        foreach (var k in r.Names) if (k != "time") log.Channels.Add(new LogChannel { Name = k.Length > 31 ? k.Substring(0, 31) : k, Unit = r.Units.TryGetValue(k, out var u) ? u : "", Freq = hz, Data = r[k] });
        File.WriteAllBytes(pos[2], MotecLog.WriteLd(log));
        return D(("channels", log.Channels.Count), ("hz", hz), ("file", pos[2]));
    }
}
