// EastDynamics - results library: every run (laps, events, imported logs) kept on disk with its metadata (vehicle
// and part versions, track, lap time, folder, star, notes), loaded on demand. Channel data is stored as gzip'd float32
// columns; the index is a small JSON file. Also holds the trace-view workspace (saved layouts, math channels).
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Text;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.IO;

namespace EastLap.Analysis
{
    public sealed class RunMeta
    {
        public string Id = "", Name = "", Kind = "Lap", Vehicle = "", Track = "", Created = "", Folder = "", Notes = "", Tags = "", Source = "";
        public bool Starred;
        /// <summary>Lap / event time in seconds (0 = unknown).</summary>
        public double LapTime;
        public int Samples; public double Distance;
        /// <summary>Part versions of the vehicle when the run was made: kind -> "name vN" (+ " (changed)" if unsaved).</summary>
        public Dictionary<string, string> Parts = new Dictionary<string, string>();
        public Dictionary<string, double> Scalars = new Dictionary<string, double>();
        public List<string> Channels = new List<string>();
        public string Label => Name;
    }

    public enum CellKind { Trace, Scatter, Distribution, Map, DeltaTime }
    /// <summary>One plot of a trace layout.</summary>
    public sealed class TraceCell
    {
        public CellKind Kind = CellKind.Trace;
        public List<string> Channels = new List<string>();
        /// <summary>Scatter: the x channel. Map: the colour channel.</summary>
        public string XChannel = "";
        public int Bins = 40;
        public string Title = "";
        public TraceCell() { }
        public TraceCell(CellKind k, string x, params string[] ch) { Kind = k; XChannel = x ?? ""; Channels = ch.ToList(); }
        public string Describe()
        {
            switch (Kind)
            {
                case CellKind.Scatter: return $"{string.Join(", ", Channels)} vs {XChannel}";
                case CellKind.Distribution: return $"Distribution of {string.Join(", ", Channels)}";
                case CellKind.Map: return "Track map" + (XChannel != "" ? $" coloured by {XChannel}" : "");
                case CellKind.DeltaTime: return "Time difference vs reference";
            }
            return Channels.Count == 0 ? "(no channels)" : string.Join(", ", Channels);
        }
    }
    public sealed class TraceLayout
    {
        public string Name = "Layout"; public int Rows = 3, Cols = 1; public string XAxis = "distance";
        /// <summary>Shift each run so its x axis starts at zero (logged data that starts mid-lap or at a different clock time).</summary>
        public bool AlignStart;
        public List<TraceCell> Cells = new List<TraceCell>();
        public TraceCell Cell(int i) { while (Cells.Count <= i) Cells.Add(new TraceCell()); return Cells[i]; }
    }
    /// <summary>A user channel: an expression of other channels, run metrics and parameters (series or a single number).</summary>
    public sealed class MathChannel { public string Name = "", Expression = "", Unit = "", Notes = ""; public bool Enabled = true; }
    public sealed class TraceWorkspace
    {
        public List<TraceLayout> Layouts = new List<TraceLayout>();
        public List<MathChannel> Math = new List<MathChannel>();
        public string Current = "";

        public static TraceWorkspace Defaults()
        {
            var w = new TraceWorkspace();
            var a = new TraceLayout { Name = "Lap overview", Rows = 3, Cols = 2 };
            a.Cells.AddRange(new[] {
                new TraceCell(CellKind.Trace, "", "speed_kmh"), new TraceCell(CellKind.Map, "speed_kmh"),
                new TraceCell(CellKind.Trace, "", "throttle", "brake"), new TraceCell(CellKind.Scatter, "ay", "ax"),
                new TraceCell(CellKind.DeltaTime, ""), new TraceCell(CellKind.Distribution, "", "speed_kmh") });
            var b = new TraceLayout { Name = "Chassis", Rows = 4, Cols = 1 };
            b.Cells.AddRange(new[] { new TraceCell(CellKind.Trace, "", "roll", "pitch"), new TraceCell(CellKind.Trace, "", "ride_height_front", "ride_height_rear"),
                new TraceCell(CellKind.Trace, "", "body_slip", "understeer_angle"), new TraceCell(CellKind.Trace, "", "yaw_rate") });
            var c = new TraceLayout { Name = "Powertrain", Rows = 4, Cols = 1 };
            c.Cells.AddRange(new[] { new TraceCell(CellKind.Trace, "", "power_elec", "power_mech"), new TraceCell(CellKind.Trace, "", "motor_rpm"),
                new TraceCell(CellKind.Trace, "", "energy"), new TraceCell(CellKind.Trace, "", "state_of_charge") });
            var d = new TraceLayout { Name = "Aero", Rows = 3, Cols = 1 };
            d.Cells.AddRange(new[] { new TraceCell(CellKind.Trace, "", "downforce", "drag"), new TraceCell(CellKind.Trace, "", "aero_balance_front"), new TraceCell(CellKind.Trace, "", "ride_height_front", "ride_height_rear") });
            w.Layouts.AddRange(new[] { a, b, c, d }); w.Current = a.Name;
            w.Math.Add(new MathChannel { Name = "combined_g", Expression = "sqrt(ax**2 + ay**2)", Unit = "g", Notes = "Total acceleration (ax and ay are in g)" });
            w.Math.Add(new MathChannel { Name = "grip_used", Expression = "100 * combined_g / max(combined_g)", Unit = "%", Notes = "A channel can use the ones above it" });
            w.Math.Add(new MathChannel { Name = "max_speed", Expression = "max(speed_kmh)", Unit = "km/h", Notes = "A reducer gives one number per run (a metric)" });
            w.Math.Add(new MathChannel { Name = "time_braking", Expression = "sum(dt when brake > 0.05)", Unit = "s", Notes = "Seconds on the brakes (dt = time step)" });
            w.Math.Add(new MathChannel { Name = "v_at_250m", Expression = "speed_kmh[distance = 250 m]", Unit = "km/h", Notes = "Lookup at a distance" });
            return w;
        }
    }

    public sealed class RunStore
    {
        sealed class Index { public List<RunMeta> Runs = new List<RunMeta>(); public List<string> Folders = new List<string>(); }
        public readonly string Dir; Index idx = new Index();
        public List<RunMeta> Runs => idx.Runs; public List<string> Folders => idx.Folders;
        readonly Dictionary<string, SimResult> cache = new Dictionary<string, SimResult>(); readonly List<string> lru = new List<string>();
        public string LastError;

        public RunStore(string dir) { Dir = dir; }
        public static RunStore Open(string dir)
        {
            var s = new RunStore(dir);
            try
            {
                Directory.CreateDirectory(dir); var f = Path.Combine(dir, "index.json");
                if (File.Exists(f)) s.idx = Json.Deserialize<Index>(File.ReadAllText(f)) ?? new Index();
                s.idx.Runs.RemoveAll(r => r == null || !File.Exists(s.DataPath(r.Id)));
            }
            catch (Exception ex) { s.LastError = ex.Message; s.idx = new Index(); }
            return s;
        }
        string DataPath(string id) => Path.Combine(Dir, id + ".elrun");
        public void SaveIndex() { try { Directory.CreateDirectory(Dir); var tmp = Path.Combine(Dir, "index.json.tmp"); File.WriteAllText(tmp, Json.Serialize(idx)); var f = Path.Combine(Dir, "index.json"); if (File.Exists(f)) File.Delete(f); File.Move(tmp, f); } catch (Exception ex) { LastError = ex.Message; } }

        public static string Now() => DateTime.Now.ToString("yyyy-MM-dd HH:mm:ss", CultureInfo.InvariantCulture);
        /// <summary>Stores a run (a copy of its channels) and returns its metadata; the result's RunId is set.</summary>
        public RunMeta Add(SimResult r, RunMeta m)
        {
            m = m ?? new RunMeta();
            m.Id = DateTime.Now.ToString("yyyyMMdd-HHmmss", CultureInfo.InvariantCulture) + "-" + Guid.NewGuid().ToString("N").Substring(0, 6);
            if (string.IsNullOrEmpty(m.Name)) m.Name = r.Name; if (string.IsNullOrEmpty(m.Created)) m.Created = Now();
            m.Samples = r.Length; m.Channels = r.Names.ToList();
            var d = r["distance"]; if (d != null && d.Length > 0) m.Distance = d.Where(Stats.Finite).DefaultIfEmpty(0).Max();
            if (m.LapTime <= 0) m.LapTime = LapTimeOf(r);
            foreach (var kv in r.Scalars) m.Scalars[kv.Key] = kv.Value;
            Write(DataPath(m.Id), r); r.RunId = m.Id;
            idx.Runs.Add(m); SaveIndex(); Remember(m.Id, r);
            return m;
        }
        public static double LapTimeOf(SimResult r)
        {
            if (r.Scalars.TryGetValue("lap_time", out var lt) && lt > 0) return lt;
            var t = r["time"]; if (t == null || t.Length < 2) return 0;
            return t.Where(Stats.Finite).DefaultIfEmpty(0).Max() - t.Where(Stats.Finite).DefaultIfEmpty(0).Min();
        }
        public RunMeta Meta(string id) => idx.Runs.FirstOrDefault(r => r.Id == id);
        public SimResult Load(string id)
        {
            if (cache.TryGetValue(id, out var c)) { Touch(id); return c; }
            var m = Meta(id); if (m == null) return null;
            var r = Read(DataPath(id)); r.Name = m.Name; r.RunId = id; Remember(id, r); return r;
        }
        void Touch(string id) { lru.Remove(id); lru.Add(id); }
        void Remember(string id, SimResult r) { cache[id] = r; Touch(id); while (lru.Count > 10) { cache.Remove(lru[0]); lru.RemoveAt(0); } }
        public void Delete(string id) { var m = Meta(id); if (m == null) return; idx.Runs.Remove(m); cache.Remove(id); lru.Remove(id); try { File.Delete(DataPath(id)); } catch { } SaveIndex(); }
        public void Rename(string id, string name) { var m = Meta(id); if (m == null) return; m.Name = name; if (cache.TryGetValue(id, out var r)) r.Name = name; SaveIndex(); }
        public void AddFolder(string name) { name = (name ?? "").Trim(); if (name != "" && !idx.Folders.Contains(name)) { idx.Folders.Add(name); idx.Folders.Sort(StringComparer.OrdinalIgnoreCase); SaveIndex(); } }
        public void RemoveFolder(string name) { idx.Folders.Remove(name); foreach (var r in idx.Runs.Where(q => q.Folder == name)) r.Folder = ""; SaveIndex(); }

        // ---------------------------------------------------------------- workspace (layouts, math channels)
        public TraceWorkspace LoadWorkspace()
        {
            try { var f = Path.Combine(Dir, "workspace.json"); if (File.Exists(f)) { var w = Json.Deserialize<TraceWorkspace>(File.ReadAllText(f)); if (w != null && w.Layouts.Count > 0) return w; } }
            catch (Exception ex) { LastError = ex.Message; }
            return TraceWorkspace.Defaults();
        }
        public void SaveWorkspace(TraceWorkspace w) { try { Directory.CreateDirectory(Dir); File.WriteAllText(Path.Combine(Dir, "workspace.json"), Json.Serialize(w)); } catch (Exception ex) { LastError = ex.Message; } }

        // ---------------------------------------------------------------- file format: "ELR1", name, scalars, notes, channels (name, unit, float32[])
        public static void Write(string path, SimResult r)
        {
            using (var fs = File.Create(path)) using (var gz = new GZipStream(fs, CompressionLevel.Optimal)) using (var w = new BinaryWriter(gz, Encoding.UTF8))
            {
                w.Write("ELR1"); w.Write(r.Name ?? "");
                w.Write(r.Scalars.Count); foreach (var kv in r.Scalars) { w.Write(kv.Key); w.Write(kv.Value); }
                w.Write(r.Notes.Count); foreach (var n in r.Notes) w.Write(n ?? "");
                var names = r.Names.ToList(); w.Write(names.Count);
                foreach (var n in names)
                {
                    var a = r.Ch[n]; w.Write(n); w.Write(r.Units.TryGetValue(n, out var u) ? u ?? "" : "");
                    // time and distance keep double precision (Δ-time needs it); other channels float32
                    bool dbl = n == "time" || n == "distance"; w.Write(dbl); w.Write(a.Length);
                    if (dbl) foreach (var v in a) w.Write(v); else foreach (var v in a) w.Write((float)v);
                }
            }
        }
        public static SimResult Read(string path)
        {
            using (var fs = File.OpenRead(path)) using (var gz = new GZipStream(fs, CompressionMode.Decompress)) using (var rd = new BinaryReader(gz, Encoding.UTF8))
            {
                if (rd.ReadString() != "ELR1") throw new FormatException("Not an EastDynamics run file.");
                var r = new SimResult { Name = rd.ReadString() };
                int ns = rd.ReadInt32(); for (int i = 0; i < ns; i++) { var k = rd.ReadString(); r.Scalars[k] = rd.ReadDouble(); }
                int nn = rd.ReadInt32(); for (int i = 0; i < nn; i++) r.Notes.Add(rd.ReadString());
                int nc = rd.ReadInt32();
                for (int c = 0; c < nc; c++)
                {
                    var n = rd.ReadString(); var u = rd.ReadString(); bool dbl = rd.ReadBoolean(); int len = rd.ReadInt32(); var a = new double[len];
                    if (dbl) for (int i = 0; i < len; i++) a[i] = rd.ReadDouble(); else for (int i = 0; i < len; i++) a[i] = rd.ReadSingle();
                    r.Ch[n] = a; r.Units[n] = u;
                }
                return r;
            }
        }
    }
}
