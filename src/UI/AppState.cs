// EastDynamics - shared application state: the project, cached kinematic tables / model / envelope (rebuilt
// lazily after vehicle edits), and the latest analysis results that several pages read.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using EastLap.Analysis;
using EastLap.Dynamics;
using EastLap.Model;

namespace EastLap.UI
{
    public sealed class AppState
    {
        public Project Project = Edition.StartProject();
        public string ProjectPath; public bool Dirty;
        public event Action VehicleChanged, ProjectLoaded, ResultsChanged;

        readonly object sync = new object(); VehicleTables tables; VehicleModel model; Envelope env; int version;
        public LapResult Lap; public LinkLoadResult Links; public TyreTargetResult Targets; public MmmResult Mmm; public List<ArmCase> Arms;
        public (double dTdCdA, double dTdm, double baseT)? Sensitivity;
        public List<SimResult> Results = new List<SimResult>();
        /// <summary>Latest 15-DOF event results (acceleration / skidpad time, s) for the overview.</summary>
        public double AccelTime = double.NaN, SkidTime = double.NaN;
        public StudyResult Sweep; public (SweepRun baseRun, List<TornadoRow> rows)? Tornado;

        public Vehicle Vehicle => Project.Vehicle;
        /// <summary>True while no vehicle is loaded (a new project): the model view, the analyses and the editors wait for one.</summary>
        public bool NoVehicle => Project.Vehicle.IsBlank();
        public SimSettings Sim => Project.Sim;

        public void MarkVehicleChanged(bool structural = true)
        {
            lock (sync) { if (structural) tables = null; model = null; env = null; version++; }
            Dirty = true; VehicleChanged?.Invoke();
        }
        public void MarkLoaded() { lock (sync) { tables = null; model = null; env = null; version++; } Lap = null; Links = null; Targets = null; Mmm = null; Arms = null; Sensitivity = null; Results.Clear(); AccelTime = SkidTime = double.NaN; Sweep = null; Tornado = null; Dirty = false; ProjectLoaded?.Invoke(); VehicleChanged?.Invoke(); ResultsChanged?.Invoke(); }
        public void MarkResults() => ResultsChanged?.Invoke();
        /// <summary>The parts library changed (a part or vehicle version saved, selected, locked, renamed, deleted).</summary>
        public event Action LibraryChanged;
        public void MarkLibrary() { Dirty = true; LibraryChanged?.Invoke(); }
        /// <summary>EV chain results (powertrain & energy page).</summary>
        public Dynamics.ChainResult EvLap; public List<Dynamics.ChainResult> EvEvent;
        /// <summary>3-D YMD (YMD over speed and CoP variants).</summary>
        public Analysis.MmmSweep MmmSweep;
        /// <summary>The lap track (S.Sim.TrackCsv / TrackName) was replaced, e.g. by the track builder.</summary>
        public event Action TrackChanged;
        public void MarkLoadedTrack() { lock (sync) { env = null; } Lap = null; TrackChanged?.Invoke(); }
        public void InvalidateModel() { lock (sync) { model = null; env = null; } }

        /// <summary>Kinematic tables and the 15-DOF model for the current vehicle (built on first use; call from a worker).</summary>
        public VehicleModel Model()
        {
            if (Project.Vehicle.IsBlank()) throw new NoVehicleException();
            lock (sync)
            {
                if (tables == null) tables = VehicleTables.Build(Project.Vehicle);
                if (model == null) model = new VehicleModel(IO.Json.Clone(Project.Vehicle), tables, IO.Json.Clone(Project.Sim)); // snapshot: edits during a run do not leak into it
                return model;
            }
        }
        public VehicleTables Tables() { Model(); lock (sync) return tables; }
        public Envelope Envelope(Action<string, double> progress = null, CancellationToken ct = default(CancellationToken))
        {
            var m = Model(); lock (sync) { if (env != null) return env; }
            var e = EnvelopeBuilder.Build(m, Project.Sim, progress, ct); lock (sync) env = e; return e;
        }
        public void SetEnvelope(Envelope e) { lock (sync) env = e; }
        /// <summary>Steering lock of the current car (understeer from the last envelope when there is one); call from a worker.</summary>
        public SteeringLock SteeringLockNow()
        {
            var m = Model(); Envelope e; lock (sync) e = env; if (e?.Lock != null && e.Lock.Measured) return e.Lock;
            // no envelope yet: the kinematic lock plus the measured full-lock circles (a few seconds of 15-DOF time)
            var lk = SteeringLock.For(m, e); var fl = EnvelopeBuilder.FullLock(m, Math.Max(Project.Sim.TimeStep, 0.0005));
            if (fl.v.Length >= 2) { lk.LockV = fl.v; lk.LockR = fl.r; lk.LockAy = fl.ay; }
            return lk;
        }
        public Track Track() => Dynamics.Track.FromCsv(string.IsNullOrWhiteSpace(Sim.TrackCsv) ? Examples.DefaultTrack() : Sim.TrackCsv, Sim, Sim.TrackName);

        /// <summary>A new run: staged for the result pages and kept in the results library with the vehicle / part versions, track and time.</summary>
        public void AddResult(SimResult r, string kind = null)
        {
            if (r == null) return;
            if (string.IsNullOrEmpty(r.RunId)) try { Store.Add(r, MetaFor(r, kind)); RunsChanged?.Invoke(); } catch (Exception ex) { Store.LastError = ex.Message; }
            Results.RemoveAll(q => q.Name == r.Name || (r.RunId != "" && q.RunId == r.RunId)); Results.Add(r); while (Results.Count > 12) Results.RemoveAt(0); ResultsChanged?.Invoke();
        }
        /// <summary>Puts a stored run on the result pages (the staged set) without storing it again.</summary>
        public void Stage(SimResult r)
        {
            if (r == null || Results.Any(q => q.RunId != "" && q.RunId == r.RunId)) return;
            if (Results.Any(q => q.Name == r.Name)) { var m = Store.Meta(r.RunId); r.Name = $"{r.Name} ({(m?.Created ?? "").Replace("-", "").Substring(Math.Max(0, (m?.Created ?? "").Replace("-", "").Length - 8))})"; }
            Results.Add(r); while (Results.Count > 12) Results.RemoveAt(0); ResultsChanged?.Invoke();
        }
        public void Unstage(SimResult r) { if (Results.Remove(r)) ResultsChanged?.Invoke(); }

        // ------------------------------------------------------------------ results library (runs on disk) and the trace workspace
        RunStore store; TraceWorkspace ws;
        public event Action RunsChanged; public void MarkRuns() => RunsChanged?.Invoke();

        /// <summary>Which project events a page listens to (see Listen).</summary>
        [Flags] public enum On { Vehicle = 1, Project = 2, Results = 4, Library = 8, Track = 16, Runs = 32 }
        /// <summary>Subscribes handler to the chosen events for as long as owner lives: the subscriptions end when owner is
        /// disposed (a closed document), and the handler is skipped once owner is disposed or disposing.</summary>
        public void Listen(System.Windows.Forms.Control owner, On events, Action handler)
        {
            Action h = () => { if (!owner.IsDisposed && !owner.Disposing) handler(); };
            void Set(bool add)
            {
                if ((events & On.Vehicle) != 0) { if (add) VehicleChanged += h; else VehicleChanged -= h; }
                if ((events & On.Project) != 0) { if (add) ProjectLoaded += h; else ProjectLoaded -= h; }
                if ((events & On.Results) != 0) { if (add) ResultsChanged += h; else ResultsChanged -= h; }
                if ((events & On.Library) != 0) { if (add) LibraryChanged += h; else LibraryChanged -= h; }
                if ((events & On.Track) != 0) { if (add) TrackChanged += h; else TrackChanged -= h; }
                if ((events & On.Runs) != 0) { if (add) RunsChanged += h; else RunsChanged -= h; }
            }
            Set(true); owner.Disposed += (s, e) => Set(false);
        }
        public static string StoreDir()
        {
            var s = UI.Theme.ReadSetting("resultsdir", ""); if (!string.IsNullOrWhiteSpace(s)) return s;
            return System.IO.Path.Combine(IO.AppInfo.DataDir(Environment.SpecialFolder.LocalApplicationData), "Results");
        }
        public RunStore Store => store ?? (store = RunStore.Open(StoreDir()));
        public void ReopenStore() { store = null; ws = null; RunsChanged?.Invoke(); }
        public TraceWorkspace Workspace => ws ?? (ws = Store.LoadWorkspace());
        public void SaveWorkspace() => Store.SaveWorkspace(Workspace);
        /// <summary>Reference run for time differences (a staged run's library id or name).</summary>
        public string Reference = "";
        public RunMeta MetaFor(SimResult r, string kind)
        {
            var p = Project; var vv = Parts.CurrentVehicleVersion(p); bool dirty = Parts.VehicleDirty(p);
            var m = new RunMeta { Name = r.Name, Kind = kind ?? KindOf(r.Name), Track = Sim.TrackName ?? "", Vehicle = (vv?.Label ?? Vehicle.Name) + (dirty ? " (changed)" : ""), Source = "EastLapSim " + IO.AppInfo.Version };
            foreach (var k in Parts.All) { var rf = Parts.Ref(p, k); m.Parts[k.ToString()] = (rf?.ToString() ?? "unsaved") + (Parts.Dirty(p, k) ? " (changed)" : ""); }
            try { foreach (var kv in ChannelMath.Standard(r)) m.Scalars[kv.Key] = kv.Value; } catch { }
            return m;
        }
        static string KindOf(string name)
        {
            var n = (name ?? "").ToLowerInvariant();
            if (n.Contains("acceleration")) return "Acceleration"; if (n.Contains("skidpad")) return "Skidpad";
            if (n.Contains("-dof")) return n.Contains("14-dof") ? "Lap (14-DOF)" : "Lap (15-DOF)"; if (n.Contains("plan") || n.Contains("line")) return "Lap (speed plan)";
            return "Lap";
        }
        /// <summary>A vehicle parameter by field path (vehicle.FrontSprings.HeaveK) for math channels; NaN if not a number.</summary>
        public double Param(string path)
        {
            try
            {
                var parts = path.Split('.'); object o = Vehicle;
                for (int i = 1; i < parts.Length && o != null; i++)
                {
                    var t = o.GetType(); var f = t.GetField(parts[i]); if (f != null) { o = f.GetValue(o); continue; }
                    var pr = t.GetProperty(parts[i]); if (pr != null && pr.GetIndexParameters().Length == 0) { o = pr.GetValue(o, null); continue; }
                    return double.NaN;
                }
                return o is double d ? d : o is int iv ? iv : o is float fv ? fv : o is bool b ? (b ? 1 : 0) : double.NaN;
            }
            catch { return double.NaN; }
        }
    }
}
