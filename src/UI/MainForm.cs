// EastDynamics - the workbench (main window), laid out as Adams Car's standard interface: menus (File, Edit, View, Adjust,
// Simulate, Review, Settings, Tools, Help) and the main tool bar; the model browser on the left (the assembly tree over a
// property editor); documents in the middle (the model view, CarSim-style Run Control, the postprocessor and the editors);
// the message window and a status bar with the units, the engines, the vehicle, progress and Cancel. Analyses run from
// the Simulate menu (one dialog each) or from Run Control; their results go to the results library and open in the
// postprocessor.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using EastLap.Analysis;
using EastLap.Chrono;
using EastLap.Dynamics;
using EastLap.IO;
using EastLap.Model;

namespace EastLap.UI
{
    public interface IPage { string Title { get; } void OnShown(); }

    public sealed class MainForm : Form
    {
        public readonly AppState S = new AppState();
        readonly ToolStripStatusLabel status = new ToolStripStatusLabel { Spring = true, TextAlign = ContentAlignment.MiddleLeft, Text = "Ready" };
        readonly ToolStripProgressBar bar = new ToolStripProgressBar { Width = Theme.Px(220), Visible = false };
        readonly ToolStripButton cancel = new ToolStripButton("Cancel") { Visible = false };
        readonly ToolStripStatusLabel unitsLbl = new ToolStripStatusLabel(), engineLbl = new ToolStripStatusLabel(), mbLbl = new ToolStripStatusLabel();
        ToolStripButton stopTool, repeatTool; ToolStrip toolbar;
        /// <summary>Raised on the UI thread when an analysis finishes (the result, or null when it failed or was cancelled).</summary>
        public event Action<SimResult> AnalysisDone;
        CancellationTokenSource cts; public bool Busy { get; private set; }
        /// <summary>Headless runs (smoke test, harnesses) skip confirmation dialogs.</summary>
        public bool Smoke;
        internal readonly DocTabs docs = new DocTabs();
        public readonly MessageWindow Messages = new MessageWindow();
        public ModelBrowser Browser { get; private set; }
        Splitter split; bool browserWanted = true;
        /// <summary>The model browser sits beside the model and the editors; the postprocessor has its own results list, so it gets the whole width.</summary>
        void PlaceBrowser()
        {
            if (Browser == null || split == null) return;
            bool on = browserWanted && docs.Current?.Key != "post";
            if (Browser.Visible != on) { SuspendLayout(); Browser.Visible = on; split.Visible = on; ResumeLayout(true); }
        }
        MenuStrip menu; ToolStripItem chip; ToolStripMenuItem msgItem;
        (AnalysisDef d, AnalysisInputs inp, string engine, string name)? lastAnalysis;

        // the car's 3-D geometry (rebuilt in the background after vehicle edits)
        public CarRig CarRig { get; private set; }
        public event Action RigChanged;
        readonly System.Windows.Forms.Timer rigTimer = new System.Windows.Forms.Timer { Interval = 600 }; bool rigBuilding, rigAgain;

        static ToolStripMenuItem TopItem(string text) => new ToolStripMenuItem(text) { ForeColor = Theme.Text, Padding = new Padding(Theme.Px(5), 0, Theme.Px(5), 0) };
        static ToolStripMenuItem Item(string text, Action a, Keys keys = Keys.None, string tip = null, string icon = null)
        {
            var i = new ToolStripMenuItem(text, null, (s, e) => a()) { Font = Theme.UiFont, ToolTipText = tip };
            if (keys != Keys.None) i.ShortcutKeys = keys; if (icon != null) i.Image = Icons.Get(icon); return i;
        }

        public MainForm()
        {
            Text = $"{AppInfo.Name} {AppInfo.Version}{Edition.Label}"; Font = Theme.UiFont; var wa = Screen.PrimaryScreen?.WorkingArea ?? new Rectangle(0, 0, 1920, 1080); Size = new Size(Math.Min(Theme.Px(1560), wa.Width), Math.Min(Theme.Px(960), wa.Height)); MinimumSize = new Size(Math.Min(Theme.Px(900), wa.Width), Math.Min(Theme.Px(600), wa.Height)); StartPosition = FormStartPosition.CenterScreen;
            try { Icon = Icon.ExtractAssociatedIcon(Application.ExecutablePath); } catch { }
            AutoScaleMode = AutoScaleMode.Dpi; BackColor = Theme.Bg; ForeColor = Theme.Text; KeyPreview = true;
            try { Props.LoadUnits(); } catch { }
            menu = new MenuStrip { BackColor = Theme.MenuBg, ForeColor = Theme.Text, Font = Theme.UiFont, Renderer = Theme.Renderer(), Padding = new Padding(Theme.Px(2), Theme.Px(2), 0, Theme.Px(2)) };

            // ---------------------------------------------------------------- File
            var file = TopItem("File");
            if (Edition.TeamProject != null) file.DropDownItems.Add(Item($"&New project ({Edition.TeamProjectName})", NewTeamProject, Keys.Control | Keys.N, $"A new project with the team's car ({Edition.TeamProjectName}), tracks and points estimator field.", "new"));
            file.DropDownItems.Add(Item("&New project (blank)", NewProject, Edition.TeamProject != null ? Keys.Control | Keys.Shift | Keys.N : Keys.Control | Keys.N, "A new, empty project: no vehicle until you open a car file or import one. The tracks stay built in.", "new"));
            file.DropDownItems.Add(Item("&Open project...", OpenProject, Keys.Control | Keys.O, null, "open"));
            file.DropDownItems.Add(Item("&Save project", () => SaveProject(false), Keys.Control | Keys.S, null, "save"));
            file.DropDownItems.Add(Item("Save project &as...", () => SaveProject(true)));
            file.DropDownItems.Add(new ToolStripSeparator());
            var imp = new ToolStripMenuItem("&Import") { Font = Theme.UiFont };
            imp.DropDownItems.Add(Item("Track (CSV)...", ImportTrack));
            imp.DropDownItems.Add(Item("AeroSim result PDFs (aero cases)...", () => { Go("aero"); PageOf<AeroPage>()?.ImportPdfs(); }));
            imp.DropDownItems.Add(Item("Kinematics sheet (optimiser geometry .xlsx)...", () => { if (NeedVehicle("Import a kinematics sheet")) ImportSheet(); }));
            imp.DropDownItems.Add(Item("Suspension hardpoints and steering column (SusProg3D .spm)...", () => { if (NeedVehicle("Import SusProg3D points")) SpmImportDialog.Run(this); }));
            imp.DropDownItems.Add(Item("DaveLap3D vehicle (.xml)...", () => ImportDaveLap(false)));
            imp.DropDownItems.Add(Item("DaveLap3D vehicle definition (.vehicledef.xml)...", () => ImportDaveLap(true)));
            imp.DropDownItems.Add(Item("Part / vehicle file (.eastparts)...", () => { Go("library"); PageOf<LibraryPage>()?.ImportFiles(); }));
            imp.DropDownItems.Add(Item("MoTeC log (.ld or CSV)...", () => { Go("logs"); PageOf<LogPage>()?.Browse(); }));
            imp.DropDownItems.Add(Item("Parameter file (.edpar)...", () => { if (NeedVehicle("Apply a parameter file")) ImportParamFile(); }, Keys.None, "A text file of keyword = value lines (any units, expressions, INCLUDE) applied onto the vehicle and the simulation settings."));
            var exp = new ToolStripMenuItem("&Export") { Font = Theme.UiFont };
            exp.DropDownItems.Add(Item("DaveLap3D vehicle (.xml)...", () => { if (NeedVehicle("Export")) Export("DaveLap3D vehicle|*.xml", WriteXml(false)); }));
            exp.DropDownItems.Add(Item("DaveLap3D vehicle definition (.vehicledef.xml)...", () => { if (NeedVehicle("Export")) Export("Vehicle definition|*.vehicledef.xml", WriteXml(true)); }));
            exp.DropDownItems.Add(Item("Image of the current document (PNG)...", () => { var d = docs.Current; if (d != null) UI.Export.SavePng(this, d.Title, () => UI.Export.ControlImage(d.Body)); }, Keys.None, null, "image"));
            imp.Image = Icons.Get("import"); exp.Image = Icons.Get("export");
            exp.DropDownItems.Add(Item("Parameter file (.edpar)...", () => { if (NeedVehicle("Export")) Export("EastDynamics parameter file|*.edpar", () => IO.ParamFile.Write(S.Vehicle, S.Sim, S.Vehicle.Name)); }, Keys.None, "Every vehicle and simulation setting as keyword = value lines with units and help, to edit, diff or script."));
            exp.DropDownItems.Add(Item("Vehicle as an FMU (FMI 2.0 co-simulation)...", () => { if (NeedVehicle("Export an FMU")) ExportFmu(); }, Keys.None, "The 15-DOF model with this vehicle as a .fmu for Simulink, Dymola, OpenModelica, Python (FMPy) and HIL rigs: steering, throttle and brake in; motion, loads and slips out."));
            file.DropDownItems.Add(imp); file.DropDownItems.Add(exp);
            file.DropDownItems.Add(new ToolStripSeparator());
            file.DropDownItems.Add(Item("E&xit", Close));

            // ---------------------------------------------------------------- Edit
            var edit = TopItem("Edit");
            edit.DropDownItems.Add(Item("Save vehicle (every modified subsystem)", () => { if (NeedVehicle("Save the vehicle")) PartOps.SaveVehicle(this, false); }, Keys.Control | Keys.Shift | Keys.S, null, "savevehicle"));
            edit.DropDownItems.Add(Item("Save vehicle as...", () => { if (NeedVehicle("Save the vehicle")) PartOps.SaveVehicle(this, true); }, Keys.None, null, "saveall"));
            edit.DropDownItems.Add(Item("Load vehicle version...", () => PartOps.SelectVehicle(this), Keys.None, null, "versions"));
            edit.DropDownItems.Add(Item("Vehicle notes...", () => PartOps.VehicleNotes(this), Keys.None, null, "notes"));
            edit.DropDownItems.Add(new ToolStripSeparator());
            edit.DropDownItems.Add(Item("Vehicle checks...", () => Dialogs.Issues(this, Browser.Issues), Keys.None, null, "warning"));
            edit.DropDownItems.Add(Item("Part versions (library)", () => Go("library"), Keys.None, null, "library"));

            // ---------------------------------------------------------------- View
            var view = TopItem("View");
            view.DropDownItems.Add(Item("Model view", () => Go("model"), Keys.Control | Keys.D1, null, "view_iso"));
            view.DropDownItems.Add(Item("Run Control", () => Go("run"), Keys.Control | Keys.D2, "The CarSim-style home screen: the vehicle's datasets, the procedure, Run and the results.", "runcontrol"));
            view.DropDownItems.Add(Item("Results", () => Go("post"), Keys.F8, null, "plot"));
            view.DropDownItems.Add(new ToolStripSeparator());
            var browserItem = new ToolStripMenuItem("Model browser") { Checked = true, CheckOnClick = true, ShortcutKeys = Keys.Control | Keys.B, Font = Theme.UiFont };
            browserItem.CheckedChanged += (s, e) => { browserWanted = browserItem.Checked; PlaceBrowser(); }; view.DropDownItems.Add(browserItem);
            msgItem = new ToolStripMenuItem("Message window") { Checked = true, CheckOnClick = true, ShortcutKeys = Keys.Control | Keys.M, Font = Theme.UiFont };
            msgItem.CheckedChanged += (s, e) => Messages.Visible = msgItem.Checked; view.DropDownItems.Add(msgItem);
            var tbItem = new ToolStripMenuItem("Main tool bar") { Checked = true, CheckOnClick = true, Font = Theme.UiFont };
            tbItem.CheckedChanged += (s, e) => { if (toolbar != null) toolbar.Visible = tbItem.Checked; }; view.DropDownItems.Add(tbItem);
        

            // ---------------------------------------------------------------- Settings (as Adams Car's): units and the 3-D view background
            var settings = TopItem("Settings");
            settings.DropDownItems.Add(Item("&Units...", () => Props.UnitDialog(this), Keys.Control | Keys.U, "Display units of every field, table and plot.", "units"));
            var vbg = new ToolStripMenuItem("3-D view background") { Font = Theme.UiFont };
            for (int i = 0; i < Theme.ViewModes.Length; i++)
            {
                int k = i; var it = new ToolStripMenuItem(Theme.ViewModes[i]) { Checked = Theme.ViewMode == i, Font = Theme.UiFont };
                it.Click += (s, e) => { Theme.SetViewMode(k); Invalidate(true); };
                vbg.DropDownItems.Add(it);
            }
            vbg.DropDownOpening += (s, e) => { for (int i = 0; i < vbg.DropDownItems.Count; i++) ((ToolStripMenuItem)vbg.DropDownItems[i]).Checked = Theme.ViewMode == i; };
            settings.DropDownItems.Add(vbg);

            // ---------------------------------------------------------------- Adjust (the subsystems)
            var adjust = TopItem("Adjust");
            adjust.DropDownItems.Add(Item("Hardpoints...", () => Go("hardpoints"), Keys.Control | Keys.H, null, "susp"));
            adjust.DropDownItems.Add(Item("Chassis and masses...", () => Go("masses"), Keys.None, null, "chassis"));
            adjust.DropDownItems.Add(Item("Springs, dampers and anti-roll bars...", () => Go("springs"), Keys.None, null, "spring"));
            adjust.DropDownItems.Add(Item("Tyres...", () => Go("tyres"), Keys.None, null, "tyre"));
            adjust.DropDownItems.Add(Item("Aerodynamics...", () => Go("aero"), Keys.None, null, "aero"));
            adjust.DropDownItems.Add(Item("Powertrain...", () => Go("powertrain"), Keys.None, null, "motor"));
            adjust.DropDownItems.Add(Item("Brakes and steering...", () => Go("brakes"), Keys.None, null, "brake"));
            adjust.DropDownItems.Add(new ToolStripSeparator());
            adjust.DropDownItems.Add(Item("Track", () => Go("track"), Keys.None, null, "flag"));
            adjust.DropDownItems.Add(Item("Environment and simulation settings...", () => Go("conditions"), Keys.None, null, "environment"));
            adjust.DropDownItems.Add(Item("Vehicle summary", () => Go("summary"), Keys.None, null, "vehicle"));

            // ---------------------------------------------------------------- Simulate (every analysis opens its dialog)
            var sim = TopItem("Simulate");
            FillCatalogue(sim.DropDownItems);
            sim.DropDownItems.Add(new ToolStripSeparator());
            sim.DropDownItems.Add(Item("Run Control...", () => Go("run"), Keys.None, "Run an analysis from the Run Control screen.", "runcontrol"));
            sim.DropDownItems.Add(Item("Repeat last analysis", RepeatLast, Keys.Control | Keys.R, null, "repeat"));
            sim.DropDownItems.Add(Item("Run setup (integrator, script, imported channels, outputs)...", () => RunSetupDialog.Show(this), Keys.Control | Keys.Shift | Keys.R, "What every 15-DOF transient run carries: the integration method, a run script with events, imported channels, the state to start from, output and echo files.", "settings"));
            var engineItem = new ToolStripMenuItem("C++ engine for the 15-DOF model") { Checked = EastLap.Native.NativeCore.Enabled, CheckOnClick = true, Enabled = EastLap.Native.NativeCore.Loaded, Font = Theme.UiFont,
                ToolTipText = "Run the 15-DOF model, driver and NMPC in the native C++ core (EastDynamicsCore.dll). Off = the C# reference engine (same results, slower)." };
            engineItem.CheckedChanged += (s, e) => { EastLap.Native.NativeCore.Enabled = engineItem.Checked; Theme.WriteSetting("engine", engineItem.Checked ? "native" : "managed"); S.InvalidateModel(); Status("15-DOF engine: " + EastLap.Native.NativeCore.Describe()); UpdateEngines(); };
            sim.DropDownItems.Add(engineItem);

            // ---------------------------------------------------------------- Review, Tools, Help
            var review = TopItem("Review");
            review.DropDownItems.Add(Item("Results (postprocessor)", () => Go("post"), Keys.F8, null, "plot"));
            review.DropDownItems.Add(Item("Log correlation (MoTeC)...", () => Go("logs"), Keys.None, null, "log"));
            review.DropDownItems.Add(Item("Part loads viewer...", OpenPartLoads, Keys.None, "Every part's nodal forces and moments in 3-D for the result shown in Results (a part loads result or a 15-DOF run).", "susp"));
            var tools = TopItem("Tools");
            tools.DropDownItems.Add(Item("FSAE points estimator", () => Go("points"), Keys.None, null, "trophy"));
            tools.DropDownItems.Add(Item("Python scripting...", () => MessageBox.Show(this, PythonHelp, "Python scripting", MessageBoxButtons.OK, MessageBoxIcon.Information), Keys.None, null, "python"));
            tools.DropDownItems.Add(new ToolStripSeparator());
            tools.DropDownItems.Add(Item("Search menus and subsystems...", Palette, Keys.Control | Keys.K, null, "search"));
            var help = TopItem("Help");
            help.DropDownItems.Add(Item("Workflow", () => MessageBox.Show(this, Workflow, "Workflow", MessageBoxButtons.OK, MessageBoxIcon.Information), Keys.None, null, "help"));
            help.DropDownItems.Add(Item("Keyboard shortcuts", () => MessageBox.Show(this, Shortcuts, "Keyboard shortcuts", MessageBoxButtons.OK, MessageBoxIcon.Information)));
            help.DropDownItems.Add(Item("Check for updates...", () => UpdateCheck.Manual(this), Keys.None, "Checks the release address for a newer EastDynamics and offers to download and install it. The update is signed and its download checksummed."));
            {
                var auto = new ToolStripMenuItem("Check for updates at start-up") { CheckOnClick = true, Checked = UpdateCheck.Auto, ForeColor = Theme.Text };
                auto.Click += (s, e) => UpdateCheck.Auto = auto.Checked; help.DropDownItems.Add(auto);
            }
            help.DropDownItems.Add(new ToolStripSeparator());
            help.DropDownItems.Add(Item("EastDynamics on GitHub", () => IO.Updater.Open(IO.Updater.Home), Keys.None, "The project page: source code, releases, documentation. EastDynamics is free and open source (MIT).", "info"));
            help.DropDownItems.Add(Item("Report a problem or ask for a feature...", () => IO.Updater.Open(IO.Updater.Home + "/issues/new/choose"), Keys.None, "Opens a new issue on GitHub.", "info"));
            help.DropDownItems.Add(Item("About", () => Dialogs.About(this), Keys.None, null, "info"));
            foreach (var t in new[] { file, edit, view, adjust, sim, review, settings, tools, help }) menu.Items.Add(t);
            BuildToolbar();

            // the status line carries the latest message; the full message log opens from it (or View > Message log, Ctrl+M)
            var ss = new StatusStrip { BackColor = Theme.Panel, SizingGrip = true, Font = Theme.UiFont, Renderer = Theme.Renderer() };
            ss.Items.Add(status);
            // the status line of the CAE packages: the message, then sunken fields for the units, the engines and the vehicle
            foreach (var l in new[] { unitsLbl, engineLbl, mbLbl }) { l.BorderSides = ToolStripStatusLabelBorderSides.All; l.BorderStyle = Border3DStyle.SunkenOuter; l.Margin = new Padding(1, 2, 1, 1); l.Padding = new Padding(Theme.Px(3), 0, Theme.Px(3), 0); ss.Items.Add(l); }
            unitsLbl.IsLink = false; unitsLbl.ToolTipText = "Display units (Settings > Units, Ctrl+U)"; unitsLbl.Click += (s, e) => Props.UnitDialog(this);
            engineLbl.ToolTipText = "The 15-DOF engine (Simulate > C++ engine)"; mbLbl.ToolTipText = "The multibody engine (Project Chrono)";
            var vch = new ToolStripStatusLabel("Vehicle") { BorderSides = ToolStripStatusLabelBorderSides.All, BorderStyle = Border3DStyle.SunkenOuter, Margin = new Padding(1, 2, 1, 1), Padding = new Padding(Theme.Px(3), 0, Theme.Px(3), 0), Tag = "keepcolor", Font = Theme.Bold, ToolTipText = "The current vehicle and its version (* = modified since it was saved). Click to load another version." };
            vch.Click += (s, e) => PartOps.SelectVehicle(this); ss.Items.Add(vch); chip = vch;
            Core.Units.Changed += UpdateUnits; UpdateUnits(); UpdateEngines();
        
            status.Spring = true; status.TextAlign = ContentAlignment.MiddleLeft; status.ImageAlign = ContentAlignment.MiddleLeft; ss.Items.Add(bar); ss.Items.Add(cancel);
            status.IsLink = false; status.ToolTipText = "Click for the message log (Ctrl+M)"; status.Click += (s, e) => msgItem.Checked = !msgItem.Checked;
            cancel.Click += (s, e) => cts?.Cancel();
            Messages.Added += (t, k) => { status.Text = t; status.ForeColor = k == MessageWindow.Kind.Error ? Theme.Bad : k == MessageWindow.Kind.Warn ? Theme.Warn : Theme.Text; status.Image = Icons.Get(k == MessageWindow.Kind.Error ? "error" : k == MessageWindow.Kind.Warn ? "warning" : k == MessageWindow.Kind.Done ? "ok" : "info"); };
            Browser = new ModelBrowser(this);
            split = new Splitter { Dock = DockStyle.Left, Width = Theme.Px(4), BackColor = Theme.Bg };
            var msgSplit = new Splitter { Dock = DockStyle.Bottom, Height = Theme.Px(4), BackColor = Theme.Bg };
            Messages.VisibleChanged += (s, e) => msgSplit.Visible = Messages.Visible; Messages.Visible = true; msgSplit.Visible = true;
            docs.Padding = new Padding(0, Theme.Px(3), Theme.Px(3), 0);
            Controls.Add(docs); Controls.Add(msgSplit); Controls.Add(Messages); Controls.Add(split); Controls.Add(Browser); Controls.Add(ss); if (toolbar != null) Controls.Add(toolbar); Controls.Add(menu); MainMenuStrip = menu;
            UI.Export.Status = Status;

            // the pinned documents: the model view and the postprocessor
            Doc("model"); Doc("run"); Doc("post"); docs.Activate(docs.Find("model"));
            docs.Activated += d => { UpdateTitle(); PlaceBrowser(); };
            FormClosing += (s, e) => { if (!ConfirmDiscard()) e.Cancel = true; else cts?.Cancel(); };
            S.VehicleChanged += () => { UpdateTitle(); RebuildRigLater(); }; S.ProjectLoaded += () => { UpdateTitle(); RebuildRigLater(); }; S.LibraryChanged += UpdateTitle;
            rigTimer.Tick += (s, e) => { rigTimer.Stop(); RebuildRig(); };
            Shown += (s, e) =>
            {
                UpdateTitle(); Browser.RefreshNow(); RebuildRig();
                Messages.Add($"{AppInfo.Name} {AppInfo.Version}{Edition.Label}. 15-DOF engine: {EastLap.Native.NativeCore.Describe()}.");
                Messages.Add(ChronoEngine.Available ? "Multibody engine (Project Chrono): ready." : "Multibody engine not found: " + ChronoEngine.LastError, ChronoEngine.Available ? MessageWindow.Kind.Info : MessageWindow.Kind.Warn);
                if (S.NoVehicle) Messages.Add(VehicleState.NoVehicle + $" Track: {S.Sim.TrackName ?? "-"}.", MessageWindow.Kind.Info);
                else Messages.Add($"Project: {(S.ProjectPath == null ? S.Project.Name + " (not saved)" : S.ProjectPath)}. Vehicle: {S.Vehicle.Name}. Track: {S.Sim.TrackName ?? "-"}.");
                UpdateEngines();
                if (!Smoke) UpdateCheck.OnStartup(this);
            };
            Theme.Apply(this);
        }

        /// <summary>The analysis catalogue as menus (Suspension Analysis, Full-Vehicle Analysis > event groups > analyses).</summary>
        void FillCatalogue(ToolStripItemCollection root)
        {
            var groups = new Dictionary<string, ToolStripMenuItem>();
            foreach (var d in Catalogue.All)
            {
                if (!groups.TryGetValue(d.Menu, out var g)) { g = new ToolStripMenuItem(d.Menu) { Font = Theme.UiFont, Image = Icons.Get(d.Rig ? "rig" : "vehicle") }; groups[d.Menu] = g; root.Add(g); }
                var parent = g;
                if (d.Sub != null)
                {
                    var subKey = d.Menu + "|" + d.Sub;
                    if (!groups.TryGetValue(subKey, out var sg)) { sg = new ToolStripMenuItem(d.Sub) { Font = Theme.UiFont, Image = Icons.Get(SubIcon(d.Sub)) }; groups[subKey] = sg; g.DropDownItems.Add(sg); }
                    parent = sg;
                }
                var key = d.Key; parent.DropDownItems.Add(Item(d.Title + "...", () => AnalysisDialog.Open(this, key), Keys.None, d.About));
            }
        }
        static string SubIcon(string sub) => sub.StartsWith("Open-Loop") ? "steer" : sub.StartsWith("Cornering") ? "tyre" : sub.StartsWith("Straight") ? "motor" : sub.StartsWith("Course") ? "flag" : sub.StartsWith("Ride") ? "spring" : sub.StartsWith("Quasi") ? "plot" : "run";

        /// <summary>The main tool bar: files, the vehicle, the documents, the subsystems, simulate / repeat / stop, tools and search.</summary>
        void BuildToolbar()
        {
            var t = toolbar = Theme.ToolBar(); t.Padding = new Padding(Theme.Px(4), Theme.Px(2), Theme.Px(4), Theme.Px(2));
            ToolStripSeparator Sep() => new ToolStripSeparator { Margin = new Padding(Theme.Px(3), 0, Theme.Px(3), 0) };
            t.Items.Add(Theme.Tool("new", "New project (Ctrl+N)", NewProject));
            t.Items.Add(Theme.Tool("open", "Open project... (Ctrl+O)", OpenProject));
            t.Items.Add(Theme.Tool("save", "Save project (Ctrl+S)", () => SaveProject(false)));
            t.Items.Add(Sep());
            var sv = Theme.Tool("savevehicle", "Save vehicle: every modified subsystem becomes its next version (Ctrl+Shift+S)", () => { if (NeedVehicle("Save the vehicle")) PartOps.SaveVehicle(this, false); }); t.Items.Add(sv);
            t.Items.Add(Theme.Tool("versions", "Load vehicle version...", () => PartOps.SelectVehicle(this)));
            t.Items.Add(Theme.Tool("warning", "Vehicle checks...", () => Dialogs.Issues(this, Browser.Issues)));
            t.Items.Add(Sep());
            t.Items.Add(Theme.Tool("view_iso", "Model view (Ctrl+1)", () => Go("model"), "Model", true));
            t.Items.Add(Theme.Tool("runcontrol", "Run Control (Ctrl+2): the vehicle's datasets, the procedure and Run", () => Go("run"), "Run Control", true));
            t.Items.Add(Theme.Tool("plot", "Results: the postprocessor (F8)", () => Go("post"), "Results", true));
            t.Items.Add(Sep());
            foreach (var (icon, tip, key) in new[] { ("susp", "Hardpoints (Ctrl+H)", "hardpoints"), ("chassis", "Chassis and masses", "masses"), ("spring", "Springs, dampers and anti-roll bars", "springs"), ("tyre", "Tyres", "tyres"), ("aero", "Aerodynamics", "aero"), ("motor", "Powertrain", "powertrain"), ("brake", "Brakes and steering", "brakes") })
            { var k = key; t.Items.Add(Theme.Tool(icon, tip, () => Go(k))); }
            t.Items.Add(Theme.Tool("flag", "Track", () => Go("track")));
            t.Items.Add(Theme.Tool("environment", "Environment and simulation settings", () => Go("conditions")));
            t.Items.Add(Sep());
            var simBtn = new ToolStripDropDownButton("Simulate") { Image = Icons.Get("run"), ImageScaling = ToolStripItemImageScaling.None, ToolTipText = "Run an analysis: suspension (K&C rig) and full-vehicle events", DisplayStyle = ToolStripItemDisplayStyle.ImageAndText };
            FillCatalogue(simBtn.DropDownItems); t.Items.Add(simBtn);
            repeatTool = Theme.Tool("repeat", "Repeat the last analysis (Ctrl+R)", RepeatLast); t.Items.Add(repeatTool);
            stopTool = Theme.Tool("stop", "Stop the running analysis", () => cts?.Cancel()); stopTool.Enabled = false; t.Items.Add(stopTool);
            t.Items.Add(Sep());
            t.Items.Add(Theme.Tool("log", "Log correlation (MoTeC)", () => Go("logs")));
            t.Items.Add(Theme.Tool("trophy", "FSAE points estimator", () => Go("points")));
            t.Items.Add(Theme.Tool("library", "Part versions (library)", () => Go("library")));
            t.Items.Add(Theme.Tool("units", "Units... (Ctrl+U)", () => Props.UnitDialog(this)));
            var search = new ToolStripButton("Search (Ctrl+K)") { Image = Icons.Get("search"), Alignment = ToolStripItemAlignment.Right, DisplayStyle = ToolStripItemDisplayStyle.ImageAndText, ImageScaling = ToolStripItemImageScaling.None, ToolTipText = "Search the menus, analyses and subsystems" };
            search.Click += (s, e) => Palette(); t.Items.Add(search);
        }

        void NewTeamProject() { if (ConfirmDiscard()) { S.Project = Edition.StartProject(); S.ProjectPath = null; S.MarkLoaded(); S.Dirty = false; UpdateTitle(); Messages.Add($"New project ({Edition.TeamProjectName})."); } }
        void NewProject() { if (ConfirmDiscard()) { S.Project = Examples.BlankProject(); S.ProjectPath = null; S.MarkLoaded(); S.Dirty = false; UpdateTitle(); Messages.Add("New project. " + VehicleState.NoVehicle); } }
        /// <summary>False (and says why) while no vehicle is loaded.</summary>
        public bool NeedVehicle(string what)
        {
            if (!S.NoVehicle) return true;
            Status($"{what}: {VehicleState.NoVehicle}");
            if (!Smoke) MessageBox.Show(this, VehicleState.NoVehicle, what, MessageBoxButtons.OK, MessageBoxIcon.Information);
            return false;
        }
        /// <summary>File > Open project (the model browser's "Open a car file" link too).</summary>
        public void OpenProjectFile() => OpenProject();
        /// <summary>File > Import > DaveLap3D vehicle definition (the model browser's link too).</summary>
        public void ImportVehicleDefinition() => ImportDaveLap(true);
        void RepeatLast() { if (lastAnalysis != null) RunAnalysis(lastAnalysis.Value.d, lastAnalysis.Value.inp, lastAnalysis.Value.engine, lastAnalysis.Value.name); else Status("Nothing to repeat yet: run an analysis from the Simulate menu or Run Control."); }
        /// <summary>The last analysis run (for Run Control), or null.</summary>
        public string LastAnalysisKey => lastAnalysis?.d.Key;
        void UpdateUnits()
        {
            string U(string q, string d) => Core.Units.QuantityPref.TryGetValue(q, out var u) ? u : d;
            unitsLbl.Text = $"Units: {U("Length", "mm")}, {U("Mass", "kg")}, {U("Force", "N")}, {U("Angle", "deg")}, {U("Time", "s")}";
        }
        void UpdateEngines()
        {
            engineLbl.Text = "15-DOF: " + (EastLap.Native.NativeCore.Active ? "C++ core" : "C# engine"); engineLbl.Image = Icons.Get(EastLap.Native.NativeCore.Active ? "ok" : "dot_amber");
            bool mb = ChronoEngine.Available; mbLbl.Text = "Multibody: " + (mb ? "Chrono ready" : "not found"); mbLbl.Image = Icons.Get(mb ? "ok" : "dot_grey");
            mbLbl.ToolTipText = mb ? "The multibody engine (Project Chrono) is ready." : "The multibody engine was not found: " + ChronoEngine.LastError;
        }

        protected override bool ProcessCmdKey(ref Message msg, Keys keyData)
        {
            if (keyData == (Keys.Control | Keys.K)) { Palette(); return true; }
            if (keyData == (Keys.Control | Keys.W)) { docs.Close(docs.Current); return true; }
            return base.ProcessCmdKey(ref msg, keyData);
        }

        // ------------------------------------------------------------------ documents
        static readonly string[] VehicleSections = { "hardpoints", "masses", "springs", "powertrain", "brakes", "summary" };
        static readonly Dictionary<string, (string title, PartKind[] parts)> DocInfo = new Dictionary<string, (string, PartKind[])>
        {
            { "model", ("Model", new PartKind[0]) }, { "run", ("Run Control", new PartKind[0]) }, { "post", ("Results", new PartKind[0]) },
            { "vehicle", ("Vehicle data", new PartKind[0]) },
            { "tyres", ("Tyres", new[] { PartKind.Tyres }) }, { "aero", ("Aerodynamics", new[] { PartKind.Aero }) }, { "conditions", ("Environment", new PartKind[0]) },
            { "track", ("Track", new[] { PartKind.Track }) }, { "library", ("Part versions", new PartKind[0]) }, { "logs", ("Log correlation", new PartKind[0]) }, { "points", ("Points estimator", new PartKind[0]) },
        };
        static readonly Dictionary<string, string> Legacy = new Dictionary<string, string> { { "overview", "model" }, { "runs", "post" }, { "traces", "post" }, { "compare", "post" }, { "metrics", "post" }, { "lap", "post" }, { "live", "post" }, { "tracks", "track" } };

        static readonly string[] SectionTitles = { "Hardpoints", "Chassis and masses", "Springs and dampers", "Powertrain", "Brakes and steering", "Summary" };
        static readonly PartKind[][] SectionParts = { new[] { PartKind.KinematicsFront, PartKind.KinematicsRear }, new[] { PartKind.Chassis }, new[] { PartKind.Suspension }, new[] { PartKind.Powertrain }, new[] { PartKind.Brakes, PartKind.KinematicsFront }, new PartKind[0] };
        SegTabs vehicleTabs;

        /// <summary>The vehicle data document (hardpoints, masses, springs, powertrain, brakes and steering, summary) on a section.</summary>
        void VehicleDoc(int section)
        {
            var d = docs.Find("vehicle");
            if (d == null)
            {
                d = docs.Open("vehicle", "Vehicle data", () =>
                {
                    var vp = new VehiclePage(this); var pb = new PartBar(this); var host = new Panel { Dock = DockStyle.Fill, BackColor = Theme.Bg };
                    vehicleTabs = new SegTabs { Dock = DockStyle.Top, Height = Theme.Px(34) };
                    foreach (var t in SectionTitles) vehicleTabs.Add(t, new Panel());
                    vehicleTabs.SelectedChanged += i => { vp.ShowSection(i); pb.Show(SectionParts[i]); var dd = docs.Find("vehicle"); if (dd != null) { dd.Title = "Vehicle: " + SectionTitles[i]; Invalidate(true); } vp.OnShown(); };
                    vp.Dock = DockStyle.Fill; host.Controls.Add(vp); host.Controls.Add(pb); host.Controls.Add(vehicleTabs); pb.Show(SectionParts[0]); return host;
                }, false, () => PageOf<VehiclePage>()?.OnShown());
            }
            else docs.Activate(d);
            if (vehicleTabs != null) { if (vehicleTabs.SelectedIndex == section) PageOf<VehiclePage>()?.ShowSection(section); vehicleTabs.SelectedIndex = section; }
        }

        DocTabs.Doc Doc(string key)
        {
            int vsec = Array.IndexOf(VehicleSections, key); if (vsec >= 0) { VehicleDoc(vsec); return docs.Find("vehicle"); }
            if (!DocInfo.TryGetValue(key, out var info)) return null;
            return docs.Open(key, info.title, () =>
            {
                Control page;
                if (key == "model") page = new ModelView(this);
                else if (key == "run") page = new RunControlPage(this);
                else if (key == "post") page = new Postprocessor(this);
                else if (key == "tyres") page = new TyreModelPage(this);
                else if (key == "aero") page = new AeroPage(this);
                else if (key == "conditions") page = new ConditionsPage(this);
                else if (key == "library") page = new LibraryPage(this);
                else if (key == "logs") page = new LogPage(this);
                else if (key == "track") page = new TrackPage(this);
                else page = new PointsPage(this);
                if (info.parts.Length == 0) return page;
                var host = new Panel { Dock = DockStyle.Fill, BackColor = Theme.Bg }; var pb = new PartBar(this); page.Dock = DockStyle.Fill;
                host.Controls.Add(page); host.Controls.Add(pb); pb.Show(info.parts); return host;
            }, key == "model" || key == "post" || key == "run", () => { var p = PageIn(docs.Find(key)); if (p is IPage ip) ip.OnShown(); });
        }
        static Control PageIn(DocTabs.Doc d) => d == null ? null : d.Body is IPage ? d.Body : d.Body.Controls.OfType<Control>().FirstOrDefault(c => c is IPage) ?? d.Body;

        /// <summary>Opens (or brings forward) a document: model, post, hardpoints, masses, springs, powertrain, brakes, summary, tyres, aero, conditions, library, logs, points.</summary>
        public void Go(string key) { if (Legacy.TryGetValue(key, out var k)) key = k; Doc(key); }
        public void OpenPart(PartKind k)
        {
            if (k == PartKind.Track) { Go("track"); return; }
            Go(Parts.PageKey(k));
            if (k == PartKind.KinematicsRear || k == PartKind.KinematicsFront) PageOf<VehiclePage>()?.ShowAxle(k == PartKind.KinematicsRear);
        }
        public string[] PageKeys => DocInfo.Keys.Where(k => k != "vehicle").Concat(VehicleSections).ToArray();
        public Control CurrentPage => PageIn(docs.Current);
        public T PageOf<T>() where T : class => docs.All.Select(PageIn).OfType<T>().FirstOrDefault();
        public Postprocessor Post => (Postprocessor)PageIn(Doc("post"));
        public void OpenResult(string id) { var r = S.Store.Load(id); if (r == null) return; var p = Post; p.Show(r); }

        // ------------------------------------------------------------------ the car's geometry for the 3-D views
        public void RebuildRigLater() { rigTimer.Stop(); rigTimer.Start(); }
        void RebuildRig()
        {
            if (S.NoVehicle) { if (rigBuilding) { rigAgain = true; return; } CarRig = null; var pp0 = PageOf<Postprocessor>(); if (pp0 != null) pp0.Rig = null; RigChanged?.Invoke(); return; }
            if (rigBuilding) { rigAgain = true; return; } rigBuilding = true; var veh = S.Vehicle;
            Task.Run(() => { try { return (CarRig.From(veh, S.Model()), (string)null); } catch (Exception ex) { return ((CarRig)null, ex.Message); } }).ContinueWith(t =>
            {
                try
                {
                    BeginInvoke((Action)(() =>
                    {
                        rigBuilding = false; var (rig, err) = t.Result;
                        if (rig != null) { CarRig = rig; var pp = PageOf<Postprocessor>(); if (pp != null) pp.Rig = rig; RigChanged?.Invoke(); }
                        else Messages.Add("The car could not be built for the 3-D views: " + err, MessageWindow.Kind.Warn);
                        if (rigAgain) { rigAgain = false; RebuildRig(); }
                    }));
                }
                catch (InvalidOperationException) { }
            });
        }

        // ------------------------------------------------------------------ analyses
        /// <summary>Runs an analysis in the background; a multibody full-vehicle run animates live in the postprocessor. The result
        /// goes to the results library and opens in the postprocessor; its headline goes to the message window.</summary>
        public void RunAnalysis(AnalysisDef d, AnalysisInputs inp, string engine, string name)
        {
            if (!NeedVehicle(d.Title)) return;
            lastAnalysis = (d, inp, engine, name);
            LiveRun live = null;
            if (d.Vehicle && engine == Catalogue.Mb && ChronoEngine.Available)
            {
                Track tr = null; try { if (d.Key == "fv.lap" || d.Key == "fv.kerbed_lap") tr = Catalogue.TrackOf(S, inp.Idx("track")); } catch { }
                live = new LiveRun { Name = name, Color = Theme.Primary, Computing = true, LapLength = tr?.Length ?? double.NaN, Rw = CarRig?.Rw.ToArray() ?? new[] { 0.2, 0.2, 0.2, 0.2 } };
                var p = Post; if (p.Rig == null) p.Rig = CarRig; p.ShowLive(live, d, name, engine, tr);
            }
            Messages.Add($"{d.Title} ({engine}) started: {name}");
            var sw = System.Diagnostics.Stopwatch.StartNew();
            Run($"{d.Title} ({ShortEngine(engine)})", (p, ct) =>
            {
                var run = new AnalysisRun { S = S, M = S.Model(), In = inp, Engine = engine, Output = name, P = p, Ct = ct, Live = live };
                if (live != null) live.Rw = run.M.Rw.ToArray();
                Analysis.RunScript.Last = null; Analysis.RunScript.LastSim = null;
                try { S.Sim.StartState = string.IsNullOrEmpty(S.Sim.StartFromRunId) ? null : Analysis.RunScript.StateOf(S.Store.Load(S.Sim.StartFromRunId)); } catch { S.Sim.StartState = null; }
                var r = d.Run(run); r.Name = name;
                // the run script's channels and messages, the final state (to start other runs from), the echo file
                try
                {
                    Analysis.RunScript.Last?.MergeInto(r);
                    var ls = Analysis.RunScript.LastSim; if (ls?.LastX != null && d.Vehicle && !run.Multibody) Analysis.RunScript.SaveFinalState(r, ls, ls.LastX);
                    if (ls?.StopRequested == true) r.Notes.Add("The run stopped early: " + ls.StopReason);
                }
                catch (Exception ex) { r.Notes.Add("Script: " + ex.Message); }
                finally { Analysis.RunScript.Last = null; Analysis.RunScript.LastSim = null; }
                return r;
            }, r =>
            {
                if (live != null) live.Computing = false;
                S.AddResult(r, d.Key);
                AfterRunFiles(r, d, inp, engine);
                try { var m = S.Store.Meta(r.RunId); if (m != null) { m.Tags = ShortEngine(engine); S.Store.SaveIndex(); } } catch { }
                var p = Post; if (p.Rig == null) p.Rig = CarRig; p.RefreshList(); p.Show(r);
                Messages.Add($"{d.Title} ({ShortEngine(engine)}) done in {sw.Elapsed.TotalSeconds:F1} s: {name}{Headline(r)}", MessageWindow.Kind.Done);
                Browser.Later(); AnalysisDone?.Invoke(r);
                if (d.Key == "opt.setup" && !Smoke) OfferSetup(r);
            }, ex => { if (live != null) live.Computing = false; Messages.Add($"{d.Title} ({ShortEngine(engine)}) {(ex is OperationCanceledException ? "cancelled" : "failed: " + ex.Message)}", ex is OperationCanceledException ? MessageWindow.Kind.Warn : MessageWindow.Kind.Error); AnalysisDone?.Invoke(null); });
        }
        void ExportFmu()
        {
            var ans = Dialogs.Prompt(this, "Export FMU", "Initial speed [km/h] (an FMU parameter, can be changed later)", "60"); if (ans == null) return;
            if (!double.TryParse(ans, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var kmh)) kmh = 60;
            using (var d = new SaveFileDialog { Filter = "FMI 2.0 co-simulation FMU|*.fmu", FileName = new string(S.Vehicle.Name.Select(ch => char.IsLetterOrDigit(ch) ? ch : '_').ToArray()) + ".fmu" })
            {
                if (d.ShowDialog(this) != DialogResult.OK) return;
                try
                {
                    var notes = IO.FmuExport.Write(S.Model(), kmh, IO.FmuExport.BinariesDir(AppDomain.CurrentDomain.BaseDirectory), d.FileName, S.Vehicle.Name);
                    Status($"FMU written: {d.FileName} ({string.Join(", ", notes)})");
                    Messages.Add($"FMU exported to {d.FileName}: FMI 2.0 co-simulation, {string.Join(" and ", notes)}. Inputs steering_wheel, throttle, brake (or steering_torque with steer_by_torque = 1).", MessageWindow.Kind.Done);
                }
                catch (Exception ex) { MessageBox.Show(this, "The FMU could not be written: " + ex.Message, "Export FMU", MessageBoxButtons.OK, MessageBoxIcon.Warning); }
            }
        }
        void ImportParamFile()
        {
            using (var d = new OpenFileDialog { Filter = "EastDynamics parameter file|*.edpar;*.par;*.txt|All files|*.*", Title = "Apply a parameter file" })
            {
                if (d.ShowDialog(this) != DialogResult.OK) return;
                try
                {
                    var v = IO.Json.Clone(S.Vehicle); var s = IO.Json.Clone(S.Sim); var r = IO.ParamFile.Read(d.FileName, v, s);
                    var msg = $"{r.Set} values read from {r.Files.Count} file(s)." + (r.Messages.Count > 0 ? "\r\n\r\nProblems (these lines were skipped):\r\n" + string.Join("\r\n", r.Messages.Take(25)) + (r.Messages.Count > 25 ? $"\r\n... and {r.Messages.Count - 25} more" : "") : "") + "\r\n\r\nApply them to the vehicle and the simulation settings?";
                    if (MessageBox.Show(this, msg, "Parameter file", MessageBoxButtons.OKCancel, r.Messages.Count > 0 ? MessageBoxIcon.Warning : MessageBoxIcon.Question) != DialogResult.OK) return;
                    IO.ParamFile.Read(d.FileName, S.Vehicle, S.Sim); S.MarkVehicleChanged(); Status($"Parameter file applied: {r.Set} values from {Path.GetFileName(d.FileName)}");
                }
                catch (Exception ex) { MessageBox.Show(this, ex.Message, "Parameter file", MessageBoxButtons.OK, MessageBoxIcon.Warning); }
            }
        }
        /// <summary>The echo file and the output files of a finished run (Simulation settings: WriteEchoFiles, WriteOutputFiles).</summary>
        void AfterRunFiles(SimResult r, AnalysisDef d, AnalysisInputs inp, string engine)
        {
            try
            {
                var dir = Path.Combine(S.Store.Dir, "files"); Directory.CreateDirectory(dir); string stem = Path.Combine(dir, (r.RunId ?? "run") + "_" + new string(r.Name.Select(ch => char.IsLetterOrDigit(ch) ? ch : '_').ToArray()));
                if (S.Sim.WriteEchoFiles)
                {
                    var fields = d.Fields(S); var lines = fields.Select(f => $"{f.Label}: {(f.IsText ? inp.Text(f.Key) : f.IsChoice ? inp.Pick(f.Key) : inp.D(f.Key).ToString("0.###", System.Globalization.CultureInfo.InvariantCulture) + " " + f.Unit)}").ToList(); lines.Add("Engine: " + engine);
                    File.WriteAllText(stem + "_echo" + IO.ParamFile.Extension, IO.ParamFile.Echo(S.Vehicle, S.Sim, r.Name, d.Title, lines, r)); r.Notes.Add("echo=" + stem + "_echo" + IO.ParamFile.Extension);
                }
                if (S.Sim.WriteOutputFiles)
                {
                    var f = Analysis.OutputWriter.Write(r, S.Sim, Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.MyDocuments), "EastDynamics", "Outputs"));
                    Messages.Add("Output file written: " + f, MessageWindow.Kind.Done);
                }
            }
            catch (Exception ex) { Messages.Add("Run files: " + ex.Message, MessageWindow.Kind.Warn); }
        }
        /// <summary>After a setup optimisation: offers to put the best setup on the vehicle.</summary>
        void OfferSetup(SimResult r)
        {
            List<string> notes; try { notes = SetupOptimiser.ApplyFromResult(Json.Clone(S.Vehicle), r); } catch (Exception ex) { Messages.Add("Setup optimisation: " + ex.Message, MessageWindow.Kind.Warn); return; }
            if (notes.Count == 0) { Messages.Add("Setup optimisation: nothing quicker than the current setup was found.", MessageWindow.Kind.Info); return; }
            if (MessageBox.Show(this, "Put the best setup found on the vehicle?\n\n" + string.Join("\n", notes.Select(n => "  " + n)) + "\n\nThe result stays in the results library either way.",
                "Setup optimisation", MessageBoxButtons.YesNo, MessageBoxIcon.Question) != DialogResult.Yes) return;
            SetupOptimiser.ApplyFromResult(S.Vehicle, r); S.MarkVehicleChanged();
            Messages.Add("Optimised setup applied: " + string.Join("; ", notes), MessageWindow.Kind.Done);
        }
        /// <summary>Runs an analysis with its remembered (or default) inputs and engine, as Run Control's Run button does.</summary>
        public void RunDefault(string key)
        {
            var d = Catalogue.Find(key); if (d == null) { Status("No analysis " + key); return; }
            RunAnalysis(d, AnalysisDialog.InputsFor(this, d), AnalysisDialog.EngineFor(d), AnalysisDialog.NextName(this, d, true));
        }
        static string ShortEngine(string e) => e == Catalogue.Kin ? "kinematic rig" : e == Catalogue.MbRig ? "multibody rig" : e == Catalogue.Dof ? "15-DOF" : e == Catalogue.Mb ? "multibody" : e;
        static string Headline(SimResult r)
        {
            var kind = AnalysisTags.Kind(r); var first = Catalogue.ShownMetrics(kind, r.Scalars).Take(2).ToList();
            return first.Count == 0 ? "" : " - " + string.Join(", ", first.Select(kv => { var (l, u, f) = Catalogue.MetricInfo(kv.Key); return $"{l.ToLowerInvariant()} {kv.Value.ToString(f)} {u}".TrimEnd(); }));
        }

        /// <summary>Runs work on a background thread with progress and cancellation; done runs on the UI thread (fail on an error or cancel).</summary>
        public void Run<T>(string title, Func<Action<string, double>, CancellationToken, T> work, Action<T> done, Action<Exception> fail = null)
        {
            if (Busy) { MessageBox.Show(this, "Another analysis is running. Wait for it to finish or press Cancel.", "Busy", MessageBoxButtons.OK, MessageBoxIcon.Information); fail?.Invoke(new OperationCanceledException()); return; }
            if (!title.StartsWith("Import"))
            {
                List<PartIssue> issues; try { issues = Parts.Check(S.Project); } catch { issues = new List<PartIssue>(); }
                var err = issues.Where(i => i.Error).ToList();
                if (err.Count > 0 && !Smoke && MessageBox.Show(this, $"The vehicle has errors that make the results unreliable:\n\n{string.Join("\n", err.Take(5).Select(i => $"{Parts.Label(i.Kind)}: {i.Message}"))}\n\nRun \"{title}\" anyway?", "Vehicle checks", MessageBoxButtons.YesNo, MessageBoxIcon.Warning, MessageBoxDefaultButton.Button2) != DialogResult.Yes)
                { Status($"{title}: not run. Fix the vehicle errors first (Edit > Vehicle checks)."); fail?.Invoke(new OperationCanceledException()); return; }
            }
            Busy = true; cts = new CancellationTokenSource(); var token = cts.Token; bar.Visible = true; cancel.Visible = true; bar.Value = 0; status.Text = title + "..."; if (stopTool != null) stopTool.Enabled = true;
            var sw = System.Diagnostics.Stopwatch.StartNew(); double lastF = -1; DateTime lastUi = DateTime.MinValue;
            Action<string, double> prog = (msg, f) =>
            {
                if ((DateTime.Now - lastUi).TotalMilliseconds < 80 && Math.Abs(f - lastF) < 0.05) return; lastUi = DateTime.Now; lastF = f;
                try { BeginInvoke((Action)(() => { status.Text = $"{title}: {msg}"; bar.Value = Math.Max(0, Math.Min(100, (int)(100 * f))); })); } catch { }
            };
            Task.Run(() => work(prog, token)).ContinueWith(t =>
            {
                BeginInvoke((Action)(() =>
                {
                    Busy = false; bar.Visible = false; cancel.Visible = false; if (stopTool != null) stopTool.Enabled = false;
                    if (t.IsFaulted)
                    {
                        var ex = t.Exception.GetBaseException();
                        if (ex is OperationCanceledException) { status.Text = $"{title}: cancelled"; fail?.Invoke(ex); return; }
                        status.Text = $"{title}: failed"; fail?.Invoke(ex);
                        if (ex is NoVehicleException) { status.Text = $"{title}: {ex.Message}"; if (!Smoke) MessageBox.Show(this, ex.Message, title, MessageBoxButtons.OK, MessageBoxIcon.Information); return; }
                        if (!Smoke) MessageBox.Show(this, ex.Message + "\n\n" + ex.StackTrace, title + " failed", MessageBoxButtons.OK, MessageBoxIcon.Error); else Console.Error.WriteLine($"{title} failed: {ex}");
                        return;
                    }
                    if (token.IsCancellationRequested) { status.Text = $"{title}: cancelled ({sw.Elapsed.TotalSeconds:F1} s)"; fail?.Invoke(new OperationCanceledException()); return; }
                    status.Text = $"{title}: done in {sw.Elapsed.TotalSeconds:F1} s";
                    try { done?.Invoke(t.Result); } catch (Exception ex) { if (!Smoke) MessageBox.Show(this, ex.Message + "\n\n" + ex.StackTrace, title, MessageBoxButtons.OK, MessageBoxIcon.Error); else Console.Error.WriteLine($"{title}: {ex}"); }
                }));
            });
        }
        public void Status(string s) => status.Text = s;

        // ------------------------------------------------------------------ title, vehicle chip, search
        public void UpdateVehicleChip()
        {
            if (chip == null) return;
            if (S.NoVehicle) { chip.Text = "Vehicle: none (File > Open project)"; chip.ForeColor = Theme.Muted; chip.Image = Icons.Get("vehicle"); return; }
            var p = S.Project; var vv = Parts.CurrentVehicleVersion(p); bool dirty = Parts.VehicleDirty(p);
            chip.Text = $"{("Vehicle: ")}{(vv?.Name ?? S.Vehicle.Name)}  {(vv == null ? "(not saved)" : "v" + vv.Version)}{(dirty ? " *" : "")}";
            chip.ForeColor = dirty ? Theme.Warn : Theme.Text; chip.Image = Icons.Get(dirty ? "dot_amber" : "vehicle");
        }
        /// <summary>The part loads viewer for the result in the postprocessor, else the newest part loads result.</summary>
        void OpenPartLoads()
        {
            SimResult r = null; try { r = PageOf<Postprocessor>()?.Current; } catch { }
            if (r == null) { var m = S.Store.Runs.Where(q => q.Kind == "fv.part_loads").OrderByDescending(q => q.Created).FirstOrDefault(); if (m != null) r = S.Store.Load(m.Id); }
            PartLoadsViewer.Open(this, r);
        }
        void UpdateTitle()
        {
            Text = $"{AppInfo.Name} {AppInfo.Version}{Edition.Label} - {(S.ProjectPath == null ? S.Project.Name : Path.GetFileName(S.ProjectPath))}{(S.Dirty ? " *" : "")}{(docs.Current != null ? "  ·  " + docs.Current.Title : "")}";
            UpdateVehicleChip();
        }
        public void ShowPalette() => Palette();
        void Palette()
        {
            var items = new List<CommandPalette.Item>();
            foreach (var kv in DocInfo) { var k = kv.Key; items.Add(new CommandPalette.Item { Title = kv.Value.title, Sub = "Open", Run = () => Go(k) }); }
            foreach (var d in Catalogue.All) { var k = d.Key; items.Add(new CommandPalette.Item { Title = d.Title, Sub = $"Simulate > {d.Menu}{(d.Sub != null ? " > " + d.Sub : "")}", Run = () => AnalysisDialog.Open(this, k) }); }
            items.Add(new CommandPalette.Item { Title = "Track", Sub = "Adjust", Run = () => Go("track") });
            items.Add(new CommandPalette.Item { Title = "Units...", Sub = "Settings", Run = () => Props.UnitDialog(this) });
            foreach (var k in Parts.All) { var kk = k; string l = Parts.Label(k); items.Add(new CommandPalette.Item { Title = $"Load {l.ToLowerInvariant()} version...", Sub = "Subsystem - " + Parts.Describe(k), Run = () => PartOps.Select(this, kk) }); }
            using (var p = new CommandPalette(items)) { p.Owner = this; p.StartPosition = FormStartPosition.Manual; p.Location = new Point(Left + (Width - p.Width) / 2, Top + Theme.Px(70)); p.ShowDialog(this); }
        }

        const string Shortcuts = "F8  results (postprocessor)\nCtrl+1  model view\nCtrl+2  Run Control\nCtrl+H  hardpoints\nCtrl+R  repeat the last analysis\nCtrl+K  search menus and subsystems\nCtrl+W  close the document\nCtrl+B  model browser\nCtrl+M  message log\nCtrl+Shift+S  save the vehicle\nCtrl+S / Ctrl+O / Ctrl+N  project save / open / new\nCtrl+U  units\nDouble-click / Enter (model browser)  modify the subsystem";
        const string Workflow = "EastDynamics works the way Adams Car does.\n\n" +
            "1  The model. The vehicle is an assembly of subsystems (chassis and masses, front and rear suspension, springs and dampers, tyres, aero, powertrain, brakes and steering), listed in the model browser with their versions. Adjust opens the editor of each one. Save the vehicle to keep a version of every changed subsystem.\n\n" +
            "2  Simulate. Every analysis opens one dialog: an output name, the engine and its inputs. Run Control (Ctrl+2) does the same on one screen, as CarSim's home screen: the vehicle's datasets as links, the procedure, Run Math Model and the results. Suspension analyses (parallel, opposite and single wheel travel, steering, compliance) run on the kinematic rig or the multibody K&C rig. Full-vehicle analyses (open-loop steering, cornering, straight line, laps and the FSAE events, ride and kerbs, quasi-static) run on the 15-DOF model or the multibody car.\n\n" +
            "3  Review. Every result goes to the postprocessor: standard plot pages for its analysis, the key results, other results overlaid (tick them), and an animation in step with the plots - the K&C rig for suspension analyses, the car driving for full-vehicle analyses. Multibody runs animate live while they compute.";
        const string PythonHelp = "The Python package (python/eastdynamics in the install folder) runs the same models from scripts: open a project, change parameters, run the 15-DOF model and the multibody car, read the channels. See python/README.md and the examples (spring sweeps, K&C reports, kerb loads, log correlation).";

        // ------------------------------------------------------------------ track
        void TrackDialog()
        {
            var cur = S.Sim.TrackName ?? "";
            using (var f = new Form { Text = "Track", FormBorderStyle = FormBorderStyle.FixedDialog, StartPosition = FormStartPosition.CenterParent, MaximizeBox = false, MinimizeBox = false, ShowInTaskbar = false, Font = Theme.UiFont, BackColor = Theme.Bg, ForeColor = Theme.Text, AutoSize = true, AutoSizeMode = AutoSizeMode.GrowAndShrink, Padding = new Padding(Theme.Px(12)) })
            {
                var lay = new FlowLayoutPanel { FlowDirection = FlowDirection.TopDown, AutoSize = true, Dock = DockStyle.Fill };
                lay.Controls.Add(Theme.Lbl($"The project track (laps, kerbed laps, the points estimator): {cur}", Theme.Bold));
                var opts = new[] { "Calder Park (built in)", "FSAE-A 2026 course (The Bend)", "Theoretical course" }.Select(t => new RadioButton { Text = t, AutoSize = true }).ToList();
                opts[0].Checked = true; foreach (var o in opts) lay.Controls.Add(o);
                var row = Theme.Row(Theme.Btn("Use this track", (s, e) => { int i = opts.FindIndex(o => o.Checked) + 1; SetTrack(Catalogue.TrackOf(S, i)); f.Close(); }, true, 130), Theme.Btn("Import a CSV...", (s, e) => { f.Close(); ImportTrack(); }, false, 120), Theme.Btn("Cancel", (s, e) => f.Close(), false, 80));
                lay.Controls.Add(row); f.Controls.Add(lay); Theme.Apply(f); f.ShowDialog(this);
            }
        }
        public void SetTrack(Track t)
        {
            if (t == null) return; S.Sim.TrackCsv = t.ToCsv(); S.Sim.TrackName = t.Name; S.Lap = null; S.Dirty = true; S.MarkLoadedTrack();
            Messages.Add($"Project track: {t.Name} ({t.Length:F0} m)."); UpdateTitle();
        }
        public void ImportTrack()
        {
            using (var d = new OpenFileDialog { Filter = "Track CSV|*.csv|All files|*.*" })
            {
                if (d.ShowDialog(this) != DialogResult.OK) return;
                try { var csv = File.ReadAllText(d.FileName); var t = Track.FromCsv(csv, S.Sim.TrackWidth, 1.0, Path.GetFileNameWithoutExtension(d.FileName)); S.Sim.TrackCsv = csv; S.Sim.TrackName = t.Name; S.Lap = null; S.Dirty = true; S.MarkLoadedTrack(); Messages.Add($"Project track: {t.Name} ({t.Length:F0} m) from {Path.GetFileName(d.FileName)}."); }
                catch (Exception ex) { MessageBox.Show(this, "Could not read the track:\n" + ex.Message, "Import track", MessageBoxButtons.OK, MessageBoxIcon.Error); }
            }
        }

        // ------------------------------------------------------------------ project I/O
        bool ConfirmDiscard()
        {
            if (!S.Dirty || Smoke) return true;
            var r = MessageBox.Show(this, "Save changes to the current project?", AppInfo.Name, MessageBoxButtons.YesNoCancel, MessageBoxIcon.Question);
            if (r == DialogResult.Cancel) return false; if (r == DialogResult.Yes) return SaveProject(false); return true;
        }
        void OpenProject()
        {
            if (!ConfirmDiscard()) return;
            using (var d = new OpenFileDialog { Filter = "EastDynamics project|*.eastlap;*.json|All files|*.*" })
            {
                if (d.ShowDialog(this) != DialogResult.OK) return;
                try { S.Project = Project.FromJson(File.ReadAllText(d.FileName)); S.ProjectPath = d.FileName; S.MarkLoaded(); UpdateTitle(); Status("Opened " + d.FileName); Messages.Add("Opened " + d.FileName); }
                catch (Exception ex) { MessageBox.Show(this, "Could not open the project:\n" + ex.Message, "Open", MessageBoxButtons.OK, MessageBoxIcon.Error); }
            }
        }
        bool SaveProject(bool asNew)
        {
            string path = S.ProjectPath;
            if (asNew || path == null)
                using (var d = new SaveFileDialog { Filter = "EastDynamics project|*.eastlap", FileName = S.Project.Name + ".eastlap" }) { if (d.ShowDialog(this) != DialogResult.OK) return false; path = d.FileName; }
            try { File.WriteAllText(path, S.Project.ToJson()); S.ProjectPath = path; S.Dirty = false; UpdateTitle(); Status("Saved " + path); return true; }
            catch (Exception ex) { MessageBox.Show(this, "Could not save:\n" + ex.Message, "Save", MessageBoxButtons.OK, MessageBoxIcon.Error); return false; }
        }
        void ImportDaveLap(bool def)
        {
            using (var d = new OpenFileDialog { Filter = def ? "Vehicle definition|*.vehicledef.xml;*.xml" : "DaveLap3D vehicle|*.xml" })
            {
                if (d.ShowDialog(this) != DialogResult.OK) return;
                try
                {
                    var notes = new List<string>(); var xml = File.ReadAllText(d.FileName); bool wasBlank = S.NoVehicle;
                    if (def) DaveLap.ReadDefinitionXml(xml, S.Vehicle, notes); else DaveLap.ReadVehicleXml(xml, S.Vehicle);
                    if (wasBlank && !S.NoVehicle)
                    {   // the first vehicle of a blank project: name it after the file and start its parts library
                        var stem = Path.GetFileName(d.FileName); foreach (var ext in new[] { ".vehicledef.xml", ".xml" }) if (stem.EndsWith(ext, StringComparison.OrdinalIgnoreCase)) { stem = stem.Substring(0, stem.Length - ext.Length); break; }
                        if (string.IsNullOrWhiteSpace(S.Vehicle.Name)) S.Vehicle.Name = stem;
                        Parts.Ensure(S.Project); S.MarkLibrary();
                        if (!TyreFactoryHas()) notes.Add("No tyre model yet: load a .tir file on the Tyres page (Adjust > Tyres) before running.");
                    }
                    S.MarkVehicleChanged(); Status("Imported " + Path.GetFileName(d.FileName));
                    if (notes.Count > 0) MessageBox.Show(this, string.Join("\n", notes.Take(30)), "Import notes", MessageBoxButtons.OK, MessageBoxIcon.Information);
                }
                catch (Exception ex) { MessageBox.Show(this, "Import failed:\n" + ex.Message, "Import", MessageBoxButtons.OK, MessageBoxIcon.Error); }
            }
        }
        void ImportSheet()
        {
            using (var d = new OpenFileDialog { Filter = "Kinematics sheet|*.xlsx", Multiselect = true })
            {
                if (d.ShowDialog(this) != DialogResult.OK) return;
                var notes = new List<string>();
                foreach (var f in d.FileNames)
                {
                    try
                    {
                        string axle = Path.GetFileName(f).ToLowerInvariant().Contains("rear") ? "rear" : Path.GetFileName(f).ToLowerInvariant().Contains("front") ? "front" : null;
                        if (axle == null) axle = MessageBox.Show(this, $"Is {Path.GetFileName(f)} the FRONT axle? (No = rear)", "Axle", MessageBoxButtons.YesNo) == DialogResult.Yes ? "front" : "rear";
                        var g = GeometrySheet.Read(f); notes.AddRange(GeometrySheet.ApplyToAxle(S.Vehicle, axle, g, true));
                    }
                    catch (Exception ex) { notes.Add($"{Path.GetFileName(f)}: {ex.Message}"); }
                }
                S.MarkVehicleChanged(); MessageBox.Show(this, string.Join("\n", notes), "Kinematics sheet import", MessageBoxButtons.OK, MessageBoxIcon.Information);
            }
        }
        bool TyreFactoryHas() => EastLap.Tyres.TyreFactory.HasModel(S.Vehicle.Tyres, true);
        Func<string> WriteXml(bool def) => () => def ? DaveLap.WriteDefinitionXml(S.Vehicle) : DaveLap.WriteVehicleXml(S.Vehicle);
        void Export(string filter, Func<string> content)
        {
            using (var d = new SaveFileDialog { Filter = filter, FileName = S.Vehicle.Name })
                if (d.ShowDialog(this) == DialogResult.OK) { try { File.WriteAllText(d.FileName, content()); Status("Exported " + d.FileName); } catch (Exception ex) { MessageBox.Show(this, ex.Message, "Export", MessageBoxButtons.OK, MessageBoxIcon.Error); } }
        }
    }

    static class Program
    {
        [System.Runtime.InteropServices.DllImport("user32.dll")] static extern bool SetProcessDPIAware();
        [STAThread]
        static void Main(string[] args)
        {
            try { if (Environment.OSVersion.Platform == PlatformID.Win32NT) SetProcessDPIAware(); } catch { }
            if (Theme.ReadSetting("engine", "native") == "managed") EastLap.Native.NativeCore.Enabled = false;
            Application.EnableVisualStyles(); Application.SetCompatibleTextRenderingDefault(false);
            Application.ThreadException += (s, e) => MessageBox.Show(e.Exception.Message + "\n\n" + e.Exception.StackTrace, AppInfo.Name, MessageBoxButtons.OK, MessageBoxIcon.Error);
            System.Globalization.CultureInfo.DefaultThreadCurrentCulture = System.Globalization.CultureInfo.InvariantCulture;
            System.Threading.Thread.CurrentThread.CurrentCulture = System.Globalization.CultureInfo.InvariantCulture;
#if TEAM
            EastLap.Team.TeamEdition.Setup();   // team (dev) build: its car, tracks and data (private folder, not in the repository)
#endif
            var f = new MainForm();
            var file = args.FirstOrDefault(a => !a.StartsWith("--"));
            if (file != null && File.Exists(file)) { try { f.S.Project = Project.FromJson(File.ReadAllText(file)); f.S.ProjectPath = file; f.S.MarkLoaded(); }
                catch (Exception ex) { var msg = $"Could not open {Path.GetFileName(file)}: {ex.Message}"; f.Shown += (s, e) => { f.Messages.Add(msg, MessageWindow.Kind.Error); if (!f.Smoke) MessageBox.Show(f, msg, AppInfo.Name, MessageBoxButtons.OK, MessageBoxIcon.Error); }; } }
            foreach (var a in args.Where(q => q.StartsWith("--")))
            {
                if (a.StartsWith("--page=")) { var k = a.Substring(7); f.Shown += (s, e) => f.Go(k); }
                if (a.StartsWith("--run=")) { var k = a.Substring(6); f.Shown += (s, e) => f.BeginInvoke((Action)(() => f.RunDefault(k))); }  // runs an analysis with its remembered (or default) inputs
                if (a.StartsWith("--dialog=")) { var k = a.Substring(9); f.Shown += (s, e) => f.BeginInvoke((Action)(() => AnalysisDialog.Open(f, k))); } // opens an analysis dialog
                if (a == "--about") f.Shown += (s, e) => f.BeginInvoke((Action)(() => Dialogs.About(f)));
                if (a == "--runsetup") f.Shown += (s, e) => f.BeginInvoke((Action)(() => RunSetupDialog.Show(f)));
                if (a == "--smoke") // opens every document once, prints failures, exits (headless check)
                {
                    f.Smoke = true;
                    f.Shown += (s, e) => f.BeginInvoke((Action)(() =>
                    {
                        int bad = 0;
                        foreach (var k in f.PageKeys) { try { f.Go(k); Application.DoEvents(); Console.WriteLine("ok   " + k); } catch (Exception ex) { bad++; Console.WriteLine($"FAIL {k}: {ex.Message}"); } }
                        // close every document that can be closed, then change the project: closed pages must not react
                        try
                        {
                            foreach (var d in f.docs.All.Where(q => !q.Pinned).ToList()) f.docs.Close(d);
                            Application.DoEvents(); f.S.MarkLoaded(); f.S.MarkVehicleChanged(); f.S.MarkLibrary(); f.S.MarkLoadedTrack(); f.S.MarkRuns(); Application.DoEvents();
                            Console.WriteLine("ok   closed documents ignore project changes");
                        }
                        catch (Exception ex) { bad++; Console.WriteLine($"FAIL closed documents: {ex.GetType().Name}: {ex.Message}"); }
                        // reopen them all: the document tabs must overflow into the list button, not off the edge
                        try { foreach (var k in f.PageKeys) f.Go(k); f.Width = Theme.Px(900); Application.DoEvents(); f.docs.Invalidate(true); f.docs.Update(); Console.WriteLine("ok   document tabs with " + f.docs.All.Count() + " open"); }
                        catch (Exception ex) { bad++; Console.WriteLine($"FAIL reopen: {ex.Message}"); }
                        Console.WriteLine(bad == 0 ? "SMOKE PASS" : $"SMOKE {bad} FAILED"); f.S.Dirty = false;
                        // dispose the window first: on Mono, finalizers at exit can otherwise lay out a tool strip whose icons were already finalized
                        try { f.Dispose(); } catch { } Environment.Exit(bad);
                    }));
                }
            }
            Application.Run(f);
        }
    }
}
