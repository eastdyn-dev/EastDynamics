// EastDynamics - Run Control (View > Run Control, Ctrl+2): one screen to set up and run an analysis, laid out as CarSim's
// home screen. Left: the vehicle's datasets as blue links (the assembly, every subsystem with its version, the track and
// the environment) and the procedure (the analysis, its solver and a summary of its inputs). Middle: the output name and
// Run Math Model. Right: the results - the latest run's key results, View results and Export, the recent runs as links,
// and the vehicle version's notes.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Linq;
using System.Windows.Forms;
using EastLap.Analysis;
using EastLap.Chrono;
using EastLap.Model;

namespace EastLap.UI
{
    public sealed class RunControlPage : UserControl, IPage
    {
        public string Title => "Run Control";
        readonly MainForm F; AppState S => F.S;
        readonly ComboBox analysis, engine; readonly TextBox output = new TextBox();
        readonly Label inputs = new Label { AutoSize = true, UseMnemonic = false }, status = new Label { AutoSize = true, UseMnemonic = false }, engines = new Label { AutoSize = true, UseMnemonic = false };
        readonly Label bandTitle = new Label { AutoSize = true, UseMnemonic = false }, bandSub = new Label { AutoSize = true, UseMnemonic = false };
        readonly TableLayoutPanel datasets = new TableLayoutPanel { ColumnCount = 3, AutoSize = true, Dock = DockStyle.Top };
        readonly FlowLayoutPanel recent = new FlowLayoutPanel { FlowDirection = FlowDirection.TopDown, AutoSize = true, Dock = DockStyle.Top, WrapContents = false };
        readonly PropTable keys = new PropTable { Dock = DockStyle.Fill };
        readonly TextBox notes = new TextBox { Multiline = true, ReadOnly = true, ScrollBars = ScrollBars.Vertical, Dock = DockStyle.Fill };
        readonly CheckBox openPost = new CheckBox { Text = "Show the results when the run finishes", Checked = true, AutoSize = true };
        readonly Button runBtn;
        readonly List<AnalysisDef> defs = Catalogue.All.ToList();
        readonly Timer later = new Timer { Interval = 300 };
        bool loading, pending;

        public RunControlPage(MainForm f)
        {
            F = f; BackColor = Theme.Bg; Dock = DockStyle.Fill; Font = Theme.UiFont;
            // ---------------------------------------------------------------- the dataset band (library and dataset, as CarSim's title row)
            var band = new Panel { Dock = DockStyle.Top, Height = Theme.Px(46) };
            band.Paint += (s, e) =>
            {
                using (var b = new LinearGradientBrush(new Rectangle(0, -1, band.Width, band.Height + 2), Color.FromArgb(252, 252, 252), Color.FromArgb(224, 230, 238), LinearGradientMode.Vertical)) e.Graphics.FillRectangle(b, band.ClientRectangle);
                using (var p = new Pen(Theme.Border)) e.Graphics.DrawLine(p, 0, band.Height - 1, band.Width, band.Height - 1);
                e.Graphics.DrawImage(Icons.Get("runcontrol", Theme.Px(32)), Theme.Px(8), (band.Height - Theme.Px(32)) / 2);
            };
            bandTitle.Font = Theme.Face(11f, FontStyle.Bold); bandTitle.ForeColor = Color.FromArgb(16, 40, 80); bandTitle.BackColor = Color.Transparent; bandTitle.Location = new Point(Theme.Px(48), Theme.Px(5));
            bandSub.ForeColor = Theme.Muted; bandSub.BackColor = Color.Transparent; bandSub.Location = new Point(Theme.Px(49), Theme.Px(26));
            band.Controls.Add(bandTitle); band.Controls.Add(bandSub);

            // ---------------------------------------------------------------- left: datasets and procedure
            datasets.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, Theme.Px(22))); datasets.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, Theme.Px(130))); datasets.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            var gData = Group("Vehicle configuration and data", datasets);
            analysis = Theme.Combo(defs.Select(d => $"{d.Category}: {d.Title}"), 0, 300); engine = Theme.Combo(new string[0], 0, 300);
            var proc = new TableLayoutPanel { ColumnCount = 2, AutoSize = true, Dock = DockStyle.Top };
            proc.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, Theme.Px(80))); proc.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            void PRow(string label, Control c) { proc.Controls.Add(new Label { Text = label, AutoSize = true, Margin = new Padding(0, Theme.Px(6), Theme.Px(4), 0) }); c.Margin = new Padding(0, Theme.Px(2), 0, Theme.Px(2)); proc.Controls.Add(c); }
            PRow("Procedure", analysis); PRow("Solver", engine);
            inputs.MaximumSize = new Size(Theme.Px(320), 0); inputs.ForeColor = Theme.Text; PRow("Inputs", inputs);
            var links = new FlowLayoutPanel { AutoSize = true, WrapContents = true, Margin = new Padding(0) };
            links.Controls.Add(Theme.LinkTo("Set up the inputs...", SetUp, "Change this procedure's inputs (kept for this session)."));
            links.Controls.Add(Theme.LinkTo("Open the analysis dialog...", () => { var d = Current(); if (d != null) AnalysisDialog.Open(F, d.Key); Refresh2(); }, "The Simulate menu's dialog: OK / Apply run it."));
            proc.Controls.Add(new Label { AutoSize = true }); proc.Controls.Add(links);
            var gProc = Group("Test specifications (procedure)", proc);

            // ---------------------------------------------------------------- middle: run
            var run = new TableLayoutPanel { ColumnCount = 1, AutoSize = true, Dock = DockStyle.Top };
            run.Controls.Add(new Label { Text = "Output prefix (the result's name)", AutoSize = true, Margin = new Padding(0, Theme.Px(4), 0, Theme.Px(2)) });
            output.Width = Theme.Px(240); output.BorderStyle = BorderStyle.Fixed3D; output.Margin = new Padding(0, 0, 0, Theme.Px(8)); run.Controls.Add(output);
            runBtn = new Button { Text = "  Run Math Model", Image = Icons.Get("runbig", Theme.Px(32)), TextImageRelation = TextImageRelation.ImageBeforeText, ImageAlign = ContentAlignment.MiddleLeft, Font = Theme.Face(10f, FontStyle.Bold), Width = Theme.Px(240), Height = Theme.Px(54), Margin = new Padding(0, 0, 0, Theme.Px(6)) };
            Theme.NativeButton(runBtn); runBtn.Font = Theme.Face(10f, FontStyle.Bold); runBtn.Click += (s, e) => RunNow();
            new ToolTip().SetToolTip(runBtn, "Run the procedure on the selected solver with these inputs (Simulate > Repeat last: Ctrl+R).");
            run.Controls.Add(runBtn); run.Controls.Add(openPost);
            var rl = new FlowLayoutPanel { AutoSize = true, Margin = new Padding(0, Theme.Px(6), 0, 0) };
            rl.Controls.Add(Theme.LinkTo("Repeat the last run", () => { if (F.LastAnalysisKey == null) F.Status("Nothing to repeat yet."); else F.RunDefault(F.LastAnalysisKey); }));
            rl.Controls.Add(Theme.LinkTo("Message window", () => { F.Messages.Visible = true; }));
            run.Controls.Add(rl);
            status.MaximumSize = new Size(Theme.Px(250), 0); status.Margin = new Padding(0, Theme.Px(10), 0, 0); run.Controls.Add(status);
            engines.MaximumSize = new Size(Theme.Px(250), 0); engines.ForeColor = Theme.Muted; engines.Margin = new Padding(0, Theme.Px(10), 0, 0); run.Controls.Add(engines);
            var gRun = Group("Run control", run);

            // ---------------------------------------------------------------- right: results and notes
            var res = new TableLayoutPanel { ColumnCount = 1, Dock = DockStyle.Fill, RowCount = 3 };
            res.RowStyles.Add(new RowStyle(SizeType.AutoSize)); res.RowStyles.Add(new RowStyle(SizeType.Percent, 100)); res.RowStyles.Add(new RowStyle(SizeType.AutoSize));
            var rb = new FlowLayoutPanel { AutoSize = true, Margin = new Padding(0, 0, 0, Theme.Px(6)) };
            Button Big(string text, string icon, Action a) { var b = new Button { Text = " " + text, Image = Icons.Get(icon, Theme.Px(24)), TextImageRelation = TextImageRelation.ImageBeforeText, Width = Theme.Px(132), Height = Theme.Px(38), Margin = new Padding(0, 0, Theme.Px(6), 0) }; Theme.NativeButton(b); b.Click += (s, e) => a(); return b; }
            rb.Controls.Add(Big("Animate", "animate", ViewLatest)); rb.Controls.Add(Big("Plot", "plot", ViewLatest));
            new ToolTip().SetToolTip(rb.Controls[0], "The latest result in the postprocessor: the animation beside its standard plots (F8)."); new ToolTip().SetToolTip(rb.Controls[1], "The latest result in the postprocessor: its standard plot pages, overlays and the custom plot (F8).");
            res.Controls.Add(rb);
            keys.MinimumSize = new Size(Theme.Px(200), Theme.Px(150)); res.Controls.Add(keys);
            var rlist = new Panel { Dock = DockStyle.Top, AutoSize = true }; rlist.Controls.Add(recent);
            res.Controls.Add(new Panel { Height = 1, Dock = DockStyle.Top });
            var gRes = Group("Results (post processing)", res);
            var gRecent = Group("Recent runs", rlist);
            var gNotes = Group("Notes (vehicle version)", notes);
            notes.Height = Theme.Px(80); notes.BackColor = Theme.Surface; notes.BorderStyle = BorderStyle.Fixed3D;

            // ---------------------------------------------------------------- the three regions
            var grid = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = 3, RowCount = 1, Padding = new Padding(Theme.Px(6)), BackColor = Theme.Bg };
            grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 40)); grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 24)); grid.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 36));
            grid.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            TableLayoutPanel Col(params (Control c, SizeType t, float v)[] cs)
            {
                var c = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = 1, RowCount = cs.Length, Margin = new Padding(Theme.Px(3)) };
                foreach (var (ctl, t, v) in cs) { c.RowStyles.Add(new RowStyle(t, v)); ctl.Dock = DockStyle.Fill; c.Controls.Add(ctl); }
                return c;
            }
            grid.Controls.Add(Col((gData, SizeType.Percent, 57), (gProc, SizeType.Percent, 43)), 0, 0);
            grid.Controls.Add(Col((gRun, SizeType.Percent, 100)), 1, 0);
            grid.Controls.Add(Col((gRes, SizeType.Percent, 50), (gRecent, SizeType.Percent, 28), (gNotes, SizeType.Percent, 22)), 2, 0);
            Controls.Add(grid); Controls.Add(band);

            analysis.SelectedIndexChanged += (s, e) => { if (loading) return; Theme.WriteSetting("runcontrol", Current()?.Key ?? ""); FillEngines(); Refresh2(); };
            engine.SelectedIndexChanged += (s, e) => { if (loading) return; var d = Current(); if (d != null) AnalysisDialog.SetEngine(d, engine.SelectedItem as string); UpdateStatus(); };
            later.Tick += (s, e) => { later.Stop(); if (Visible) Refresh2(); };
            S.VehicleChanged += Later; S.LibraryChanged += Later; S.ProjectLoaded += Later; S.TrackChanged += Later; S.RunsChanged += Later;
            F.AnalysisDone += r => { if (pending && !openPost.Checked) F.Go("run"); pending = false; Later(); };
            F.Messages.Added += (t, k) => { status.Text = "Last message: " + t; status.ForeColor = k == MessageWindow.Kind.Error ? Theme.Bad : k == MessageWindow.Kind.Warn ? Theme.Warn : k == MessageWindow.Kind.Done ? Theme.Good : Theme.Text; };
            var startKey = Theme.ReadSetting("runcontrol", "fv.lap"); int si = defs.FindIndex(d => d.Key == startKey); loading = true; analysis.SelectedIndex = Math.Max(0, si); loading = false; FillEngines();
            Theme.Apply(this);
            output.BackColor = Theme.EditBg; runBtn.Font = Theme.Face(10f, FontStyle.Bold);
        }
        static GroupBox Group(string caption, Control content)
        {
            var g = Theme.Group(caption); g.Margin = new Padding(Theme.Px(3));
            var host = new Panel { Dock = DockStyle.Fill, AutoScroll = true, BackColor = Color.Transparent, ForeColor = Theme.Text }; content.Dock = content.Dock == DockStyle.Fill ? DockStyle.Fill : DockStyle.Top; host.Controls.Add(content);
            g.Controls.Add(host); return g;
        }
        void Later() { later.Stop(); later.Start(); }
        AnalysisDef Current() => analysis.SelectedIndex >= 0 && analysis.SelectedIndex < defs.Count ? defs[analysis.SelectedIndex] : null;

        void FillEngines()
        {
            var d = Current(); if (d == null) return; loading = true;
            engine.Items.Clear(); foreach (var e in d.Engines) engine.Items.Add(e);
            var cur = AnalysisDialog.EngineFor(d); engine.SelectedIndex = Math.Max(0, Array.IndexOf(d.Engines, cur)); loading = false;
        }

        public void OnShown() => Refresh2();

        void Refresh2()
        {
            var p = S.Project; var d = Current();
            var vv = Parts.CurrentVehicleVersion(p); bool vd = Parts.VehicleDirty(p);
            bandTitle.Text = S.NoVehicle ? $"No vehicle loaded   -   {d?.Title ?? ""}" : $"{vv?.Name ?? S.Vehicle.Name}{(vv != null ? " v" + vv.Version : "")}{(vd ? " *" : "")}   -   {d?.Title ?? ""}";
            bandSub.Text = $"Run Control   ·   {(S.ProjectPath == null ? S.Project.Name + " (project not saved)" : System.IO.Path.GetFileName(S.ProjectPath))}   ·   {d?.Menu}{(d?.Sub != null ? " > " + d.Sub : "")}";
            // the datasets: category on the left, the blue link on the right
            List<PartIssue> issues; try { issues = Parts.Check(p); } catch { issues = new List<PartIssue>(); }
            datasets.SuspendLayout(); foreach (Control c in datasets.Controls.Cast<Control>().ToList()) { datasets.Controls.Remove(c); c.Dispose(); } datasets.RowStyles.Clear();
            void DRow(string icon, string cat, string link, Action click, Color? col = null, string tip = null)
            {
                var pic = new PictureBox { Image = Icons.Get(icon), SizeMode = PictureBoxSizeMode.CenterImage, Width = Theme.Px(18), Height = Theme.Px(20), Margin = new Padding(0, Theme.Px(1), Theme.Px(2), 0) };
                var l = new Label { Text = cat, AutoSize = true, Margin = new Padding(0, Theme.Px(4), 0, Theme.Px(2)), ForeColor = Theme.Text, UseMnemonic = false };
                var a = Theme.LinkTo(link, click, tip); a.Margin = new Padding(0, Theme.Px(4), 0, Theme.Px(2)); if (col.HasValue) a.LinkColor = col.Value;
                datasets.Controls.Add(pic); datasets.Controls.Add(l); datasets.Controls.Add(a);
            }
            if (S.NoVehicle) DRow("vehicle", "Vehicle assembly", "None loaded: open a car file...", () => F.OpenProjectFile(), Theme.Bad, VehicleState.NoVehicle);
            else DRow("vehicle", "Vehicle assembly", $"{vv?.Name ?? S.Vehicle.Name}{(vv == null ? "  (not saved)" : "  v" + vv.Version)}{(vd ? "  *" : "")}", () => F.Go("summary"), null, "The vehicle summary. Save the vehicle with Edit > Save vehicle (Ctrl+Shift+S).");
            foreach (var k in Parts.All)
            {
                var r = Parts.Ref(p, k); bool dirty = Parts.Dirty(p, k); bool err = issues.Any(i => i.Kind == k && i.Error); var kk = k;
                string text = k == PartKind.Track ? (S.Sim.TrackName ?? r?.Name ?? "Track") + (r != null ? "  v" + r.Version : "") : (r == null ? "(not saved)" : $"{r.Name}  v{r.Version}");
                DRow(Icons.ForPart(k), Parts.Label(k), text + (dirty ? "  *" : ""), () => F.OpenPart(kk), err ? Theme.Bad : (Color?)null, Parts.Describe(k) + (err ? "\nThis subsystem fails a check: " + issues.First(i => i.Kind == k && i.Error).Message : ""));
            }
            DRow("environment", "Environment", "Conditions and solver settings", () => F.Go("conditions"), null, "Air, road, wind and the simulation settings.");
            datasets.ResumeLayout();
            // the procedure's inputs
            inputs.Text = d == null ? "" : AnalysisDialog.Summary(F, d);
            if (string.IsNullOrWhiteSpace(output.Text) || output.Tag as string != d?.Key || output.Text.StartsWith(Catalogue.Slug(S.Vehicle.Name) + "_")) { if (d != null) { output.Text = AnalysisDialog.NextName(F, d, false); output.Tag = d.Key; } }
            // the latest result and the recent runs
            var runs = S.Store.Runs.OrderByDescending(r => r.Created).ToList();
            var last = runs.FirstOrDefault(); var it = new List<PropTable.Item>();
            if (last != null)
            {
                var ad = Catalogue.Find(last.Kind);
                it.Add(new PropTable.Item { Key = "Latest run", Category = true });
                it.Add(new PropTable.Item { Key = "Name", Value = last.Name }); it.Add(new PropTable.Item { Key = "Analysis", Value = ad?.Title ?? last.Kind }); it.Add(new PropTable.Item { Key = "Solver", Value = last.Tags ?? "" }); it.Add(new PropTable.Item { Key = "Created", Value = last.Created });
                try
                {
                    var r = S.Store.Load(last.Id);
                    if (r != null) { it.Add(new PropTable.Item { Key = "Key results", Category = true }); foreach (var kv in Catalogue.ShownMetrics(AnalysisTags.Kind(r), r.Scalars).Take(10)) { var (label, unit, fmt) = Catalogue.MetricInfo(kv.Key); it.Add(new PropTable.Item { Key = label, Value = kv.Value.ToString(fmt) + (unit != "" ? " " + unit : "") }); } }
                }
                catch { }
            }
            else it.Add(new PropTable.Item { Key = "No runs yet: press Run Math Model", Category = true });
            keys.Set("Key results", it);
            recent.SuspendLayout(); foreach (Control c in recent.Controls.Cast<Control>().ToList()) { recent.Controls.Remove(c); c.Dispose(); }
            foreach (var m in runs.Take(8))
            {
                var id = m.Id; var row = new FlowLayoutPanel { AutoSize = true, WrapContents = false, Margin = new Padding(0) };
                row.Controls.Add(new PictureBox { Image = Icons.Get(Catalogue.Find(m.Kind)?.Rig == true ? "rig" : "result"), SizeMode = PictureBoxSizeMode.AutoSize, Margin = new Padding(0, Theme.Px(3), Theme.Px(3), 0) });
                row.Controls.Add(Theme.LinkTo(m.Name, () => { F.Go("post"); F.OpenResult(id); }, $"{Catalogue.Find(m.Kind)?.Title ?? m.Kind} · {m.Tags} · {m.Created}"));
                row.Controls.Add(new Label { Text = When(m.Created) + (string.IsNullOrEmpty(m.Tags) ? "" : "  " + m.Tags), AutoSize = true, ForeColor = Theme.Muted, Margin = new Padding(0, Theme.Px(3), 0, 0) });
                recent.Controls.Add(row);
            }
            if (runs.Count == 0) recent.Controls.Add(new Label { Text = "No runs yet.", AutoSize = true, ForeColor = Theme.Muted });
            recent.ResumeLayout();
            notes.Text = vv == null ? "Save the vehicle (Edit > Save vehicle) to keep notes with its version." : string.IsNullOrEmpty(vv.Notes) ? "(no notes for " + vv.Label + ")" : vv.Notes;
            UpdateStatus();
            Theme.Apply(datasets); Theme.Apply(recent); output.BackColor = Theme.EditBg;
        }
        static string When(string created)
        {
            if (!DateTime.TryParse(created, System.Globalization.CultureInfo.InvariantCulture, System.Globalization.DateTimeStyles.None, out var t)) return created ?? "";
            return t.Date == DateTime.Today ? t.ToString("HH:mm") : t.ToString("d MMM", System.Globalization.CultureInfo.InvariantCulture);
        }
        void UpdateStatus()
        {
            engines.Text = $"15-DOF engine: {(EastLap.Native.NativeCore.Active ? "C++ native core" : "C# managed engine")}\nMultibody engine: {(ChronoEngine.Available ? "Project Chrono, ready" : "not found")}";
            var eng = engine.SelectedItem as string ?? ""; bool mb = eng == Catalogue.Mb || eng == Catalogue.MbRig;
            runBtn.Enabled = !(mb && !ChronoEngine.Available);
            if (mb && !ChronoEngine.Available) { status.Text = "The multibody engine is not available here: choose another solver."; status.ForeColor = Theme.Warn; }
        }

        void SetUp() { var d = Current(); if (d == null) return; if (AnalysisDialog.Open(F, d.Key, true) == DialogResult.OK) { FillEngines(); Refresh2(); } }
        void RunNow()
        {
            var d = Current(); if (d == null) return;
            if (F.Busy) { MessageBox.Show(F, "Another analysis is running. Wait for it to finish or press Stop.", Title, MessageBoxButtons.OK, MessageBoxIcon.Information); return; }
            var eng = engine.SelectedItem as string ?? AnalysisDialog.EngineFor(d); AnalysisDialog.SetEngine(d, eng);
            string auto = AnalysisDialog.NextName(F, d, false), name = string.IsNullOrWhiteSpace(output.Text) ? auto : output.Text.Trim();
            if (name == auto) AnalysisDialog.NextName(F, d, true);
            pending = true; F.RunAnalysis(d, AnalysisDialog.InputsFor(F, d), eng, name);
            output.Text = AnalysisDialog.NextName(F, d, false); output.Tag = d.Key;
        }
        void ViewLatest()
        {
            var last = S.Store.Runs.OrderByDescending(r => r.Created).FirstOrDefault();
            F.Go("post"); if (last != null) F.OpenResult(last.Id);
        }
    }
}
