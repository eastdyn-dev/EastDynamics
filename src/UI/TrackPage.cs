// EastDynamics - the Track tab: the project's track (the Track subsystem) with its configuration on the left (the track and
// its source, width, closed / open, pre-processing filters, sectors, the racing line and the ambient conditions), the track
// in plan or 3-D in the middle and its traces against distance on the right. "Edit in track builder" opens the course
// builder (path elements, cone features, FSAE rules check).
using System;
using System.Collections.Generic;
using System.ComponentModel;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Windows.Forms;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.IO;
using EastLap.Model;

namespace EastLap.UI
{
    public sealed class TrackPage : UserControl, IPage
    {
        public string Title => "Track";
        readonly MainForm F; AppState S => F.S; SimSettings Sim => S.Sim; Conditions C => Sim.Cond ?? (Sim.Cond = new Conditions());
        readonly TrackView view = new TrackView { Dock = DockStyle.Fill };
        readonly TraceStack traces = new TraceStack { Dock = DockStyle.Fill };
        readonly Timer debounce = new Timer { Interval = 300 };
        Track track; LapResult line; bool filling;
        NumericUpDown width, ds, smooth, clear, margin, corridor; ComboBox closedBox, lineBox; CheckBox fromCar, condOn; TextBox sectors;
        Label info, lineInfo, marginInfo, sectorInfo, filterInfo; PropertyGrid ambient;
        ToolStripButton flat, threeD;

        public TrackPage(MainForm f)
        {
            F = f; Dock = DockStyle.Fill; BackColor = Theme.Bg;
            debounce.Tick += (s, e) => { debounce.Stop(); if (!IsDisposed) Reload(false); }; Disposed += (s, e) => debounce.Dispose();
            var left = BuildLeft();
            // the view with its tool bar
            var vt = Theme.ToolBar();
            flat = new ToolStripButton("Flat") { Checked = true, ToolTipText = "Plan view" }; threeD = new ToolStripButton("3D") { ToolTipText = "Perspective view (orbit with the mouse)" };
            flat.Click += (s, e) => { flat.Checked = true; threeD.Checked = false; view.SetThreeD(false); };
            threeD.Click += (s, e) => { flat.Checked = false; threeD.Checked = true; view.SetThreeD(true); };
            vt.Items.Add(flat); vt.Items.Add(threeD); vt.Items.Add(new ToolStripSeparator());
            ToolStripButton Toggle(string text, string tipText, bool on, Action<bool> set) { var b = new ToolStripButton(text) { CheckOnClick = true, Checked = on, ToolTipText = tipText }; b.CheckedChanged += (s, e) => { set(b.Checked); view.Invalidate(); }; vt.Items.Add(b); return b; }
            Toggle("Sectors", "Sector splits and colours", true, v => view.ShowSectors = v);
            Toggle("Wind", "Wind speed and direction", true, v => view.ShowWind = v);
            Toggle("Cones", "Cones (struck by the racing line in red)", true, v => view.ShowCones = v);
            Toggle("Raw points", "The points of the file before resampling and smoothing", false, v => view.ShowRaw = v);
            Toggle("Centre line", "The processed centre line", true, v => view.ShowCentre = v);
            Toggle("Racing line", "The computed racing line, coloured by speed", true, v => view.ShowLine = v);
            vt.Items.Add(new ToolStripSeparator());
            vt.Items.Add(Theme.Tool("fit", "Fit the track in the view", () => { view.Fit(); }));
            vt.Items.Add(Theme.Tool("image", "Save the view as a picture", SaveImage));
            var viewHost = new Panel { Dock = DockStyle.Fill }; viewHost.Controls.Add(view); viewHost.Controls.Add(vt);
            // traces with their channel menu
            var tt = Theme.ToolBar(); var pick = new ToolStripDropDownButton("Traces") { Image = Icons.Get("plot"), ToolTipText = "Choose the traces" };
            pick.DropDownOpening += (s, e) =>
            {
                pick.DropDownItems.Clear();
                foreach (var q in traces.Traces) { var qq = q; var it = new ToolStripMenuItem(q.Name + (q.Unit != "" ? $" [{q.Unit}]" : "")) { Checked = q.Visible, CheckOnClick = true }; it.CheckedChanged += (a, b) => { qq.Visible = it.Checked; traces.Invalidate(); }; pick.DropDownItems.Add(it); }
            };
            pick.DropDown.Font = Theme.UiFont; tt.Items.Add(pick); tt.Items.Add(Theme.Tool("fit", "Show the whole lap (or double-click the traces)", () => traces.ResetZoom(), "Whole lap", true));
            var trHost = new Panel { Dock = DockStyle.Fill, BackColor = Theme.ChartBg }; trHost.Controls.Add(traces); trHost.Controls.Add(tt);
            view.HoverS += s => { traces.CursorS = s; traces.Invalidate(); };
            traces.HoverS += s => { view.CursorS = s; view.Invalidate(); };
            var right = Theme.Split(Orientation.Vertical, 640, viewHost, trHost, false);
            Controls.Add(Theme.Split(Orientation.Vertical, 330, left, right, true));
            S.Listen(this, AppState.On.Track | AppState.On.Project, () => { line = null; Fill(); Reload(true); });
            S.Listen(this, AppState.On.Vehicle, MarginInfo);
        }

        // ------------------------------------------------------------------ the configuration panel
        Control BuildLeft()
        {
            var host = new Panel { Dock = DockStyle.Fill, AutoScroll = true, BackColor = Theme.Panel };
            var stack = new TableLayoutPanel { Dock = DockStyle.Top, AutoSize = true, AutoSizeMode = AutoSizeMode.GrowAndShrink, ColumnCount = 1, Padding = new Padding(Theme.Px(6), Theme.Px(4), Theme.Px(10), Theme.Px(10)), BackColor = Theme.Panel };
            stack.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100));
            void Add(Control c) { c.Dock = DockStyle.Top; c.Margin = new Padding(0); stack.Controls.Add(c); }
            var cap = new CaptionBar("Track Configuration", "flag") { Dock = DockStyle.Top }; cap.Action("Guide", () => MessageBox.Show(this, Guide, "Track", MessageBoxButtons.OK, MessageBoxIcon.Information));
            Add(cap);

            // track source
            var newBtn = Theme.DropButton(Theme.Btn("New track", null, false, 145)); var editBtn = Theme.Btn("Edit in track builder...", (s, e) => EditInBuilder(), true, 145);
            newBtn.Click += (s, e) =>
            {
                var m = new ContextMenuStrip { Font = Theme.UiFont };
                m.Items.Add("FSAE-A 2026 course (The Bend), built from cone features", null, (a, b) => UseDesign(TrackBuilder.Bend2026()));
                m.Items.Add("Theoretical course (path elements and features)", null, (a, b) => UseDesign(TrackBuilder.Blank()));
                m.Items.Add("Calder Park (built-in driven line)", null, (a, b) => F.SetTrack(Catalogue.TrackOf(S, 1)));
                foreach (var (tn, csv) in Edition.Tracks) { var nn = tn; var cc = csv; m.Items.Add(nn, null, (a, b) => { var t = Track.FromCsv(cc, S.Sim, nn); t.Name = nn; F.SetTrack(t); }); }
                m.Items.Add(new ToolStripSeparator());
                m.Items.Add("New course in the track builder...", null, (a, b) => OpenBuilder(TrackBuilder.Blank(), true));
                m.Items.Add("Import a CSV (x, y [, z, width, left, right])...", null, (a, b) => F.ImportTrack());
                m.Show(newBtn, 0, newBtn.Height);
            };
            var row1 = Theme.Row(newBtn, editBtn); row1.WrapContents = false;
            var row2 = Theme.Row(Theme.LinkTo("Import CSV...", () => F.ImportTrack(), "Read a track file: x, y [, z, width, left, right] columns."), Theme.LinkTo("Export CSV...", ExportCsv, "Write the processed track (with cone boundaries and cones)."), Theme.LinkTo("Part versions", () => { F.Go("library"); F.PageOf<LibraryPage>()?.ShowKind(PartKind.Track); }));
            info = new Label { AutoSize = true, ForeColor = Theme.Muted, Margin = new Padding(Theme.Px(4), Theme.Px(2), 0, Theme.Px(6)), MaximumSize = new Size(Theme.Px(300), 0), UseMnemonic = false };
            Add(Section("Track", true, row1, row2, info));

            // geometry
            width = Theme.Num(Sim.TrackWidth, 1, 60, 2, 0.5, 80); closedBox = Theme.Combo(new[] { "Auto (ends within 15 m)", "Closed circuit", "Open (point to point)" }, 0, 160);
            width.ValueChanged += (s, e) => { if (filling) return; Sim.TrackWidth = (double)width.Value; Changed(); };
            closedBox.SelectedIndexChanged += (s, e) => { if (filling) return; Sim.TrackClosed = closedBox.SelectedIndex; Changed(); };
            Add(Section("Geometry", true, Fields(("Track width", width, "m", "Width of the course where the file has no width or cone boundaries (the corridor the line may use)."), ("Circuit", closedBox, "", "Closed: the lap ends where it starts. Open: a point-to-point run."))));

            // pre-processing filters
            ds = Theme.Num(Sim.TrackDs, 0.25, 10, 2, 0.25, 80); smooth = Theme.Num(Sim.TrackSmoothing, 0, 50, 0, 1, 80);
            ds.ValueChanged += (s, e) => { if (filling) return; Sim.TrackDs = (double)ds.Value; Changed(); };
            smooth.ValueChanged += (s, e) => { if (filling) return; Sim.TrackSmoothing = (int)smooth.Value; Changed(); };
            filterInfo = new Label { AutoSize = true, ForeColor = Theme.Muted, MaximumSize = new Size(Theme.Px(300), 0), Margin = new Padding(Theme.Px(4), Theme.Px(2), 0, Theme.Px(4)) };
            Add(Section("Pre-processing filters", false, Fields(("Resample step", ds, "m", "The centre line is resampled at this spacing; heading and curvature are worked out from it."), ("Smoothing passes", smooth, "", "Passes of a 1-2-1 filter over the coordinates (removes digitising noise). Courses with cone boundaries are used as built.")), filterInfo));

            // sectors
            sectors = new TextBox { Width = Theme.Px(170), BackColor = Theme.EditBg, BorderStyle = BorderStyle.Fixed3D, Text = Sim.TrackSectors ?? "" };
            sectors.TextChanged += (s, e) => { if (filling) return; Sim.TrackSectors = sectors.Text; S.Dirty = true; debounce.Stop(); debounce.Start(); };
            sectorInfo = new Label { AutoSize = true, ForeColor = Theme.Muted, MaximumSize = new Size(Theme.Px(300), 0), Margin = new Padding(Theme.Px(4), Theme.Px(2), 0, Theme.Px(4)) };
            Add(Section("Sectors", false, Fields(("Split at", sectors, "m", "Distances where a sector ends, comma separated (e.g. 320, 700). Blank: three equal sectors.")), sectorInfo));

            // racing line
            lineBox = Theme.Combo(new[] { "Corridor around the track's line", "Optimise within the course width", "Minimum curvature" }, (int)Sim.Line, 180);
            lineBox.SelectedIndexChanged += (s, e) => { if (filling) return; Sim.Line = (LineMode)lineBox.SelectedIndex; Changed(); };
            fromCar = new CheckBox { Text = "Keep the whole car off the cones", AutoSize = true, Checked = Sim.EdgeMarginFromCar, Margin = new Padding(Theme.Px(3), Theme.Px(4), 0, Theme.Px(2)) };
            fromCar.CheckedChanged += (s, e) => { if (filling) return; Sim.EdgeMarginFromCar = fromCar.Checked; Changed(); };
            clear = Theme.Num(Sim.ConeClearance, 0, 1, 2, 0.05, 80); margin = Theme.Num(Sim.EdgeMargin, 0, 3, 2, 0.05, 80); corridor = Theme.Num(Sim.CorridorHalfWidth, 0, 5, 2, 0.05, 80);
            clear.ValueChanged += (s, e) => { if (filling) return; Sim.ConeClearance = (double)clear.Value; Changed(); };
            margin.ValueChanged += (s, e) => { if (filling) return; Sim.EdgeMargin = (double)margin.Value; Changed(); };
            corridor.ValueChanged += (s, e) => { if (filling) return; Sim.CorridorHalfWidth = (double)corridor.Value; Changed(); };
            marginInfo = new Label { AutoSize = true, ForeColor = Theme.Muted, MaximumSize = new Size(Theme.Px(300), 0), Margin = new Padding(Theme.Px(4), Theme.Px(2), 0, Theme.Px(4)) };
            var compute = Theme.Btn("Compute racing line", (s, e) => ComputeLine(), true, 290);
            lineInfo = new Label { AutoSize = true, ForeColor = Theme.Text, MaximumSize = new Size(Theme.Px(300), 0), Margin = new Padding(Theme.Px(4), Theme.Px(4), 0, Theme.Px(4)), UseMnemonic = false };
            var runLink = Theme.LinkTo("Drive it in a 15-DOF lap (Run Control)...", () => F.Go("run"));
            Add(Section("Racing line", true, Fields(("Line", lineBox, "", "Corridor: the car stays within the corridor half width of the track file's line (a driven line such as Calder Park). Optimise within the course width: the planner and the NMPC may use the whole course. Courses with cone boundaries are always planned between the boundaries.")),
                fromCar, Fields(("Cone clearance", clear, "m", "Kept between the tyres and the cones, on top of half the car's width and the cone radius."), ("Fixed edge margin", margin, "m", "Used when 'Keep the whole car off the cones' is off: car centre line to the edge."), ("Corridor half width", corridor, "m", "Corridor mode: how far the line may move either side of the track file's line.")),
                marginInfo, compute, lineInfo, runLink));

            // ambient conditions
            condOn = new CheckBox { Text = "Apply to all simulations", AutoSize = true, Font = Theme.Bold, Margin = new Padding(Theme.Px(3), Theme.Px(4), 0, Theme.Px(2)) };
            condOn.CheckedChanged += (s, e) => { if (filling) return; C.Enabled = condOn.Checked; S.Dirty = true; S.MarkLoadedTrack(); };
            ambient = new PropertyGrid { ToolbarVisible = false, HelpVisible = true, PropertySort = PropertySort.Categorized, Height = Theme.Px(300), Width = Theme.Px(300) };
            Theme.StylePropertyGrid(ambient); ambient.PropertyValueChanged += (s, e) => { S.Dirty = true; view.WindKmh = C.WindKmh; view.WindFromDeg = C.WindFromDeg; view.Invalidate(); ambient.Refresh(); };
            Add(Section("Ambient conditions", true, condOn, ambient, Theme.LinkTo("Power, energy budget and replay: Environment...", () => F.Go("conditions"))));

            host.Controls.Add(stack);
            return host;
        }

        const string Guide = "The Track tab holds the project's track (the Track subsystem: save it from the bar above).\n\n" +
            "- New track: a built-in course, a course built from cone features, or a CSV (x, y and optionally z, width, left / right boundaries).\n" +
            "- Edit in track builder: path elements (straights and arcs) or digitised points, cone features (slaloms, lane changes, hairpins ...) and the FSAE course rules check.\n" +
            "- Pre-processing filters: resampling and smoothing of a file's centre line (compare with Raw points in the view).\n" +
            "- Sectors: split distances; the planned sector times show after Compute racing line.\n" +
            "- Racing line: the planner keeps half the car's width, the cone radius and the clearance off the cone lines (Keep the whole car off the cones), and in turns the room the car's corners sweep. Cones the line still touches are marked red; laps count them as cones down or out (2 s each).\n" +
            "- Ambient conditions: air, wind and grip for every simulation while applied.";

        /// <summary>A section: a bold title with a rule and a fold arrow, then its controls.</summary>
        Control Section(string title, bool open, params Control[] body)
        {
            var p = new TableLayoutPanel { AutoSize = true, AutoSizeMode = AutoSizeMode.GrowAndShrink, ColumnCount = 1, Dock = DockStyle.Top, Margin = new Padding(0), Padding = new Padding(0, 0, 0, Theme.Px(4)), BackColor = Theme.Panel };
            var head = new Label { Text = title, Font = Theme.Title, ForeColor = Theme.Accent, Padding = new Padding(Theme.Px(18), 0, 0, Theme.Px(2)), AutoSize = false, Height = Theme.Px(26), Width = Theme.Px(300), TextAlign = ContentAlignment.BottomLeft, Cursor = Cursors.Hand, Margin = new Padding(0, Theme.Px(6), 0, Theme.Px(2)), UseMnemonic = false };
            head.Paint += (s, e) => { using (var pen = new Pen(Theme.GridLine)) e.Graphics.DrawLine(pen, 0, head.Height - 1, head.Width, head.Height - 1); int ic = Theme.Px(16); e.Graphics.DrawImage(Icons.Get(body.Length > 0 && body[0].Visible ? "expanded" : "collapsed"), 0, head.Height - ic - Theme.Px(3), ic, ic); };
            p.Controls.Add(head);
            foreach (var c in body) { c.Visible = open; c.Margin = c.Margin == Padding.Empty ? new Padding(Theme.Px(2)) : c.Margin; p.Controls.Add(c); }
            head.Click += (s, e) => { bool o = !body[0].Visible; foreach (var c in body) c.Visible = o; head.Invalidate(); };
            return p;
        }
        /// <summary>Label - field - unit rows.</summary>
        Control Fields(params (string label, Control c, string unit, string tip)[] rows)
        {
            var t = new TableLayoutPanel { AutoSize = true, AutoSizeMode = AutoSizeMode.GrowAndShrink, ColumnCount = 3, Margin = new Padding(0), BackColor = Theme.Panel };
            t.ColumnStyles.Add(new ColumnStyle(SizeType.Absolute, Theme.Px(112))); t.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize)); t.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            var tipC = new ToolTip { AutoPopDelay = 20000 };
            foreach (var r in rows)
            {
                var l = new Label { Text = r.label, AutoSize = false, Width = Theme.Px(110), Height = Theme.Px(24), TextAlign = ContentAlignment.MiddleLeft, UseMnemonic = false, Margin = new Padding(Theme.Px(2), 0, 0, 0) };
                r.c.Margin = new Padding(Theme.Px(2), Theme.Px(2), Theme.Px(2), Theme.Px(2)); t.Controls.Add(l); t.Controls.Add(r.c);
                t.Controls.Add(new Label { Text = r.unit, AutoSize = true, ForeColor = Theme.Muted, Margin = new Padding(Theme.Px(2), Theme.Px(6), 0, 0) });
                if (!string.IsNullOrEmpty(r.tip)) { tipC.SetToolTip(l, r.tip); tipC.SetToolTip(r.c, r.tip); }
            }
            return t;
        }

        sealed class AmbientView
        {
            readonly Func<Conditions> c; public AmbientView(Func<Conditions> c) { this.c = c; } Conditions C => c();
            [Category("1  Air"), DisplayName("Air temperature [°C]")] public double T { get => C.AirTempC; set => C.AirTempC = value; }
            [Category("1  Air"), DisplayName("Air pressure [kPa]"), Description("101.3 kPa at sea level; about 1.2 kPa less per 100 m of altitude.")] public double P { get => C.PressureKPa; set => C.PressureKPa = Math.Max(50, value); }
            [Category("1  Air"), DisplayName("Relative humidity [%]")] public double H { get => C.HumidityPct; set => C.HumidityPct = Math.Max(0, Math.Min(100, value)); }
            [Category("1  Air"), DisplayName("Air density, calculated [kg/m³]"), Description("From temperature, pressure and humidity (moist air). Replaces the aero setup's density when applied.")] public string Rho => C.Density().ToString("F4", CultureInfo.InvariantCulture);
            [Category("2  Wind and track"), DisplayName("Wind speed [km/h]"), Description("Acts on the 15-DOF transient laps; the speed plan uses still air.")] public double W { get => C.WindKmh; set => C.WindKmh = Math.Max(0, value); }
            [Category("2  Wind and track"), DisplayName("Wind direction, from [deg]"), Description("Direction the wind comes from in the track map: 0 = from +x, 90 = from +y.")] public double Wd { get => C.WindFromDeg; set => C.WindFromDeg = value; }
            [Category("2  Wind and track"), DisplayName("Track grip [%]"), Description("Scales the tyre forces (100 = the tyre model as fitted). Use it for a green, cold or damp track.")] public double G { get => C.TrackGripPct; set => C.TrackGripPct = Math.Max(5, value); }
        }

        // ------------------------------------------------------------------ state
        public void OnShown() { Fill(); Reload(track == null); }
        void Fill()
        {
            filling = true;
            try
            {
                width.Value = (decimal)Stats.Clamp(Sim.TrackWidth, 1, 60); closedBox.SelectedIndex = Math.Max(0, Math.Min(2, Sim.TrackClosed));
                ds.Value = (decimal)Stats.Clamp(Sim.TrackDs, 0.25, 10); smooth.Value = Math.Max(0, Math.Min(50, Sim.TrackSmoothing)); sectors.Text = Sim.TrackSectors ?? "";
                lineBox.SelectedIndex = Math.Max(0, Math.Min(2, (int)Sim.Line)); fromCar.Checked = Sim.EdgeMarginFromCar; clear.Value = (decimal)Stats.Clamp(Sim.ConeClearance, 0, 1);
                margin.Value = (decimal)Stats.Clamp(Sim.EdgeMargin, 0, 3); corridor.Value = (decimal)Stats.Clamp(Sim.CorridorHalfWidth, 0, 5);
                condOn.Checked = C.Enabled; ambient.SelectedObject = new AmbientView(() => C);
                clear.Enabled = fromCar.Checked; margin.Enabled = !fromCar.Checked;
            }
            finally { filling = false; }
        }
        /// <summary>A setting that changes the track or the line: the project is modified, the lap and the envelope are stale.</summary>
        void Changed() { S.Dirty = true; line = null; clear.Enabled = fromCar.Checked; margin.Enabled = !fromCar.Checked; debounce.Stop(); debounce.Start(); }

        void Reload(bool fit)
        {
            string err = null;
            try { track = S.Track(); } catch (Exception ex) { track = null; err = ex.Message; }
            view.Track = track; view.Message = err == null ? "" : "The track could not be read: " + err; view.Struck = new HashSet<int>();
            view.WindKmh = C.WindKmh; view.WindFromDeg = C.WindFromDeg;
            if (line != null && line.Plan != null) { view.Line = line.Plan.Line; view.LineV = line.Plan.LineV; if (line.PlanCones != null) view.Struck = new HashSet<int>(line.PlanCones.Hits.Select(h => h.Cone)); }
            else { view.Line = null; view.LineV = null; }
            var splits = Splits(); view.Splits = splits; traces.Splits = splits;
            if (track != null)
            {
                view.Title = Sim.TrackName ?? track.Name; view.Sub = $"{track.Length:N0} m   ·   {(track.Closed ? "closed circuit" : "open")}";
                info.Text = Describe(track);
                filterInfo.Text = track.HasEdges ? "This course has cone boundaries: it is used as built (no smoothing)." : $"{track.RawX?.Length ?? 0} points in the file, resampled to {track.N} at {track.Length / Math.Max(1, track.N):F2} m.";
                sectorInfo.Text = SectorText(splits);
                Traces();
                if (fit) view.Fit();
            }
            else { info.Text = err ?? ""; traces.Traces.Clear(); }
            MarginInfo(); LineText();
            view.Invalidate(); traces.Invalidate();
        }
        static string Describe(Track t)
        {
            var s = $"{t.Length:N0} m, {(t.Closed ? "closed circuit" : "open")}, ";
            s += t.HasEdges ? $"course {t.W.Min():F1}-{t.W.Max():F1} m wide between cone lines, {t.Cones.Count} cones (radius {t.ConeRadius:F2} m)" : $"{t.W.Average():F1} m wide";
            double kmax = t.K.Select(Math.Abs).Max(); s += $". Tightest radius {(kmax > 1e-6 ? 1 / kmax : double.PositiveInfinity):F1} m";
            if (t.Z != null) s += $", height {t.Z.Min():F1}-{t.Z.Max():F1} m";
            return s + ".";
        }
        double[] Splits()
        {
            if (track == null) return new double[0]; double L = track.Length;
            var vals = (Sim.TrackSectors ?? "").Split(new[] { ',', ';', ' ' }, StringSplitOptions.RemoveEmptyEntries).Select(q => Fmt.Parse(q)).Where(v => Stats.Finite(v) && v > 1 && v < L - 1).OrderBy(v => v).Distinct().ToArray();
            return vals.Length > 0 ? vals : new[] { L / 3, 2 * L / 3 };
        }
        string SectorText(double[] sp)
        {
            if (track == null) return ""; var b = new List<double> { 0 }; b.AddRange(sp); b.Add(track.Length);
            return string.Join(",  ", Enumerable.Range(0, b.Count - 1).Select(k => $"S{k + 1} {b[k + 1] - b[k]:F0} m")) + (string.IsNullOrWhiteSpace(Sim.TrackSectors) ? "  (three equal sectors)" : "");
        }
        void MarginInfo()
        {
            if (marginInfo == null) return;
            try
            {
                var lk = SteeringLock.For(S.Model()); var t = track;
                marginInfo.Text = "Line keeps " + LapSim.DescribeMargin(Sim, t, lk) + (t != null && t.HasEdges ? " from the cone lines" : " from the course edge") + ", plus the room the car's corners sweep in the turns.";
            }
            catch (Exception ex) { marginInfo.Text = "Edge margin: " + ex.Message; }
        }
        void Traces()
        {
            var t = track; var keep = traces.Traces.ToDictionary(q => q.Name, q => q.Visible); traces.Traces.Clear(); traces.Length = t.Length;
            void Add(string name, string unit, double[] v, Color c, string fmt, bool vis = true, double[] s = null) { if (v == null) return; traces.Traces.Add(new TraceStack.Trace { Name = name, Unit = unit, V = v, S = s ?? t.S, Color = c, Fmt = fmt, Visible = keep.TryGetValue(name, out var k) ? k : vis }); }
            Add("X", "m", t.X, Color.FromArgb(31, 119, 180), "F1"); Add("Y", "m", t.Y, Color.FromArgb(255, 127, 14), "F1");
            Add("Curvature", "1/m", t.K, Color.FromArgb(44, 160, 44), "F3");
            Add("Course width", "m", Enumerable.Range(0, t.N).Select(i => t.EL_(i) - t.ER_(i)).ToArray(), Color.FromArgb(148, 103, 189), "F2", t.HasEdges);
            Add("Heading", "deg", t.Psi.Select(p => p * Geo.Rad).ToArray(), Color.FromArgb(127, 127, 127), "F1", false);
            if (t.Z != null)
            {
                Add("Road height", "m", t.Z, Color.FromArgb(140, 86, 75), "F2");
                var gr = new double[t.N]; for (int i = 0; i < t.N; i++) { int a = Math.Max(0, i - 2), b = Math.Min(t.N - 1, i + 2); gr[i] = 100 * (t.Z[b] - t.Z[a]) / Math.Max(1e-6, t.S[b] - t.S[a]); }
                Add("Gradient", "%", gr, Color.FromArgb(214, 39, 40), "F1");
            }
            if (line?.Plan != null)
            {
                var pl = line.Plan; var sc = pl.S.Select(s => s * t.Length / Math.Max(1e-9, pl.Line.Length)).ToArray();
                Add("Planned speed", "km/h", pl.V.Select(v => v * 3.6).ToArray(), Color.FromArgb(227, 119, 194), "F1", true, sc);
                Add("Line offset", "m", pl.N, Color.FromArgb(23, 190, 207), "F2", true, sc);
            }
        }
        void LineText()
        {
            if (lineInfo == null) return;
            if (line?.Plan == null) { lineInfo.Text = "Not computed. The line is planned in the current car's g-g envelope (built on first use)."; lineInfo.ForeColor = Theme.Muted; return; }
            var pl = line.Plan; var sp = Splits(); var b = new List<double> { 0 }; b.AddRange(sp); b.Add(track?.Length ?? pl.Line.Length);
            double k = pl.Line.Length / Math.Max(1e-9, track?.Length ?? pl.Line.Length);
            var times = Enumerable.Range(0, b.Count - 1).Select(i => Interp.Lin(b[i + 1] * k, pl.S, pl.T) - Interp.Lin(b[i] * k, pl.S, pl.T)).ToList();
            if (track != null && track.Closed) times[times.Count - 1] = pl.LapTime - times.Take(times.Count - 1).Sum();
            var c = line.PlanCones;
            lineInfo.Text = $"Planned lap {pl.LapTime:F2} s (quasi-steady), top {pl.V.Max() * 3.6:F0} km/h.\nSectors: {string.Join(" / ", times.Select(q => q.ToString("F2", CultureInfo.InvariantCulture)))} s.\n"
                + (c == null ? "No cones on this track." : c.Hits.Count == 0 ? "The whole car clears every cone on this line." : $"The car's footprint touches {c.Hits.Count} cone{(c.Hits.Count == 1 ? "" : "s")} on this line (red; +{c.PenaltyS:F0} s if they go down), at s = {string.Join(", ", c.Hits.Take(12).Select(h => h.S.ToString("F0", CultureInfo.InvariantCulture)))} m.")
                + (line.Notes.Any(n => n.Contains("cones / off course likely")) ? "\nThe steering lock cannot make some turns inside the cones (see the lap notes): more rack travel would fix it." : "");
            lineInfo.ForeColor = c != null && c.Hits.Count > 0 ? Theme.Bad : Theme.Text;
        }

        // ------------------------------------------------------------------ actions
        void ComputeLine()
        {
            var t = track; if (t == null) return; var sim = Json.Clone(Sim);
            F.Run("Racing line", (prog, ct) =>
            {
                var env = S.Envelope((m, f) => prog(m, 0.8 * f), ct);
                return LapSim.Run(S.Model(), t, sim, new LapOptions { Transient = false, Envelope = env, Name = Sim.TrackName ?? "Track" }, (m, f) => prog(m, 0.8 + 0.2 * f), ct);
            }, lap =>
            {
                line = lap; Reload(false);
                F.Messages.Add($"Racing line on {Sim.TrackName}: planned lap {lap.PlanLapTime:F2} s; {(lap.PlanCones == null ? "no cones" : lap.PlanCones.Describe())}.", lap.PlanCones != null && lap.PlanCones.Hits.Count > 0 ? MessageWindow.Kind.Warn : MessageWindow.Kind.Done);
            });
        }
        void ExportCsv()
        {
            if (track == null) return;
            using (var d = new SaveFileDialog { Filter = "Track CSV|*.csv", FileName = (Sim.TrackName ?? "track") + ".csv" })
                if (d.ShowDialog(this) == DialogResult.OK) { File.WriteAllText(d.FileName, track.ToCsv()); F.Messages.Add($"Track written to {d.FileName}."); }
        }
        void SaveImage()
        {
            using (var d = new SaveFileDialog { Filter = "PNG image|*.png", FileName = (Sim.TrackName ?? "track") + ".png" })
                if (d.ShowDialog(this) == DialogResult.OK) using (var b = view.Snapshot()) b.Save(d.FileName, System.Drawing.Imaging.ImageFormat.Png);
        }
        void UseDesign(TrackDesign d)
        {
            var b = TrackBuilder.Build(d); var t = b.Track; t.Name = d.Name;
            S.Project.TrackDesign = d; F.SetTrack(t);
        }
        /// <summary>Edit in track builder: the project's course design when the track came from it, else the current track's line as digitised points.</summary>
        void EditInBuilder()
        {
            var d = S.Project.TrackDesign;
            bool fromDesign = d != null && (Sim.TrackName ?? "") == d.Name;
            if (!fromDesign && track != null)
            {
                d = new TrackDesign { Name = (Sim.TrackName ?? "Track") + " (course)", Event = CourseEvent.Endurance, Width = Math.Max(3, Sim.TrackWidth), Notes = "Made from the track's centre line: add cone features, or replace the points with path elements." };
                int step = Math.Max(1, (int)Math.Round(3 / Math.Max(0.1, track.Length / track.N)));
                for (int i = 0; i < track.N; i += step) d.Points.Add(new[] { track.X[i], track.Y[i] });
            }
            OpenBuilder(Json.Clone(d ?? TrackBuilder.Blank()), !fromDesign);
        }
        void OpenBuilder(TrackDesign d, bool isNew)
        {
            using (var dlg = new TrackBuilderDialog(F, d))
                if (dlg.ShowDialog(this) == DialogResult.OK && dlg.Result != null) UseDesign(dlg.Result);
        }
    }

    /// <summary>
    /// The track builder: a course as path elements (straights and arcs, + left / - right) or digitised points, with cone
    /// features along it; built and checked against the FSAE course rules as you edit.
    /// </summary>
    public sealed class TrackBuilderDialog : Form
    {
        readonly MainForm F; TrackDesign d; public TrackDesign Result;
        readonly DataGridView seg = Theme.Grid(), feat = Theme.Grid(), checks = Theme.Grid(true);
        readonly TrackView view = new TrackView { Dock = DockStyle.Fill, ShowSectors = false, ShowWind = false };
        readonly TextBox name = new TextBox { Width = 0 }; readonly ComboBox ev = Theme.Combo(new[] { "Autocross", "Endurance" }, 1, 110);
        NumericUpDown width, coneR; readonly Label status = new Label { AutoSize = true, ForeColor = Theme.Muted, Margin = new Padding(6, 9, 3, 3), UseMnemonic = false };
        readonly Label pointsNote = new Label { AutoSize = true, ForeColor = Theme.Warn, Margin = new Padding(4, 6, 4, 4), UseMnemonic = false };
        readonly FlowLayoutPanel pointsBar = new FlowLayoutPanel { Dock = DockStyle.Top, AutoSize = true, AutoSizeMode = AutoSizeMode.GrowAndShrink, WrapContents = true };
        readonly Timer later = new Timer { Interval = 400 }; bool filling;
        static readonly string[] FeatureNames = Enum.GetNames(typeof(FeatureType));

        public TrackBuilderDialog(MainForm f, TrackDesign design)
        {
            F = f; d = design ?? TrackBuilder.Blank();
            Text = "Track builder: " + d.Name; Font = Theme.UiFont; BackColor = Theme.Bg; StartPosition = FormStartPosition.CenterParent; ShowInTaskbar = false; MinimizeBox = false;
            Size = new Size(Theme.Px(1240), Theme.Px(780));
            name.Width = Theme.Px(260); name.BackColor = Theme.EditBg; width = Theme.Num(d.Width, 2, 30, 2, 0.25, 70); coneR = Theme.Num(d.ConeRadius, 0.05, 0.5, 3, 0.01, 70);
            var presets = Theme.DropButton(Theme.Btn("Presets", null, false, 90));
            presets.Click += (s, e) =>
            {
                var m = new ContextMenuStrip { Font = Theme.UiFont };
                m.Items.Add("FSAE-A 2026 The Bend (reconstructed)", null, (a, b) => { d = TrackBuilder.Bend2026(); FillAll(); });
                m.Items.Add("Theoretical course", null, (a, b) => { d = TrackBuilder.Blank(); FillAll(); });
                m.Items.Add("Empty (one straight)", null, (a, b) => { d = new TrackDesign { Name = "New course", Width = 4.5 }; d.Segments.Add(new PathSegment { Type = PathElement.Straight, Length = 50 }); FillAll(); });
                m.Show(presets, 0, presets.Height);
            };
            var top = Theme.Row(Theme.Lbl("Name"), name, Theme.Lbl("Event"), ev, Theme.Lbl("Course width [m]"), width, Theme.Lbl("Cone radius [m]"), coneR, presets); top.WrapContents = false;
            top.BackColor = Theme.Panel; top.Padding = new Padding(Theme.Px(6), Theme.Px(4), 0, Theme.Px(4));
            // path elements
            seg.AllowUserToAddRows = false; seg.Columns.Add(new DataGridViewComboBoxColumn { Name = "type", HeaderText = "Element", Width = Theme.Px(80), DataSource = new[] { "Straight", "Arc", "Clothoid" }, FlatStyle = FlatStyle.Flat, ToolTipText = "Clothoid: a transition whose curvature changes linearly from the start radius to the end radius (0 = straight) over its length, turning to the side of the angle's sign." });
            seg.Columns.Add(Theme.Col("len", "Length [m]", 70)); seg.Columns.Add(Theme.Col("r", "Radius [m]", 70)); seg.Columns.Add(Theme.Col("ang", "Angle [deg] (+left)", 105)); seg.Columns.Add(Theme.Col("r2", "End radius [m] (0 = same)", 140));
            var segBar = Theme.Row(Theme.Btn("Add straight", (s, e) => { Read(); d.Segments.Insert(Ins(seg, d.Segments.Count), new PathSegment { Type = PathElement.Straight, Length = 30 }); FillGrids(); Later(); }),
                Theme.Btn("Add arc", (s, e) => { Read(); d.Segments.Insert(Ins(seg, d.Segments.Count), new PathSegment { Type = PathElement.Arc, Radius = 12, Angle = 90 }); FillGrids(); Later(); }),
                Theme.Btn("Add clothoid", (s, e) => { Read(); d.Segments.Insert(Ins(seg, d.Segments.Count), new PathSegment { Type = PathElement.Clothoid, Length = 15, Radius = 0, Radius2 = 12, Angle = 1 }); FillGrids(); Later(); }),
                Theme.Btn("Delete", (s, e) => { Read(); int i = seg.CurrentCell?.RowIndex ?? -1; if (i >= 0 && i < d.Segments.Count) d.Segments.RemoveAt(i); FillGrids(); Later(); }),
                Theme.Btn("Close the loop", (s, e) => { Read(); CloseLoop(); FillGrids(); Later(); }));
            pointsBar.Controls.Add(pointsNote);
            pointsBar.Controls.Add(Theme.LinkTo("Use path elements instead", () => { d.Points.Clear(); if (d.Segments.Count == 0) d.Segments.Add(new PathSegment { Type = PathElement.Straight, Length = 50 }); FillGrids(); Later(); }, "Drop the digitised points and build the path from the elements in the table."));
            var segTab = new Panel { Dock = DockStyle.Fill }; segTab.Controls.Add(seg); segTab.Controls.Add(pointsBar); segTab.Controls.Add(segBar);
            // cone features
            feat.Columns.Add(new DataGridViewComboBoxColumn { Name = "type", HeaderText = "Feature", Width = Theme.Px(105), DataSource = FeatureNames, FlatStyle = FlatStyle.Flat });
            feat.Columns.Add(Theme.Col("start", "Start [m]", 62)); feat.Columns.Add(Theme.Col("len", "Length [m]", 66)); feat.Columns.Add(Theme.Col("sp", "Spacing [m]", 70)); feat.Columns.Add(Theme.Col("sp2", "End spacing [m]", 88));
            feat.Columns.Add(Theme.Col("off", "Offset [m]", 62)); feat.Columns.Add(new DataGridViewComboBoxColumn { Name = "side", HeaderText = "Side", Width = Theme.Px(58), DataSource = new[] { "Left", "Right" }, FlatStyle = FlatStyle.Flat });
            feat.Columns.Add(Theme.Col("rad", "Radius [m]", 62)); feat.Columns.Add(Theme.Col("note", "Note", 150));
            var featBar = Theme.Row(Theme.Btn("Add feature", (s, e) => { Read(); var at = d.Features.Count > 0 ? d.Features.Max(q => q.Start + q.Length) + 10 : 10; d.Features.Add(new TrackFeature { Type = FeatureType.Slalom, Start = at, Length = 50, Spacing = 12 }); FillGrids(); Later(); }),
                Theme.Btn("Delete", (s, e) => { Read(); int i = feat.CurrentCell?.RowIndex ?? -1; if (i >= 0 && i < d.Features.Count) d.Features.RemoveAt(i); FillGrids(); Later(); }),
                Theme.Btn("Space them out", (s, e) => { Read(); TrackBuilder.SpaceFeatures(d); FillGrids(); Later(); }));
            var featTab = new Panel { Dock = DockStyle.Fill }; featTab.Controls.Add(feat); featTab.Controls.Add(featBar);
            var tabs = new SegTabs { Dock = DockStyle.Top, Height = Theme.Px(30) }; var tabHost = new Panel { Dock = DockStyle.Fill };
            tabs.Add("Path", segTab); tabs.Add("Cone features", featTab);
            tabs.SelectedChanged += i => { tabHost.Controls.Clear(); var p = i == 0 ? segTab : featTab; tabHost.Controls.Add(p); };
            tabHost.Controls.Add(segTab);
            var leftPane = new Panel { Dock = DockStyle.Fill }; leftPane.Controls.Add(tabHost); leftPane.Controls.Add(tabs);
            // preview and checks
            checks.Columns.Add(Theme.Col("ok", "", 26, true)); checks.Columns.Add(Theme.Col("c", "Check", 190, true)); checks.Columns.Add(Theme.Col("v", "Value", 210, true)); checks.Columns.Add(Theme.Col("l", "Limit", 170, true));
            checks.Columns["v"].AutoSizeMode = DataGridViewAutoSizeColumnMode.Fill;
            var rightPane = Theme.Split(Orientation.Horizontal, 430, view, checks, false);
            var body = Theme.Split(Orientation.Vertical, 600, leftPane, rightPane, true);
            var ok = Theme.Btn("Use this course", (s, e) => { if (Apply()) { DialogResult = DialogResult.OK; Close(); } }, true, 130); var cancel = Theme.Btn("Cancel", (s, e) => Close(), false, 80);
            var bottom = new FlowLayoutPanel { Dock = DockStyle.Bottom, Height = Theme.Px(36), FlowDirection = FlowDirection.RightToLeft, Padding = new Padding(Theme.Px(6), Theme.Px(4), Theme.Px(6), 0), BackColor = Theme.Panel };
            bottom.Controls.Add(cancel); bottom.Controls.Add(ok); bottom.Controls.Add(status);
            Controls.Add(body); Controls.Add(top); Controls.Add(bottom);
            AcceptButton = null; CancelButton = cancel;
            later.Tick += (s, e) => { later.Stop(); if (!IsDisposed) Rebuild(); }; FormClosed += (s, e) => later.Dispose();
            EventHandler ch = (s, e) => { if (!filling) Later(); };
            name.TextChanged += ch; ev.SelectedIndexChanged += ch; width.ValueChanged += ch; coneR.ValueChanged += ch;
            seg.CellValueChanged += (s, e) => { if (!filling) Later(); }; feat.CellValueChanged += (s, e) => { if (!filling) Later(); };
            seg.CurrentCellDirtyStateChanged += (s, e) => { if (seg.IsCurrentCellDirty && seg.CurrentCell is DataGridViewComboBoxCell) seg.CommitEdit(DataGridViewDataErrorContexts.Commit); };
            feat.CurrentCellDirtyStateChanged += (s, e) => { if (feat.IsCurrentCellDirty && feat.CurrentCell is DataGridViewComboBoxCell) feat.CommitEdit(DataGridViewDataErrorContexts.Commit); };
            Theme.Apply(this);
            FillAll();
        }
        static int Ins(DataGridView g, int count) { int i = g.CurrentCell?.RowIndex ?? -1; return i >= 0 && i < count ? i + 1 : count; }
        void Later() { later.Stop(); later.Start(); }
        void FillAll()
        {
            filling = true;
            try { name.Text = d.Name; ev.SelectedIndex = d.Event == CourseEvent.Autocross ? 0 : 1; width.Value = (decimal)Stats.Clamp(d.Width, 2, 30); coneR.Value = (decimal)Stats.Clamp(d.ConeRadius, 0.05, 0.5); }
            finally { filling = false; }
            FillGrids(); Rebuild(); view.Fit();
        }
        void FillGrids()
        {
            filling = true;
            try
            {
                var ci = CultureInfo.InvariantCulture;
                seg.Rows.Clear(); foreach (var p in d.Segments) seg.Rows.Add(p.Type.ToString(), p.Length.ToString("0.##", ci), p.Radius.ToString("0.##", ci), p.Angle.ToString("0.##", ci), p.Radius2.ToString("0.##", ci));
                feat.Rows.Clear(); foreach (var q in d.Features) feat.Rows.Add(q.Type.ToString(), q.Start.ToString("0.#", ci), q.Length.ToString("0.#", ci), q.Spacing.ToString("0.##", ci), q.SpacingEnd.ToString("0.##", ci), q.Offset.ToString("0.##", ci), q.Side >= 0 ? "Left" : "Right", q.Radius.ToString("0.##", ci), q.Note ?? "");
                bool pts = d.Points != null && d.Points.Count >= 10;
                pointsNote.Text = pts ? $"This course follows {d.Points.Count} digitised points, so the path elements below are not used." : "";
                pointsBar.Visible = pts;
                seg.Enabled = !pts;
            }
            finally { filling = false; }
        }
        static double Num(object v, double dflt) { var x = Fmt.Parse(Convert.ToString(v, CultureInfo.InvariantCulture)); return Stats.Finite(x) ? x : dflt; }
        /// <summary>The grids and fields back into the design.</summary>
        void Read()
        {
            d.Name = string.IsNullOrWhiteSpace(name.Text) ? "Course" : name.Text.Trim(); d.Event = ev.SelectedIndex == 0 ? CourseEvent.Autocross : CourseEvent.Endurance;
            d.Width = (double)width.Value; d.ConeRadius = (double)coneR.Value;
            var segs = new List<PathSegment>();
            foreach (DataGridViewRow r in seg.Rows)
            {
                var ty = Convert.ToString(r.Cells["type"].Value) == "Arc" ? PathElement.Arc : Convert.ToString(r.Cells["type"].Value) == "Clothoid" ? PathElement.Clothoid : PathElement.Straight;
                segs.Add(new PathSegment { Type = ty, Length = Math.Max(0.5, Num(r.Cells["len"].Value, 10)), Radius = ty == PathElement.Clothoid ? Math.Max(0, Num(r.Cells["r"].Value, 0)) : Math.Max(1, Num(r.Cells["r"].Value, 10)), Angle = Num(r.Cells["ang"].Value, 90), Radius2 = Math.Max(0, Num(r.Cells["r2"].Value, 0)) });
            }
            d.Segments = segs;
            var fs = new List<TrackFeature>();
            foreach (DataGridViewRow r in feat.Rows)
            {
                Enum.TryParse(Convert.ToString(r.Cells["type"].Value), out FeatureType ft);
                fs.Add(new TrackFeature { Type = ft, Start = Math.Max(0, Num(r.Cells["start"].Value, 0)), Length = Math.Max(5, Num(r.Cells["len"].Value, 50)), Spacing = Math.Max(0, Num(r.Cells["sp"].Value, 10)), SpacingEnd = Math.Max(0, Num(r.Cells["sp2"].Value, 0)),
                    Offset = Num(r.Cells["off"].Value, 1), Side = Convert.ToString(r.Cells["side"].Value) == "Right" ? -1 : 1, Radius = Math.Max(1, Num(r.Cells["rad"].Value, 4.5)), Note = Convert.ToString(r.Cells["note"].Value) ?? "" });
            }
            d.Features = fs;
        }
        /// <summary>Adds the straight and the arc that bring the path back to its start (heading included, roughly).</summary>
        void CloseLoop()
        {
            var r = TrackBuilder.Reference(new TrackDesign { Segments = d.Segments, Width = d.Width });
            double gx = r.X[0] - r.X[r.N - 1], gy = r.Y[0] - r.Y[r.N - 1], gap = Math.Sqrt(gx * gx + gy * gy); if (gap < 1) return;
            double head = r.Psi[r.N - 1], want = Math.Atan2(gy, gx), turn = want - head; while (turn > Math.PI) turn -= 2 * Math.PI; while (turn < -Math.PI) turn += 2 * Math.PI;
            if (Math.Abs(turn) > 0.05) d.Segments.Add(new PathSegment { Type = PathElement.Arc, Radius = 10, Angle = Math.Round(turn * Geo.Rad, 1) });
            var r2 = TrackBuilder.Reference(new TrackDesign { Segments = d.Segments, Width = d.Width });
            double g2 = Math.Sqrt(Math.Pow(r2.X[0] - r2.X[r2.N - 1], 2) + Math.Pow(r2.Y[0] - r2.Y[r2.N - 1], 2));
            if (g2 > 1) d.Segments.Add(new PathSegment { Type = PathElement.Straight, Length = Math.Round(g2, 1) });
        }
        BuiltTrack Rebuild()
        {
            Read(); BuiltTrack b;
            try { b = TrackBuilder.Build(d); }
            catch (Exception ex) { status.Text = "Cannot build: " + ex.Message; status.ForeColor = Theme.Bad; view.Track = null; view.Message = ex.Message; view.Invalidate(); return null; }
            view.Track = b.Track; view.Title = d.Name; view.Sub = $"{b.Track.Length:N0} m   ·   {b.Track.Cones.Count} cones   ·   {d.Event}";
            view.Labels = b.Labels.Select(q => (q.x, q.y, string.IsNullOrEmpty(q.f.Note) ? q.f.Type.ToString() : q.f.Note)).ToList(); view.Splits = new double[0]; view.Invalidate();
            checks.Rows.Clear();
            foreach (var c in b.Checks) { int i = checks.Rows.Add(c.ok ? "✓" : "✗", c.check, c.value, c.limit); checks.Rows[i].Cells[0].Style.ForeColor = c.ok ? Theme.Good : Theme.Bad; if (!c.ok) checks.Rows[i].Cells[2].Style.ForeColor = Theme.Bad; checks.Rows[i].Cells[2].ToolTipText = c.value; }
            int bad = b.Checks.Count(c => !c.ok); status.Text = bad == 0 ? "The course meets the FSAE course rules checked." : $"{bad} check{(bad == 1 ? "" : "s")} not met (see the table)."; status.ForeColor = bad == 0 ? Theme.Muted : Theme.Warn;
            Text = "Track builder: " + d.Name;
            return b;
        }
        bool Apply() { var b = Rebuild(); if (b == null) return false; Result = Json.Clone(d); return true; }
    }
}
