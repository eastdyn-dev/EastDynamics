// EastDynamics - the workbench's pieces: the model browser (the assembly and its subsystems, the vehicle checks and the
// latest results), the document tabs (the model view, the postprocessor and the editors), the model view (the car in 3-D
// in the studio) and the message window.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Linq;
using System.Windows.Forms;
using EastLap.Analysis;
using EastLap.Model;
using EastLap.Core;

namespace EastLap.UI
{
    /// <summary>Document tabs: a strip of tabs (closable unless pinned) over the documents.</summary>
    public sealed class DocTabs : Panel
    {
        public sealed class Doc { public string Key, Title, Icon; public Control Body; public bool Pinned; public Action Shown; }
        static readonly Dictionary<string, string> IconOf = new Dictionary<string, string> { { "model", "view_iso" }, { "run", "runcontrol" }, { "post", "plot" }, { "vehicle", "susp" }, { "tyres", "tyre" }, { "aero", "aero" }, { "conditions", "environment" }, { "library", "library" }, { "logs", "log" }, { "points", "trophy" }, { "track", "flag" } };
        public new void Invalidate(bool all) { base.Invalidate(all); strip.Invalidate(); }
        readonly List<Doc> docs = new List<Doc>(); readonly Panel body = new Panel { Dock = DockStyle.Fill, BackColor = Theme.Bg }; readonly Strip strip; Doc sel;
        public event Action<Doc> Activated;
        public DocTabs() { Dock = DockStyle.Fill; strip = new Strip(this) { Dock = DockStyle.Top, Height = Theme.Px(25) }; Controls.Add(body); Controls.Add(strip); }
        public Doc Current => sel;
        public IEnumerable<Doc> All => docs;
        public Doc Find(string key) => docs.FirstOrDefault(d => d.Key == key);
        public Doc Open(string key, string title, Func<Control> make, bool pinned = false, Action shown = null)
        {
            var d = Find(key);
            if (d == null) { var c = make(); c.Dock = DockStyle.Fill; c.Visible = false; body.Controls.Add(c); d = new Doc { Key = key, Title = title, Body = c, Pinned = pinned, Shown = shown, Icon = IconOf.TryGetValue(key, out var ic) ? ic : "result" }; docs.Add(d); }
            Activate(d); return d;
        }
        public void Activate(Doc d)
        {
            if (d == null) return; if (sel != null && sel != d) sel.Body.Visible = false;
            sel = d; d.Body.Visible = true; d.Body.BringToFront(); strip.Invalidate();
            try { d.Shown?.Invoke(); } catch (Exception ex) { Console.Error.WriteLine("doc " + d.Key + ": " + ex.Message); }
            Activated?.Invoke(d);
        }
        public void Close(Doc d)
        {
            if (d == null || d.Pinned) return; int i = docs.IndexOf(d); docs.Remove(d); body.Controls.Remove(d.Body); d.Body.Dispose();
            if (sel == d) { sel = null; Activate(docs.Count == 0 ? null : docs[Math.Max(0, Math.Min(docs.Count - 1, i - 1))]); }
            strip.Invalidate();
        }

        sealed class Strip : Control
        {
            readonly DocTabs o; readonly List<(Rectangle tab, Rectangle close, Doc d)> hits = new List<(Rectangle, Rectangle, Doc)>(); int hover = -1;
            public Strip(DocTabs o) { this.o = o; DoubleBuffered = true; SetStyle(ControlStyles.ResizeRedraw | ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer, true); Cursor = Cursors.Hand; }
            protected override void OnPaint(PaintEventArgs e) => PaintTabs(e.Graphics);
            /// <summary>Document tabs with an icon, as the MDI tabs of the CAE packages.</summary>
            void PaintTabs(Graphics g)
            {
                g.Clear(Theme.Panel); hits.Clear(); int x = Theme.Px(3), H = Height, ico = Theme.Px(16); var f = Theme.UiFont;
                using (var p = new Pen(Theme.Border)) g.DrawLine(p, 0, H - 1, Width, H - 1);
                // tab widths; when they overflow, skip tabs from the left until the selected one fits and add a list button
                var widths = o.docs.Select(d => ico + TextRenderer.MeasureText(g, d.Title, Theme.Bold, Size.Empty, TextFormatFlags.NoPrefix | TextFormatFlags.SingleLine).Width + Theme.Px(16) + (d.Pinned ? 0 : Theme.Px(16))).ToList();
                int first = 0, avail = Width - x; more = Rectangle.Empty;
                if (widths.Sum() + widths.Count > avail)
                {
                    more = new Rectangle(Width - Theme.Px(22), Theme.Px(3), Theme.Px(20), H - Theme.Px(5)); avail = more.X - Theme.Px(4) - x;
                    int si = Math.Max(0, o.docs.IndexOf(o.sel));
                    while (first < si && widths.Skip(first).Take(si - first + 1).Sum() + (si - first + 1) > avail) first++;
                }
                for (int i = first; i < o.docs.Count; i++)
                {
                    var d = o.docs[i]; bool s = d == o.sel;
                    var sz = TextRenderer.MeasureText(g, d.Title, Theme.Bold, Size.Empty, TextFormatFlags.NoPrefix | TextFormatFlags.SingleLine); int cw = d.Pinned ? 0 : Theme.Px(16); int w = widths[i];
                    if (more != Rectangle.Empty && x + w > more.X - Theme.Px(4)) break;
                    var r = new Rectangle(x, s ? Theme.Px(2) : Theme.Px(4), w, H - (s ? Theme.Px(2) : Theme.Px(4)));
                    if (s) using (var b = new SolidBrush(Theme.Bg)) g.FillRectangle(b, r.X, r.Y, r.Width, r.Height);
                    else using (var b = new LinearGradientBrush(new Rectangle(r.X, r.Y - 1, r.Width, r.Height + 2), i == hover ? Color.FromArgb(240, 246, 252) : Color.FromArgb(242, 242, 242), i == hover ? Theme.Hover : Color.FromArgb(218, 218, 218), LinearGradientMode.Vertical)) g.FillRectangle(b, r);
                    using (var p = new Pen(s ? Theme.Border : Color.FromArgb(170, 170, 170))) { g.DrawLine(p, r.X, r.Bottom, r.X, r.Y); g.DrawLine(p, r.X, r.Y, r.Right, r.Y); g.DrawLine(p, r.Right, r.Y, r.Right, r.Bottom - (s ? 0 : 1)); }
                    if (s) using (var b = new SolidBrush(Theme.Primary)) g.FillRectangle(b, r.X + 1, r.Y + 1, r.Width - 1, Theme.Px(2));
                    if (s) using (var p = new Pen(Theme.Bg)) g.DrawLine(p, r.X + 1, H - 1, r.Right - 1, H - 1);
                    g.DrawImage(Icons.Get(d.Icon ?? "result"), r.X + Theme.Px(5), r.Y + (r.Height - ico) / 2 + (s ? 1 : 0), ico, ico);
                    TextRenderer.DrawText(g, d.Title, s ? Theme.Bold : f, new Rectangle(r.X + Theme.Px(7) + ico, r.Y, sz.Width + Theme.Px(8), r.Height), Theme.Text, TextFormatFlags.VerticalCenter | TextFormatFlags.NoPrefix | TextFormatFlags.Left | TextFormatFlags.SingleLine);
                    var cr = Rectangle.Empty;
                    if (!d.Pinned)
                    {
                        cr = new Rectangle(r.Right - cw - Theme.Px(1), r.Y + (r.Height - Theme.Px(13)) / 2, Theme.Px(13), Theme.Px(13));
                        using (var p = new Pen(i == hover || s ? Color.FromArgb(90, 90, 90) : Color.FromArgb(150, 150, 150), 1.3f)) { int m = Theme.Px(4); g.DrawLine(p, cr.X + m, cr.Y + m, cr.Right - m, cr.Bottom - m); g.DrawLine(p, cr.Right - m, cr.Y + m, cr.X + m, cr.Bottom - m); }
                    }
                    hits.Add((new Rectangle(x, 0, w, H), cr, d)); x += w + 1;
                }
                if (more != Rectangle.Empty)
                {
                    using (var b = new SolidBrush(Theme.Panel)) g.FillRectangle(b, more.X - Theme.Px(2), 0, Width - more.X + Theme.Px(2), H - 1);
                    using (var p = new Pen(Theme.Border)) g.DrawRectangle(p, more.X, more.Y, more.Width - 1, more.Height - 1);
                    Theme.Chevron(g, more, Theme.Text);
                }
            }
            Rectangle more = Rectangle.Empty;
            /// <summary>The list of every open document (shown when the tabs overflow).</summary>
            void ShowList()
            {
                var m = new ContextMenuStrip { Font = Theme.UiFont, Renderer = Theme.Renderer() };
                foreach (var d in o.docs) { var dd = d; m.Items.Add(new ToolStripMenuItem(d.Title, Icons.Get(d.Icon ?? "result"), (a, b) => o.Activate(dd)) { Checked = d == o.sel }); }
                m.Show(this, new Point(more.Left, more.Bottom));
            }
            protected override void OnMouseMove(MouseEventArgs e) { int h = hits.FindIndex(q => q.tab.Contains(e.Location)); if (h != hover) { hover = h; Invalidate(); } }
            protected override void OnMouseLeave(EventArgs e) { hover = -1; Invalidate(); }
            protected override void OnMouseUp(MouseEventArgs e)
            {
                if (more.Contains(e.Location)) { if (e.Button == MouseButtons.Left) ShowList(); return; }
                var h = hits.FirstOrDefault(q => q.tab.Contains(e.Location)); if (h.d == null) return;
                if (e.Button == MouseButtons.Middle || (h.close != Rectangle.Empty && h.close.Contains(e.Location))) o.Close(h.d); else o.Activate(h.d);
            }
        }
    }

    /// <summary>The car in 3-D in the studio, at its design position (with view presets); the first document.</summary>
    public sealed class ModelView : UserControl, IPage
    {
        public string Title => "Model";
        readonly MainForm F; readonly Live3DView view = new Live3DView { Dock = DockStyle.Fill }; string info = "";
        readonly ComboBox preset = Theme.Combo(Live3DView.StudioPresets, 0, 140);
        public ModelView(MainForm f)
        {
            F = f; BackColor = Theme.Bg;
            view.Studio = Frame; view.Forces = false; view.LoadColours = false; view.SetStudioPreset(0);
            preset.SelectedIndexChanged += (s, e) => view.SetStudioPreset(preset.SelectedIndex);
            // the view tool bar of the multibody packages: view presets, display options, background, image
            var tb = Theme.ToolBar();
            string[] icons = { "view_iso", "view_front", "view_side", "view_top", "view_rear", "susp", "fit" };
            for (int i = 0; i < Live3DView.StudioPresets.Length; i++) { int k = i; tb.Items.Add(Theme.Tool(icons[Math.Min(i, icons.Length - 1)], "View: " + Live3DView.StudioPresets[i], () => { preset.SelectedIndex = k; })); }
            tb.Items.Add(new ToolStripSeparator());
            var disp = new ToolStripDropDownButton("Display") { Image = Icons.Get("eye"), ImageScaling = ToolStripItemImageScaling.None, ToolTipText = "Display options" };
            var a = new ToolStripMenuItem("Wheel loads (static)") { CheckOnClick = true }; a.CheckedChanged += (x, y) => { view.Forces = a.Checked; view.Invalidate(); }; disp.DropDownItems.Add(a);
            var b = new ToolStripMenuItem("On the K&&C rig") { CheckOnClick = true }; b.CheckedChanged += (x, y) => { rigMode = b.Checked; view.Invalidate(); }; disp.DropDownItems.Add(b);
            var cm = new ToolStripMenuItem("Part centres of mass") { CheckOnClick = true, Image = Icons.Get("cm"), ToolTipText = "Show every part's centre of mass (click one to select the part)" };
            cm.CheckedChanged += (x, y) => { view.ShowCms = cm.Checked; view.Invalidate(); }; disp.DropDownItems.Add(cm);
            disp.DropDown.Font = Theme.UiFont; tb.Items.Add(disp);
            var bg = new ToolStripDropDownButton("Background") { Image = Icons.Get("image"), ImageScaling = ToolStripItemImageScaling.None, ToolTipText = "Viewport background" };
            for (int i = 0; i < Theme.ViewModes.Length; i++) { int k = i; var it = new ToolStripMenuItem(Theme.ViewModes[i]) { Checked = Theme.ViewMode == i }; it.Click += (x, y) => { Theme.SetViewMode(k); F.Invalidate(true); }; bg.DropDownItems.Add(it); }
            bg.DropDownOpening += (x, y) => { for (int i = 0; i < bg.DropDownItems.Count; i++) ((ToolStripMenuItem)bg.DropDownItems[i]).Checked = Theme.ViewMode == i; };
            bg.DropDown.Font = Theme.UiFont; tb.Items.Add(bg);
            tb.Items.Add(new ToolStripSeparator());
            tb.Items.Add(Theme.Tool("camera", "Save image of the view...", () => Export.SavePng(FindForm(), F.S.Vehicle.Name + " model", () => Export.ControlImage(view)), "Save image", true));
            var host = new ToolStripControlHost(preset) { Alignment = ToolStripItemAlignment.Right, Margin = new Padding(2, 1, 4, 1) }; tb.Items.Add(host);
            tb.Items.Add(new ToolStripLabel("View:") { Alignment = ToolStripItemAlignment.Right });
            Controls.Add(view); Controls.Add(tb);
            F.RigChanged += () => { view.Rig = F.CarRig; SetMessage(); Describe(); BuildPicks(); view.Invalidate(); };
            F.S.VehicleChanged += () => { Describe(); BuildPicks(); };
            // parts: click one in the view to select it in the model browser (and edit it there), double-click to modify it
            view.Picked += tag => F.Browser.SelectTag(tag);
            view.PickedDouble += tag => { F.Browser.SelectTag(tag); if (tag is CarPart q) PartEditor.Modify(F, q); };
            F.Browser.SelectionChanged += tag => { view.Selected = tag as CarPart; view.Invalidate(); };
            view.Selected = F.Browser.Selected as CarPart; BuildPicks();
        }
        /// <summary>The parts as the view can pick them: corner parts first (they win a tie with the chassis outline), then the masses, then the body.</summary>
        void BuildPicks()
        {
            if (F.S.NoVehicle) { view.Pickables = new List<Live3DView.Pickable>(); view.Invalidate(); return; }
            var v = F.S.Vehicle; VehicleDerived d = null; try { d = VehicleDerived.Compute(v); } catch { }
            var list = new List<Live3DView.Pickable>(); Live3DView.Pickable body = null;
            foreach (var q in PartEditor.All(v))
            {
                Vec3 c; try { c = d == null && q.Type == CarPartType.Corner ? Vec3.Zero : PartEditor.Cm(v, d, q); } catch { c = Vec3.Zero; }
                var pk = new Live3DView.Pickable { Tag = q, Name = PartEditor.Name(v, q), Mass = PartEditor.Mass(v, q), Cm = c, Segs = PartEditor.Segments(v, q) };
                if (q.Type == CarPartType.Body) { body = pk; if (F.CarRig != null) pk.Segs.AddRange(F.CarRig.Chassis); continue; }
                list.Add(pk);
            }
            list.Sort((x, y) => (((CarPart)x.Tag).Type == CarPartType.Corner ? 0 : 1).CompareTo(((CarPart)y.Tag).Type == CarPartType.Corner ? 0 : 1));
            if (body != null) list.Add(body);
            view.Pickables = list; view.Invalidate();
        }
        bool rigMode;
        Live3DView.RigFrame Frame()
        {
            var rig = F.CarRig; if (rig == null) return null;
            var p = rig.PosedRig(new double[4], 0, rig.Fz0);
            var fr = new Live3DView.RigFrame { Pose = p, Pads = rigMode, ActiveAxle = 2, Title = F.S.Vehicle.Name + ".assembly" + (view.Selected is CarPart q ? "  >  " + PartEditor.Name(F.S.Vehicle, q) : ""), Sub = "Design position" + (rigMode ? ", on the K&C rig" : "") + (info != "" ? "   ·   " + info : "") };
            for (int i = 0; i < 4; i++) fr.PadTop[i] = p.W(p.C[i].WC).Z - (rig.Rw[i] - rig.Fz0[i] / rig.Kt[i]);
            return fr;
        }
        void Describe()
        {
            if (F.S.NoVehicle) { info = ""; view.Invalidate(); return; }
            try
            {
                var d = VehicleDerived.Compute(F.S.Vehicle);
                info = $"{d.TotalMass:F1} kg   ·   wheelbase {d.WheelbaseMm:F0} mm   ·   track {d.FrontTrackMm:F0} / {d.RearTrackMm:F0} mm   ·   CG {d.CG.Z:F0} mm   ·   {100 * (1 - d.RearWeightFraction):F1} % front";
            }
            catch (Exception ex) { info = ex.Message; }
            view.Invalidate();
        }
        public void OnShown() { view.Rig = F.CarRig; SetMessage(); Describe(); view.Invalidate(); }
        /// <summary>What the empty view says: no vehicle yet (a new project), or the car being built.</summary>
        void SetMessage() => view.Message = F.S.NoVehicle ? "No vehicle loaded\n\nFile > Open project (Ctrl+O) opens a car file (.eastlap).\nFile > Import > DaveLap3D vehicle definition starts a new one." : "Building the car...";
    }

    /// <summary>The model browser: the vehicle and its subsystems, with their versions, what changed and what fails its checks.
    /// A tree (the assembly, its subsystems, the latest analyses and the checks) over a property editor; one click selects
    /// and shows the properties, a double-click (or Enter) opens the editor, right-click for versions.</summary>
    public sealed class ModelBrowser : Panel
    {
        readonly MainForm F; readonly SlimList list = new SlimList { Dock = DockStyle.Fill };
        readonly PropTable props = new PropTable { Dock = DockStyle.Bottom };
        readonly Timer debounce = new Timer { Interval = 400 }; List<PartIssue> issues = new List<PartIssue>();
        readonly HashSet<string> folded = new HashSet<string> { "fold:c:front:L", "fold:c:front:R", "fold:c:rear:L", "fold:c:rear:R" }; object selTag = "asm";
        public List<PartIssue> Issues => issues;
        /// <summary>The selected object: "asm", a PartKind, a CarPart (a part of the car), an analysis or a check.</summary>
        public object Selected => selTag;
        /// <summary>The selection changed (from the tree, or SelectTag).</summary>
        public event Action<object> SelectionChanged;
        sealed class ResultRef { public string Id; }
        public ModelBrowser(MainForm f)
        {
            F = f; Dock = DockStyle.Left; Width = Theme.Px(262); BackColor = Theme.Bg;
            var cap = new CaptionBar("Model Browser", "assembly") { Dock = DockStyle.Top };
            cap.Action("Collapse", () => { folded.Add("fold:results"); folded.Add("fold:checks"); RefreshNow(); });
            var psplit = new Splitter { Dock = DockStyle.Bottom, Height = Theme.Px(4), BackColor = Theme.Bg };
            props.Height = Theme.Px(236);
            Controls.Add(list); Controls.Add(psplit); Controls.Add(props); Controls.Add(cap);
            Padding = new Padding(Theme.Px(3), Theme.Px(3), 0, Theme.Px(3));
            list.RowClick += r => Select(r.Tag);
            list.RowDoubleClick += r => { Select(r.Tag); Act(r.Tag); };
            list.HeaderClick += r => { var k = FoldKey(r.Tag); if (k != null) { if (!folded.Remove(k)) folded.Add(k); RefreshNow(); } };
            props.Edited += () => { ShowProps(); Later(); if (selTag is CarPart q) F.Status($"{PartEditor.Name(F.S.Vehicle, q)}: {PartEditor.Mass(F.S.Vehicle, q):0.###} kg"); };
            props.Error += m => F.Messages.Add(m, MessageWindow.Kind.Warn);
            list.RowRightClick += (r, pt) => { Select(r.Tag); Menu(r.Tag)?.Show(list, pt); };
            debounce.Tick += (s, e) => { debounce.Stop(); RefreshNow(); };
            F.S.VehicleChanged += Later; F.S.LibraryChanged += Later; F.S.ProjectLoaded += Later; F.S.TrackChanged += Later; F.S.RunsChanged += Later;
        }
        public void Later() { debounce.Stop(); debounce.Start(); }
        static string FoldKey(object tag) => tag is string s ? s : tag is PartKind k ? "part:" + k : null;

        public void RefreshNow()
        {
            var p = F.S.Project; try { issues = Parts.Check(p); } catch { issues = new List<PartIssue>(); }
            var vv = Parts.CurrentVehicleVersion(p); bool vd = Parts.VehicleDirty(p);
            list.SetRows(TreeRows(vv, vd)); ShowProps(); F.UpdateVehicleChip();
        }

        bool Is(object a, object b) => a is ResultRef ra && b is ResultRef rb ? ra.Id == rb.Id : Equals(a, b);
        List<SlimList.Row> TreeRows(VehicleVersion vv, bool vd)
        {
            var p = F.S.Project; var rows = new List<SlimList.Row>();
            if (F.S.NoVehicle)
            {   // a new project: links to open a car file or import a vehicle, then the analyses on this computer
                rows.Add(new SlimList.Row { Kind = SlimList.RowKind.Header, Level = 0, Text = "No vehicle loaded", Bold = true, Icon = "vehicle", Selectable = true, Tag = "asm", Selected = Is(selTag, "asm"), Tip = VehicleState.NoVehicle });
                rows.Add(new SlimList.Row { Level = 1, Text = "Open a car file (.eastlap)...", Icon = "open", Tag = "cmd:open", Tip = "File > Open project (Ctrl+O). Double-click to open." });
                rows.Add(new SlimList.Row { Level = 1, Text = "Import a DaveLap3D vehicle definition...", Icon = "import", Tag = "cmd:import", Tip = "File > Import > DaveLap3D vehicle definition (.vehicledef.xml), e.g. from the HTML vehicle builder. Double-click to import." });
                rows.Add(new SlimList.Row { Level = 1, Text = "Track: " + (F.S.Sim.TrackName ?? "-"), Icon = "flag", Tag = PartKind.Track, Tip = "The tracks stay built in. Double-click for the track page." });
                return rows;
            }
            bool asmOpen = !folded.Contains("asm");
            rows.Add(new SlimList.Row { Kind = SlimList.RowKind.Header, Level = 0, Text = vv?.Name ?? F.S.Vehicle.Name, Bold = true, Icon = "vehicle", Selectable = true, Tag = "asm", Folded = !asmOpen,
                Right = vv == null ? "not saved" : $"v{vv.Version}{(vd ? " *" : "")}", Selected = Is(selTag, "asm"), Tip = "The vehicle assembly. Double-click for the summary; right-click to save it or load another version." });
            if (!asmOpen) return rows;
            bool subOpen = !folded.Contains("fold:subs");
            rows.Add(new SlimList.Row { Kind = SlimList.RowKind.Header, Level = 1, Text = "Subsystems", Tag = "fold:subs", Folded = !subOpen, Right = Parts.All.Length.ToString() });
            if (subOpen)
                foreach (var k in Parts.All)
                {
                    var rf = Parts.Ref(p, k); bool dirty = Parts.Dirty(p, k); bool err = issues.Any(i => i.Kind == k && i.Error), note = issues.Any(i => i.Kind == k && !i.Error);
                    var row = new SlimList.Row { Level = 1, Text = Parts.Label(k), Icon = Icons.ForPart(k), Right = rf == null ? "new" : "v" + rf.Version + (dirty ? " *" : ""), Tag = k, Selected = Is(selTag, k),
                        Tip = Parts.Describe(k) + (dirty ? "\nModified since it was saved." : "") + "\nDouble-click to modify.", Dot = err ? Theme.Bad : dirty ? Theme.Contrast : note ? (Color?)Theme.Muted : null, TextColor = err ? Theme.Bad : (Color?)null };
                    rows.Add(row);
                    if (k == PartKind.Chassis)
                    {
                        // the chassis subsystem holds the parts of the car (as the parts of an Adams subsystem): expandable
                        bool open = !folded.Contains(FoldKey(k));
                        row.Kind = SlimList.RowKind.Header; row.Level = 2; row.Selectable = true; row.Folded = !open; row.Tip += "\nExpand it for the parts: select one to edit its mass, centre of mass and inertia.";
                        if (open) PartRows(rows);
                    }
                }
            var runs = F.S.Store.Runs.OrderByDescending(r => r.Created).Take(8).ToList();
            bool resOpen = !folded.Contains("fold:results");
            rows.Add(new SlimList.Row { Kind = SlimList.RowKind.Header, Level = 1, Text = "Analyses", Tag = "fold:results", Folded = !resOpen, Right = F.S.Store.Runs.Count().ToString() });
            if (resOpen)
            {
                if (runs.Count == 0) rows.Add(new SlimList.Row { Level = 1, Text = "(none yet: Simulate menu)", TextColor = Theme.Muted, Icon = "info" });
                foreach (var m in runs)
                {
                    var rr = new ResultRef { Id = m.Id };
                    rows.Add(new SlimList.Row { Level = 1, Text = m.Name, Icon = Catalogue.Find(m.Kind)?.Rig == true ? "rig" : "result", Sub = (string.IsNullOrEmpty(m.Tags) ? "" : m.Tags + "  ") + When(m.Created), Tag = rr, Selected = Is(selTag, rr),
                        Tip = $"{Catalogue.Find(m.Kind)?.Title ?? m.Kind}  ·  {m.Tags}  ·  {m.Created}\nDouble-click to open it in the postprocessor (F8)." });
                }
            }
            if (issues.Count > 0)
            {
                bool chkOpen = !folded.Contains("fold:checks"); int ne = issues.Count(i => i.Error);
                rows.Add(new SlimList.Row { Kind = SlimList.RowKind.Header, Level = 1, Text = "Checks", Icon = ne > 0 ? "error" : "warning", Tag = "fold:checks", Folded = !chkOpen, Right = issues.Count.ToString(), TextColor = ne > 0 ? Theme.Bad : (Color?)null });
                if (chkOpen)
                    foreach (var i in issues.OrderByDescending(q => q.Error).Take(12))
                        rows.Add(new SlimList.Row { Level = 1, Text = $"{Parts.Label(i.Kind)}: {i.Message}", Icon = i.Error ? "error" : "warning", Tag = i, Selected = Is(selTag, i), Tip = i.Message + "\nDouble-click to open the subsystem." });
            }
            return rows;
        }
        /// <summary>The parts under the chassis subsystem: body, rack, lumped masses, then each corner's parts.</summary>
        void PartRows(List<SlimList.Row> rows)
        {
            var v = F.S.Vehicle; string M(CarPart q) => PartEditor.Mass(v, q).ToString("0.00", System.Globalization.CultureInfo.InvariantCulture) + " kg";
            SlimList.Row Part(CarPart q, int level)
            {
                bool off = q.Type == CarPartType.Lump && !v.Lumps[q.Lump].Enabled;
                return new SlimList.Row { Level = level, Text = PartEditor.Short(v, q), Icon = PartEditor.Icon(q), Right = M(q), Tag = q, Selected = Is(selTag, q), TextColor = off ? Theme.Muted : (Color?)null,
                    Tip = PartEditor.Name(v, q) + (off ? " (inactive)" : "") + "\nClick to edit its properties below; double-click for Modify Part." };
            }
            foreach (var q in PartEditor.All(v).Where(q => q.Type != CarPartType.Corner)) rows.Add(Part(q, 2));
            foreach (var axle in new[] { "front", "rear" })
                foreach (var left in new[] { true, false })
                {
                    string key = $"fold:c:{axle}:{(left ? "L" : "R")}"; bool open = !folded.Contains(key);
                    double sum = Template.MassRoles.Sum(mr => PartEditor.Mass(v, CarPart.Corner(axle, left, mr.Key)));
                    rows.Add(new SlimList.Row { Kind = SlimList.RowKind.Header, Level = 3, Text = (axle == "front" ? "Front " : "Rear ") + (left ? "left" : "right") + " corner", Icon = "susp", Tag = key, Folded = !open,
                        Right = sum.ToString("0.0", System.Globalization.CultureInfo.InvariantCulture) + " kg", Tip = "The parts of the corner (wheel, brake, motor, links, upright, rocker)." });
                    if (open) foreach (var mr in Template.MassRoles) rows.Add(Part(CarPart.Corner(axle, left, mr.Key), 3));
                }
        }

        /// <summary>Selects an object in the tree (a part picked in the 3-D view, say), unfolding what hides it.</summary>
        public void SelectTag(object tag)
        {
            if (tag == null) tag = "asm";
            if (tag is CarPart q)
            {
                folded.Remove("asm"); folded.Remove("fold:subs"); folded.Remove(FoldKey(PartKind.Chassis));
                if (q.Type == CarPartType.Corner) folded.Remove($"fold:c:{q.Axle}:{(q.Left ? "L" : "R")}");
                RefreshNow();
            }
            Select(tag); var row = list.Rows.FirstOrDefault(r => Is(r.Tag, tag)); if (row != null) list.EnsureVisible(row);
        }

        static string When(string created)
        {
            if (!DateTime.TryParse(created, System.Globalization.CultureInfo.InvariantCulture, System.Globalization.DateTimeStyles.None, out var t)) return created ?? "";
            return t.Date == DateTime.Today ? t.ToString("HH:mm") : t.ToString("d MMM", System.Globalization.CultureInfo.InvariantCulture);
        }

        void Select(object tag)
        {
            if (tag == null || (tag is string s && s.StartsWith("fold:"))) return;
            bool changed = !Is(selTag, tag);
            selTag = tag; foreach (var r in list.Rows) r.Selected = Is(r.Tag, tag); list.Invalidate(); ShowProps();
            if (tag is PartKind k) F.Status($"{Parts.Label(k)}: {Parts.Describe(k)}  (double-click to modify)");
            if (tag is CarPart q) F.Status($"{PartEditor.Name(F.S.Vehicle, q)}: {PartEditor.Mass(F.S.Vehicle, q):0.###} kg  (edit below, or double-click for Modify Part)");
            if (changed) SelectionChanged?.Invoke(tag);
        }

        /// <summary>The property editor below the tree: what the selected object is, its version and state, and its key numbers.</summary>
        void ShowProps()
        {
            var it = new List<PropTable.Item>(); var p = F.S.Project;
            void Cat(string t) => it.Add(new PropTable.Item { Key = t, Category = true });
            void KV(string k, string v, Color? c = null) => it.Add(new PropTable.Item { Key = k, Value = v ?? "", ValueColor = c });
            try
            {
                if (selTag is CarPart part)
                {
                    if (!PartEditor.Exists(F.S.Vehicle, part)) { selTag = PartKind.Chassis; ShowProps(); SelectionChanged?.Invoke(selTag); return; }
                    props.Set("Properties: " + PartEditor.Name(F.S.Vehicle, part), PartEditor.Items(F, part)); return;
                }
                if (selTag is PartKind k)
                {
                    var r = Parts.Ref(p, k); var c = Parts.Current(p, k); bool dirty = Parts.Dirty(p, k);
                    Cat("Subsystem"); KV("Type", Parts.Label(k)); KV("Name", r?.Name ?? "(not saved)"); KV("Version", r == null ? "-" : "v" + r.Version);
                    KV("State", r == null ? "Not saved" : dirty ? "Modified" : c?.Locked == true ? "Locked" : "Saved", dirty ? Theme.Warn : (Color?)null);
                    if (c != null) { KV("Saved", c.Saved); KV("Notes", string.IsNullOrEmpty(c.Notes) ? "-" : c.Notes); }
                    Cat("Description"); KV("Contents", Parts.Describe(k));
                    var mine = issues.Where(q => q.Kind == k).ToList();
                    Cat("Checks"); if (mine.Count == 0) KV("Status", "OK", Theme.Good); foreach (var q in mine) KV(q.Error ? "Error" : "Note", q.Message, q.Error ? Theme.Bad : Theme.Warn);
                    props.Set("Properties: " + Parts.Label(k), it); return;
                }
                if (selTag is ResultRef rr)
                {
                    var m = F.S.Store.Meta(rr.Id); if (m == null) { props.Set("Properties", it); return; }
                    var d = Catalogue.Find(m.Kind);
                    Cat("Analysis"); KV("Name", m.Name); KV("Analysis", d?.Title ?? m.Kind); KV("Group", d == null ? "-" : d.Menu + (d.Sub != null ? " > " + d.Sub : "")); KV("Engine", string.IsNullOrEmpty(m.Tags) ? "-" : m.Tags); KV("Created", m.Created); KV("Vehicle", m.Vehicle);
                    var res = F.S.Store.Load(rr.Id);
                    if (res != null)
                    {
                        Cat("Key results");
                        foreach (var kv in Catalogue.ShownMetrics(AnalysisTags.Kind(res), res.Scalars).Take(12)) { var (label, unit, fmt) = Catalogue.MetricInfo(kv.Key); KV(label, kv.Value.ToString(fmt) + (unit != "" ? " " + unit : "")); }
                        Cat("Channels"); KV("Samples", res.Length.ToString()); KV("Channels", res.Names.Count().ToString());
                    }
                    props.Set("Properties: analysis", it); return;
                }
                if (selTag is PartIssue pi) { Cat("Check"); KV("Subsystem", Parts.Label(pi.Kind)); KV("Severity", pi.Error ? "Error" : "Note", pi.Error ? Theme.Bad : Theme.Warn); KV("Problem", pi.Message); props.Set("Properties: check", it); return; }
                // the assembly
                if (F.S.NoVehicle) { Cat("Assembly"); KV("Vehicle", "None loaded"); KV("Open", "File > Open project (Ctrl+O)"); KV("Import", "File > Import > DaveLap3D vehicle"); Cat("Project"); KV("Track", F.S.Sim.TrackName ?? "-"); props.Set("Properties: no vehicle", it); return; }
                var vv = Parts.CurrentVehicleVersion(p); bool vd = Parts.VehicleDirty(p);
                Cat("Assembly"); KV("Name", vv?.Name ?? F.S.Vehicle.Name); KV("Version", vv == null ? "(not saved)" : "v" + vv.Version); KV("State", vv == null ? "Not saved" : vd ? "Modified" : "Saved", vd ? Theme.Warn : (Color?)null);
                if (vv != null && !string.IsNullOrEmpty(vv.Notes)) KV("Notes", vv.Notes);
                var dd = VehicleDerived.Compute(F.S.Vehicle);
                Cat("Mass properties"); KV("Total mass", $"{dd.TotalMass:F1} kg"); KV("Front weight", $"{100 * (1 - dd.RearWeightFraction):F1} %"); KV("CG height", $"{dd.CG.Z:F1} mm"); KV("CG x (from front axle)", $"{dd.CG.X:F1} mm");
                Cat("Geometry"); KV("Wheelbase", $"{dd.WheelbaseMm:F1} mm"); KV("Front track", $"{dd.FrontTrackMm:F1} mm"); KV("Rear track", $"{dd.RearTrackMm:F1} mm");
                Cat("Project"); KV("File", F.S.ProjectPath == null ? "(not saved)" : System.IO.Path.GetFileName(F.S.ProjectPath)); KV("Track", F.S.Sim.TrackName ?? "-");
                Cat("Checks"); int ne = issues.Count(q => q.Error), nn = issues.Count - ne; KV("Errors", ne.ToString(), ne > 0 ? Theme.Bad : Theme.Good); KV("Notes", nn.ToString());
            }
            catch (Exception ex) { KV("Error", ex.Message, Theme.Bad); }
            props.Set("Properties: assembly", it);
        }

        void Act(object tag)
        {
            if (tag as string == "cmd:open") { F.OpenProjectFile(); return; }
            if (tag as string == "cmd:import") { F.ImportVehicleDefinition(); return; }
            if (F.S.NoVehicle && !(tag is PartKind pk0 && pk0 == PartKind.Track) && !(tag is ResultRef)) { F.Status(VehicleState.NoVehicle); return; }
            if (tag is PartKind k) F.OpenPart(k);
            else if (tag is CarPart q) PartEditor.Modify(F, q);
            else if (tag as string == "checks") Dialogs.Issues(F, issues);
            else if (tag as string == "asm") F.Go("summary");
            else if (tag is ResultRef rr) { F.Go("post"); F.OpenResult(rr.Id); }
            else if (tag is PartIssue pi) F.OpenPart(pi.Kind);
        }
        ContextMenuStrip Menu(object tag)
        {
            if (tag is PartKind k)
                return Export.Menu(("Modify...", () => F.OpenPart(k)), ("-", null), ("Save as next version", () => PartOps.Save(F, k)), ("Save as...", () => PartOps.SaveAs(F, k)),
                    ("Load a version...", () => PartOps.Select(F, k)), ("Notes...", () => PartOps.Notes(F, k)), ("Lock / unlock", () => PartOps.Lock(F, k)), ("-", null), ("Part versions", () => F.Go("library")));
            if (tag is CarPart q)
                return Export.Menu(("Modify Part...", () => PartEditor.Modify(F, q)), ("Show in the model view", () => { F.Go("model"); SelectionChanged?.Invoke(q); }), ("-", null),
                    ("Mass table (Chassis and masses)...", () => F.Go("masses")), ("Mass properties of the vehicle...", () => F.Go("summary")));
            if (tag as string == "asm" && F.S.NoVehicle)
                return Export.Menu(("Open a car file...", () => F.OpenProjectFile()), ("Import a DaveLap3D vehicle definition...", () => F.ImportVehicleDefinition()));
            if (tag as string == "asm")
                return Export.Menu(("Vehicle summary", () => F.Go("summary")), ("-", null), ("Save vehicle", () => PartOps.SaveVehicle(F, false)), ("Save vehicle as...", () => PartOps.SaveVehicle(F, true)), ("Load vehicle version...", () => PartOps.SelectVehicle(F)), ("Vehicle notes...", () => PartOps.VehicleNotes(F)), ("-", null), ("Vehicle checks...", () => Dialogs.Issues(F, issues)));
            if (tag is ResultRef rr)
                return Export.Menu(("Open in the postprocessor", () => { F.Go("post"); F.OpenResult(rr.Id); }), ("-", null), ("Results library...", () => F.Go("post")));
            if (tag is PartIssue pi) return Export.Menu(("Open " + Parts.Label(pi.Kind).ToLowerInvariant(), () => F.OpenPart(pi.Kind)), ("All checks...", () => Dialogs.Issues(F, issues)));
            return null;
        }
    }

    /// <summary>The caption of a docked panel (Model Browser, Properties, Message Window): an icon, a bold title and links on the right.</summary>
    public sealed class CaptionBar : Control
    {
        public string Icon; readonly List<(string text, Action act)> actions = new List<(string, Action)>(); readonly List<Rectangle> hits = new List<Rectangle>(); int hover = -1;
        public CaptionBar(string text, string icon = null)
        {
            Text = text; Icon = icon; Height = Theme.Px(21); Font = Theme.Bold;
            DoubleBuffered = true; SetStyle(ControlStyles.ResizeRedraw | ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer, true);
        }
        public CaptionBar Action(string text, Action a) { actions.Add((text, a)); Invalidate(); return this; }
        protected override void OnPaint(PaintEventArgs e)
        {
            var g = e.Graphics; var r = ClientRectangle;
            using (var b = new LinearGradientBrush(new Rectangle(0, -1, Width, Height + 2), Color.FromArgb(248, 250, 253), Color.FromArgb(218, 226, 236), LinearGradientMode.Vertical)) g.FillRectangle(b, r);
            using (var p = new Pen(Color.FromArgb(160, 170, 182))) g.DrawRectangle(p, 0, 0, Width - 1, Height - 1);
            int x = Theme.Px(4); if (!string.IsNullOrEmpty(Icon)) { int s = Theme.Px(16); g.DrawImage(Icons.Get(Icon), x, (Height - s) / 2, s, s); x += s + Theme.Px(4); }
            TextRenderer.DrawText(g, Text, Font, new Rectangle(x, 0, Width - x, Height), Color.FromArgb(20, 30, 46), TextFormatFlags.VerticalCenter | TextFormatFlags.NoPrefix | TextFormatFlags.EndEllipsis);
            hits.Clear(); int rx = Width - Theme.Px(6);
            for (int i = actions.Count - 1; i >= 0; i--)
            {
                var sz = TextRenderer.MeasureText(actions[i].text, Theme.UiFont); var ar = new Rectangle(rx - sz.Width, 0, sz.Width, Height); hits.Insert(0, ar);
                using (var f = new Font(Theme.UiFont, i == hover ? FontStyle.Underline : FontStyle.Regular)) TextRenderer.DrawText(g, actions[i].text, f, ar, Theme.Link, TextFormatFlags.VerticalCenter | TextFormatFlags.NoPrefix);
                rx -= sz.Width + Theme.Px(10);
            }
        }
        protected override void OnMouseMove(MouseEventArgs e) { int h = hits.FindIndex(q => q.Contains(e.Location)); if (h != hover) { hover = h; Cursor = h >= 0 ? Cursors.Hand : Cursors.Default; Invalidate(); } }
        protected override void OnMouseLeave(EventArgs e) { hover = -1; Invalidate(); }
        protected override void OnMouseClick(MouseEventArgs e) { int h = hits.FindIndex(q => q.Contains(e.Location)); if (h >= 0) actions[h].act(); }
    }

    /// <summary>A read-only property editor in the manner of the CAE packages' (category rows, name and value columns).</summary>
    public sealed class PropTable : Control
    {
        /// <summary>A row: a category band, or a name and value. With Set the value is editable (yellow, as the multibody packages
        /// mark editable fields): click it to type a new value (Enter applies, Esc cancels), or tick it when IsBool.</summary>
        public sealed class Item
        {
            public string Key, Value, EditText, Tip; public bool Category, IsBool, Checked; public Color? ValueColor;
            /// <summary>Applies an edited value; returns an error message, or null.</summary>
            public Func<string, string> Set;
            public bool Editable => Set != null;
        }
        List<Item> items = new List<Item>(); string caption = "Properties"; int scroll, total; readonly ToolTip tip = new ToolTip { InitialDelay = 400, AutoPopDelay = 20000 }; int tipRow = -1;
        TextBox editor; int editRow = -1;
        /// <summary>After a value was applied (or rejected: the message).</summary>
        public event Action Edited; public event Action<string> Error;
        public PropTable() { DoubleBuffered = true; SetStyle(ControlStyles.ResizeRedraw | ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer, true); Font = Theme.UiFont; }
        /// <summary>Shows a list of rows. The same caption again keeps the scroll position (and an edit in progress on the same row).</summary>
        public void Set(string cap, IEnumerable<Item> it)
        {
            bool same = cap == caption; var old = editRow >= 0 && editRow < items.Count ? items[editRow].Key : null;
            caption = cap; items = it.ToList();
            if (!same) scroll = 0; else scroll = Math.Max(0, Math.Min(scroll, Math.Max(0, total - (Height - CapH))));
            if (editor != null && !(same && editRow < items.Count && items[editRow].Key == old && items[editRow].Editable)) EndEdit(false);
            Invalidate();
        }
        int CapH => Theme.Px(21); int RowH => Theme.Px(18);
        int ColW => Math.Max(Theme.Px(90), (int)(Width * 0.44));
        Rectangle ValueRect(int i) => new Rectangle(ColW + 1, CapH - scroll + i * RowH, Width - ColW - 2, RowH - 1);
        Rectangle BoxRect(int i) { var r = ValueRect(i); int s = Theme.Px(13); return new Rectangle(r.X + Theme.Px(4), r.Y + (r.Height - s) / 2, s, s); }
        protected override void OnPaint(PaintEventArgs e)
        {
            var g = e.Graphics; g.Clear(Color.White); int cw = ColW;
            Color catBg = Color.FromArgb(236, 236, 236), lineC = Color.FromArgb(228, 228, 228);
            // caption
            using (var b = new LinearGradientBrush(new Rectangle(0, -1, Width, CapH + 2), Color.FromArgb(248, 250, 253), Color.FromArgb(218, 226, 236), LinearGradientMode.Vertical)) g.FillRectangle(b, 0, 0, Width, CapH);
            g.DrawImage(Icons.Get("table"), Theme.Px(4), (CapH - Theme.Px(16)) / 2, Theme.Px(16), Theme.Px(16));
            TextRenderer.DrawText(g, caption, Theme.Bold, new Rectangle(Theme.Px(24), 0, Width - Theme.Px(26), CapH), Color.FromArgb(20, 30, 46), TextFormatFlags.VerticalCenter | TextFormatFlags.NoPrefix | TextFormatFlags.EndEllipsis);
            var clip = new Rectangle(0, CapH, Width, Height - CapH); g.SetClip(clip);
            int y = CapH - scroll; const TextFormatFlags L = TextFormatFlags.VerticalCenter | TextFormatFlags.NoPrefix | TextFormatFlags.EndEllipsis | TextFormatFlags.Left;
            using (var line = new Pen(lineC))
                for (int i = 0; i < items.Count; i++)
                {
                    var it = items[i]; var r = new Rectangle(0, y, Width, RowH);
                    if (y + RowH < CapH || y > Height) { y += RowH; continue; }
                    if (it.Category)
                    {
                        using (var b = new SolidBrush(catBg)) g.FillRectangle(b, r);
                        using (var p = new Pen(Theme.Muted)) g.DrawLine(p, Theme.Px(5), y + RowH / 2, Theme.Px(10), y + RowH / 2);
                        TextRenderer.DrawText(g, it.Key, Theme.Bold, new Rectangle(Theme.Px(14), y, Width - Theme.Px(16), RowH), Theme.Text, L);
                    }
                    else
                    {
                        using (var b = new SolidBrush(catBg)) g.FillRectangle(b, 0, y, Theme.Px(12), RowH);
                        if (it.Editable && !it.IsBool) using (var b = new SolidBrush(Theme.EditBg)) g.FillRectangle(b, ValueRect(i));
                        TextRenderer.DrawText(g, it.Key, it.Editable ? Theme.UiFont : Theme.UiFont, new Rectangle(Theme.Px(16), y, cw - Theme.Px(18), RowH), Theme.Text, L);
                        if (it.IsBool)
                        {
                            var br = BoxRect(i);
                            using (var b = new SolidBrush(it.Editable ? Color.White : Theme.Bg)) g.FillRectangle(b, br);
                            using (var p = new Pen(it.Editable ? Color.FromArgb(112, 112, 112) : Theme.Border)) g.DrawRectangle(p, br);
                            if (it.Checked)
                                using (var p = new Pen(it.Editable ? Theme.Text : Theme.Muted, Math.Max(1.6f, Theme.Px(2))))
                                {
                                    var sm = g.SmoothingMode; g.SmoothingMode = SmoothingMode.AntiAlias;
                                    g.DrawLines(p, new[] { new PointF(br.X + br.Width * 0.22f, br.Y + br.Height * 0.52f), new PointF(br.X + br.Width * 0.42f, br.Y + br.Height * 0.74f), new PointF(br.X + br.Width * 0.8f, br.Y + br.Height * 0.26f) });
                                    g.SmoothingMode = sm;
                                }
                            TextRenderer.DrawText(g, it.Checked ? "Yes" : "No", Theme.UiFont, new Rectangle(br.Right + Theme.Px(5), y, Width - br.Right - Theme.Px(7), RowH), it.Editable ? Theme.Text : Theme.Muted, L);
                        }
                        else if (i != editRow) TextRenderer.DrawText(g, it.Value, Theme.UiFont, new Rectangle(cw + Theme.Px(3), y, Width - cw - Theme.Px(5), RowH), it.ValueColor ?? (it.Editable ? Theme.Text : Theme.Text), L);
                        g.DrawLine(line, cw, y, cw, y + RowH); g.DrawLine(line, Theme.Px(12), y + RowH - 1, Width, y + RowH - 1);
                    }
                    y += RowH;
                }
            total = y + scroll - CapH; g.ResetClip();
            using (var p = new Pen(Theme.Border)) { g.DrawRectangle(p, 0, 0, Width - 1, Height - 1); g.DrawLine(p, 0, CapH, Width, CapH); }
        }
        int RowAt(Point pt) { if (pt.Y < CapH) return -1; int i = (pt.Y - CapH + scroll) / RowH; return i >= 0 && i < items.Count ? i : -1; }
        protected override void OnMouseWheel(MouseEventArgs e) { base.OnMouseWheel(e); if (editor != null) EndEdit(true); scroll = Math.Max(0, Math.Min(Math.Max(0, total - (Height - CapH)), scroll - Math.Sign(e.Delta) * RowH * 3)); Invalidate(); }
        protected override void OnMouseMove(MouseEventArgs e)
        {
            base.OnMouseMove(e); int i = RowAt(e.Location);
            bool over = i >= 0 && items[i].Editable && e.X > ColW; Cursor = over ? (items[i].IsBool ? Cursors.Hand : Cursors.IBeam) : Cursors.Default;
            if (i != tipRow)
            {
                tipRow = i; var it = i >= 0 ? items[i] : null;
                tip.SetToolTip(this, it == null || it.Category ? "" : (it.Key + ": " + (it.IsBool ? (it.Checked ? "Yes" : "No") : it.Value)) + (string.IsNullOrEmpty(it.Tip) ? "" : "\n" + it.Tip) + (it.Editable ? "\nClick the value to change it." : ""));
            }
        }
        protected override void OnMouseUp(MouseEventArgs e)
        {
            base.OnMouseUp(e); if (e.Button != MouseButtons.Left) return; int i = RowAt(e.Location);
            if (i < 0 || !items[i].Editable || e.X <= ColW) return;
            var it = items[i];
            if (it.IsBool) { Commit(it, it.Checked ? "False" : "True"); return; }
            BeginEdit(i);
        }
        void BeginEdit(int i)
        {
            EndEdit(true); var it = items[i]; var r = ValueRect(i); editRow = i;
            editor = new TextBox { BorderStyle = BorderStyle.None, Font = Theme.UiFont, BackColor = Color.White, ForeColor = Theme.Text, Text = it.EditText ?? it.Value ?? "" };
            editor.SetBounds(r.X + Theme.Px(2), r.Y + Math.Max(1, (r.Height - editor.PreferredHeight) / 2), r.Width - Theme.Px(3), Math.Min(editor.PreferredHeight, r.Height - 1));
            editor.KeyDown += (s, e) =>
            {
                if (e.KeyCode == Keys.Enter) { e.Handled = e.SuppressKeyPress = true; EndEdit(true); }
                else if (e.KeyCode == Keys.Escape) { e.Handled = e.SuppressKeyPress = true; EndEdit(false); }
                else if (e.KeyCode == Keys.Tab || e.KeyCode == Keys.Down || e.KeyCode == Keys.Up)
                {
                    // move to the next (previous) editable value, as in a property grid
                    e.Handled = e.SuppressKeyPress = true; int dir = e.Shift || e.KeyCode == Keys.Up ? -1 : 1, at = editRow; EndEdit(true);
                    for (int k = at + dir; k >= 0 && k < items.Count; k += dir) if (items[k].Editable && !items[k].IsBool) { EnsureRow(k); BeginEdit(k); break; }
                }
            };
            editor.LostFocus += (s, e) => BeginInvoke((Action)(() => { if (editor != null && !editor.Focused) EndEdit(true); }));
            Controls.Add(editor); editor.Focus(); editor.SelectAll(); Invalidate();
        }
        void EnsureRow(int i)
        {
            int top = i * RowH, view = Height - CapH;
            if (top < scroll) scroll = top; else if (top + RowH > scroll + view) scroll = top + RowH - view; Invalidate();
        }
        void EndEdit(bool apply)
        {
            var ed = editor; if (ed == null) return; int i = editRow; editor = null; editRow = -1;
            string text = ed.Text; Controls.Remove(ed); ed.Dispose(); Invalidate();
            if (apply && i >= 0 && i < items.Count && items[i].Editable && text != (items[i].EditText ?? items[i].Value ?? "")) Commit(items[i], text);
        }
        void Commit(Item it, string text)
        {
            string err; try { err = it.Set(text); } catch (Exception ex) { err = ex.Message; }
            if (err != null) Error?.Invoke(err);
            Edited?.Invoke(); Invalidate();
        }
        protected override void OnResize(EventArgs e) { base.OnResize(e); if (editor != null) EndEdit(true); }
        protected override void OnMouseEnter(EventArgs e) { base.OnMouseEnter(e); if (editor == null) Focus(); }
    }

    /// <summary>The message window: what ran, how long it took and its headline result, warnings and errors.</summary>
    public sealed class MessageWindow : Panel
    {
        readonly ListBox list = new ListBox { Dock = DockStyle.Fill, BorderStyle = BorderStyle.None, IntegralHeight = false, DrawMode = DrawMode.OwnerDrawFixed };
        public enum Kind { Info, Done, Warn, Error }
        public MessageWindow()
        {
            Dock = DockStyle.Bottom; Height = Theme.Px(124);
            // the Adams message window: a caption, monospaced lines with the time and the kind
            BackColor = Theme.Bg; Padding = new Padding(Theme.Px(3), 0, Theme.Px(3), Theme.Px(2));
            list.BackColor = Color.White; list.ForeColor = Theme.Text; list.Font = Theme.Mono; list.ItemHeight = Theme.Px(15);
            var frame = new Panel { Dock = DockStyle.Fill, BackColor = Color.White, Padding = new Padding(1) };
            frame.Paint += (s, e) => { using (var p = new Pen(Theme.Border)) e.Graphics.DrawRectangle(p, 0, 0, frame.Width - 1, frame.Height - 1); };
            frame.Controls.Add(list);
            var cap = new CaptionBar("Message Window", "messages") { Dock = DockStyle.Top };
            cap.Action("Clear", () => list.Items.Clear()); cap.Action("Copy all", () => { try { Clipboard.SetText(string.Join(Environment.NewLine, Lines)); } catch { } });
            list.DrawItem += (s, e) =>
            {
                if (e.Index < 0) return; var (t, k) = ((string, Kind))list.Items[e.Index]; var g = e.Graphics;
                using (var b = new SolidBrush((e.State & DrawItemState.Selected) != 0 ? Theme.Selection : Color.White)) g.FillRectangle(b, e.Bounds);
                string time = t.Length >= 8 ? t.Substring(0, 8) : "", text = t.Length > 11 ? t.Substring(11) : t;
                string tag = k == Kind.Error ? "ERROR" : k == Kind.Warn ? "WARNING" : k == Kind.Done ? "DONE" : "INFO";
                var c = k == Kind.Error ? Theme.Bad : k == Kind.Warn ? Theme.Warn : k == Kind.Done ? Theme.Good : Theme.Text;
                int x = e.Bounds.X + Theme.Px(4), cw = TextRenderer.MeasureText("0", list.Font, Size.Empty, TextFormatFlags.NoPadding).Width;
                const TextFormatFlags F = TextFormatFlags.Left | TextFormatFlags.VerticalCenter | TextFormatFlags.NoPrefix | TextFormatFlags.NoPadding;
                TextRenderer.DrawText(g, time, list.Font, new Rectangle(x, e.Bounds.Y, cw * 9, e.Bounds.Height), Theme.Muted, F); x += cw * 10;
                TextRenderer.DrawText(g, tag + ":", list.Font, new Rectangle(x, e.Bounds.Y, cw * 9, e.Bounds.Height), k == Kind.Info ? Theme.Accent : c, F); x += cw * 10;
                TextRenderer.DrawText(g, text, list.Font, new Rectangle(x, e.Bounds.Y, e.Bounds.Right - x, e.Bounds.Height), c, F | TextFormatFlags.EndEllipsis);
            };
            Controls.Add(frame); Controls.Add(cap);
        
        }
        /// <summary>Every message as it is added (the status line shows the latest).</summary>
        public event Action<string, Kind> Added;
        public void Add(string text, Kind k = Kind.Info)
        {
            Added?.Invoke(text, k);
            list.Items.Add(($"{DateTime.Now:HH:mm:ss}   {text}", k)); while (list.Items.Count > 400) list.Items.RemoveAt(0);
            list.TopIndex = Math.Max(0, list.Items.Count - 1);
        }
        public IEnumerable<string> Lines => list.Items.Cast<(string, Kind)>().Select(q => q.Item1);
    }
}
