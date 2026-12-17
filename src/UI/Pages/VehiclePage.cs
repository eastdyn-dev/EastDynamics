// EastDynamics - vehicle builder: hardpoints (per axle, mirrored or independent left/right), layout, all masses
// with reference points, lumped sprung masses, springs / dampers, powertrain, brakes, steering, summary (tyres have their own page),
// and a 3-D view.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Windows.Forms;
using EastLap.Core;
using EastLap.Kinematics;
using EastLap.Model;
using EastLap.Tyres;

namespace EastLap.UI
{
    public sealed class VehiclePage : UserControl, IPage
    {
        public string Title => SectionNames[section];
        readonly MainForm F; AppState S => F.S;
        readonly Viewer3D view = new Viewer3D { Dock = DockStyle.Fill };
        readonly DataGridView pts = Theme.Grid(), mass = Theme.Grid(), lumps = Theme.Grid();
        readonly ComboBox axleSel = Theme.Combo(new[] { "Front axle", "Rear axle" }, 0, 100), rod = Theme.Combo(Enum.GetNames(typeof(RodType)), 0, 82), rodOn = Theme.Combo(Enum.GetNames(typeof(RodMount)), 0, 118),
            toe = Theme.Combo(new[] { "Steering", "TieRod" }, 0, 90), springs = Theme.Combo(new[] { "HeaveRoll", "Corner" }, 0, 100);
        readonly TextBox summary = new TextBox { Multiline = true, ReadOnly = true, ScrollBars = ScrollBars.Both, Dock = DockStyle.Fill, Font = Theme.Mono, WordWrap = false, BackColor = Theme.Bg };
        readonly TextBox name = new TextBox { Width = Theme.Px(160) };
        readonly PlotControl damperPlot = new PlotControl { Dock = DockStyle.Fill, Title = "Damper force - velocity", XLabel = "Velocity [m/s] (+ rebound)", YLabel = "Force [N]" };
        PropertyGrid springsGrid, ptGrid, brakeGrid, steerGrid; readonly ComboBox springAxle = Theme.Combo(new[] { "Front", "Rear" }, 0, 80);
        readonly ComboBox axleSel2 = Theme.Combo(new[] { "Front axle", "Rear axle" }, 0, 120);
        bool loading;
        readonly List<Panel> sections = new List<Panel>(); readonly Panel host = new Panel { Dock = DockStyle.Fill, BackColor = Theme.Bg }; SplitContainer split; int section;
        public static readonly string[] SectionNames = { "Hardpoints", "Masses", "Springs & dampers", "Powertrain", "Brakes & steering", "Summary" };

        public VehiclePage(MainForm f)
        {
            F = f; BackColor = Theme.Bg;
            foreach (var tp in new[] { PointsTab(), MassTab(), SpringTab(), PowertrainTab(), BrakesTab(), SummaryTab() })
            {
                var pnl = new Panel { Dock = DockStyle.Fill, BackColor = Theme.Bg, Visible = false }; foreach (var c in tp.Controls.Cast<Control>().ToList()) pnl.Controls.Add(c);
                sections.Add(pnl); host.Controls.Add(pnl);
            }
            sections[0].Visible = true;
            var viewPanel = new Panel { Dock = DockStyle.Fill };
            // the same view tool bar as the Model view: icon presets, labels, image
            var vbtn = Theme.ToolBar();
            foreach (var (icon, v) in new[] { ("view_iso", "Iso"), ("view_front", "Front"), ("view_side", "Side"), ("view_top", "Top") }) { var vv = v; vbtn.Items.Add(Theme.Tool(icon, "View: " + v, () => { view.View(vv); view.Invalidate(); })); }
            vbtn.Items.Add(new ToolStripSeparator());
            var labels = new ToolStripButton("Labels") { CheckOnClick = true, Image = Icons.Get("show"), ImageScaling = ToolStripItemImageScaling.None, DisplayStyle = ToolStripItemDisplayStyle.ImageAndText, ToolTipText = "Name every point in the view" };
            labels.CheckedChanged += (s, e) => { view.ShowLabels = labels.Checked; view.Invalidate(); }; vbtn.Items.Add(labels);
            vbtn.Items.Add(Theme.Tool("camera", "Save image of the view...", () => Export.SavePng(FindForm(), S.Vehicle.Name + " suspension", () => Export.ControlImage(view)), "Save image", true));
            viewPanel.Controls.Add(view); viewPanel.Controls.Add(vbtn);
            split = Theme.Split(Orientation.Vertical, 890, host, viewPanel, false); Controls.Add(split);
            S.Listen(this, AppState.On.Vehicle, () => { if (!loading) Reload(); });
            S.Listen(this, AppState.On.Project, Reload);
        }

        public void OnShown() { Reload(); }
        /// <summary>Shows one vehicle section (the navigation has one entry per section); the 3-D view is shown beside hardpoints and masses.</summary>
        /// <summary>Hardpoints of the front or rear axle (used when a kinematics part is opened from the parts panel).</summary>
        /// <summary>Raised when the hardpoints axle changes (the editor header follows it: one axle's subsystem at a time).</summary>
        public event Action<bool> AxleChanged;
        public bool RearAxle => axleSel.SelectedIndex == 1;
        public void ShowAxle(bool rear) { int i = rear ? 1 : 0; if (axleSel.SelectedIndex != i) axleSel.SelectedIndex = i; }
        public void ShowSection(int i)
        {
            section = Math.Max(0, Math.Min(sections.Count - 1, i));
            for (int k = 0; k < sections.Count; k++) sections[k].Visible = k == section;
            split.Panel2Collapsed = section > 1;
            if (section == 3) PlotPowertrain();
        }

        // ------------------------------------------------------------------ hardpoints
        TabPage PointsTab()
        {
            var tp = new TabPage("Hardpoints");
            pts.Columns.Add(Theme.Col("key", "Key", 50, true)); pts.Columns.Add(Theme.Col("group", "Group", 105, true)); pts.Columns.Add(Theme.Col("label", "Point", 150, true));
            pts.Columns.Add(Theme.Chk("mirror", "Mirror", 48));
            foreach (var c in new[] { "Left X", "Left Y", "Left Z", "Right X", "Right Y", "Right Z" }) pts.Columns.Add(Theme.Col(c.Replace(" ", ""), c + " [mm]", 82, false, "F2"));
            pts.Columns[0].Visible = false;
            pts.CellEndEdit += (s, e) => CommitPoint(e.RowIndex);
            pts.CurrentCellDirtyStateChanged += (s, e) => { if (pts.IsCurrentCellDirty && pts.CurrentCell is DataGridViewCheckBoxCell) pts.CommitEdit(DataGridViewDataErrorContexts.Commit); };
            pts.CellValueChanged += (s, e) => { if (!loading && e.ColumnIndex == 3 && e.RowIndex >= 0) CommitPoint(e.RowIndex); };
            pts.SelectionChanged += (s, e) => { if (pts.CurrentRow != null) { view.Highlight = pts.CurrentRow.Cells[0].Value as string; view.FromVehicle(S.Vehicle); } };
            pts.CellToolTipTextNeeded += (s, e) => { if (e.RowIndex >= 0) { var k = pts.Rows[e.RowIndex].Cells[0].Value as string; var r = Template.Roles.FirstOrDefault(q => q.Key == k); if (r != null) e.ToolTipText = r.Hint; } };
            axleSel.SelectedIndexChanged += (s, e) => { if (axleSel2.SelectedIndex != axleSel.SelectedIndex) axleSel2.SelectedIndex = axleSel.SelectedIndex; Reload(); AxleChanged?.Invoke(axleSel.SelectedIndex == 1); };
            axleSel2.SelectedIndexChanged += (s, e) => { if (axleSel.SelectedIndex != axleSel2.SelectedIndex) axleSel.SelectedIndex = axleSel2.SelectedIndex; };
            foreach (var c in new[] { rod, rodOn, toe, springs }) c.SelectedIndexChanged += (s, e) => LayoutChanged();
            var top = Theme.Row(Theme.Lbl("Axle", Theme.Bold), axleSel, Theme.Lbl("  Rod"), rod, Theme.Lbl("on"), rodOn, Theme.Lbl("  Toe"), toe, Theme.Lbl("  Springs"), springs,
                UiBits.Menu("Tools", ("Mirror every point left -> right", () => { foreach (var p in Ax.Points.Values) { p.Mirror = true; } S.MarkVehicleChanged(); }),
                                     ("Copy left to right, then edit sides independently", () => { foreach (var p in Ax.Points.Values) { p.R = p.L.MirrorY(); p.Mirror = false; } S.MarkVehicleChanged(); }),
                                     ("Paste points from clipboard (rows: name x y z [x y z])", () => PastePoints())));
            var bot = Theme.Row(Theme.Lbl("Coordinates: x forward, y left, z up, mm, ground at z = 0. Tick Mirror to drive the right side from the left. Select a row to highlight the point in the 3-D view.", Theme.Small, Theme.Muted));
            bot.Dock = DockStyle.Bottom;
            tp.Controls.Add(pts); tp.Controls.Add(top); tp.Controls.Add(bot);
            return tp;
        }
        AxleDef Ax => S.Vehicle.Axle(axleSel.SelectedIndex == 0 ? "front" : "rear");

        void LayoutChanged()
        {
            if (loading) return; var l = Ax.Layout;
            l.Rod = (RodType)Enum.Parse(typeof(RodType), rod.Text); l.RodOn = (RodMount)Enum.Parse(typeof(RodMount), rodOn.Text);
            l.Toe = toe.SelectedIndex == 0 ? ToeLink.Steering : ToeLink.TieRod; l.Springs = springs.SelectedIndex == 0 ? SpringLayout.HeaveRoll : SpringLayout.Corner;
            foreach (var r in Template.Roles) if (r.Active(l) && !Ax.Points.ContainsKey(r.Key)) Ax.Points[r.Key] = new PointPair(Default(r.Key));
            S.MarkVehicleChanged();
        }
        Vec3 Default(string key)
        {
            var b = Ax.Has("rk_f") ? Ax.P("rk_f", true) : Ax.Has("uwb_f") ? Ax.P("uwb_f", true) : new Vec3(0, 250, 300);
            return key == "spr_c" ? b + new Vec3(0, -150, 0) : key == "spr_r" ? b + new Vec3(0, 0, 60) : b + new Vec3(0, -60, 40);
        }

        void CommitPoint(int row)
        {
            if (loading || row < 0) return; var r = pts.Rows[row]; var key = r.Cells[0].Value as string; if (key == null) return;
            if (!Ax.Points.TryGetValue(key, out var p)) { p = new PointPair(Vec3.Zero); Ax.Points[key] = p; }
            double C(int i) => Fmt.Parse(Convert.ToString(r.Cells[i].Value, System.Globalization.CultureInfo.InvariantCulture), 0);
            bool mir = r.Cells[3].Value is bool b && b;
            p.L = new Vec3(C(4), C(5), C(6)); if (!mir) p.R = new Vec3(C(7), C(8), C(9)); else if (!p.Mirror) p.R = p.L.MirrorY(); p.Mirror = mir;
            loading = true; FillRow(r, key, p); loading = false;
            S.MarkVehicleChanged(); view.FromVehicle(S.Vehicle); UpdateSummary();
        }
        void FillRow(DataGridViewRow r, string key, PointPair p)
        {
            var info = Template.Roles.FirstOrDefault(q => q.Key == key);
            r.Cells[0].Value = key; r.Cells[1].Value = info?.Group ?? ""; r.Cells[2].Value = info?.Label ?? key; r.Cells[3].Value = p.Mirror;
            var R = p.Right; double[] v = { p.L.X, p.L.Y, p.L.Z, R.X, R.Y, R.Z };
            for (int i = 0; i < 6; i++) { r.Cells[4 + i].Value = Math.Round(v[i], 3); r.Cells[4 + i].ReadOnly = i >= 3 && p.Mirror; r.Cells[4 + i].Style.ForeColor = i >= 3 && p.Mirror ? Theme.Muted : Theme.Text; }
        }
        void PastePoints()
        {
            var txt = Clipboard.GetText(); int n = 0;
            foreach (var line in txt.Split('\n'))
            {
                var t = line.Split(new[] { '\t', ',', ';', ' ' }, StringSplitOptions.RemoveEmptyEntries); if (t.Length < 4) continue;
                var key = t[0].Trim(); var role = Template.Roles.FirstOrDefault(q => q.Key == key || q.Label.Equals(key, StringComparison.OrdinalIgnoreCase));
                if (role == null && IO.GeometrySheet.RoleOf.TryGetValue(key, out var mapped)) role = Template.Roles.First(q => q.Key == mapped);
                if (role == null) continue; var v = t.Skip(1).Select(q => Fmt.Parse(q)).ToArray(); if (v.Take(3).Any(double.IsNaN)) continue;
                var pp = new PointPair(new Vec3(v[0], v[1], v[2])); if (v.Length >= 6 && !v.Skip(3).Take(3).Any(double.IsNaN)) { pp.R = new Vec3(v[3], v[4], v[5]); pp.Mirror = false; }
                Ax.Points[role.Key] = pp; n++;
            }
            S.MarkVehicleChanged(); F.Status($"Pasted {n} points into the {Ax.Axle} axle.");
        }

        // ------------------------------------------------------------------ masses
        TabPage MassTab()
        {
            var tp = new TabPage("Masses");
            mass.Columns.Add(Theme.Col("key", "Key", 40, true)); mass.Columns.Add(Theme.Col("label", "Part", 170, true)); mass.Columns.Add(Theme.Chk("mirror", "Mirror", 48));
            mass.Columns.Add(Theme.Col("ml", "Left [kg]", 70, false, "F3")); mass.Columns.Add(Theme.Col("mr", "Right [kg]", 70, false, "F3"));
            mass.Columns.Add(Theme.Col("share", "Unsprung share", 64, false, "0.##"));
            foreach (var c in new[] { "Ixx", "Iyy", "Izz" }) mass.Columns.Add(Theme.Col(c, c + " [kg m2]", 66, false, "0.#####"));
            mass.Columns.Add(Theme.Col("ol", "Left reference point (expression)", 230)); mass.Columns.Add(Theme.Col("or", "Right reference point", 200));
            mass.Columns[0].Visible = false;
            mass.Columns["share"].ToolTipText = "Share of the part's mass carried by the wheel (unsprung) in the 15-DOF model; the rest is sprung. Blank restores the part's default.";
            foreach (var c in new[] { "Ixx", "Iyy", "Izz" }) mass.Columns[c].ToolTipText = "The part's own inertia about its centre of mass, vehicle axes (left side, or both with Mirror). The right side's own values: Modify Part (double-click the part in the Model Browser).";
            mass.CellEndEdit += (s, e) => CommitMass(e.RowIndex);
            mass.CurrentCellDirtyStateChanged += (s, e) => { if (mass.IsCurrentCellDirty && mass.CurrentCell is DataGridViewCheckBoxCell) mass.CommitEdit(DataGridViewDataErrorContexts.Commit); };
            mass.CellValueChanged += (s, e) => { if (!loading && e.ColumnIndex == 2 && e.RowIndex >= 0) CommitMass(e.RowIndex); };
            lumps.Columns.Add(Theme.Chk("on", "On", 34)); lumps.Columns.Add(Theme.Col("name", "Sprung mass", 140)); lumps.Columns.Add(Theme.Col("m", "Mass [kg]", 70, false, "F2"));
            foreach (var c in new[] { "x", "y", "z" }) lumps.Columns.Add(Theme.Col(c, c + " [mm]", 64, false, "F1"));
            foreach (var c in new[] { "Ixx", "Iyy", "Izz" }) lumps.Columns.Add(Theme.Col(c, c + " [kg m2]", 70, false, "F3"));
            lumps.AllowUserToAddRows = true; lumps.AllowUserToDeleteRows = true;
            lumps.CellEndEdit += (s, e) => CommitLumps(); lumps.UserDeletedRow += (s, e) => CommitLumps();
            lumps.CurrentCellDirtyStateChanged += (s, e) => { if (lumps.IsCurrentCellDirty && lumps.CurrentCell is DataGridViewCheckBoxCell) lumps.CommitEdit(DataGridViewDataErrorContexts.Commit); };
            lumps.CellValueChanged += (s, e) => { if (!loading && e.ColumnIndex == 0) CommitLumps(); };
            var chassis = Props.Grid(new ChassisMassView(this), () => { S.MarkVehicleChanged(false); UpdateSummary(); });
            var axTop = Theme.Row(Theme.Lbl("Axle", Theme.Bold), axleSel2, Theme.Lbl("Corner masses. Reference points accept expressions: {role} names, + - * /, numbers, [x, y, z].", Theme.Small, Theme.Muted));
            var massPanel = new Panel { Dock = DockStyle.Fill }; massPanel.Controls.Add(mass); massPanel.Controls.Add(axTop);
            var lumpPanel = new Panel { Dock = DockStyle.Fill }; lumpPanel.Controls.Add(lumps); lumpPanel.Controls.Add(Theme.Row(Theme.Lbl("Lumped sprung masses (driver, accumulator, inverters, ...) added to the chassis. Add rows at the bottom.", Theme.Small, Theme.Muted)));
            var right = Theme.Split(Orientation.Horizontal, 260, chassis, lumpPanel, true);
            tp.Controls.Add(Theme.Split(Orientation.Vertical, 520, massPanel, right, false));
            return tp;
        }
        sealed class ChassisMassView
        {
            readonly VehiclePage p; public ChassisMassView(VehiclePage p) { this.p = p; }
            Vehicle V => p.S.Vehicle;
            [System.ComponentModel.DisplayName("Vehicle name")] public string VehicleName { get => V.Name; set => V.Name = value; }
            [System.ComponentModel.TypeConverter(typeof(ShortDoubleConverter)), System.ComponentModel.DisplayName("Chassis mass [kg]"), System.ComponentModel.Description("Chassis lump (with the driver unless the driver is a lumped mass below).")] public double ChassisMassKg { get => V.ChassisMass; set => V.ChassisMass = value; }
            [System.ComponentModel.TypeConverter(typeof(ShortDoubleConverter)), System.ComponentModel.DisplayName("Chassis CoG x [mm]")] public double ChassisCoGX { get => V.ChassisCoG.X; set => V.ChassisCoG = new Vec3(value, V.ChassisCoG.Y, V.ChassisCoG.Z); }
            [System.ComponentModel.TypeConverter(typeof(ShortDoubleConverter)), System.ComponentModel.DisplayName("Chassis CoG y [mm]")] public double ChassisCoGY { get => V.ChassisCoG.Y; set => V.ChassisCoG = new Vec3(V.ChassisCoG.X, value, V.ChassisCoG.Z); }
            [System.ComponentModel.TypeConverter(typeof(ShortDoubleConverter)), System.ComponentModel.DisplayName("Chassis CoG z [mm]")] public double ChassisCoGZ { get => V.ChassisCoG.Z; set => V.ChassisCoG = new Vec3(V.ChassisCoG.X, V.ChassisCoG.Y, value); }
            [System.ComponentModel.TypeConverter(typeof(ShortDoubleConverter)), System.ComponentModel.DisplayName("Chassis Ixx [kg m2]")] public double ChassisIxx { get => V.ChassisIxx; set => V.ChassisIxx = value; }
            [System.ComponentModel.TypeConverter(typeof(ShortDoubleConverter)), System.ComponentModel.DisplayName("Chassis Iyy [kg m2]")] public double ChassisIyy { get => V.ChassisIyy; set => V.ChassisIyy = value; }
            [System.ComponentModel.TypeConverter(typeof(ShortDoubleConverter)), System.ComponentModel.DisplayName("Chassis Izz [kg m2]")] public double ChassisIzz { get => V.ChassisIzz; set => V.ChassisIzz = value; }
            [System.ComponentModel.TypeConverter(typeof(ShortDoubleConverter)), System.ComponentModel.DisplayName("Steering rack mass [kg]")] public double SteeringRackMassKg { get => V.RackMass; set => V.RackMass = value; }
            [System.ComponentModel.TypeConverter(typeof(ShortDoubleConverter)), System.ComponentModel.DisplayName("Aero centre of pressure x [mm]")] public double CentreOfPressureX { get => V.CoP.X; set => V.CoP = new Vec3(value, V.CoP.Y, V.CoP.Z); }
            [System.ComponentModel.TypeConverter(typeof(ShortDoubleConverter)), System.ComponentModel.DisplayName("Aero centre of pressure z [mm]")] public double CentreOfPressureZ { get => V.CoP.Z; set => V.CoP = new Vec3(V.CoP.X, V.CoP.Y, value); }
        }
        void CommitMass(int row)
        {
            if (loading || row < 0) return; var r = mass.Rows[row]; var key = r.Cells[0].Value as string;
            if (!Ax.Masses.TryGetValue(key, out var mp)) { mp = new MassPair(); Ax.Masses[key] = mp; }
            mp.Mirror = r.Cells[2].Value is bool b && b; mp.L = Fmt.Parse(Convert.ToString(r.Cells[3].Value, System.Globalization.CultureInfo.InvariantCulture), 0);
            mp.R = mp.Mirror ? mp.L : Fmt.Parse(Convert.ToString(r.Cells[4].Value, System.Globalization.CultureInfo.InvariantCulture), 0);
            mp.OriginL = Convert.ToString(r.Cells["ol"].Value) ?? ""; mp.OriginR = Convert.ToString(r.Cells["or"].Value) ?? ""; mp.OriginMirror = mp.OriginR == "";
            if (mp.OriginL == Template.DefaultOrigin[key]) mp.OriginL = "";
            // the unsprung share: blank or the part's default means "the default"
            double tmpl = Template.MassRoles.First(q => q.Key == key).UnsprungShare, sh = Fmt.Parse(Convert.ToString(r.Cells["share"].Value, System.Globalization.CultureInfo.InvariantCulture));
            mp.Share = double.IsNaN(sh) || Math.Abs(sh - tmpl) < 1e-9 ? -1 : Math.Max(0, Math.Min(1, sh));
            double I(string c) => Math.Max(0, Fmt.Parse(Convert.ToString(r.Cells[c].Value, System.Globalization.CultureInfo.InvariantCulture), 0));
            mp.SetInertia(true, new Vec3(I("Ixx"), I("Iyy"), I("Izz"))); if (mp.Mirror) mp.SetInertia(false, mp.Inertia(true));
            S.MarkVehicleChanged(false); UpdateSummary();
        }
        void CommitLumps()
        {
            if (loading) return; var l = new List<LumpMass>();
            foreach (DataGridViewRow r in lumps.Rows)
            {
                if (r.IsNewRow) continue; double C(int i) => Fmt.Parse(Convert.ToString(r.Cells[i].Value, System.Globalization.CultureInfo.InvariantCulture), 0);
                var nm = Convert.ToString(r.Cells[1].Value); if (string.IsNullOrWhiteSpace(nm) && C(2) == 0) continue;
                l.Add(new LumpMass { Enabled = !(r.Cells[0].Value is bool b) || b, Name = nm ?? "Mass", Mass = C(2), Position = new Vec3(C(3), C(4), C(5)), Ixx = C(6), Iyy = C(7), Izz = C(8) });
            }
            S.Vehicle.Lumps = l; S.MarkVehicleChanged(false); UpdateSummary(); view.FromVehicle(S.Vehicle);
        }

        // ------------------------------------------------------------------ springs / dampers
        TabPage SpringTab()
        {
            var tp = new TabPage("Springs && dampers");
            springsGrid = Props.Grid(S.Vehicle.FrontSprings, () => { S.MarkVehicleChanged(false); PlotDampers(); });
            springAxle.SelectedIndexChanged += (s, e) => { springsGrid.SelectedObject = springAxle.SelectedIndex == 0 ? S.Vehicle.FrontSprings : S.Vehicle.RearSprings; PlotDampers(); };
            var left = new Panel { Dock = DockStyle.Fill }; left.Controls.Add(springsGrid);
            left.Controls.Add(UiBits.Hint("Element rates in N/mm on the heave / roll element (or coil-over). Expand a damper to edit its curve.")); left.Controls.Add(Theme.Row(Theme.Lbl("Axle"), springAxle));
            tp.Controls.Add(Theme.Split(Orientation.Vertical, 430, left, damperPlot, true));
            return tp;
        }
        void PlotDampers()
        {
            damperPlot.Clear(); var sp = springAxle.SelectedIndex == 0 ? S.Vehicle.FrontSprings : S.Vehicle.RearSprings; var v = Interp.Linspace(-0.3, 0.3, 121);
            bool corner = S.Vehicle.Axle(springAxle.SelectedIndex == 0 ? "front" : "rear").Layout.Springs == SpringLayout.Corner;
            if (corner) damperPlot.Add("Coil-over damper", v, v.Select(sp.CornerDamper.Force).ToArray());
            else { damperPlot.Add("Heave damper", v, v.Select(sp.HeaveDamper.Force).ToArray()); damperPlot.Add("Roll damper", v, v.Select(sp.RollDamper.Force).ToArray()); }
            damperPlot.RefV(0); damperPlot.RefH(0);
        }

        // ------------------------------------------------------------------ aero / powertrain / brakes / steering
        readonly PlotControl tractive = new PlotControl { Dock = DockStyle.Fill, Title = "Tractive force at the wheels", XLabel = "Speed [km/h]", YLabel = "Force [N]" };
        readonly PlotControl motorPlot = new PlotControl { Dock = DockStyle.Fill, Title = "Motor torque", XLabel = "Motor speed [rpm]", YLabel = "Torque [N m]" };
        static Control Box(string title, Control c)
        {
            var g = new GroupBox { Text = title, Dock = DockStyle.Fill, Font = Theme.Bold, ForeColor = Theme.Heading, Padding = new Padding(Theme.Px(6)) };
            c.Font = Theme.UiFont; c.ForeColor = Theme.Text; c.Dock = DockStyle.Fill; g.Controls.Add(c); return g;
        }

        TabPage PowertrainTab()
        {
            var tp = new TabPage("Powertrain");
            ptGrid = Props.Grid(S.Vehicle.Powertrain, () => { S.MarkVehicleChanged(false); PlotPowertrain(); });
            var plots = Theme.Split(Orientation.Horizontal, 360, tractive, motorPlot, false);
            var t = Theme.Split(Orientation.Vertical, 560, Box("Motors, gearing, power limit, losses, accumulator, differential", ptGrid), plots, false);
            tp.Controls.Add(t); return tp;
        }

        TabPage BrakesTab()
        {
            var tp = new TabPage("Brakes & steering");
            brakeGrid = Props.Grid(S.Vehicle.Brakes, () => S.MarkVehicleChanged(false)); steerGrid = Props.Grid(S.Vehicle.Steering, () => S.MarkVehicleChanged(true));
            var t = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = 2, RowCount = 1, Padding = new Padding(Theme.Px(6)) };
            t.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50)); t.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50)); t.RowStyles.Add(new RowStyle(SizeType.Percent, 100));
            t.Controls.Add(Box("Brakes: bias, line pressure, callipers, pads and discs", brakeGrid), 0, 0);
            t.Controls.Add(Box("Steering: rack, column and ratio (saved with the front kinematics)", steerGrid), 1, 0);
            tp.Controls.Add(t); return tp;
        }

        /// <summary>Tractive force at the wheels against speed (motor torque through the ratio, capped by the power limit) and the
        /// motor torque curves, for the Powertrain section.</summary>
        void PlotPowertrain()
        {
            tractive.Clear(); motorPlot.Clear();
            try
            {
                var m = S.Model(); var pt = S.Vehicle.Powertrain; int n = 131;
                var v = new double[n]; var f = new double[n]; var fp = new double[n];
                double plim = pt.PowerLimitKw * 1000 * pt.Efficiency;
                for (int k = 0; k < n; k++)
                {
                    v[k] = k; double u = Math.Max(0.1, k / 3.6), tot = 0;
                    for (int i = 0; i < 4; i++) if (m.Driven[i]) tot += m.MaxWheelTorque(i, u / m.Rw[i]) / m.Rw[i];
                    fp[k] = k > 3 ? plim / u : double.NaN; f[k] = Math.Min(tot, double.IsNaN(fp[k]) ? tot : fp[k]);
                }
                double cap = 1.6 * f.Where(x => !double.IsNaN(x)).DefaultIfEmpty(1000).Max();
                for (int k = 0; k < n; k++) if (fp[k] > cap) fp[k] = double.NaN;   // the power hyperbola only where it matters
                tractive.Add("available", v, f, Theme.S(0));
                var s2 = tractive.Add($"power limit {pt.PowerLimitKw:F0} kW", v, fp, Theme.S(1)); s2.Dashed = true;
                motorPlot.Add("peak torque", pt.TorqueRpm, pt.TorqueNm, Theme.S(0));
                if (pt.S6Rpm != null && pt.S6Rpm.Length > 1) { var s6 = motorPlot.Add("S6 rating", pt.S6Rpm, pt.S6Nm, Theme.S(2)); s6.Dashed = true; }
                motorPlot.RefV(pt.RpmLimit, $"limit {pt.RpmLimit:F0} rpm");
            }
            catch (Exception ex) { tractive.Title = "Tractive force: " + ex.Message; }
        }

        TabPage SummaryTab()
        {
            var tp = new TabPage("Summary");
            tp.Controls.Add(summary); summary.Enter += (s, e) => BeginInvoke((Action)(() => { if (summary.SelectionLength > 0 && summary.SelectionLength == summary.TextLength) summary.Select(0, 0); }));
            return tp;
        }

        /// <summary>Opens the steering column's points in the steering grid (they are what the 3-D views draw).</summary>
        static void ExpandColumn(PropertyGrid g)
        {
            try
            {
                var root = g.SelectedGridItem; while (root?.Parent != null) root = root.Parent; if (root == null) return;
                GridItem Find(GridItem it) { if (it.PropertyDescriptor?.Name == "Column") return it; foreach (GridItem c in it.GridItems) { var f = Find(c); if (f != null) return f; } return null; }
                var col = Find(root); if (col != null && col.Expandable) col.Expanded = true;
            }
            catch { }
        }
        void UpdateSummary()
        {
            try
            {
                var d = VehicleDerived.Compute(S.Vehicle); var sb = new System.Text.StringBuilder();
                sb.AppendLine($"{S.Vehicle.Name}");
                sb.AppendLine($"Total mass            {d.TotalMass,9:F2} kg     sprung {d.SprungMass:F2} kg");
                sb.AppendLine($"CG (x, y, z)          {d.CG.X,9:F1} {d.CG.Y,8:F1} {d.CG.Z,8:F1} mm");
                sb.AppendLine($"Sprung CG             {d.SprungCG.X,9:F1} {d.SprungCG.Y,8:F1} {d.SprungCG.Z,8:F1} mm");
                sb.AppendLine($"Wheelbase             {d.WheelbaseMm,9:F1} mm   tracks F {d.FrontTrackMm:F1} R {d.RearTrackMm:F1} mm");
                sb.AppendLine($"Rear weight fraction  {d.RearWeightFraction,9:F3}     aero rear fraction {d.AeroRearFraction:F3}");
                sb.AppendLine($"Aero                  {S.Vehicle.Aero.Describe()}");
                sb.AppendLine($"Unsprung FL FR RL RR  {string.Join("  ", d.Unsprung.Select(u => u.ToString("F2")))} kg");
                sb.AppendLine($"Static corner loads   {string.Join("  ", d.StaticCornerN.Select(u => u.ToString("F0")))} N");
                sb.AppendLine($"Sprung inertia        Ixx {d.SprungIxx:F2}  Iyy {d.SprungIyy:F2}  Izz {d.SprungIzz:F2} kg m2");
                foreach (var axn in new[] { "front", "rear" })
                {
                    try
                    {
                        var ak = KinBridge.Axle(S.Vehicle, axn); var rk = KinBridge.Rocker(S.Vehicle, axn, ak); var sc = ak.Scalars(rk);
                        sb.AppendLine(); sb.AppendLine($"{axn.ToUpper()} AXLE static kinematics");
                        foreach (var kv in sc) sb.AppendLine($"  {kv.Key,-24} {Fmt.F(kv.Value, 3)}");
                    }
                    catch (Exception ex) { sb.AppendLine($"{axn}: kinematics failed - {ex.Message}"); }
                }
                sb.AppendLine(); sb.AppendLine("Parts:"); foreach (var p in d.Parts) sb.AppendLine($"  {p.name,-40} {p.mass,8:F3} kg  at ({p.at.X:F0}, {p.at.Y:F0}, {p.at.Z:F0})  unsprung share {p.unsprungShare:F1}");
                if (d.Issues.Count > 0) { sb.AppendLine(); sb.AppendLine("Issues:"); foreach (var i in d.Issues) sb.AppendLine("  ! " + i); }
                summary.Text = sb.ToString(); summary.Select(0, 0);
            }
            catch (Exception ex) { summary.Text = "Could not compute: " + ex.Message; }
        }

        void Reload()
        {
            loading = true;
            try
            {
                var l = Ax.Layout; rod.Text = l.Rod.ToString(); rodOn.Text = l.RodOn.ToString(); toe.SelectedIndex = l.Toe == ToeLink.Steering ? 0 : 1; springs.SelectedIndex = l.Springs == SpringLayout.HeaveRoll ? 0 : 1;
                pts.Rows.Clear();
                foreach (var key in Template.NodeOrder)
                {
                    var role = Template.Roles.First(r => r.Key == key); if (!role.Active(l)) continue;
                    if (!Ax.Points.TryGetValue(key, out var p)) continue;
                    int i = pts.Rows.Add(); FillRow(pts.Rows[i], key, p);
                }
                mass.Rows.Clear();
                foreach (var mr in Template.MassRoles)
                {
                    Ax.Masses.TryGetValue(mr.Key, out var mp); mp = mp ?? new MassPair();
                    var inl = mp.Inertia(true);
                    int i = mass.Rows.Add(mr.Key, mr.Label, mp.Mirror, mp.L, mp.Right, mp.ShareOr(mr.UnsprungShare), inl.X, inl.Y, inl.Z, string.IsNullOrEmpty(mp.OriginL) ? Template.DefaultOrigin[mr.Key] : mp.OriginL, mp.OriginMirror ? "" : mp.OriginR);
                    if (mp.Share >= 0) mass.Rows[i].Cells["share"].Style.ForeColor = Theme.Accent;
                }
                lumps.Rows.Clear(); foreach (var lm in S.Vehicle.Lumps ?? new List<LumpMass>()) lumps.Rows.Add(lm.Enabled, lm.Name, lm.Mass, lm.Position.X, lm.Position.Y, lm.Position.Z, lm.Ixx, lm.Iyy, lm.Izz);
                springsGrid.SelectedObject = springAxle.SelectedIndex == 0 ? S.Vehicle.FrontSprings : S.Vehicle.RearSprings;
                ptGrid.SelectedObject = S.Vehicle.Powertrain; brakeGrid.SelectedObject = S.Vehicle.Brakes; steerGrid.SelectedObject = S.Vehicle.Steering; ExpandColumn(steerGrid);
            }
            finally { loading = false; }
            view.FromVehicle(S.Vehicle); UpdateSummary(); PlotDampers(); if (section == 3) PlotPowertrain();
        }
    }
}
