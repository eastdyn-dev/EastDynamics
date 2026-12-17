// EastDynamics - aero packages: upload AeroSim result PDFs (one case per page), edit / add cases, part breakdown,
// ride-height map fit and sensitivities, choose the package the simulations use, and compare packages on lap time and
// points through the sweep engine.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Text;
using System.Windows.Forms;
using EastLap.Analysis;
using EastLap.Core;
using EastLap.IO;
using EastLap.Model;

namespace EastLap.UI
{
    public sealed class AeroPage : UserControl, IPage
    {
        public string Title => "Aero";
        readonly MainForm F; AppState S => F.S; AeroSetup A => S.Vehicle.Aero;
        readonly ListBox pkgs = new ListBox { Dock = DockStyle.Top, Height = Theme.Px(150), IntegralHeight = false, Font = Theme.UiFont, BorderStyle = BorderStyle.FixedSingle };
        readonly ComboBox active = Theme.Combo(new string[0], 0, 250);
        readonly RadioButton live = new RadioButton { Text = "Ride-height map (15-DOF reads it at the live ride heights)", AutoSize = true, Margin = new Padding(6, 4, 3, 0) };
        readonly RadioButton fixedRb = new RadioButton { Text = "Fixed at the static ride heights", AutoSize = true, Margin = new Padding(6, 2, 3, 4) };
        readonly NumericUpDown rhF = Theme.Num(0, 0, 500, 1, 1, 70), rhR = Theme.Num(0, 0, 500, 1, 1, 70);
        readonly Card summary = new Card { Heading = "Car runs", Dock = DockStyle.Top, Height = Theme.Px(176), Accent = Theme.Secondary };
        readonly DataGridView cases = Theme.Grid(), compare = Theme.Grid(true);
        readonly HBarChart parts = new HBarChart { Dock = DockStyle.Fill, Unit = "N", EmptyMessage = "Select a case with a part table (AeroSim PDFs include one)." };
        readonly PlotControl mapF = new PlotControl { Dock = DockStyle.Fill, Title = "ClA vs front ride height", XLabel = "Front ride height [mm]", YLabel = "ClA [m²]", EmptyMessage = "Import cases to see the map." };
        readonly PlotControl mapR = new PlotControl { Dock = DockStyle.Fill, Title = "ClA vs rear ride height", XLabel = "Rear ride height [mm]", YLabel = "ClA [m²]", EmptyMessage = "Import cases to see the map." };
        readonly PlotControl balF = new PlotControl { Dock = DockStyle.Fill, Title = "Front balance vs ride heights", XLabel = "Ride height [mm]", YLabel = "Front share [%]", EmptyMessage = "Import cases to see the map." };
        readonly PlotControl dragP = new PlotControl { Dock = DockStyle.Fill, Title = "CdA vs ride heights", XLabel = "Ride height [mm]", YLabel = "CdA [m²]", EmptyMessage = "Import cases to see the map." };
        readonly TextBox mapNotes = Theme.Notes(64), compNotes = Theme.Notes(60);
        readonly ComboBox partMode = Theme.Combo(new[] { "Downforce and drag", "Change vs first case" }, 0, 180);
        readonly Label pkgInfo = new Label { AutoSize = false, Dock = DockStyle.Top, Height = Theme.Px(40), ForeColor = Theme.Muted, Font = Theme.Small };
        readonly SegTabs tabs = new SegTabs();
        bool filling;

        static readonly string[] CaseCols = { "Use", "Case", "Speed [m/s]", "Front RH [mm]", "Rear RH [mm]", "Yaw [deg]", "Steer [deg]", "Radius [m]", "Drag [N]", "Downforce [N]", "Front [%]", "ClA [m²]", "CdA [m²]", "L/D", "Description", "Source" };

        public AeroPage(MainForm f)
        {
            F = f; BackColor = Theme.Bg;
            // ---- left: packages and what the car uses
            pkgs.SelectedIndexChanged += (s, e) => { if (!filling) ShowPackage(); };
            pkgs.DrawMode = DrawMode.OwnerDrawFixed; pkgs.ItemHeight = Theme.Px(24);
            pkgs.DrawItem += (s, e) =>
            {
                if (e.Index < 0) return; var p = A.Packages[e.Index]; bool sel = (e.State & DrawItemState.Selected) != 0;
                using (var b = new SolidBrush(sel ? Theme.Selection : Theme.Input)) e.Graphics.FillRectangle(b, e.Bounds);
                bool act = p.Name == A.ActivePackage;
                TextRenderer.DrawText(e.Graphics, (act ? "● " : "   ") + p.Name, act ? Theme.Bold : Theme.UiFont, new Rectangle(e.Bounds.X + 4, e.Bounds.Y, e.Bounds.Width - 70, e.Bounds.Height), act ? Theme.Heading : Theme.Text, TextFormatFlags.VerticalCenter | TextFormatFlags.NoPrefix | TextFormatFlags.EndEllipsis);
                TextRenderer.DrawText(e.Graphics, $"{p.Cases.Count} case{(p.Cases.Count == 1 ? "" : "s")}", Theme.Small, new Rectangle(e.Bounds.Right - 70, e.Bounds.Y, 66, e.Bounds.Height), Theme.Muted, TextFormatFlags.VerticalCenter | TextFormatFlags.Right);
            };
            active.SelectedIndexChanged += (s, e) => { if (filling) return; A.ActivePackage = active.SelectedIndex <= 0 ? "" : active.Text; Changed(); };
            live.CheckedChanged += (s, e) => { if (filling || !live.Checked) return; A.Mode = AeroMode.RideHeightMap; Changed(); };
            fixedRb.CheckedChanged += (s, e) => { if (filling || !fixedRb.Checked) return; A.Mode = AeroMode.Fixed; Changed(); };
            rhF.ValueChanged += (s, e) => { if (filling) return; A.StaticFrontRH = (double)rhF.Value; Changed(); }; rhR.ValueChanged += (s, e) => { if (filling) return; A.StaticRearRH = (double)rhR.Value; Changed(); };
            var pkgButtons = Theme.Row(Theme.Btn("Upload AeroSim PDFs...", (s, e) => ImportPdfs(), true), Theme.Btn("New", (s, e) => NewPackage()),
                UiBits.Menu("More", ("Rename package...", RenamePackage), ("Duplicate package", DuplicatePackage), ("Delete package", DeletePackage), ("-", null),
                    ("Add a case by hand", AddCase), ("Import cases from CSV...", ImportCsv), ("Export cases to CSV...", ExportCsv), ("-", null), ("Fixed coefficients (no package)...", () => UiBits.Settings(this, "Fixed aero coefficients", new FixedView(this), Changed)),
                    ("Speed / ride-height dependence (maps or expressions)...", () => UiBits.Settings(this, "ClA, CdA and balance as a map or an expression", new SourcesView(this), Changed))));
            var left = Theme.Stack(Theme.Header("Packages"), pkgs, pkgButtons, pkgInfo,
                Theme.Header("Simulations use"), Theme.Row(active), Theme.Row(live), Theme.Row(fixedRb),
                Theme.Row(Theme.Lbl("Static ride height F"), rhF, Theme.Lbl("R"), rhR, Theme.Lbl("mm", Theme.Small, Theme.Muted)),
                UiBits.Hint("Ride heights in the CFD convention; 0 = the package's first (baseline) case. Body heave and pitch move the car around this point."),
                summary);
            // ---- cases grid
            foreach (var c in CaseCols) { if (c == "Use") cases.Columns.Add(Theme.Chk("use", "Use", 36)); else cases.Columns.Add(Theme.Col(c, c, c == "Case" ? 170 : c == "Description" ? 220 : c == "Source" ? 150 : 74, c.StartsWith("ClA") || c.StartsWith("CdA") || c == "L/D" || c == "Source", c.Contains("[") || c == "L/D" ? "G5" : null)); }
            cases.CurrentCellDirtyStateChanged += (s, e) => { if (cases.IsCurrentCellDirty && cases.CurrentCell is DataGridViewCheckBoxCell) cases.CommitEdit(DataGridViewDataErrorContexts.Commit); };
            cases.CellValueChanged += (s, e) => { if (!filling && e.RowIndex >= 0) CommitCase(e.RowIndex); };
            cases.SelectionChanged += (s, e) => { if (!filling) DrawParts(); };
            cases.SelectionMode = DataGridViewSelectionMode.FullRowSelect;
            var caseBar = Theme.Row(Theme.Btn("Upload AeroSim PDFs...", (s, e) => ImportPdfs(), true), Theme.Btn("Add case", (s, e) => AddCase()), Theme.Btn("Remove selected", (s, e) => RemoveCases()),
                Theme.Lbl("Edit ride heights, speed or forces in the table; ClA / CdA follow from the forces at the CFD density.", Theme.Small, Theme.Muted));
            var casePanel = new Panel { Dock = DockStyle.Fill }; casePanel.Controls.Add(cases); casePanel.Controls.Add(caseBar);
            // ---- parts
            partMode.SelectedIndexChanged += (s, e) => DrawParts();
            var partPanel = new Panel { Dock = DockStyle.Fill }; partPanel.Controls.Add(parts); partPanel.Controls.Add(Theme.Row(Theme.Lbl("Show", Theme.Bold), partMode, Theme.Lbl("Select one or more cases in the Cases tab.", Theme.Small, Theme.Muted)));
            // ---- map
            var mg = new TableLayoutPanel { Dock = DockStyle.Fill, ColumnCount = 2, RowCount = 2 };
            mg.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50)); mg.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 50)); mg.RowStyles.Add(new RowStyle(SizeType.Percent, 50)); mg.RowStyles.Add(new RowStyle(SizeType.Percent, 50));
            mg.Controls.Add(mapF, 0, 0); mg.Controls.Add(mapR, 1, 0); mg.Controls.Add(balF, 0, 1); mg.Controls.Add(dragP, 1, 1);
            var mapPanel = new Panel { Dock = DockStyle.Fill }; mapPanel.Controls.Add(mg); mapPanel.Controls.Add(mapNotes); mapNotes.Dock = DockStyle.Bottom;
            // ---- compare packages
            foreach (var c in new[] { "Package", "Cases", "ClA [m²]", "CdA [m²]", "L/D", "Front [%]", "dClA/dFRH [/mm]", "dClA/dRRH [/mm]", "Lap [s]", "Δ lap [s]", "Points", "Δ points", "Energy [kWh]" }) compare.Columns.Add(Theme.Col(c, c, c == "Package" ? 170 : 84, true));
            var compPanel = new Panel { Dock = DockStyle.Fill }; compPanel.Controls.Add(compare); compPanel.Controls.Add(compNotes); compNotes.Dock = DockStyle.Bottom;
            compPanel.Controls.Add(Theme.Row(Theme.Btn("Run lap time and points for every package", (s, e) => ComparePackages(), true), Theme.Lbl("Uses the sweep engine (15-DOF envelope + QSS on the racing line) and the Points estimator field.", Theme.Small, Theme.Muted)));
            tabs.Add("Cases", casePanel); tabs.Add("Part breakdown", partPanel); tabs.Add("Ride-height map", mapPanel); tabs.Add("Compare packages", compPanel);
            tabs.SelectedChanged += i => { if (i == 2) DrawMap(); if (i == 1) DrawParts(); };
            Controls.Add(Theme.Split(Orientation.Vertical, 380, left, tabs, true));
            // drag AeroSim PDFs anywhere onto the page
            AllowDrop = true; foreach (Control c in new Control[] { this, cases, pkgs, parts }) { c.AllowDrop = true; c.DragEnter += OnDragEnter; c.DragDrop += OnDragDrop; }
            S.Listen(this, AppState.On.Project, () => { if (Visible) OnShown(); });
        }

        sealed class FixedView
        {
            readonly AeroPage p; public FixedView(AeroPage p) { this.p = p; } AeroSetup A => p.A;
            [System.ComponentModel.DisplayName("ClA [m²]")] public double ClA { get => A.ClA; set => A.ClA = value; }
            [System.ComponentModel.DisplayName("CdA [m²]")] public double CdA { get => A.CdA; set => A.CdA = value; }
            [System.ComponentModel.DisplayName("Balance from the centre of pressure")] public bool BalanceFromCoP { get => A.BalanceFromCoP; set => A.BalanceFromCoP = value; }
            [System.ComponentModel.DisplayName("Front share (when not from CoP) [0-1]")] public double FrontShare { get => A.FrontShare; set => A.FrontShare = value; }
            [System.ComponentModel.DisplayName("Air density [kg/m³]")] public double Rho { get => A.Rho; set => A.Rho = value; }
            [System.ComponentModel.DisplayName("DRS CdA reduction [m²]")] public double Drs { get => A.DrsCdAReduction; set => A.DrsCdAReduction = value; }
        }

        /// <summary>ClA, CdA and front share as a value (the package / fixed number), a 1-D map over speed, or an expression of v, hf, hr and yaw.</summary>
        sealed class SourcesView : ISourceOwner
        {
            readonly AeroPage p; public SourcesView(AeroPage p) { this.p = p; } AeroSetup A => p.A; public object SourceOwner => A;
            const string Cat = "Sources (Value = use the package or fixed number)";
            [System.ComponentModel.Category(Cat), System.ComponentModel.DisplayName("ClA source"), System.ComponentModel.Description("Value, a 1-D map over speed [km/h], or an expression of v [km/h], hf / hr [mm] and yaw [deg]. Click ... to edit."),
             System.ComponentModel.Editor(typeof(SourceEditor), typeof(System.Drawing.Design.UITypeEditor)), System.ComponentModel.TypeConverter(typeof(SourceConverter))]
            public ParamSource ClASource { get => A.ClASource; set => A.ClASource = value ?? new ParamSource(); }
            [System.ComponentModel.Category(Cat), System.ComponentModel.DisplayName("CdA source"), System.ComponentModel.Description("Value, a 1-D map over speed [km/h], or an expression of v, hf, hr and yaw."),
             System.ComponentModel.Editor(typeof(SourceEditor), typeof(System.Drawing.Design.UITypeEditor)), System.ComponentModel.TypeConverter(typeof(SourceConverter))]
            public ParamSource CdASource { get => A.CdASource; set => A.CdASource = value ?? new ParamSource(); }
            [System.ComponentModel.Category(Cat), System.ComponentModel.DisplayName("Front share source"), System.ComponentModel.Description("Aero balance (front share, 0-1) as a value, a map over speed or an expression."),
             System.ComponentModel.Editor(typeof(SourceEditor), typeof(System.Drawing.Design.UITypeEditor)), System.ComponentModel.TypeConverter(typeof(SourceConverter))]
            public ParamSource BalanceSource { get => A.BalanceSource; set => A.BalanceSource = value ?? new ParamSource(); }
            [System.ComponentModel.Category("Summary"), System.ComponentModel.DisplayName("Reference speed for the summary numbers [km/h]")] public double RefSpeed { get => A.SourceRefSpeedKmh; set => A.SourceRefSpeedKmh = Math.Max(1, value); }
        }

        public void OnShown() { FillPackages(); ShowPackage(); }
        void OnDragEnter(object s, DragEventArgs e) { if (e.Data.GetDataPresent(DataFormats.FileDrop) && ((string[])e.Data.GetData(DataFormats.FileDrop)).Any(x => x.EndsWith(".pdf", StringComparison.OrdinalIgnoreCase))) e.Effect = DragDropEffects.Copy; }
        void OnDragDrop(object s, DragEventArgs e) { var fs = ((string[])e.Data.GetData(DataFormats.FileDrop)).Where(x => x.EndsWith(".pdf", StringComparison.OrdinalIgnoreCase)).ToArray(); if (fs.Length > 0) ImportPdfFiles(fs, true); }
        AeroPackage Cur => pkgs.SelectedIndex >= 0 && pkgs.SelectedIndex < A.Packages.Count ? A.Packages[pkgs.SelectedIndex] : null;
        void Changed() { S.MarkVehicleChanged(false); FillActive(); UpdateSummary(); pkgs.Invalidate(); if (tabs.SelectedIndex == 2) DrawMap(); }

        void FillPackages()
        {
            filling = true;
            try
            {
                var sel = Cur?.Name; pkgs.Items.Clear(); foreach (var p in A.Packages) pkgs.Items.Add(p.Name);
                int i = A.Packages.FindIndex(p => p.Name == sel); if (i < 0) i = A.Packages.FindIndex(p => p.Name == A.ActivePackage); if (i < 0 && A.Packages.Count > 0) i = 0; pkgs.SelectedIndex = i;
            }
            finally { filling = false; }
            FillActive();
        }
        void FillActive()
        {
            filling = true;
            try
            {
                active.Items.Clear(); active.Items.Add("Fixed coefficients (no package)"); foreach (var p in A.Packages) active.Items.Add(p.Name);
                int i = A.Packages.FindIndex(p => p.Name == A.ActivePackage); active.SelectedIndex = i + 1;
                live.Checked = A.Mode == AeroMode.RideHeightMap; fixedRb.Checked = A.Mode == AeroMode.Fixed; live.Enabled = fixedRb.Enabled = A.Package != null;
                rhF.Value = (decimal)Stats.Clamp(A.StaticFrontRH, 0, 500); rhR.Value = (decimal)Stats.Clamp(A.StaticRearRH, 0, 500);
            }
            finally { filling = false; }
            UpdateSummary();
        }
        void UpdateSummary()
        {
            var d = VehicleDerived.Compute(S.Vehicle); var n = A.Nominal(1 - d.AeroRearFraction); var m = A.Map();
            summary.Heading = "Car runs"; summary.Value = A.Package?.Name ?? "Fixed coefficients"; summary.Caption = A.Package == null ? "no package selected" : A.Live ? $"ride-height map, {m.Cases} case{(m.Cases == 1 ? "" : "s")}" : "fixed at the static ride heights";
            summary.Lines = new List<(string, string)> { ("ClA / CdA", $"{n.ClA:F3} / {n.CdA:F3} m²"), ("L / D", n.CdA > 0 ? $"{n.ClA / n.CdA:F2}" : "-"), ("Front balance", $"{100 * n.FrontShare:F1} %"), ("Downforce @ 60 km/h", $"{0.5 * A.Rho * Math.Pow(60 / 3.6, 2) * n.ClA:F0} N") };
            if (m != null && (m.UseF || m.UseR)) { var sl = m.Slopes(m.F0, m.R0); summary.Lines.Add(("dClA per mm F / R", $"{sl.dClAdF:+0.0000;-0.0000} / {sl.dClAdR:+0.0000;-0.0000}")); }
            summary.Invalidate();
        }

        void ShowPackage()
        {
            var p = Cur; filling = true;
            try
            {
                cases.Rows.Clear();
                if (p != null)
                    foreach (var c in p.Cases)
                    {
                        int i = cases.Rows.Add(c.Enabled, c.Label, c.Speed, c.FrontRH, c.RearRH, c.Yaw, c.Steer, c.Radius, Math.Round(c.DragN, 3), Math.Round(c.DownforceN, 3), Math.Round(100 * c.FrontShare, 2), Math.Round(c.ClA, 4), Math.Round(c.CdA, 4), Math.Round(c.LoverD, 3), c.Description, c.Source);
                        cases.Rows[i].Tag = c;
                    }
                pkgInfo.Text = p == null ? "No packages yet. Upload AeroSim result PDFs to create one (each PDF page is a case)." : $"{p.Name}: {p.Cases.Count} case(s), CFD density {p.CfdRho:F3} kg/m³. {(p.Name == A.ActivePackage ? "Used by the simulations." : "Not used - pick it under 'Simulations use'.")}";
            }
            finally { filling = false; }
            DrawParts(); if (tabs.SelectedIndex == 2) DrawMap();
        }

        void CommitCase(int row)
        {
            var r = cases.Rows[row]; if (!(r.Tag is AeroCase c) || Cur == null) return;
            double N(int i, double def) => Fmt.Parse(Convert.ToString(r.Cells[i].Value, System.Globalization.CultureInfo.InvariantCulture), def);
            c.Enabled = r.Cells[0].Value is bool b && b; c.Name = Convert.ToString(r.Cells[1].Value) ?? c.Name;
            c.Speed = N(2, c.Speed); c.FrontRH = N(3, c.FrontRH); c.RearRH = N(4, c.RearRH); c.Yaw = N(5, c.Yaw); c.Steer = N(6, c.Steer); c.Radius = N(7, c.Radius);
            c.DragN = N(8, c.DragN); double down = N(9, c.DownforceN), fr = N(10, 100 * c.FrontShare) / 100;
            c.DownforceN = down; c.FrontDownforceN = down * fr; c.RearDownforceN = down - c.FrontDownforceN; c.Description = Convert.ToString(r.Cells[14].Value) ?? "";
            c.Derive(Cur.CfdRho);
            filling = true; r.Cells[11].Value = Math.Round(c.ClA, 4); r.Cells[12].Value = Math.Round(c.CdA, 4); r.Cells[13].Value = Math.Round(c.LoverD, 3); filling = false;
            Changed();
        }

        // ------------------------------------------------------------------ package management
        string UniqueName(string n) { var b = n; int k = 2; while (A.Packages.Any(p => p.Name == n)) n = $"{b} ({k++})"; return n; }
        void NewPackage() { var n = Prompt("New aero package", "Name:", UniqueName("Package " + (A.Packages.Count + 1))); if (n == null) return; A.Packages.Add(new AeroPackage { Name = UniqueName(n), ClA = A.ClA, CdA = A.CdA, FrontShare = A.FrontShare }); S.MarkVehicleChanged(false); FillPackages(); pkgs.SelectedIndex = A.Packages.Count - 1; }
        void RenamePackage()
        {
            var p = Cur; if (p == null) return; var n = Prompt("Rename package", "Name:", p.Name); if (n == null || n == p.Name) return; n = UniqueName(n);
            bool act = A.ActivePackage == p.Name; p.Name = n; if (act) A.ActivePackage = n; S.MarkVehicleChanged(false); FillPackages();
        }
        void DuplicatePackage() { var p = Cur; if (p == null) return; var q = Json.Clone(p); q.Name = UniqueName(p.Name + " copy"); A.Packages.Add(q); S.MarkVehicleChanged(false); FillPackages(); pkgs.SelectedIndex = A.Packages.Count - 1; }
        void DeletePackage()
        {
            var p = Cur; if (p == null) return; if (MessageBox.Show(this, $"Delete package '{p.Name}' and its {p.Cases.Count} case(s)?", "Delete", MessageBoxButtons.OKCancel, MessageBoxIcon.Warning) != DialogResult.OK) return;
            A.Packages.Remove(p); if (A.ActivePackage == p.Name) A.ActivePackage = ""; S.MarkVehicleChanged(false); FillPackages(); ShowPackage();
        }
        void AddCase()
        {
            if (Cur == null) NewPackage(); var p = Cur; if (p == null) return;
            var c = new AeroCase { Name = "Case " + (p.Cases.Count + 1), Speed = 15, FrontRH = p.Cases.FirstOrDefault()?.FrontRH ?? 50, RearRH = p.Cases.FirstOrDefault()?.RearRH ?? 60, Source = "typed in" };
            double q = 0.5 * p.CfdRho * c.Speed * c.Speed; c.DownforceN = q * (p.ClA > 0 ? p.ClA : 3); c.DragN = q * (p.CdA > 0 ? p.CdA : 1.2); c.FrontDownforceN = c.DownforceN * 0.45; c.RearDownforceN = c.DownforceN * 0.55; c.Derive(p.CfdRho);
            p.Cases.Add(c); S.MarkVehicleChanged(false); ShowPackage(); tabs.SelectedIndex = 0;
        }
        void RemoveCases()
        {
            var p = Cur; if (p == null) return; var sel = cases.SelectedRows.Cast<DataGridViewRow>().Select(r => r.Tag as AeroCase).Where(c => c != null).ToList(); if (sel.Count == 0) return;
            foreach (var c in sel) p.Cases.Remove(c); S.MarkVehicleChanged(false); ShowPackage();
        }

        /// <summary>Uploads AeroSim result PDFs into the selected package (or a new one named after the first case).</summary>
        public void ImportPdfs()
        {
            using (var d = new OpenFileDialog { Filter = "AeroSim result PDF|*.pdf|All files|*.*", Multiselect = true, Title = "Upload AeroSim result summaries" })
                if (d.ShowDialog(this) == DialogResult.OK) ImportPdfFiles(d.FileNames, true);
        }
        /// <summary>Imports AeroSim PDFs (also used by drag and drop and the --import command-line option).</summary>
        public void ImportPdfFiles(string[] files, bool interactive)
        {
            {
                var target = Cur; var notes = new List<string>(); var got = new List<AeroCase>();
                foreach (var fn in files)
                {
                    try { got.AddRange(AeroSimPdf.Read(fn, target?.CfdRho ?? 1.225, notes)); }
                    catch (Exception ex) { notes.Add($"{Path.GetFileName(fn)}: could not read ({ex.Message})."); }
                }
                if (got.Count == 0) { if (interactive) MessageBox.Show(this, "No cases found.\n\n" + string.Join("\n", notes), "Upload", MessageBoxButtons.OK, MessageBoxIcon.Warning); else F.Status("No AeroSim cases found."); return; }
                if (target == null || (interactive && target.Cases.Count > 0 && MessageBox.Show(this, $"Add {got.Count} case(s) to '{target.Name}'?\n\nYes = add to this package (one map)\nNo = create a new package", "Upload", MessageBoxButtons.YesNo) == DialogResult.No))
                {
                    var nm = got[0].Description != "" ? got[0].Description : got[0].Label; if (nm.Length > 40) nm = nm.Substring(0, 40);
                    target = new AeroPackage { Name = UniqueName(nm) }; A.Packages.Add(target);
                }
                foreach (var c in got) { c.Derive(target.CfdRho); target.Cases.Add(c); }
                var n0 = target.Cases[0]; target.ClA = n0.ClA; target.CdA = n0.CdA; target.FrontShare = n0.FrontShare;
                bool makeActive = string.IsNullOrEmpty(A.ActivePackage);
                if (makeActive) A.ActivePackage = target.Name;
                S.MarkVehicleChanged(false); FillPackages(); pkgs.SelectedIndex = A.Packages.IndexOf(target); ShowPackage(); tabs.SelectedIndex = 0;
                var sb = new StringBuilder($"Added {got.Count} case(s) to '{target.Name}'.");
                foreach (var c in got) sb.Append($"\n  {c.Label}: ClA {c.ClA:F3} m², CdA {c.CdA:F3} m², front {100 * c.FrontShare:F1} %, RH {c.FrontRH:F1} / {c.RearRH:F1} mm at {c.Speed:F2} m/s");
                if (makeActive) sb.Append($"\n\nThe car now uses '{target.Name}'.");
                if (notes.Count > 0) sb.Append("\n\nNotes:\n" + string.Join("\n", notes.Take(12)));
                if (interactive) MessageBox.Show(this, sb.ToString(), "AeroSim upload", MessageBoxButtons.OK, MessageBoxIcon.Information); else F.Status(sb.ToString().Split('\n')[0]);
            }
        }

        void ImportCsv()
        {
            using (var d = new OpenFileDialog { Filter = "CSV|*.csv|All|*.*" })
            {
                if (d.ShowDialog(this) != DialogResult.OK) return; if (Cur == null) NewPackage(); var p = Cur; if (p == null) return;
                try
                {
                    var lines = File.ReadAllLines(d.FileName).Where(l => l.Trim() != "").ToList(); var h = lines[0].Split(',').Select(x => x.Trim().ToLowerInvariant()).ToList(); int n = 0;
                    int I(params string[] keys) => h.FindIndex(x => keys.Any(k => x.StartsWith(k)));
                    int iN = I("case", "name"), iV = I("speed", "velocity", "v"), iF = I("front rh", "frh", "fr-rh", "front ride"), iR = I("rear rh", "rrh", "rr-rh", "rear ride"), iY = I("yaw"), iD = I("drag"), iL = I("downforce", "down"), iB = I("front [%]", "front", "bal"), iCl = I("cla", "cl"), iCd = I("cda", "cd");
                    foreach (var l in lines.Skip(1))
                    {
                        var c = l.Split(','); double G(int i, double def) => i >= 0 && i < c.Length ? Fmt.Parse(c[i], def) : def;
                        var ac = new AeroCase { Name = iN >= 0 && iN < c.Length ? c[iN].Trim() : $"Case {p.Cases.Count + 1}", Speed = G(iV, 15), FrontRH = G(iF, 0), RearRH = G(iR, 0), Yaw = G(iY, 0), Source = Path.GetFileName(d.FileName) };
                        double q = 0.5 * p.CfdRho * ac.Speed * ac.Speed, bal = G(iB, 45); if (bal > 1.5) bal /= 100;
                        ac.DownforceN = iL >= 0 ? G(iL, 0) : G(iCl, 0) * q; ac.DragN = iD >= 0 ? G(iD, 0) : G(iCd, 0) * q; ac.FrontDownforceN = ac.DownforceN * bal; ac.RearDownforceN = ac.DownforceN - ac.FrontDownforceN; ac.Derive(p.CfdRho);
                        p.Cases.Add(ac); n++;
                    }
                    S.MarkVehicleChanged(false); ShowPackage(); F.Status($"Imported {n} case(s).");
                }
                catch (Exception ex) { MessageBox.Show(this, "Could not read the CSV:\n" + ex.Message, "Import", MessageBoxButtons.OK, MessageBoxIcon.Error); }
            }
        }
        void ExportCsv()
        {
            var p = Cur; if (p == null) return;
            using (var d = new SaveFileDialog { Filter = "CSV|*.csv", FileName = p.Name + " cases.csv" })
            {
                if (d.ShowDialog(this) != DialogResult.OK) return; var sb = new StringBuilder("case,speed,front rh,rear rh,yaw,steer,radius,drag,downforce,front [%],ClA,CdA,description\n");
                foreach (var c in p.Cases) sb.AppendLine(string.Join(",", new[] { c.Label.Replace(",", " "), Fmt.G(c.Speed), Fmt.G(c.FrontRH), Fmt.G(c.RearRH), Fmt.G(c.Yaw), Fmt.G(c.Steer), Fmt.G(c.Radius), Fmt.G(c.DragN), Fmt.G(c.DownforceN), Fmt.G(100 * c.FrontShare), Fmt.G(c.ClA), Fmt.G(c.CdA), (c.Description ?? "").Replace(",", " ") }));
                File.WriteAllText(d.FileName, sb.ToString()); F.Status("Exported " + d.FileName);
            }
        }

        // ------------------------------------------------------------------ charts
        void DrawParts()
        {
            parts.Clear(); var sel = cases.SelectedRows.Cast<DataGridViewRow>().Select(r => r.Tag as AeroCase).Where(c => c != null && c.Parts.Count > 0).OrderBy(c => Cur?.Cases.IndexOf(c) ?? 0).ToList();
            if (sel.Count == 0 && Cur != null) sel = Cur.Cases.Where(c => c.Parts.Count > 0).Take(1).ToList();
            if (sel.Count == 0) { parts.Invalidate(); return; }
            var names = sel.SelectMany(c => c.Parts.Select(q => q.Name)).Distinct().ToList(); parts.Categories = names;
            double V(AeroCase c, string n, bool drag) { var q = c.Parts.FirstOrDefault(x => x.Name == n); return q == null ? 0 : drag ? q.DragN : q.DownforceN; }
            if (partMode.SelectedIndex == 1 && Cur != null && Cur.Cases.Count > 1)
            {
                var b = Cur.Cases[0]; parts.Title = $"Change vs '{b.Label}'";
                foreach (var c in sel.Where(c => c != b).Take(4)) { int k = sel.IndexOf(c); parts.Series.Add(($"{c.Label}: Δ downforce", names.Select(n => V(c, n, false) - V(b, n, false)).ToArray(), Theme.S(2 * k))); parts.Series.Add(($"{c.Label}: Δ drag", names.Select(n => V(c, n, true) - V(b, n, true)).ToArray(), Theme.S(2 * k + 1))); }
            }
            else
            {
                var c = sel[0]; parts.Title = $"{c.Label}: downforce and drag by part (total {c.DownforceN:F1} N down, {c.DragN:F1} N drag at {c.Speed:F2} m/s)";
                parts.Series.Add(("Downforce", names.Select(n => V(c, n, false)).ToArray(), Theme.Accent)); parts.Series.Add(("Drag", names.Select(n => V(c, n, true)).ToArray(), Theme.Contrast));
            }
            parts.Invalidate();
        }

        void DrawMap()
        {
            foreach (var pc in new[] { mapF, mapR, balF, dragP }) pc.Clear();
            var p = Cur; if (p == null || p.Cases.Count == 0) { mapNotes.Text = ""; return; }
            var m = AeroMap.Fit(p, p.Name == A.ActivePackage ? A.StaticFrontRH : 0, p.Name == A.ActivePackage ? A.StaticRearRH : 0); var act = p.Active.ToList();
            if (m == null) { mapNotes.Text = "No enabled cases."; return; }
            double fLo = Math.Min(m.FMin, m.F0) - 10, fHi = Math.Max(m.FMax, m.F0) + 10, rLo = Math.Min(m.RMin, m.R0) - 10, rHi = Math.Max(m.RMax, m.R0) + 10;
            var fx = Interp.Linspace(fLo, fHi, 41); var rx = Interp.Linspace(rLo, rHi, 41);
            mapF.Add("cases", act.Select(c => c.FrontRH).ToArray(), act.Select(c => c.ClA).ToArray(), Theme.Contrast, SeriesStyle.Points).MarkerSize = 7;
            mapF.Add($"map at rear RH {m.R0:F0} mm", fx, fx.Select(x => m.Eval(x, m.R0).ClA).ToArray(), Theme.Accent, SeriesStyle.Line, 2); mapF.RefV(m.F0, "static");
            mapR.Add("cases", act.Select(c => c.RearRH).ToArray(), act.Select(c => c.ClA).ToArray(), Theme.Contrast, SeriesStyle.Points).MarkerSize = 7;
            mapR.Add($"map at front RH {m.F0:F0} mm", rx, rx.Select(x => m.Eval(m.F0, x).ClA).ToArray(), Theme.Accent, SeriesStyle.Line, 2); mapR.RefV(m.R0, "static");
            balF.Add("cases vs front RH", act.Select(c => c.FrontRH).ToArray(), act.Select(c => 100 * c.FrontShare).ToArray(), Theme.Contrast, SeriesStyle.Points).MarkerSize = 7;
            balF.Add("map vs front RH", fx, fx.Select(x => 100 * m.Eval(x, m.R0).FrontShare).ToArray(), Theme.Accent, SeriesStyle.Line, 2);
            balF.Add("map vs rear RH", rx, rx.Select(x => 100 * m.Eval(m.F0, x).FrontShare).ToArray(), Theme.S(2), SeriesStyle.Line, 2).Dashed = true;
            dragP.Add("cases vs front RH", act.Select(c => c.FrontRH).ToArray(), act.Select(c => c.CdA).ToArray(), Theme.Contrast, SeriesStyle.Points).MarkerSize = 7;
            dragP.Add("map vs front RH", fx, fx.Select(x => m.Eval(x, m.R0).CdA).ToArray(), Theme.Accent, SeriesStyle.Line, 2);
            dragP.Add("map vs rear RH", rx, rx.Select(x => m.Eval(m.F0, x).CdA).ToArray(), Theme.S(2), SeriesStyle.Line, 2).Dashed = true;
            var sl = m.Slopes(m.F0, m.R0);
            mapNotes.Text = string.Join(" ", m.Notes) + $"  At the static heights ({m.F0:F1} / {m.R0:F1} mm): dClA/dFRH {sl.dClAdF:+0.0000;-0.0000} /mm, dClA/dRRH {sl.dClAdR:+0.0000;-0.0000} /mm, d(front %)/dFRH {100 * sl.dBaldF:+0.00;-0.00} /mm. Fit residual {m.RmsClA:F4} m² (ClA). Heights outside the cases are held at the nearest case + 5 mm.";
        }

        void ComparePackages()
        {
            if (A.Packages.Count == 0) { MessageBox.Show(this, "Upload AeroSim PDFs or create packages first.", "Compare"); return; }
            var proj = Json.Clone(S.Project); var auto = S.Track(); var line = S.Lap?.Plan?.Line;
            var st = new SweepSettings(); st.Dims.Add(new SweepDim { Key = "aero_package", Choices = A.Packages.Select(p => p.Name).ToList() });
            F.Run("Aero package comparison", (p, ct) => Sweep.Run(proj, auto, line, st, p, ct), r =>
            {
                compare.Rows.Clear(); var b = r.Baseline;
                foreach (var run in r.Runs)
                {
                    var name = run.Values["aero_package"] as string; var pk = A.Packages.FirstOrDefault(q => q.Name == name); var m = pk != null ? AeroMap.Fit(pk, 0, 0) : null;
                    var n = m != null ? m.Eval(m.F0, m.R0) : new AeroCoeffs { ClA = pk?.ClA ?? 0, CdA = pk?.CdA ?? 0, FrontShare = pk?.FrontShare ?? 0 }; var sl = m != null && (m.UseF || m.UseR) ? m.Slopes(m.F0, m.R0) : default((double, double, double, double, double, double));
                    double G(string k) => run.M.TryGetValue(k, out var v) ? v : double.NaN;
                    int i = compare.Rows.Add(name, pk?.Cases.Count ?? 0, Fmt.F(n.ClA, 3), Fmt.F(n.CdA, 3), n.CdA > 0 ? Fmt.F(n.ClA / n.CdA, 2) : "-", Fmt.F(100 * n.FrontShare, 1), m != null && m.UseF ? Fmt.F(sl.Item1, 4) : "-", m != null && m.UseR ? Fmt.F(sl.Item2, 4) : "-",
                        run.Error != null ? "DNF" : Fmt.F(G("lap"), 3), Fmt.F(G("dlap"), 3), Fmt.F(G("points"), 1), Fmt.F(G("dpoints"), 1), Fmt.F(G("energy"), 2));
                    if (name == A.ActivePackage) compare.Rows[i].DefaultCellStyle.Font = Theme.Bold;
                }
                var best = r.Runs.Where(q => q.Error == null && q.M.ContainsKey("points")).OrderByDescending(q => q.M["points"]).FirstOrDefault();
                compNotes.Text = $"Baseline = the car as it is now ({A.Describe()}), lap {Fmt.F(b.M.TryGetValue("lap", out var bl) ? bl : double.NaN, 3)} s. " + (best != null ? $"Most points: {best.Values["aero_package"]} ({best.M["points"]:F1} pts). " : "") + string.Join(" ", r.Notes);
                S.Sweep = r; tabs.SelectedIndex = 3;
            });
        }

        static string Prompt(string title, string label, string value)
        {
            using (var f = new Form { Text = title, Width = Theme.Px(380), Height = Theme.Px(150), StartPosition = FormStartPosition.CenterParent, FormBorderStyle = FormBorderStyle.FixedDialog, MinimizeBox = false, MaximizeBox = false, Font = Theme.UiFont })
            {
                var tb = new TextBox { Text = value, Left = Theme.Px(12), Top = Theme.Px(34), Width = Theme.Px(340) }; var l = new Label { Text = label, Left = Theme.Px(12), Top = Theme.Px(12), AutoSize = true };
                var ok = new Button { Text = "OK", DialogResult = DialogResult.OK, Left = Theme.Px(196), Top = Theme.Px(68), Width = Theme.Px(75) }; var ca = new Button { Text = "Cancel", DialogResult = DialogResult.Cancel, Left = Theme.Px(277), Top = Theme.Px(68), Width = Theme.Px(75) };
                f.Controls.AddRange(new Control[] { l, tb, ok, ca }); f.AcceptButton = ok; f.CancelButton = ca; UiBits.Dialog(f);
                return f.ShowDialog() == DialogResult.OK && tb.Text.Trim() != "" ? tb.Text.Trim() : null;
            }
        }
    }
}
