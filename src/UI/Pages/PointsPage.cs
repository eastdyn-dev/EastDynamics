// EastDynamics - FSAE points estimator: every car editable (parameters x cars grid), editable field, Excel mass
// import / export, competition scoring, points sensitivity with the point-mass model or the 15-DOF model
// (envelope + QSS on the racing line, or the full transient), and 2-D parameter maps.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using System.Windows.Forms;
using EastLap.Analysis;
using EastLap.Core;
using EastLap.IO;
using EastLap.PointMass;

namespace EastLap.UI
{
    public sealed class PointsPage : UserControl, IPage
    {
        public string Title => "Points estimator";
        readonly MainForm F; AppState S => F.S; PmState P => S.Project.PointEstimator;
        readonly DataGridView cars = Theme.Grid(), field = Theme.Grid(), comp = Theme.Grid(true);
        readonly PlotControl sens = new PlotControl { Dock = DockStyle.Fill, Title = "Points sensitivity", XLabel = "Parameter", YLabel = "Points change" };
        readonly DataGridView sensTable = Theme.Grid(true);
        readonly HeatMap heat = new HeatMap { Dock = DockStyle.Fill };
        readonly ComboBox engine = Theme.Combo(new[] { "Point mass (fast)", "15-DOF envelope + speed plan on the line", "15-DOF lap with the driver (slow)" }, 0, 250), car = Theme.Combo(new string[0], 0, 200);
        static readonly string[] MetricKeys = PmStudies.MapMetrics.Keys.ToArray();
        readonly ComboBox mx = Theme.Combo(PmData.Keys.Select(k => PmData.Info[k].label), 0, 250), my = Theme.Combo(PmData.Keys.Select(k => PmData.Info[k].label), Array.IndexOf(PmData.Keys, "CdA"), 250), metric = Theme.Combo(MetricKeys.Select(k => PmStudies.MapMetrics[k]), 0, 190);
        readonly NumericUpDown pct = Theme.Num(10, 0.5, 100, 1), xr = Theme.Num(20, 1, 100, 0), yr = Theme.Num(20, 1, 100, 0), mn = Theme.Num(7, 3, 21, 0);
        readonly TextBox notes = Theme.Notes(80);
        readonly DataGridViewComboBoxColumn standIn = new DataGridViewComboBoxColumn { Name = "car", HeaderText = "Stand-in car (when simulated)", Width = Theme.Px(200), FlatStyle = FlatStyle.Flat };
        bool loading;

        public PointsPage(MainForm f)
        {
            F = f;
            cars.CellEndEdit += (s, e) => CommitCars(); cars.CurrentCellDirtyStateChanged += (s, e) => { if (cars.IsCurrentCellDirty && cars.CurrentCell is DataGridViewCheckBoxCell) cars.CommitEdit(DataGridViewDataErrorContexts.Commit); };
            cars.CellValueChanged += (s, e) => { if (!loading && e.RowIndex >= 0 && cars.Rows[e.RowIndex].Cells[e.ColumnIndex] is DataGridViewCheckBoxCell) CommitCars(); };
            foreach (var c in new[] { "Team", "Accel [s]", "Skidpad [s]", "Autocross [s]", "Endurance [s]", "Energy [kWh]" }) field.Columns.Add(Theme.Col(c, c, c == "Team" ? 200 : 90, false, c == "Team" ? null : "G6"));
            field.Columns.Add(Theme.Chk("sim", "Simulate", 64)); field.Columns.Add(standIn);
            field.Columns.Add(Theme.Col("share", "Endurance done (0-1, 0 = from time)", 110, false, "G4")); field.AllowUserToAddRows = true; field.AllowUserToDeleteRows = true;
            field.CellEndEdit += (s, e) => CommitField(); field.UserDeletedRow += (s, e) => CommitField(); field.CurrentCellDirtyStateChanged += (s, e) => { if (field.IsCurrentCellDirty && field.CurrentCell is DataGridViewCheckBoxCell) field.CommitEdit(DataGridViewDataErrorContexts.Commit); };
            field.CellValueChanged += (s, e) => { if (!loading && (e.ColumnIndex == 6 || e.ColumnIndex == 7)) CommitField(); };
            foreach (var c in new[] { "Rank", "Team", "Accel [s]", "Skidpad [s]", "Autocross [s]", "Endurance [s]", "Energy [kWh]", "Accel points", "Skidpad points", "Autocross points", "Endurance points", "Efficiency points", "Total points" }) comp.Columns.Add(Theme.Col(c, c, c == "Team" ? 200 : c == "Rank" ? 50 : 96, true, c == "Team" || c == "Rank" ? null : "F2"));
            foreach (var c in new[] { "Parameter", "Step", "Total", "Accel", "Skidpad", "Autocross", "Endurance", "Efficiency" }) sensTable.Columns.Add(Theme.Col(c, c, c == "Parameter" ? 130 : 76, true, c == "Parameter" ? null : "F2"));
            var carBtns = Theme.Row(Theme.Btn("Add car (copy)", (s, e) => AddCar()), Theme.Btn("Remove car", (s, e) => RemoveCar()), Theme.Btn("Rename car", (s, e) => RenameCar()), Theme.Btn("New season names...", (s, e) => SeasonRename()),
                                    Theme.Btn("Import Excel...", (s, e) => Import(), true), Theme.Btn("Export Excel / template...", (s, e) => Export()), Theme.Btn("Clear...", (s, e) => { if (MessageBox.Show(this, "Remove every car and the whole field? (The options are kept.)", "Clear", MessageBoxButtons.OKCancel) == DialogResult.OK) { var o = P.Options; S.Project.PointEstimator = PmState.Default(); S.Project.PointEstimator.Options = o; S.Dirty = true; Fill(); } }));
            var runBtns = Theme.Row(Theme.Btn("Run competition", (s, e) => Competition(), true), Theme.Lbl("Engine"), engine, Theme.Lbl("Car"), car, Theme.Lbl("Step %"), pct, Theme.Btn("Sensitivity", (s, e) => Sensitivity(), true));
            var mapBtns = Theme.Row(Theme.Lbl("Map: across"), mx, Theme.Lbl("+/- %"), xr, Theme.Lbl("up"), my, Theme.Lbl("+/- %"), yr, Theme.Lbl("Points per axis"), mn, Theme.Lbl("Result"), metric, Theme.Btn("Run map", (s, e) => Map()));
            var opts = Props.Grid(P.Options, () => S.Dirty = true);
            var tabs = new SegTabs();
            void T(string n, Control c) => tabs.Add(n, c);
            var carPanel = new Panel { Dock = DockStyle.Fill }; carPanel.Controls.Add(cars); carPanel.Controls.Add(Theme.Row(Theme.Lbl("Every car is editable, one column per car: type in the Name row to rename (field links follow). 'Reference' cars stand in for field teams marked Simulate (pick the car on the Field tab); non-reference cars in competition are scored as ours. 'New season names' renames everything at once (e.g. 24 -> 25). Import an Excel sheet named Cars (Name, Reference, then the parameter names as headers) and/or Field.", Theme.Small, Theme.Muted)));
            T("Cars", carPanel); T("Field", field); T("Options", opts); T("Competition", comp);
            var sp = new Panel { Dock = DockStyle.Fill }; sp.Controls.Add(Theme.Split(Orientation.Vertical, 700, sens, sensTable, false)); T("Sensitivity", sp);
            T("Map", heat);
            Controls.Add(tabs); Controls.Add(notes); Controls.Add(mapBtns); Controls.Add(runBtns); Controls.Add(carBtns);
            notes.Dock = DockStyle.Bottom;
            S.Listen(this, AppState.On.Project, () => { opts.SelectedObject = P.Options; Fill(); });
            Fill();
        }
        public void OnShown() { }

        void Fill()
        {
            loading = true;
            cars.Columns.Clear(); cars.Rows.Clear();
            cars.Columns.Add(Theme.Col("key", "Key", 50, true)); cars.Columns.Add(Theme.Col("param", "Parameter", 300, true)); cars.Columns.Add(Theme.Col("unit", "Unit", 60, true));
            cars.Columns[0].Visible = false;   // the short key stays as the row's tag; people see the full name
            foreach (var c in P.Cars) cars.Columns.Add(Theme.Col("car" + cars.Columns.Count, c.Name, 110, false, "G6"));
            int rn = cars.Rows.Add(new object[] { "", "Name (type to rename)", "" }.Concat(P.Cars.Select(c => (object)c.Name)).ToArray()); cars.Rows[rn].Tag = "name";
            cars.Rows[rn].DefaultCellStyle.Font = Theme.Bold; cars.Rows[rn].DefaultCellStyle.BackColor = Theme.Highlight2;
            int r0 = cars.Rows.Add("", "In competition", ""); int r1 = cars.Rows.Add("", "Reference (field stand-in)", ""); cars.Rows[r0].Tag = "comp"; cars.Rows[r1].Tag = "ref";
            for (int j = 0; j < P.Cars.Count; j++) { cars.Rows[r0].Cells[3 + j] = new DataGridViewCheckBoxCell { Value = P.Cars[j].InCompetition }; cars.Rows[r1].Cells[3 + j] = new DataGridViewCheckBoxCell { Value = P.Cars[j].Reference }; }
            foreach (var k in PmData.Keys) { var i = PmData.Info[k]; var row = new object[] { k, i.label, i.unit }.Concat(P.Cars.Select(c => (object)c[k])).ToArray(); int ri = cars.Rows.Add(row); cars.Rows[ri].Tag = k; cars.Rows[ri].Cells[1].ToolTipText = i.hint; }
            standIn.Items.Clear(); standIn.Items.Add(""); foreach (var c in P.Cars.Where(c => c.Reference)) standIn.Items.Add(c.Name);
            field.Rows.Clear();
            foreach (var fr in P.Field)
            {
                var link = string.IsNullOrWhiteSpace(fr.Car) ? (P.Cars.Any(c => c.Reference && c.Name == fr.Name) ? fr.Name : "") : fr.Car;
                if (!standIn.Items.Contains(link)) standIn.Items.Add(link);
                int fi = field.Rows.Add(fr.Name, fr.Acc, fr.Skid, fr.Auto, fr.End, fr.E, fr.Simulate, link, fr.EndShare); field.Rows[fi].Tag = fr;
            }
            var sel = car.Text; car.Items.Clear(); foreach (var c in P.Cars.Where(c => !c.Reference)) car.Items.Add(c.Name); if (car.Items.Count > 0) car.SelectedIndex = car.Items.Contains(sel) ? car.Items.IndexOf(sel) : 0;
            loading = false;
        }
        void CommitCars()
        {
            if (loading) return;
            bool renamed = false;
            for (int j = 0; j < P.Cars.Count; j++)
            {
                var c = P.Cars[j]; int col = 3 + j;
                foreach (DataGridViewRow row in cars.Rows)
                {
                    var tag = row.Tag as string; var val = row.Cells[col].Value;
                    if (tag == "name") { var n = Convert.ToString(val)?.Trim(); if (!string.IsNullOrEmpty(n) && n != c.Name) { PmStudies.RenameCar(P, c, n); renamed = true; } }
                    else if (tag == "comp") c.InCompetition = val is bool a && a;
                    else if (tag == "ref") c.Reference = val is bool b && b;
                    else if (tag != null) { double v = Fmt.Parse(Convert.ToString(val, System.Globalization.CultureInfo.InvariantCulture)); if (Stats.Finite(v)) c[tag] = v; }
                }
            }
            S.Dirty = true;
            if (renamed) { var cell = cars.CurrentCell; BeginInvoke((Action)(() => { Fill(); F.Status("Car renamed; field teams that use it as their stand-in were updated."); })); }
        }
        void CommitField()
        {
            if (loading) return; var l = new List<FieldRow>();
            for (int i = 0; i < field.Rows.Count; i++)
            {
                var r = field.Rows[i]; if (r.IsNewRow) continue; var n = Convert.ToString(r.Cells[0].Value)?.Trim(); if (string.IsNullOrWhiteSpace(n)) continue;
                double C(int c) => Fmt.Parse(Convert.ToString(r.Cells[c].Value, System.Globalization.CultureInfo.InvariantCulture), double.NaN);
                var link = Convert.ToString(r.Cells[7].Value)?.Trim() ?? "";
                var old = r.Tag as FieldRow;
                l.Add(new FieldRow { Name = n, Acc = C(1), Skid = C(2), Auto = C(3), End = C(4), E = C(5), Simulate = r.Cells[6].Value is bool b && b, Car = link == n ? "" : link, Sheet = old?.Sheet ?? new double[0], EndShare = Stats.Finite(C(8)) ? Math.Min(Math.Max(C(8), 0), 1) : 0 });
            }
            P.Field.Clear(); P.Field.AddRange(l); S.Dirty = true;
            for (int i = 0, k = 0; i < field.Rows.Count && k < l.Count; i++) if (!field.Rows[i].IsNewRow && !string.IsNullOrWhiteSpace(Convert.ToString(field.Rows[i].Cells[0].Value))) field.Rows[i].Tag = l[k++];
        }
        PmCar Selected() => P.Cars.FirstOrDefault(c => c.Name == car.Text) ?? P.Cars.FirstOrDefault(c => !c.Reference);
        void AddCar()
        {
            CommitCars(); var b = Selected() ?? new PmCar(); var c = b.Clone(); c.Reference = false; c.Name = Unique(b.Name + " copy"); P.Cars.Add(c); Fill(); car.Text = c.Name;
        }
        string Unique(string n) => PmStudies.UniqueName(P, n);
        void RemoveCar()
        {
            var c = Selected(); if (c == null) return; if (MessageBox.Show(this, $"Remove '{c.Name}'?", "Remove car", MessageBoxButtons.OKCancel) != DialogResult.OK) return; P.Cars.Remove(c); Fill();
        }
        void RenameCar()
        {
            int col = cars.CurrentCell?.ColumnIndex ?? -1; var c = col >= 3 ? P.Cars[col - 3] : Selected(); if (c == null) return;
            CommitCars(); var n = Prompt("Car name", c.Name); if (string.IsNullOrWhiteSpace(n)) return; var used = PmStudies.RenameCar(P, c, n.Trim()); S.Dirty = true; Fill(); car.Text = used;
        }
        void SeasonRename()
        {
            CommitCars(); CommitField();
            using (var f = new Form { Text = "Rename cars and teams for a new season", Width = Theme.Px(460), Height = Theme.Px(210), FormBorderStyle = FormBorderStyle.FixedDialog, StartPosition = FormStartPosition.CenterParent, MinimizeBox = false, MaximizeBox = false, Font = Theme.UiFont })
            {
                var l1 = new Label { Text = "Replace this text in every car and team name:", Left = 12, Top = 12, AutoSize = true };
                var a = new TextBox { Text = "24", Left = 12, Top = 34, Width = Theme.Px(150) };
                var l2 = new Label { Text = "with:", Left = Theme.Px(180), Top = 37, AutoSize = true };
                var b = new TextBox { Text = "25", Left = Theme.Px(220), Top = 34, Width = Theme.Px(150) };
                var hint = new Label { Text = "e.g. 24 -> 25 turns EV24 Frog into EV25 Frog and M24 into M25. Stand-in links are kept.", Left = 12, Top = Theme.Px(70), Width = Theme.Px(420), Height = Theme.Px(34), ForeColor = Theme.Muted };
                var ok = new Button { Text = "Rename", DialogResult = DialogResult.OK, Left = Theme.Px(270), Top = Theme.Px(120), Width = Theme.Px(80) }; var ca = new Button { Text = "Cancel", DialogResult = DialogResult.Cancel, Left = Theme.Px(356), Top = Theme.Px(120), Width = Theme.Px(80) };
                f.Controls.AddRange(new Control[] { l1, a, l2, b, hint, ok, ca }); f.AcceptButton = ok; f.CancelButton = ca;
                if (f.ShowDialog(this) != DialogResult.OK || a.Text == "") return;
                int n = PmStudies.RenameEverywhere(P, a.Text, b.Text); S.Dirty = true; Fill(); notes.Text = $"Renamed {n} car / team name(s): '{a.Text}' -> '{b.Text}'. Update the field results (Field tab or Excel import) for the new season.";
            }
        }

        static string Prompt(string title, string value)
        {
            using (var f = new Form { Text = title, Width = Theme.Px(380), Height = Theme.Px(140), FormBorderStyle = FormBorderStyle.FixedDialog, StartPosition = FormStartPosition.CenterParent, MinimizeBox = false, MaximizeBox = false })
            {
                var t = new TextBox { Text = value, Left = Theme.Px(12), Top = Theme.Px(14), Width = Theme.Px(340) }; var ok = new Button { Text = "OK", DialogResult = DialogResult.OK, Left = Theme.Px(196), Top = Theme.Px(50), Width = Theme.Px(75), Height = Theme.Px(23) }; var ca = new Button { Text = "Cancel", DialogResult = DialogResult.Cancel, Left = Theme.Px(277), Top = Theme.Px(50), Width = Theme.Px(75), Height = Theme.Px(23) };
                f.Controls.AddRange(new Control[] { t, ok, ca }); f.AcceptButton = ok; f.CancelButton = ca; return f.ShowDialog() == DialogResult.OK ? t.Text : null;
            }
        }

        void Import()
        {
            using (var d = new OpenFileDialog { Filter = "Excel workbook|*.xlsx" })
            {
                if (d.ShowDialog(this) != DialogResult.OK) return;
                try
                {
                    var sh = Xlsx.Read(d.FileName); bool replace = MessageBox.Show(this, "Replace existing non-reference cars and the field with the imported rows?\n(No = merge / update by name)", "Import", MessageBoxButtons.YesNo) == DialogResult.Yes;
                    var msg = PmStudies.FromSheets(P, sh, replace); Fill(); notes.Text = msg; S.Dirty = true;
                }
                catch (Exception ex) { MessageBox.Show(this, "Import failed:\n" + ex.Message, "Import", MessageBoxButtons.OK, MessageBoxIcon.Error); }
            }
        }
        void Export()
        {
            CommitCars(); CommitField();
            using (var d = new SaveFileDialog { Filter = "Excel workbook|*.xlsx", FileName = "Points estimator cars.xlsx" })
                if (d.ShowDialog(this) == DialogResult.OK) { Xlsx.Write(d.FileName, PmStudies.ToSheets(P)); notes.Text = "Exported " + d.FileName + " (sheets: Cars, Field, Parameter help). Edit it in Excel and import it back."; }
        }

        PmTrack PmTrk() => PmTrackTools.For(S.Sim.TrackCsv, S.Sim.TrackWidth, S.Sim.EdgeMargin);

        Func<PmCar, EventTimes> Engine(PmCar baseCar, System.Threading.CancellationToken ct, out TransientEventSim ts)
        {
            ts = null; var st = P; var tr = PmTrk();
            if (engine.SelectedIndex == 0) return c => PmStudies.Simulate(c, tr, st.Options);
            var t = new TransientEventSim { BaseVehicle = Json.Clone(S.Vehicle), Sim = Json.Clone(S.Sim), Autocross = S.Track(), Line = S.Lap?.Plan?.Line, BaseCar = baseCar, Options = st.Options, Engine = engine.SelectedIndex == 1 ? EventEngine.Envelope14Dof : EventEngine.FullTransient };
            ts = t; return c => t.Run(c, ct);
        }

        void Competition()
        {
            CommitCars(); CommitField(); var st = Json.Clone(P); var b = Selected();
            F.Run("Competition", (p, ct) =>
            {
                var sim = Engine(b, ct, out _);
                // only our (non-reference) cars use the selected engine; reference stand-ins for the field use the point mass for consistency
                var tr = PmTrk(); Func<PmCar, EventTimes> s2 = c => c.Reference ? PmStudies.Simulate(c, tr, st.Options) : sim(c);
                var rows = PmStudies.CompetitionRows(st, tr, s2); Scoring.Score(rows, st.Options.EfMin); return rows;
            }, rows =>
            {
                comp.Rows.Clear(); int rank = 1;
                foreach (var r in rows.OrderByDescending(q => q.Total))
                {
                    int i = comp.Rows.Add(rank++, r.Name, r.Acc, r.Skid, r.Auto, r.End, r.E, r.PAcc, r.PSkid, r.PAuto, r.PEnd, r.PEff, r.Total);
                    if (r.Mine) { comp.Rows[i].DefaultCellStyle.BackColor = Theme.Highlight; comp.Rows[i].DefaultCellStyle.Font = Theme.Bold; }
                }
                notes.Text = $"Competition scored with the FSAE-A rules (dynamic events + efficiency). Our cars: {(engine.SelectedIndex == 0 ? "point-mass" : engine.Text)} engine.";
            });
        }

        void Sensitivity()
        {
            CommitCars(); CommitField(); var st = Json.Clone(P); var b = Selected(); if (b == null) return; double step = (double)pct.Value;
            if (engine.SelectedIndex == 2 && MessageBox.Show(this, "The full engine runs 15-DOF laps with the path-following driver for every parameter step (minutes per parameter). Continue?", "Full transient", MessageBoxButtons.OKCancel) != DialogResult.OK) return;
            F.Run("Points sensitivity", (p, ct) =>
            {
                var sim = Engine(b, ct, out var ts); var res = PmStudies.Sensitivity(st, b, PmTrk(), step, sim, (lab, f) => p(lab, f));
                res.Engine = engine.Text; return (res, ts?.Unmapped);
            }, r =>
            {
                var res = r.res; var rows = res.Rows.OrderByDescending(q => Math.Abs(q.Total)).ToList();
                sens.Clear(); var xs = Enumerable.Range(0, rows.Count).Select(i => (double)i).ToArray();
                sens.Add("Gain", xs, rows.Select(q => q.Total > 0 ? q.Total : 0).ToArray(), Theme.Accent, SeriesStyle.Bars); sens.Add("Loss", xs, rows.Select(q => q.Total < 0 ? q.Total : 0).ToArray(), Theme.Contrast, SeriesStyle.Bars);
                sens.XCategories = rows.Select(q => q.Label).ToArray();   // names under the bars, written upwards, so they never overlap
                sens.RefH(0); sens.Title = $"Points change for +{step:F1} % on each parameter - {res.Name} ({res.Engine}); baseline {res.Base.Total:F1} pts"; sens.XLabel = ""; sens.HideXTitle = true;
                sensTable.Rows.Clear(); foreach (var q in rows) sensTable.Rows.Add(q.Label, step, q.Total, q.Parts[0], q.Parts[1], q.Parts[2], q.Parts[3], q.Parts[4]);
                notes.Text = $"Baseline times: accel {res.BaseTimes.Acc:F3} s, skidpad {res.BaseTimes.Skid:F3} s, autocross {res.BaseTimes.Auto:F2} s, endurance {res.BaseTimes.End:F0} s, energy {res.BaseTimes.E:F2} kWh ({res.BaseTimes.Source})." +
                             (r.Unmapped != null && r.Unmapped.Count > 0 ? $"  Not mapped onto the 15-DOF vehicle (zero effect there): {string.Join(", ", r.Unmapped.Select(k => PmData.Info.TryGetValue(k, out var i) ? i.label : k))}." : "") +
                             (engine.SelectedIndex > 0 && S.Lap?.Plan?.Line == null ? "  Tip: run a lap first so the 15-DOF engine uses the planned line instead of the centreline." : "");
            });
        }

        void Map()
        {
            CommitCars(); CommitField(); var st = Json.Clone(P); var b = Selected(); if (b == null) return; string xk = PmData.Keys[Math.Max(0, mx.SelectedIndex)], yk = PmData.Keys[Math.Max(0, my.SelectedIndex)], m = MetricKeys[Math.Max(0, metric.SelectedIndex)]; double xrr = (double)xr.Value, yrr = (double)yr.Value; int n = (int)mn.Value;
            F.Run("Points map", (p, ct) => { var sim = Engine(b, ct, out _); return PmStudies.Map(st, b, PmTrk(), xk, yk, xrr, yrr, n, new[] { m }, sim, f => p($"{f * 100:F0} %", f)); }, r =>
            {
                heat.Xs = r.Xs; heat.Ys = r.Ys; heat.Z = r.Z[m]; heat.XLabel = PmData.Info[xk].label; heat.YLabel = PmData.Info[yk].label; heat.ZLabel = PmStudies.MapMetrics[m]; heat.Title = $"{PmStudies.MapMetrics[m]} - {b.Name}";
                heat.Diverging = m == "dPoints"; heat.Marker = (b[xk], b[yk]); heat.Invalidate();
            });
        }
    }
}
