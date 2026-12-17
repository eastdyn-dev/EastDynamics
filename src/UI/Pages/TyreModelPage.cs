// EastDynamics - tyre models: the lateral model (Fy, Mz), the longitudinal model (Fx) and the combined-slip model
// (friction ellipse / Magic Formula combined / force limit), each visible as plots and editable: source .tir per
// direction, PAC2002 scaling factors (L*), raw coefficients, ellipse exponent and reference slips. The composite can be
// exported as one PAC2002 .tir. Everything here feeds every simulation (15-DOF lap, YMD, envelope, events).
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.RegularExpressions;
using System.Windows.Forms;
using EastLap.Core;
using EastLap.Model;
using EastLap.Tyres;

namespace EastLap.UI
{
    public sealed class TyreModelPage : UserControl, IPage
    {
        public string Title => "Tyres";
        readonly MainForm F; AppState S => F.S; TyreSetup T => S.Vehicle.Tyres;
        const string SameFile = "(same file as the lateral model)", Fallback = "(similarity fallback: mu_x = k x mu_y)";
        static readonly string[] MethodNames = { "Auto (MF combined if the files have it, else ellipse)", "Magic Formula combined (PAC2002 G-functions)", "Friction ellipse - combined slip", "Friction ellipse - force limit", "Independent (no interaction)" };

        readonly ComboBox axle = Theme.Combo(new[] { "Front axle", "Rear axle" }, 0, 110), latSrc = Theme.Combo(new string[0], 0, 330), lonSrc = Theme.Combo(new string[0], 0, 330),
            method = Theme.Combo(MethodNames, 0, 330);
        readonly CheckBox rearOwn = new CheckBox { Text = "Rear axle has its own tyre model", AutoSize = true, Margin = new Padding(6, 8, 3, 3) };
        readonly NumericUpDown expo = Theme.Num(2, 1, 12, 2, 0.25, 70), refA = Theme.Num(0, 0, 30, 1, 0.5, 70), refK = Theme.Num(0, 0, 0.5, 3, 0.01, 70), grip = Theme.Num(0.65, 0.2, 1.5, 3, 0.01, 70),
            fzSel = Theme.Num(657, 100, 2500, 0, 50, 80), camSel = Theme.Num(0, -6, 6, 1, 0.5, 60);
        readonly Label latInfo = Wrap(), lonInfo = Wrap(), comInfo = Wrap();
        static Label Wrap() { var l = Theme.Lbl("", Theme.Small, Theme.Muted); l.AutoSize = false; l.Height = Theme.Px(32); l.Margin = new Padding(6, 2, 3, 4); return l; }
        readonly CheckBox overlay = new CheckBox { Text = "Overlay all combined methods", AutoSize = true, Checked = true, Margin = new Padding(6, 8, 3, 3) };
        readonly DataGridView scaleGrid = Theme.Grid(), latGrid = Theme.Grid(), lonGrid = Theme.Grid(), otherGrid = Theme.Grid();
        readonly PlotControl latPlot = new PlotControl { Dock = DockStyle.Fill, Title = "Lateral model: Fy vs slip angle (grip-scaled)", XLabel = "Slip angle [deg]", YLabel = "Fy [N]" },
            lonPlot = new PlotControl { Dock = DockStyle.Fill, Title = "Longitudinal model: Fx vs slip ratio (grip-scaled)", XLabel = "Slip ratio [-]", YLabel = "Fx [N]" },
            ellPlot = new PlotControl { Dock = DockStyle.Fill, EqualAspect = true, Title = "Combined model: friction ellipse", XLabel = "Fy [N]", YLabel = "Fx [N] (+ drive)" },
            fyk = new PlotControl { Dock = DockStyle.Fill, Title = "Combined: lateral force lost to slip ratio", XLabel = "Slip ratio [-]", YLabel = "Fy [N]" },
            fxa = new PlotControl { Dock = DockStyle.Fill, Title = "Combined: longitudinal force lost to slip angle", XLabel = "Slip angle [deg]", YLabel = "Fx [N]" },
            muPlot = new PlotControl { Dock = DockStyle.Fill, Title = "Peak friction vs load (grip-scaled)", XLabel = "Fz [N]", YLabel = "mu [-]" },
            mzPlot = new PlotControl { Dock = DockStyle.Fill, Title = "Aligning moment vs slip angle", XLabel = "Slip angle [deg]", YLabel = "Mz [Nm]" };
        bool loading;
        static readonly (string key, string unit, string help, double min, double max)[] Other =
        {
            ("RelaxationLength", "m", "Lateral relaxation length (0 = steady-state slip).", 0, 2),
            ("RollingResistance", "-", "Rolling resistance coefficient.", 0, 0.1),
            ("VerticalStiffnessOverride", "N/mm", "Tyre vertical stiffness (0 = from the lateral .tir).", 0, 1000),
            ("WheelInertia", "kg m2", "Spin inertia per wheel (tyre, rim, hub, rotor; motor added separately).", 0, 5),
            ("MuXOverMuY", "-", "Fallback only: peak mu_x as a fraction of peak mu_y.", 0.1, 2),
            ("PeakSlipRatio", "-", "Fallback only: slip ratio at peak Fx.", 0.02, 0.5),
        };

        public TyreModelPage(MainForm f)
        {
            F = f; BackColor = Theme.Bg;
            // ---------- left: sources, combined method, scaling and coefficient tables
            var load1 = Theme.Btn("Load .tir...", (s, e) => LoadTir(true)); var fitData = Theme.Btn("Fit from data...", (s, e) => FitFromData()); var load2 = Theme.Btn("Load .tir...", (s, e) => LoadTir(false));
            var top = Theme.Stack(
                Theme.Row(axle, rearOwn),
                Theme.Header("1  Lateral model (Fy, Mz)"), Theme.Row(latSrc, load1, fitData), latInfo,
                Theme.Header("2  Longitudinal model (Fx)"), Theme.Row(lonSrc, load2), lonInfo,
                Theme.Header("3  Combined slip"), Theme.Row(method),
                Theme.Row(Theme.Lbl("Ellipse exponent n"), expo, Theme.Lbl("Ref. slip angle [deg]"), refA, Theme.Lbl("Ref. slip ratio"), refK), comInfo,
                Theme.Row(Theme.Lbl("Grip scale (track correlation)"), grip,
                    Theme.Btn("Export combined .tir...", (s, e) => ExportTir()), UiBits.Menu("Reset", ("Reset scaling factors to 1", ResetScaling), ("Revert coefficient edits", RevertEdits))),
                UiBits.Hint("Scaling factors multiply the files' own L-factors (1 = as fitted); the grip scale multiplies Fx and Fy of every tyre. Edited coefficients are shown in orange. Reference slips 0 = automatic."));
            SetupGrids();
            var gtabs = new SegTabs(); gtabs.Add("Scaling factors", scaleGrid); gtabs.Add("Lateral coefficients", latGrid); gtabs.Add("Longitudinal coefficients", lonGrid); gtabs.Add("Other", otherGrid);
            var left = Theme.Split(Orientation.Horizontal, 470, top, gtabs, true);
            // ---------- right: plots
            var ptabs = new SegTabs();
            ptabs.Add("Lateral Fy", latPlot); ptabs.Add("Longitudinal Fx", lonPlot); ptabs.Add("Friction ellipse", ellPlot); ptabs.Add("Fy vs slip ratio", fyk); ptabs.Add("Fx vs slip angle", fxa); ptabs.Add("mu vs load", muPlot); ptabs.Add("Aligning Mz", mzPlot);
            var right = new Panel { Dock = DockStyle.Fill }; right.Controls.Add(ptabs);
            right.Controls.Add(Theme.Row(Theme.Lbl("Combined plots at Fz [N]"), fzSel, Theme.Lbl("camber [deg]"), camSel, overlay));
            Controls.Add(Theme.Split(Orientation.Vertical, 600, left, right, true));
            // ---------- events
            axle.SelectedIndexChanged += (s, e) => { if (!loading) Reload(); };
            rearOwn.CheckedChanged += (s, e) =>
            {
                if (loading) return; var t = T;
                if (rearOwn.Checked && !t.RearOwnModel)
                {   // start the rear as a copy of the front
                    t.RearTirName = t.FrontTirName; t.RearTirText = t.FrontTirText; t.RearFxTirName = t.FrontFxTirName; t.RearFxTirText = t.FrontFxTirText; t.RearFxFallback = t.FrontFxFallback;
                    t.RearEdits = new Dictionary<string, double>(t.FrontEdits); t.RearScaling = IO.Json.Clone(t.FrontScaling);
                }
                t.RearOwnModel = rearOwn.Checked; if (!rearOwn.Checked) axle.SelectedIndex = 0; Changed(true);
            };
            latSrc.SelectedIndexChanged += (s, e) => { if (!loading) SetLat(latSrc.Text, null); };
            lonSrc.SelectedIndexChanged += (s, e) => { if (!loading) SetLon(lonSrc.Text, null); };
            method.SelectedIndexChanged += (s, e) => { if (loading) return; T.Combined = (CombinedSlip)method.SelectedIndex; Changed(false); };
            expo.ValueChanged += (s, e) => { if (loading) return; T.TyreEllipseExponent = (double)expo.Value; Changed(false); };
            refA.ValueChanged += (s, e) => { if (loading) return; T.RefSlipAngleDeg = (double)refA.Value; Changed(false); };
            refK.ValueChanged += (s, e) => { if (loading) return; T.RefSlipRatio = (double)refK.Value; Changed(false); };
            grip.ValueChanged += (s, e) => { if (loading) return; T.GripScale = (double)grip.Value; Changed(false); };
            fzSel.ValueChanged += (s, e) => Plot(); camSel.ValueChanged += (s, e) => Plot(); overlay.CheckedChanged += (s, e) => Plot();
            S.Listen(this, AppState.On.Project, Reload); S.Listen(this, AppState.On.Vehicle, () => { if (!loading && Visible) Reload(); });
            Reload();
        }
        public void OnShown() => Reload();

        bool Front => axle.SelectedIndex == 0 || !T.RearOwnModel;
        Dictionary<string, double> Edits { get { var t = T; if (Front) return t.FrontEdits ?? (t.FrontEdits = new Dictionary<string, double>()); return t.RearEdits ?? (t.RearEdits = new Dictionary<string, double>()); } }
        TyreScaling Scaling { get { var t = T; if (Front) return t.FrontScaling ?? (t.FrontScaling = new TyreScaling()); return t.RearScaling ?? (t.RearScaling = new TyreScaling()); } }
        string LatName => Front ? T.FrontTirName : T.RearTirName; string LatText => Front ? T.FrontTirText : T.RearTirText;
        string LonName => Front ? T.FrontFxTirName : T.RearFxTirName; string LonText => Front ? T.FrontFxTirText : T.RearFxTirText;
        bool LonFallback => Front ? T.FrontFxFallback : T.RearFxFallback;
        /// <summary>The lateral file, or null when none is loaded (no tyre is built in).</summary>
        TirFile LatFile() => string.IsNullOrWhiteSpace(LatText) ? null : TirFile.Parse(LatText, LatName);
        TirFile LonFile() => string.IsNullOrEmpty(LonText) ? LatFile() : TirFile.Parse(LonText, LonName);
        Pac2002 Model() => TyreFactory.Build(T, Front, null);

        void Changed(bool reloadAll)
        {
            S.MarkVehicleChanged(false);
            if (reloadAll) Reload(); else { Info(); Plot(); }
        }

        // ------------------------------------------------------------------ sources
        static IEnumerable<string> Bundled() => Res.Names().Where(q => q.EndsWith(".tir", StringComparison.OrdinalIgnoreCase)).Select(q => q.Replace("EastLap.Resources.", "")).OrderBy(q => q);
        void SetLat(string name, string text)
        {
            text = text ?? Res.Text(name); if (text == null) return; var t = T;
            if (Front) { t.FrontTirName = name; t.FrontTirText = text; } else { t.RearTirName = name; t.RearTirText = text; }
            foreach (var k in Edits.Keys.Where(q => q.StartsWith("Y:")).ToList()) Edits.Remove(k);
            Changed(true);
        }
        void SetLon(string name, string text)
        {
            var t = T; bool fb = name == Fallback; bool same = name == SameFile || fb;
            if (!same) { text = text ?? Res.Text(name); if (text == null) return; }
            if (Front) { t.FrontFxTirName = same ? "" : name; t.FrontFxTirText = same ? "" : text; t.FrontFxFallback = fb; }
            else { t.RearFxTirName = same ? "" : name; t.RearFxTirText = same ? "" : text; t.RearFxFallback = fb; }
            foreach (var k in Edits.Keys.Where(q => q.StartsWith("X:")).ToList()) Edits.Remove(k);
            Changed(true);
        }
        void LoadTir(bool lateral)
        {
            using (var d = new OpenFileDialog { Filter = "Tyre property file|*.tir|All|*.*", Title = lateral ? "Lateral model (Fy, Mz)" : "Longitudinal model (Fx)" })
            {
                if (d.ShowDialog(this) != DialogResult.OK) return;
                try
                {
                    var txt = File.ReadAllText(d.FileName); var tf = TirFile.Parse(txt, Path.GetFileName(d.FileName));
                    if (lateral && tf.Missing().Count > 0) throw new Exception("Missing lateral coefficients: " + string.Join(", ", tf.Missing()));
                    if (!lateral && !(Math.Abs(tf.Get("PDX1")) > 0.2 && Math.Abs(tf.Get("PCX1")) > 0.1 && Math.Abs(tf.Get("PKX1")) > 1e-6))
                        throw new Exception("This file has no longitudinal (Fx) fit: PCX1, PDX1 and PKX1 must be non-zero.");
                    if (lateral) SetLat(Path.GetFileName(d.FileName), txt); else SetLon(Path.GetFileName(d.FileName), txt);
                }
                catch (Exception ex) { MessageBox.Show(this, "Not usable as a " + (lateral ? "lateral" : "longitudinal") + " model:\n" + ex.Message, "Tyre", MessageBoxButtons.OK, MessageBoxIcon.Error); }
            }
        }
        /// <summary>Fits a PAC2002 model to test data and uses it for this axle's lateral or longitudinal model.</summary>
        void FitFromData()
        {
            using (var d = new TyreFitDialog(LatText, Front ? (T.RearOwnModel ? "front axle" : "both axles") : "rear axle"))
            {
                if (d.ShowDialog(this) != DialogResult.OK || string.IsNullOrEmpty(d.FittedText)) return;
                if (d.UseAsLateral) SetLat(d.FittedName, d.FittedText); else SetLon(d.FittedName, d.FittedText);
            }
        }
        void ExportTir()
        {
            var notes = new List<string>();
            try
            {
                var txt = TyreFactory.ExportCombined(T, Front, null, notes);
                using (var d = new SaveFileDialog { Filter = "Tyre property file|*.tir", FileName = Path.GetFileNameWithoutExtension(LatName) + "_combined.tir" })
                {
                    if (d.ShowDialog(this) != DialogResult.OK) return;
                    File.WriteAllText(d.FileName, txt.Replace("\n", "\r\n"));
                    F.Status("Exported " + Path.GetFileName(d.FileName));
                    if (notes.Count > 0) MessageBox.Show(this, string.Join("\n\n", notes), "Export notes", MessageBoxButtons.OK, MessageBoxIcon.Information);
                }
            }
            catch (Exception ex) { MessageBox.Show(this, "Export failed:\n" + ex.Message, "Tyre", MessageBoxButtons.OK, MessageBoxIcon.Error); }
        }
        void ResetScaling() { var sc = Scaling; foreach (var k in TyreScaling.Keys) sc[k] = 1; Changed(true); }
        void RevertEdits() { Edits.Clear(); Changed(true); }

        // ------------------------------------------------------------------ tables
        void SetupGrids()
        {
            scaleGrid.Columns.Add(Theme.Col("k", "Factor", 70, true)); scaleGrid.Columns.Add(Theme.Col("a", "Model", 90, true)); scaleGrid.Columns.Add(Theme.Col("d", "Scales", 230, true));
            scaleGrid.Columns.Add(Theme.Col("f", "In file", 60, true)); scaleGrid.Columns.Add(Theme.Col("v", "Your scale", 80)); scaleGrid.Columns.Add(Theme.Col("e", "Effective", 70, true));
            scaleGrid.CellEndEdit += (s, e) =>
            {
                if (loading || e.ColumnIndex != 4) return; var key = Convert.ToString(scaleGrid.Rows[e.RowIndex].Cells[0].Value);
                double v = Fmt.Parse(Convert.ToString(scaleGrid.Rows[e.RowIndex].Cells[4].Value, CultureInfo.InvariantCulture));
                if (Stats.Finite(v)) Scaling[key] = v; Changed(true);
            };
            foreach (var g in new[] { latGrid, lonGrid })
            {
                g.Columns.Add(Theme.Col("k", "Coefficient", 80, true)); g.Columns.Add(Theme.Col("v", "Value", 100)); g.Columns.Add(Theme.Col("f", "In file", 90, true)); g.Columns.Add(Theme.Col("d", "Description", 300, true));
                var grid = g; string prefix = g == latGrid ? "Y:" : "X:";
                g.CellEndEdit += (s, e) =>
                {
                    if (loading || e.ColumnIndex != 1) return; var key = Convert.ToString(grid.Rows[e.RowIndex].Cells[0].Value);
                    var txt = Convert.ToString(grid.Rows[e.RowIndex].Cells[1].Value, CultureInfo.InvariantCulture); double v = Fmt.Parse(txt);
                    double fileV = Fmt.Parse(Convert.ToString(grid.Rows[e.RowIndex].Cells[2].Value, CultureInfo.InvariantCulture));
                    if (string.IsNullOrWhiteSpace(txt) || (Stats.Finite(fileV) && Stats.Finite(v) && Math.Abs(v - fileV) < 1e-15)) Edits.Remove(prefix + key);
                    else if (Stats.Finite(v)) Edits[prefix + key] = v;
                    Changed(true);
                };
            }
            otherGrid.Columns.Add(Theme.Col("k", "Setting", 160, true)); otherGrid.Columns.Add(Theme.Col("v", "Value", 80)); otherGrid.Columns.Add(Theme.Col("u", "Unit", 60, true)); otherGrid.Columns.Add(Theme.Col("d", "Description", 330, true));
            otherGrid.CellEndEdit += (s, e) =>
            {
                if (loading || e.ColumnIndex != 1) return; var o = Other[e.RowIndex];
                double v = Fmt.Parse(Convert.ToString(otherGrid.Rows[e.RowIndex].Cells[1].Value, CultureInfo.InvariantCulture));
                if (Stats.Finite(v)) typeof(TyreSetup).GetField(o.key).SetValue(T, Stats.Clamp(v, o.min, o.max));
                Changed(true);
            };
        }

        static readonly Dictionary<string, (string model, string text)> ScaleInfo = new Dictionary<string, (string, string)>
        {
            {"LMUY",("Lateral","peak lateral friction (mu_y)")},{"LKY",("Lateral","cornering stiffness")},{"LCY",("Lateral","Fy shape factor")},{"LEY",("Lateral","Fy curvature")},
            {"LHY",("Lateral","Fy horizontal shift")},{"LVY",("Lateral","Fy vertical shift")},{"LGAY",("Lateral","camber thrust (Fy)")},{"LKYG",("Lateral","camber stiffness")},
            {"LMUX",("Longitudinal","peak longitudinal friction (mu_x)")},{"LKX",("Longitudinal","slip stiffness")},{"LCX",("Longitudinal","Fx shape factor")},{"LEX",("Longitudinal","Fx curvature")},
            {"LHX",("Longitudinal","Fx horizontal shift")},{"LVX",("Longitudinal","Fx vertical shift")},
            {"LXAL",("Combined","Fx loss with slip angle (MF combined)")},{"LYKA",("Combined","Fy loss with slip ratio (MF combined)")},{"LVYKA",("Combined","kappa-induced Fy (MF combined)")},
            {"LTR",("Aligning","pneumatic trail")},{"LRES",("Aligning","residual torque")},{"LFZO",("All","nominal load FNOMIN")},
        };
        static readonly string[] LatKeys = { "FNOMIN", "PCY1", "PDY1", "PDY2", "PDY3", "PEY1", "PEY2", "PEY3", "PEY4", "PKY1", "PKY2", "PKY3", "PHY1", "PHY2", "PHY3", "PVY1", "PVY2", "PVY3", "PVY4",
            "RBY1", "RBY2", "RBY3", "RCY1", "REY1", "REY2", "RHY1", "RHY2", "RVY1", "RVY2", "RVY3", "RVY4", "RVY5", "RVY6",
            "QBZ1", "QBZ2", "QBZ3", "QBZ4", "QBZ5", "QBZ9", "QBZ10", "QCZ1", "QDZ1", "QDZ2", "QDZ3", "QDZ4", "QDZ6", "QDZ7", "QDZ8", "QDZ9", "QEZ1", "QEZ2", "QEZ3", "QEZ4", "QEZ5", "QHZ1", "QHZ2", "QHZ3", "QHZ4",
            "UNLOADED_RADIUS", "VERTICAL_STIFFNESS", "VERTICAL_DAMPING", "ALPMIN", "ALPMAX", "CAMMIN", "CAMMAX", "FZMIN", "FZMAX" };
        static readonly string[] LonKeys = { "FNOMIN", "PCX1", "PDX1", "PDX2", "PDX3", "PEX1", "PEX2", "PEX3", "PEX4", "PKX1", "PKX2", "PKX3", "PHX1", "PHX2", "PVX1", "PVX2", "RBX1", "RBX2", "RCX1", "REX1", "REX2", "RHX1", "KPUMIN", "KPUMAX" };
        static readonly Regex Comment = new Regex(@"^\s*([A-Za-z_][A-Za-z_0-9]*)\s*=\s*[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?\s*\$(.*)$", RegexOptions.Multiline);
        static Dictionary<string, string> Comments(string text)
        {
            var d = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);
            foreach (Match m in Comment.Matches((text ?? "").Replace("\r", ""))) d[m.Groups[1].Value] = m.Groups[2].Value.Trim();
            return d;
        }

        void FillCoefGrid(DataGridView g, string[] keys, TirFile file, string prefix)
        {
            g.Rows.Clear(); var com = Comments(file.Text); var edits = Edits;
            foreach (var k in keys)
            {
                double fv = file.Get(k, double.NaN); bool ed = edits.TryGetValue(prefix + k, out var ev);
                int i = g.Rows.Add(k, Fmt.G(ed ? ev : fv, 6), Fmt.G(fv, 6), com.TryGetValue(k, out var c) ? c : "");
                if (ed) { g.Rows[i].Cells[1].Style.ForeColor = Theme.Warn; g.Rows[i].Cells[1].Style.Font = Theme.Bold; }
            }
        }

        void Reload()
        {
            loading = true;
            try
            {
                var t = T;
                rearOwn.Checked = t.RearOwnModel; axle.Enabled = t.RearOwnModel; if (!t.RearOwnModel) axle.SelectedIndex = 0;
                latSrc.Items.Clear(); foreach (var n in Bundled()) latSrc.Items.Add(n);
                string ln = string.IsNullOrWhiteSpace(LatText) ? "" : LatName ?? ""; if (ln != "" && !latSrc.Items.Contains(ln)) latSrc.Items.Add(ln); latSrc.Text = ln;
                lonSrc.Items.Clear(); lonSrc.Items.Add(SameFile); lonSrc.Items.Add(Fallback); foreach (var n in Bundled()) lonSrc.Items.Add(n);
                string on = LonFallback ? Fallback : string.IsNullOrEmpty(LonText) ? SameFile : LonName; if (!lonSrc.Items.Contains(on)) lonSrc.Items.Add(on); lonSrc.Text = on;
                method.SelectedIndex = (int)t.Combined; expo.Value = (decimal)Stats.Clamp(t.TyreEllipseExponent, 1, 12); refA.Value = (decimal)Stats.Clamp(t.RefSlipAngleDeg, 0, 30); refK.Value = (decimal)Stats.Clamp(t.RefSlipRatio, 0, 0.5);
                grip.Value = (decimal)Stats.Clamp(t.GripScale, 0.2, 1.5);
                var lat = LatFile(); var lon = LonFile(); var sc = Scaling;
                scaleGrid.Rows.Clear(); latGrid.Rows.Clear(); lonGrid.Rows.Clear();
                otherGrid.Rows.Clear(); foreach (var o in Other) otherGrid.Rows.Add(FieldProvider.Nice(o.key), Fmt.G((double)typeof(TyreSetup).GetField(o.key).GetValue(t), 5), o.unit, o.help);
                if (lat != null)   // none loaded yet: Info and Plot say so
                foreach (var k in TyreScaling.Keys)
                {
                    bool isLong = Array.IndexOf(TirFile.LongScaleKeys, k) >= 0; double fv = (isLong ? lon : lat).Get(k, 1);
                    var info = ScaleInfo.TryGetValue(k, out var q) ? q : ("", "");
                    int i = scaleGrid.Rows.Add(k, info.Item1, info.Item2, Fmt.G(fv, 4), Fmt.G(sc[k], 4), Fmt.G(fv * sc[k], 4));
                    if (Math.Abs(sc[k] - 1) > 1e-12) { scaleGrid.Rows[i].Cells[4].Style.ForeColor = Theme.Warn; scaleGrid.Rows[i].Cells[4].Style.Font = Theme.Bold; }
                }
                if (lat != null) { FillCoefGrid(latGrid, LatKeys, lat, "Y:"); FillCoefGrid(lonGrid, LonKeys, lon, "X:"); }
                lonGrid.Enabled = !LonFallback;
            }
            finally { loading = false; }
            Info(); Plot();
        }

        void Info()
        {
            try
            {
                var p = Model(); double fz = p.FNOMIN;
                latInfo.Text = $"{p.LatName}: FNOMIN {p.FNOMIN:F0} N, peak mu_y {Math.Abs(p.MuY(0, fz)):F2} raw = {p.GripScale * Math.Abs(p.MuY(0, fz)):F2} grip-scaled; cornering stiffness {Math.Abs(p.Kya(0, fz)) * Geo.Deg:F0} N/deg";
                lonInfo.Text = p.HasLongitudinal
                    ? $"{(p.LongName != "" ? p.LongName : "same file")}: peak mu_x {p.MuX(0, p.FNOMINX):F2} raw = {p.GripScale * p.MuX(0, p.FNOMINX):F2} grip-scaled; slip stiffness {p.Kx(0, p.FNOMINX) / p.FNOMINX:F1} x Fz; 99 % of peak at slip {p.KappaPeak:F3}" + (p.HasCombinedX ? "; has Fx combined terms (RBX)" : "")
                    : $"Similarity fallback: mu_x = {T.MuXOverMuY:F2} x mu_y, peak at slip ratio {T.PeakSlipRatio:F2} (no Fx fit in the source).";
                comInfo.Text = $"In use: {MethodNames[(int)p.EffectiveMethod]}" + (p.EffectiveMethod == CombinedSlip.EllipseSlip ? $"; ellipse slips {p.AlphaRef * Geo.Rad:F1} deg and {p.KappaRef:F3}" : "")
                    + (p.EffectiveMethod == CombinedSlip.MagicFormula && !p.HasCombinedY ? " (no RBY terms: Fy uses the ellipse)" : "")
                    + (T.Combined == CombinedSlip.Auto && !p.HasCombinedY ? ". Auto picked the ellipse because the files have no Fy combined-slip terms (RBY = 0)." : "");
                if (!Front) latInfo.Text = "REAR: " + latInfo.Text;
            }
            catch (Exception ex) { latInfo.Text = TyreFactory.HasModel(T, Front) ? "Tyre model error: " + ex.Message : "No .tir loaded: press Load .tir... (EastDynamics has no tyre of its own)."; lonInfo.Text = comInfo.Text = ""; }
        }

        // ------------------------------------------------------------------ plots
        static readonly double[] Loads = { 300, 600, 900, 1200 };
        void Plot()
        {
            foreach (var pl in new[] { latPlot, lonPlot, ellPlot, fyk, fxa, muPlot, mzPlot }) pl.Clear();
            Pac2002 p; try { p = Model(); } catch (Exception ex) { foreach (var pl in new[] { latPlot, lonPlot, ellPlot, fyk, fxa, muPlot, mzPlot }) { pl.EmptyMessage = "No tyre model: " + ex.Message; pl.Invalidate(); } return; }
            foreach (var pl in new[] { latPlot, lonPlot, ellPlot, fyk, fxa, muPlot, mzPlot }) pl.EmptyMessage = "No tyre data to plot.";
            double gs = p.GripScale, cam = (double)camSel.Value * Geo.Deg, fzc = (double)fzSel.Value;
            int sc = p.SignC; // plot in the vehicle convention: + slip angle -> + Fy
            // lateral
            var a = Interp.Linspace(-15, 15, 121);
            for (int i = 0; i < Loads.Length; i++)
            {
                double fz = Loads[i];
                latPlot.Add($"Fz {fz:F0} N", a, a.Select(q => gs * sc * p.Fy0(q * Geo.Deg, 0, fz)).ToArray(), Theme.S(i));
                var s2 = latPlot.Add($"Fz {fz:F0} N, camber 2 deg", a, a.Select(q => gs * sc * p.Fy0(q * Geo.Deg, -p.CamberT * -2 * Geo.Deg, fz)).ToArray(), Theme.S(i)); s2.Dashed = true;
                mzPlot.Add($"Fz {fz:F0} N", a, a.Select(q => sc * p.Mz0(q * Geo.Deg, 0, fz)).ToArray(), Theme.S(i));
            }
            latPlot.RefV(0); latPlot.RefH(0); mzPlot.RefV(0); mzPlot.RefH(0);
            latPlot.Title = $"Lateral model: {p.LatName} (grip x{gs:F2}; dashed = 2 deg camber, top in)";
            // longitudinal
            var k = Interp.Linspace(-0.3, 0.3, 121);
            for (int i = 0; i < Loads.Length; i++) { double fz = Loads[i]; lonPlot.Add($"Fz {fz:F0} N", k, k.Select(q => gs * p.FxPure(q, 0, fz)).ToArray(), Theme.S(i)); }
            lonPlot.RefV(S.Sim.TcSlip, "TC limit", Theme.Muted); lonPlot.RefV(-S.Sim.TcSlip, "ABS limit", Theme.Muted); lonPlot.RefH(0);
            lonPlot.Title = $"Longitudinal model: {(p.HasLongitudinal ? (p.LongName != "" ? p.LongName : p.LatName) : "similarity fallback")} (grip x{gs:F2})";
            // friction ellipse carpet at the chosen load: constant slip angle lines swept in slip ratio
            double gT = -p.CamberT * cam;
            foreach (var (ad, i) in new[] { 1.0, 2, 4, 6, 8, 12 }.Select((x, i) => (x, i)))
            {
                var fy = new List<double>(); var fx = new List<double>();
                foreach (var kk in Interp.Linspace(-0.3, 0.3, 121)) { p.Combined(kk, ad * Geo.Deg, gT, fzc, out double x, out double y, out _); fy.Add(sc * y); fx.Add(x); }
                ellPlot.Add($"alpha {ad:F0} deg", fy.ToArray(), fx.ToArray(), Theme.S(i), SeriesStyle.Line, 1.4f);
            }
            {   // ideal ellipse boundary from the peak frictions
                double dx = gs * p.MuX(cam, fzc) * fzc, dy = gs * Math.Abs(p.MuY(cam, fzc)) * fzc, n = Math.Max(1, p.EllipseN);
                var th = Interp.Linspace(0, 2 * Math.PI, 181);
                var bx = th.Select(t => dy * Math.Sign(Math.Cos(t)) * Math.Pow(Math.Abs(Math.Cos(t)), 2 / n)).ToArray(); var by = th.Select(t => dx * Math.Sign(Math.Sin(t)) * Math.Pow(Math.Abs(Math.Sin(t)), 2 / n)).ToArray();
                var s = ellPlot.Add($"Ellipse n = {n:G3} (mu_x {dx / fzc:F2}, mu_y {dy / fzc:F2})", bx, by, Theme.Muted, SeriesStyle.Line, 1.2f); s.Dashed = true;
            }
            if (overlay.Checked)
            {
                int ci = 6;
                foreach (CombinedSlip m in new[] { CombinedSlip.MagicFormula, CombinedSlip.EllipseSlip, CombinedSlip.EllipseForce, CombinedSlip.Independent })
                {
                    if (m == p.EffectiveMethod) { ci++; continue; }
                    var q = TyreFactory.Build(T, Front, null); q.Method = m;
                    var env = Envelope(q, gT, fzc); var s = ellPlot.Add($"{Short(m)} envelope", env.fy.Select(v => sc * v).ToArray(), env.fx, Theme.S(ci++), SeriesStyle.Line, 1f); s.Dashed = true;
                }
                var own = Envelope(p, gT, fzc); ellPlot.Add($"{Short(p.EffectiveMethod)} envelope (in use)", own.fy.Select(v => sc * v).ToArray(), own.fx, Theme.Contrast, SeriesStyle.Line, 2.4f);
            }
            ellPlot.RefV(0); ellPlot.RefH(0);
            ellPlot.Title = $"Combined model: {MethodNames[(int)p.EffectiveMethod]} at Fz {fzc:F0} N, camber {(double)camSel.Value:F1} deg";
            // Fy vs slip ratio at fixed slip angles; Fx vs slip angle at fixed slip ratios
            foreach (var (ad, i) in new[] { 2.0, 4, 6, 8, 12 }.Select((x, i) => (x, i)))
                fyk.Add($"alpha {ad:F0} deg", k, k.Select(kk => { p.Combined(kk, ad * Geo.Deg, gT, fzc, out _, out double y, out _); return sc * y; }).ToArray(), Theme.S(i));
            fyk.RefV(0);
            var a2 = Interp.Linspace(0, 15, 61);
            foreach (var (kv, i) in new[] { -0.1, -0.05, 0.05, 0.1, 0.15 }.Select((x, i) => (x, i)))
                fxa.Add($"slip ratio {kv:+0.00;-0.00}", a2, a2.Select(ad => { p.Combined(kv, ad * Geo.Deg, gT, fzc, out double x, out _, out _); return x; }).ToArray(), Theme.S(i));
            fxa.RefH(0);
            fyk.Title = $"Combined: Fy vs slip ratio at Fz {fzc:F0} N ({Short(p.EffectiveMethod)})"; fxa.Title = $"Combined: Fx vs slip angle at Fz {fzc:F0} N ({Short(p.EffectiveMethod)})";
            // friction vs load
            var fzs = Interp.Linspace(Math.Max(100, p.FZMIN), Math.Max(p.FZMAX, 1500), 40);
            muPlot.Add("Peak mu_y (Dy / Fz)", fzs, fzs.Select(z => gs * Math.Abs(p.MuY(0, z))).ToArray(), Theme.S(0));
            muPlot.Add("Peak mu_x (Dx / Fz)", fzs, fzs.Select(z => gs * p.MuX(0, z)).ToArray(), Theme.S(1));
            muPlot.RefV(p.FNOMIN, "FNOMIN", Theme.Muted);
        }
        static string Short(CombinedSlip m) => m == CombinedSlip.MagicFormula ? "MF combined" : m == CombinedSlip.EllipseSlip ? "Ellipse (slip)" : m == CombinedSlip.EllipseForce ? "Ellipse (force)" : m == CombinedSlip.Independent ? "Independent" : "Auto";

        /// <summary>Outer force envelope of a combined model: max force magnitude per force direction over a slip grid.</summary>
        static (double[] fy, double[] fx) Envelope(Pac2002 p, double gamma, double fz)
        {
            int nb = 72; var best = new double[nb]; var bx = new double[nb]; var by = new double[nb];
            foreach (var kk in Interp.Linspace(-0.3, 0.3, 61))
                foreach (var ad in Interp.Linspace(-15, 15, 61))
                {
                    p.Combined(kk, ad * Geo.Deg, gamma, fz, out double x, out double y, out _);
                    double r = Math.Sqrt(x * x + y * y); int b = (int)((Math.Atan2(x, y) + Math.PI) / (2 * Math.PI) * nb) % nb;
                    if (r > best[b]) { best[b] = r; bx[b] = x; by[b] = y; }
                }
            var ix = Enumerable.Range(0, nb).Where(i => best[i] > 0).ToList(); if (ix.Count > 0) ix.Add(ix[0]);
            return (ix.Select(i => by[i]).ToArray(), ix.Select(i => bx[i]).ToArray());
        }
    }
}
