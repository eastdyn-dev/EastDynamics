// EastDynamics - editor for a value / 1-D map / expression input (spring rate of travel, brake bias of speed, aero
// coefficients of speed and ride height): mode, table (paste from Excel), expression with live checking, and a preview plot.
using System;
using System.ComponentModel;
using System.Drawing;
using System.Drawing.Design;
using System.Globalization;
using System.Linq;
using System.Windows.Forms;
using System.Windows.Forms.Design;
using EastLap.Core;
using EastLap.Model;

namespace EastLap.UI
{
    /// <summary>A view object that edits sources of another object (the dialog's fallback and preview use that object).</summary>
    public interface ISourceOwner { object SourceOwner { get; } }
    public sealed class SourceEditor : UITypeEditor
    {
        public static SourcedInputs.Info InfoFor(string field)
        {
            switch (field)
            {
                case "HeaveRate": case "RollRate": case "CornerRate": return SourcedInputs.Spring;
                case "Bias": return SourcedInputs.BrakeBias;
                case "ClASource": return SourcedInputs.AeroClA;
                case "CdASource": return SourcedInputs.AeroCdA;
                case "BalanceSource": return SourcedInputs.AeroBalance;
                case "BumpStopForce": return SourcedInputs.BumpStop;
                case "PadMuFactor": return SourcedInputs.PadMu;
                case "RelaxationSource": return SourcedInputs.Relaxation;
                case "AssistSource": return SourcedInputs.Assist;
                case "SideForceSource": return SourcedInputs.AeroSide;
                case "YawMomentSource": return SourcedInputs.AeroYaw;
                case "RollMomentSource": return SourcedInputs.AeroRoll;
                case "FrictionMap": return SourcedInputs.Friction;
                case "WindSpeedSource": return SourcedInputs.WindSpeed;
                case "WindDirSource": return SourcedInputs.WindDir;
            }
            return null;
        }
        /// <summary>The value-mode number the source falls back to, from the owning object.</summary>
        public static double Fallback(object owner, string field)
        {
            switch (field)
            {
                case "PadMuFactor": case "FrictionMap": return 1;
                case "SideForceSource": case "YawMomentSource": case "RollMomentSource": return 0;
                case "BumpStopForce": return 0;
                case "RelaxationSource": return (owner as TyreSetup)?.RelaxationLength ?? 0.25;
                case "AssistSource": return (owner as SteeringSetup)?.AssistGain ?? 0;
                case "WindSpeedSource": return (owner as Conditions)?.WindKmh ?? 0;
                case "WindDirSource": return (owner as Conditions)?.WindFromDeg ?? 0;
            }
            switch (owner)
            {
                case AxleSprings sp: return field == "HeaveRate" ? sp.HeaveK : field == "RollRate" ? sp.RollK : sp.CornerK;
                case BrakeSetup b: return b.BiasFront;
                case AeroSetup a: { var n = a.Nominal(); return field == "ClASource" ? n.ClA : field == "CdASource" ? n.CdA : n.FrontShare; }
            }
            return 0;
        }
        public override UITypeEditorEditStyle GetEditStyle(ITypeDescriptorContext context) => UITypeEditorEditStyle.Modal;
        public override object EditValue(ITypeDescriptorContext context, IServiceProvider provider, object value)
        {
            var src = (value as ParamSource) ?? new ParamSource(); var field = context?.PropertyDescriptor?.Name ?? "";
            var info = InfoFor(field) ?? new SourcedInputs.Info { Label = field, XName = "x", XLabel = "x", Vars = new[] { "x" }, Help = "" };
            var owner = context?.Instance; if (owner is ISourceOwner so) owner = so.SourceOwner;
            var svc = provider?.GetService(typeof(IWindowsFormsEditorService)) as IWindowsFormsEditorService;
            using (var dlg = new SourceDialog(info, src.Clone(), Fallback(owner, field), owner))
            {
                var res = svc != null ? svc.ShowDialog(dlg) : dlg.ShowDialog();
                if (res != DialogResult.OK) return value;
                var r = dlg.Result;
                // keep the linear / static number consistent with the map (quasi-static tools use it)
                if (r.Active)
                {
                    if (owner is AxleSprings sp) { double k0 = r.Eval(Fallback(owner, field), "x", 0); if (field == "HeaveRate") sp.HeaveK = k0; else if (field == "RollRate") sp.RollK = k0; else sp.CornerK = k0; }
                }
                return r;
            }
        }
    }

    sealed class SourceDialog : Form
    {
        readonly SourcedInputs.Info info; readonly double fallback; readonly object owner;
        public ParamSource Result;
        readonly RadioButton rValue = new RadioButton { Text = "Value", AutoSize = true }, rMap = new RadioButton { Text = "1-D map", AutoSize = true }, rExpr = new RadioButton { Text = "Expression", AutoSize = true },
            rCoef = new RadioButton { Text = "Coefficient", AutoSize = true }, rMap2 = new RadioButton { Text = "2-D map", AutoSize = true };
        readonly ComboBox interp = Theme.Combo(new[] { "Linear", "Step", "Spline" }, 0, 90), extrap = Theme.Combo(new[] { "Flat ends", "Linear ends", "Loop (periodic)" }, 0, 120);
        readonly NumericUpDown inGain = Theme.Num(1, -1e6, 1e6, 4, 0.1, 80), inOff = Theme.Num(0, -1e6, 1e6, 4, 1, 80), outGain = Theme.Num(1, -1e6, 1e6, 4, 0.1, 80), outOff = Theme.Num(0, -1e6, 1e6, 4, 1, 80), coef = Theme.Num(0, -1e9, 1e9, 6, 0.1, 110);
        readonly TextBox map2 = new TextBox { Multiline = true, Dock = DockStyle.Fill, Font = new Font(FontFamily.GenericMonospace, 9.5f), ScrollBars = ScrollBars.Both, WordWrap = false, AcceptsReturn = true };
        readonly Panel coefPanel = new Panel { Dock = DockStyle.Fill }, map2Panel = new Panel { Dock = DockStyle.Fill };
        string rowVar;
        readonly DataGridView table = Theme.Grid(); readonly TextBox expr = new TextBox { Multiline = true, Height = 70, Font = new Font("Consolas", 10f), ScrollBars = ScrollBars.Vertical };
        readonly Label err = new Label { AutoSize = false, Height = 36, ForeColor = Theme.Bad }, valueNote = new Label { AutoSize = false, Height = 40 };
        readonly PlotControl plot = new PlotControl { Dock = DockStyle.Fill };
        readonly Panel mapPanel = new Panel { Dock = DockStyle.Fill }, exprPanel = new Panel { Dock = DockStyle.Fill }, valuePanel = new Panel { Dock = DockStyle.Fill };
        bool loading;

        public SourceDialog(SourcedInputs.Info info, ParamSource src, double fallback, object owner)
        {
            this.info = info; this.fallback = fallback; this.owner = owner; Result = src;
            Text = $"{info.Label}: value, map or expression"; Width = Theme.Px(820); Height = Theme.Px(600); StartPosition = FormStartPosition.CenterParent; FormBorderStyle = FormBorderStyle.Sizable; MinimizeBox = false;
            var help = UiBits.Hint(info.Help); help.Dock = DockStyle.Top;
            rowVar = info.Vars.Contains("n") ? "n" : null; rMap2.Enabled = rowVar != null;
            var modes = Theme.Row(Theme.Lbl("Source", Theme.Bold), rValue, rCoef, rMap, rMap2, rExpr); modes.Dock = DockStyle.Top;
            foreach (var rb in new[] { rValue, rMap, rExpr, rCoef, rMap2 }) rb.CheckedChanged += (s, e) => { if (((RadioButton)s).Checked) ModeChanged(); };
            var shape = Theme.Row(Theme.Lbl("Interpolation"), interp, Theme.Lbl("Outside the table"), extrap); shape.Dock = DockStyle.Top;
            var gains = Theme.Row(Theme.Lbl($"Input: {info.XName} x"), inGain, Theme.Lbl("+"), inOff, Theme.Lbl("  Output: y x"), outGain, Theme.Lbl("+"), outOff); gains.Dock = DockStyle.Top;
            new ToolTip().SetToolTip(gains, $"Maps, coefficient: y = output gain x f(input gain x {info.XName} + input offset) + output offset.");
            foreach (Control c in new Control[] { interp, extrap }) ((ComboBox)c).SelectedIndexChanged += (s, e) => { if (!loading) Refresh2(); };
            foreach (var n in new[] { inGain, inOff, outGain, outOff, coef }) n.ValueChanged += (s, e) => { if (!loading) Refresh2(); };
            // coefficient
            var coefRow = Theme.Row(Theme.Lbl($"{info.Label} = coefficient x {info.XName}:"), coef); coefRow.Dock = DockStyle.Top; coefPanel.Controls.Add(coefRow);
            // 2-D map
            var m2Help = UiBits.Hint($"First line: the {info.XLabel.ToLowerInvariant()} values ({info.XName}, {info.XUnit}). Each further line: a value of {rowVar} then the {info.Label.ToLowerInvariant()} at each {info.XName}. Tabs, commas or spaces; pastes from Excel."); m2Help.Dock = DockStyle.Top;
            map2.TextChanged += (s, e) => { if (!loading) Refresh2(); }; map2Panel.Controls.Add(map2); map2Panel.Controls.Add(m2Help);
            // value
            valueNote.Dock = DockStyle.Top; valueNote.Text = $"Uses the number in the grid: {Units.Fmt(fallback)} {info.Unit}."; valuePanel.Controls.Add(valueNote);
            // map
            table.AllowUserToAddRows = true; table.Dock = DockStyle.Fill;
            table.Columns.Add(Theme.Col("x", $"{info.XLabel} ({info.XName}) [{info.XUnit}]", 150, false, "G6")); table.Columns.Add(Theme.Col("y", $"{info.Label} [{info.Unit}]", 150, false, "G6"));
            table.CellEndEdit += (s, e) => Refresh2(); table.RowsRemoved += (s, e) => { if (!loading) Refresh2(); };
            var mapBtns = Theme.Row(Theme.Btn("Paste from clipboard", (s, e) => Paste()), Theme.Btn("Sort by X", (s, e) => SortRows()),
                Theme.Btn("Start from the value", (s, e) => FromValue()), Theme.Btn("Clear", (s, e) => { table.Rows.Clear(); Refresh2(); }));
            mapBtns.Dock = DockStyle.Bottom; mapPanel.Controls.Add(table); mapPanel.Controls.Add(mapBtns);
            // expression
            expr.Dock = DockStyle.Top; expr.TextChanged += (s, e) => { if (!loading) Refresh2(); };
            var vars = UiBits.Hint($"Variables: {string.Join(", ", info.Vars.Select(VarHelp))}.  Operators + - * / ** (or ^), comparisons, && || !.  Functions: {string.Join(", ", Expr.Functions)}; if(c, a, b); a when c otherwise b.  Constants pi, e.");
            vars.Dock = DockStyle.Top;
            var fmt = Theme.Row(Theme.Btn("Format", (s, e) => { if (Expr.TryParse(expr.Text, out var ex, out _)) expr.Text = ex.Format(); }), Theme.Btn("Start from the value", (s, e) => { expr.Text = Units.Fmt(fallback); }));
            fmt.Dock = DockStyle.Top; err.Dock = DockStyle.Top;
            exprPanel.Controls.Add(err); exprPanel.Controls.Add(fmt); exprPanel.Controls.Add(vars); exprPanel.Controls.Add(expr);
            // layout
            var editHost = new Panel { Dock = DockStyle.Fill }; editHost.Controls.Add(valuePanel); editHost.Controls.Add(mapPanel); editHost.Controls.Add(exprPanel); editHost.Controls.Add(coefPanel); editHost.Controls.Add(map2Panel);
            plot.XLabel = $"{info.XLabel} [{info.XUnit}]"; plot.YLabel = $"{info.Label} [{info.Unit}]"; plot.Title = "Preview";
            var split = Theme.Split(Orientation.Vertical, Theme.Px(380), editHost, plot, false);
            var ok = Theme.Btn("OK", (s, e) => Accept(), true); var cancel = Theme.Btn("Cancel", (s, e) => { DialogResult = DialogResult.Cancel; });
            var bot = Theme.Row(ok, cancel); bot.Dock = DockStyle.Bottom; bot.FlowDirection = FlowDirection.RightToLeft;
            Controls.Add(split); Controls.Add(gains); Controls.Add(shape); Controls.Add(modes); Controls.Add(help); Controls.Add(bot); AcceptButton = null; CancelButton = cancel; UiBits.Dialog(this);
            // load
            loading = true;
            for (int i = 0; i < (src.X?.Length ?? 0) && i < (src.Y?.Length ?? 0); i++) table.Rows.Add(src.X[i], src.Y[i]);
            expr.Text = src.Expression ?? "";
            interp.SelectedIndex = (int)src.Interp; extrap.SelectedIndex = (int)src.Extrap; coef.Value = (decimal)Math.Max(-1e9, Math.Min(1e9, src.Coefficient));
            inGain.Value = (decimal)src.InGain; inOff.Value = (decimal)src.InOffset; outGain.Value = (decimal)src.OutGain; outOff.Value = (decimal)src.OutOffset;
            if (src.Rows != null && src.Rows.Length > 0 && src.X != null && src.Z != null && src.Z.Length == src.Rows.Length * src.X.Length)
            {
                var sb = new System.Text.StringBuilder(string.Join("\t", src.X.Select(v => v.ToString("G6", CultureInfo.InvariantCulture)))).Append("\r\n");
                for (int r = 0; r < src.Rows.Length; r++) sb.Append(src.Rows[r].ToString("G6", CultureInfo.InvariantCulture)).Append('\t').Append(string.Join("\t", Enumerable.Range(0, src.X.Length).Select(c => src.Z[r * src.X.Length + c].ToString("G6", CultureInfo.InvariantCulture)))).Append("\r\n");
                map2.Text = sb.ToString();
            }
            (src.Mode == SourceMode.Map1D ? rMap : src.Mode == SourceMode.Expression ? rExpr : src.Mode == SourceMode.Coefficient ? rCoef : src.Mode == SourceMode.Map2D && rowVar != null ? rMap2 : rValue).Checked = true;
            loading = false; ModeChanged();
        }
        string VarHelp(string v)
        {
            switch (v)
            {
                case "x": return "x = element travel (mm, + compression)";
                case "v": return "v = speed (km/h)";
                case "hf": return "hf = front ride height (mm)";
                case "hr": return "hr = rear ride height (mm)";
                case "yaw": return "yaw = body slip / aero yaw (deg)";
                case "T": return "T = disc temperature (deg C)";
                case "Fz": return "Fz = wheel load (N)";
                case "s": return "s = distance along the track (m)";
                case "n": return "n = lateral offset from the line (m, + left)";
                case "t": return "t = time (s)";
            }
            return v;
        }
        SourceMode Mode => rMap.Checked ? SourceMode.Map1D : rExpr.Checked ? SourceMode.Expression : rCoef.Checked ? SourceMode.Coefficient : rMap2.Checked ? SourceMode.Map2D : SourceMode.Value;
        void ModeChanged()
        {
            valuePanel.Visible = Mode == SourceMode.Value; mapPanel.Visible = Mode == SourceMode.Map1D; exprPanel.Visible = Mode == SourceMode.Expression; coefPanel.Visible = Mode == SourceMode.Coefficient; map2Panel.Visible = Mode == SourceMode.Map2D;
            interp.Enabled = extrap.Enabled = Mode == SourceMode.Map1D || Mode == SourceMode.Map2D; foreach (var n in new[] { inGain, inOff, outGain, outOff }) n.Enabled = Mode != SourceMode.Value && Mode != SourceMode.Expression;
            Refresh2();
        }
        ParamSource Build()
        {
            var rows = table.Rows.Cast<DataGridViewRow>().Where(r => !r.IsNewRow).Select(r => (x: Parse(r.Cells[0].Value), y: Parse(r.Cells[1].Value))).Where(q => !double.IsNaN(q.x) && !double.IsNaN(q.y)).ToList();
            var p = new ParamSource
            {
                Mode = Mode, X = rows.Select(q => q.x).ToArray(), Y = rows.Select(q => q.y).ToArray(), Expression = expr.Text.Trim(), Interp = (InterpKind)Math.Max(0, interp.SelectedIndex), Extrap = (ExtrapKind)Math.Max(0, extrap.SelectedIndex),
                Coefficient = (double)coef.Value, InGain = (double)inGain.Value, InOffset = (double)inOff.Value, OutGain = (double)outGain.Value, OutOffset = (double)outOff.Value
            };
            if (Mode == SourceMode.Map2D)
            {
                var lines = map2.Text.Replace("\r", "").Split('\n').Select(l => l.Split(new[] { '\t', ',', ';', ' ' }, StringSplitOptions.RemoveEmptyEntries).Select(t => Fmt.Parse(t)).ToArray()).Where(a => a.Length > 0).ToList();
                if (lines.Count >= 2)
                {
                    var xs = lines[0]; var body = lines.Skip(1).Where(a => a.Length == xs.Length + 1).OrderBy(a => a[0]).ToList();
                    p.X = xs; p.Rows = body.Select(a => a[0]).ToArray(); p.Z = body.SelectMany(a => a.Skip(1)).ToArray(); p.Y = new double[0];
                }
            }
            return p;
        }
        static double Parse(object o) => Fmt.Parse(Convert.ToString(o, CultureInfo.InvariantCulture)?.Replace(',', '.') ?? "");
        void Refresh2()
        {
            if (loading) return; var s = Build(); var e = s.Mode == SourceMode.Value ? null : s.Error(info.Vars);
            err.Text = e == null ? (s.Mode == SourceMode.Expression ? "Expression OK." : "") : "Problem: " + e; err.ForeColor = e == null ? Theme.Good : Theme.Bad;
            plot.Clear();
            double x0, x1;
            switch (info.XName) { case "x": x0 = info == SourcedInputs.BumpStop ? 0 : -40; x1 = 40; break; case "T": x0 = 0; x1 = 700; break; case "Fz": x0 = 0; x1 = 3000; break; case "yaw": x0 = -20; x1 = 20; break; case "s": x0 = 0; x1 = 1500; break; case "t": x0 = 0; x1 = 60; break; default: x0 = 0; x1 = 130; break; }
            if (s.Mode == SourceMode.Map1D && s.X.Length >= 2) { x0 = Math.Min(x0, s.X.Min()); x1 = Math.Max(x1, s.X.Max()); }
            var xs = Interp.Linspace(x0, x1, 161);
            Func<string, double> other = k => k == "hf" ? (owner as AeroSetup)?.RefFrontRH ?? 0 : k == "hr" ? (owner as AeroSetup)?.RefRearRH ?? 0 : k == "yaw" ? 0 : double.NaN;
            if (s.Mode == SourceMode.Map2D && rowVar != null && s.Rows.Length > 0)
            {
                if (s.X.Length >= 2) { x0 = Math.Min(x0, s.X.Min()); x1 = Math.Max(x1, s.X.Max()); xs = Interp.Linspace(x0, x1, 161); }
                for (int r = 0; r < s.Rows.Length && r < 8; r++) { double rv = s.Rows[r]; plot.Add($"{rowVar} = {rv:G4}", xs, xs.Select(x => s.Eval(fallback, info.XName, x, k => k == rowVar ? rv : other(k), rowVar)).ToArray(), Theme.S(r), SeriesStyle.Line, 1.8f); }
                plot.Invalidate(); return;
            }
            var ys = xs.Select(x => s.Eval(fallback, info.XName, x, other)).ToArray();
            plot.Add(s.Mode == SourceMode.Value ? "Value" : s.Summary(), xs, ys, Theme.S(0), SeriesStyle.Line, 2f);
            if (s.Mode == SourceMode.Map1D && s.X.Length > 0) plot.Add("Map points", s.X, s.Y, Theme.S(1), SeriesStyle.Points);
            if (info.XName == "x" && s.Mode != SourceMode.Value)
            {
                var curve = new SpringCurve(s, fallback); plot.Texts.Add(new PlotText { X = x0, Y = ys.Where(Stats.Finite).DefaultIfEmpty(0).Max(), Text = $"force at +20 mm: {curve.Force(20):F0} N (linear {fallback * 20:F0} N)", Color = Theme.Text });
            }
            plot.Invalidate();
        }
        void Paste()
        {
            var txt = Clipboard.GetText(); int n = 0; loading = true;
            foreach (var line in txt.Split('\n'))
            {
                var t = line.Split(new[] { '\t', ',', ';', ' ' }, StringSplitOptions.RemoveEmptyEntries); if (t.Length < 2) continue;
                double x = Fmt.Parse(t[0]), y = Fmt.Parse(t[1]); if (double.IsNaN(x) || double.IsNaN(y)) continue;
                table.Rows.Add(x, y); n++;
            }
            loading = false; SortRows(); if (n == 0) err.Text = "The clipboard has no rows of two numbers.";
        }
        void SortRows()
        {
            var rows = table.Rows.Cast<DataGridViewRow>().Where(r => !r.IsNewRow).Select(r => (x: Parse(r.Cells[0].Value), y: Parse(r.Cells[1].Value))).Where(q => !double.IsNaN(q.x)).OrderBy(q => q.x).ToList();
            loading = true; table.Rows.Clear(); foreach (var r in rows) table.Rows.Add(r.x, r.y); loading = false; Refresh2();
        }
        void FromValue()
        {
            double[] xs = info.XName == "x" ? new[] { -40.0, -20, 0, 20, 40 } : new[] { 0.0, 40, 80, 120 };
            loading = true; table.Rows.Clear(); foreach (var x in xs) table.Rows.Add(x, fallback); loading = false; Refresh2();
        }
        void Accept()
        {
            var s = Build(); var e = s.Mode == SourceMode.Value ? null : s.Error(info.Vars);
            if (e != null) { MessageBox.Show(this, "Fix this first: " + e, Text, MessageBoxButtons.OK, MessageBoxIcon.Warning); return; }
            Result = s; DialogResult = DialogResult.OK;
        }
    }
}
