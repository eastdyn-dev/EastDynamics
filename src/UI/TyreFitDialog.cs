// EastDynamics - fit a PAC2002 tyre model to test data (Tyres page > Fit from data...). Load one or more runs (.mat or text
// with FZ, FY, SA, IA ... columns), pick the pressure, fit in the background, check the fit against the data per load and
// inclination, then use it for the axle's lateral or longitudinal model or save it as a .tir. The data stays on this computer
// and is not stored in the project; only the fitted file is.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using EastLap.Tyres;
using EastLap.Tyres.Fitting;

namespace EastLap.UI
{
    public sealed class TyreFitDialog : Form
    {
        const double Deg = Math.PI / 180;
        readonly ListBox files = new ListBox { IntegralHeight = false, BorderStyle = BorderStyle.Fixed3D, HorizontalScrollbar = true };
        readonly ComboBox pressure = Theme.Combo(new[] { "Pressure: the one with most data" }, 0, 230), camber = Theme.Combo(new string[0], 0, 110), alphaLvl = Theme.Combo(new string[0], 0, 110);
        readonly NumericUpDown fnom = Theme.Num(0, 0, 10000, 0, 10, 80), radius = Theme.Num(0, 0, 1, 4, 0.001, 80);
        readonly CheckBox fitFy = new CheckBox { Text = "Fy and Mz", Checked = true, AutoSize = true, Margin = new Padding(6, 6, 3, 3) },
            fitFx = new CheckBox { Text = "Fx", Checked = true, AutoSize = true, Margin = new Padding(6, 6, 3, 3) },
            fitCom = new CheckBox { Text = "Combined slip", Checked = true, AutoSize = true, Margin = new Padding(6, 6, 3, 3) };
        readonly RichTextBox report = new RichTextBox { ReadOnly = true, WordWrap = false, Dock = DockStyle.Fill, BorderStyle = BorderStyle.None, DetectUrls = false, Font = new Font(FontFamily.GenericMonospace, 8.25f) };
        readonly Label status = Theme.Lbl("Add the test runs to fit: .mat files or text files with FZ, FY, SA, IA (and FX, SR, MZ, P, V) columns.", Theme.Small, Theme.Muted);
        readonly PlotControl fyPlot = new PlotControl { Dock = DockStyle.Fill, Title = "Pure lateral force: data (points) and fit (lines)", XLabel = "Slip angle [deg]", YLabel = "Fy [N]" },
            mzPlot = new PlotControl { Dock = DockStyle.Fill, Title = "Aligning moment: data (points) and fit (lines)", XLabel = "Slip angle [deg]", YLabel = "Mz [Nm]" },
            fxPlot = new PlotControl { Dock = DockStyle.Fill, Title = "Pure longitudinal force: data (points) and fit (lines)", XLabel = "Slip ratio [-]", YLabel = "Fx [N]" },
            cxPlot = new PlotControl { Dock = DockStyle.Fill, Title = "Combined: Fx at a slip angle", XLabel = "Slip ratio [-]", YLabel = "Fx [N]" },
            cyPlot = new PlotControl { Dock = DockStyle.Fill, Title = "Combined: Fy at a slip angle", XLabel = "Slip ratio [-]", YLabel = "Fy [N]" };
        readonly Button fitBtn, stopBtn, latBtn, lonBtn, saveBtn;
        readonly List<string> paths = new List<string>();
        readonly string template;
        TyreData data; TyreBins bins; double[] pressures = new double[0]; TyreFitResult result; CancellationTokenSource cts;

        /// <summary>The fitted file and a name for it once the user chose to use it.</summary>
        public string FittedText => result?.TirText;
        public string FittedName { get; private set; } = "";
        /// <summary>True: use it as the lateral model; false: as the longitudinal model.</summary>
        public bool UseAsLateral { get; private set; }

        public TyreFitDialog(string templateTir, string axleName)
        {
            template = templateTir;
            Text = "Fit a tyre model to test data (" + axleName + ")"; Font = Theme.UiFont; BackColor = Theme.Bg; StartPosition = FormStartPosition.CenterParent; ShowInTaskbar = false; MinimizeBox = false;
            Size = new Size(Theme.Px(1180), Theme.Px(760));
            var add = Theme.Btn("Add runs...", (s, e) => AddFiles()); var rem = Theme.Btn("Remove", (s, e) => RemoveFile());
            fitBtn = Theme.Btn("Fit", (s, e) => RunFit(), true, 80); stopBtn = Theme.Btn("Stop", (s, e) => cts?.Cancel(), false, 70); stopBtn.Enabled = false;
            var filesBox = Theme.Group("Test runs (one tyre, one rim)", files); filesBox.Dock = DockStyle.Fill;
            var opts = Theme.Stack(
                Theme.Row(add, rem),
                Theme.Header("Conditions"), Theme.Row(pressure),
                Theme.Row(Theme.Lbl("Nominal load FNOMIN [N] (0 = auto)"), fnom),
                Theme.Row(Theme.Lbl("Unloaded radius [m] (0 = from the current file)"), radius),
                Theme.Header("Fit"), Theme.Row(fitFy, fitFx, fitCom), Theme.Row(fitBtn, stopBtn),
                UiBits.Hint("PAC2002 has no pressure terms: each pressure is a separate fit. Fy and Mz need cornering runs (slip angle sweeps), Fx a drive/brake run (slip ratio sweeps at zero slip angle), combined slip drive/brake sweeps at set slip angles."));
            var left = Theme.Split(Orientation.Horizontal, 170, filesBox, opts, true);
            var tabs = new SegTabs(); tabs.Add("Lateral Fy", fyPlot); tabs.Add("Aligning Mz", mzPlot); tabs.Add("Longitudinal Fx", fxPlot); tabs.Add("Combined Fx", cxPlot); tabs.Add("Combined Fy", cyPlot);
            var plotPane = new Panel { Dock = DockStyle.Fill }; plotPane.Controls.Add(tabs);
            plotPane.Controls.Add(Theme.Row(Theme.Lbl("Inclination"), camber, Theme.Lbl("Combined at slip angle"), alphaLvl));
            var repBox = Theme.Group("Fit report", report); repBox.Dock = DockStyle.Fill;
            var right = Theme.Split(Orientation.Horizontal, 430, plotPane, repBox, false);
            var body = Theme.Split(Orientation.Vertical, 360, left, right, true);
            latBtn = Theme.Btn("Use as lateral model (Fy, Mz)", (s, e) => Use(true), true); lonBtn = Theme.Btn("Use as longitudinal model (Fx)", (s, e) => Use(false));
            saveBtn = Theme.Btn("Save .tir...", (s, e) => Save()); var close = Theme.Btn("Close", (s, e) => Close(), false, 80);
            latBtn.Enabled = lonBtn.Enabled = saveBtn.Enabled = false;
            var bottom = new FlowLayoutPanel { Dock = DockStyle.Bottom, Height = Theme.Px(36), FlowDirection = FlowDirection.RightToLeft, Padding = new Padding(Theme.Px(6), Theme.Px(4), Theme.Px(6), 0), BackColor = Theme.Panel };
            bottom.Controls.Add(close); bottom.Controls.Add(saveBtn); bottom.Controls.Add(lonBtn); bottom.Controls.Add(latBtn);
            var top = Theme.Row(status); top.BackColor = Theme.Panel; top.Padding = new Padding(Theme.Px(4));
            Controls.Add(body); Controls.Add(top); Controls.Add(bottom); CancelButton = close;
            camber.SelectedIndexChanged += (s, e) => Plot(); alphaLvl.SelectedIndexChanged += (s, e) => Plot();
            FormClosing += (s, e) => cts?.Cancel();
            Theme.Apply(this);
        }

        void AddFiles()
        {
            using (var d = new OpenFileDialog { Multiselect = true, Title = "Tyre test runs", Filter = "Tyre test data|*.mat;*.dat;*.txt;*.csv;*.tsv|All|*.*" })
            {
                if (d.ShowDialog(this) != DialogResult.OK) return;
                foreach (var f in d.FileNames) if (!paths.Contains(f)) { paths.Add(f); files.Items.Add(Path.GetFileName(f)); }
            }
            LoadData();
        }
        void RemoveFile()
        {
            int i = files.SelectedIndex; if (i < 0) return;
            paths.RemoveAt(i); files.Items.RemoveAt(i); LoadData();
        }

        /// <summary>Reads the runs in the background and lists the pressures they hold.</summary>
        async void LoadData()
        {
            data = null; bins = null; result = null; Busy(true); Clear();
            if (paths.Count == 0) { status.Text = "No runs."; Busy(false); return; }
            status.Text = "Reading " + paths.Count + " run(s)...";
            var list = paths.ToList();
            try
            {
                data = await Task.Run(() => TyreData.Merge(list.Select(p => TyreData.LoadAny(p))));
                var b = await Task.Run(() => SteadyState.Separate(data));
                pressures = b.PressureLevels;
                pressure.Items.Clear(); pressure.Items.Add("Pressure: the one with most data");
                foreach (var p in b.PressureLevels) pressure.Items.Add($"{p:0} kPa ({p / 6.894757:0.0} psi)");
                pressure.SelectedIndex = 0;
                status.Text = $"{data.Samples.Count:N0} samples; {b.LoadLevels.Length} loads, {b.GammaLevels.Length} inclinations" + (b.PressureLevels.Length > 0 ? $", {b.PressureLevels.Length} pressures" : "") + ". Press Fit.";
                report.Text = string.Join(Environment.NewLine, data.Notes.Concat(b.Notes).Select(n => "! " + n));
            }
            catch (Exception ex) { data = null; status.Text = "Could not read the data: " + ex.Message; }
            Busy(false);
        }

        async void RunFit()
        {
            if (data == null) { status.Text = "Add test runs first."; return; }
            cts = new CancellationTokenSource(); var ct = cts.Token; Busy(true);
            var ss = new SteadyStateOptions();
            int pi = pressure.SelectedIndex;
            ss.Pressure = pi > 0 && pi - 1 < pressures.Length ? pressures[pi - 1] : double.NaN;
            var o = new TyreFitOptions
            {
                Fnomin = (double)fnom.Value, UnloadedRadius = (double)radius.Value, FitFy = fitFy.Checked, FitMz = fitFy.Checked, FitFx = fitFx.Checked, FitCombined = fitCom.Checked,
                TemplateTir = template, Source = string.Join(", ", paths.Select(Path.GetFileName)),
            };
            var progress = new Progress<string>(m => status.Text = m);
            try
            {
                var sw = System.Diagnostics.Stopwatch.StartNew();
                var r = await Task.Run(() =>
                {
                    var b = SteadyState.Separate(data, ss); b.Notes.InsertRange(0, data.Notes);
                    return TyreFitter.Fit(b, o, progress, ct);
                }, ct);
                result = r; bins = r.Bins;
                report.Text = TyreFitter.Report(r).Replace("\n", Environment.NewLine);
                status.Text = $"Fitted in {sw.Elapsed.TotalSeconds:0.0} s: " + (r.Stages.Count == 0 ? "nothing could be fitted (see the report)." : string.Join("; ", r.Stages.Select(st => $"{Short(st.Name)} {st.RmsPercent:0.0} %")) + " RMS error of peak.");
                FillLevels(); Plot();
            }
            catch (OperationCanceledException) { status.Text = "Stopped."; }
            catch (Exception ex) { status.Text = "The fit failed: " + ex.Message; }
            Busy(false);
        }
        static string Short(string stage) => stage.StartsWith("Pure lateral") ? "Fy" : stage.StartsWith("Aligning") ? "Mz" : stage.StartsWith("Pure longitudinal") ? "Fx" : stage.StartsWith("Combined: Fx") ? "combined Fx" : "combined Fy";

        void Busy(bool b)
        {
            fitBtn.Enabled = !b && paths.Count > 0; stopBtn.Enabled = b; files.Enabled = !b; UseWaitCursor = b;
            bool ok = !b && result != null && result.Stages.Count > 0;
            latBtn.Enabled = ok && result.Stages.Any(s => s.Name.StartsWith("Pure lateral"));
            lonBtn.Enabled = ok && result.Model != null && result.Model.HasLongitudinal;
            saveBtn.Enabled = ok;
        }

        void FillLevels()
        {
            camber.Items.Clear(); foreach (var g in bins.GammaLevels) camber.Items.Add($"{g / Deg:0.0} deg"); if (camber.Items.Count > 0) camber.SelectedIndex = 0;
            alphaLvl.Items.Clear();
            foreach (var a in bins.Combined.Select(p => Math.Round(p.Alpha / Deg)).Distinct().OrderBy(a => a)) alphaLvl.Items.Add($"{a:0} deg");
            if (alphaLvl.Items.Count > 0) alphaLvl.SelectedIndex = 0;
        }

        void Clear() { foreach (var p in new[] { fyPlot, mzPlot, fxPlot, cxPlot, cyPlot }) p.Clear(); }

        /// <summary>Data points and the fitted curve per load level, at the chosen inclination (and slip angle for combined slip).</summary>
        void Plot()
        {
            Clear();
            if (result?.Model == null || bins == null || camber.SelectedIndex < 0) return;
            var m = result.Model; double g = bins.GammaLevels[camber.SelectedIndex];
            bool Sel(TyrePoint p) => Math.Abs(p.GammaLevel - g) < 1e-9;
            for (int i = 0; i < bins.LoadLevels.Length; i++)
            {
                double fz = bins.LoadLevels[i]; var c = Theme.S(i); string nm = $"{fz:0} N";
                bool L(TyrePoint p) => Math.Abs(p.FzLevel - fz) < 1e-9 && Sel(p);
                var lat = bins.Lateral.Where(L).ToList();
                if (lat.Count > 0)
                {
                    var a = Range(lat.Min(p => p.Alpha), lat.Max(p => p.Alpha));
                    fyPlot.Add(nm, lat.Select(p => p.Alpha / Deg).ToArray(), lat.Select(p => p.Fy).ToArray(), c, SeriesStyle.Points);
                    fyPlot.Add("", a.Select(x => x / Deg).ToArray(), a.Select(x => m.Fy0(x, g, fz)).ToArray(), c);
                    if (result.Stages.Any(s => s.Name.StartsWith("Aligning")))
                    {
                        mzPlot.Add(nm, lat.Select(p => p.Alpha / Deg).ToArray(), lat.Select(p => p.Mz).ToArray(), c, SeriesStyle.Points);
                        mzPlot.Add("", a.Select(x => x / Deg).ToArray(), a.Select(x => m.Mz0(x, g, fz)).ToArray(), c);
                    }
                }
                var lon = bins.Longitudinal.Where(L).ToList();
                if (lon.Count > 0 && m.HasLongitudinal)
                {
                    var k = Range(lon.Min(p => p.Kappa), lon.Max(p => p.Kappa));
                    fxPlot.Add(nm, lon.Select(p => p.Kappa).ToArray(), lon.Select(p => p.Fx).ToArray(), c, SeriesStyle.Points);
                    fxPlot.Add("", k, k.Select(x => m.Fx0(x, g, fz)).ToArray(), c);
                }
                if (alphaLvl.SelectedIndex >= 0 && result.Stages.Any(s => s.Name.StartsWith("Combined")))
                {
                    double aDeg = double.Parse(alphaLvl.Text.Split(' ')[0], CultureInfo.CurrentCulture);
                    var com = bins.Combined.Where(p => L(p) && Math.Abs(p.Alpha / Deg - aDeg) < 1).ToList();
                    if (com.Count > 0)
                    {
                        double am = com.Average(p => p.Alpha); var k = Range(com.Min(p => p.Kappa), com.Max(p => p.Kappa));
                        var mx = k.Select(x => TyreFitter.Model(m, new TyrePoint { Fz = fz, Alpha = am, Kappa = x, Gamma = g }, TyreFitter.Kind.CombinedFx)).ToArray();
                        var my = k.Select(x => TyreFitter.Model(m, new TyrePoint { Fz = fz, Alpha = am, Kappa = x, Gamma = g }, TyreFitter.Kind.CombinedFy)).ToArray();
                        cxPlot.Add(nm, com.Select(p => p.Kappa).ToArray(), com.Select(p => p.Fx).ToArray(), c, SeriesStyle.Points); cxPlot.Add("", k, mx, c);
                        cyPlot.Add(nm, com.Select(p => p.Kappa).ToArray(), com.Select(p => p.Fy).ToArray(), c, SeriesStyle.Points); cyPlot.Add("", k, my, c);
                    }
                }
            }
        }
        static double[] Range(double lo, double hi, int n = 121) => Enumerable.Range(0, n).Select(i => lo + (hi - lo) * i / (n - 1)).ToArray();

        string DefaultName()
        {
            var b = paths.Count > 0 ? Path.GetFileNameWithoutExtension(paths[0]) : "tyre";
            return b + (bins != null && !double.IsNaN(bins.Pressure) ? $"_{bins.Pressure:0}kPa" : "") + "_fit.tir";
        }
        void Use(bool lateral)
        {
            if (result == null) return;
            FittedName = DefaultName(); UseAsLateral = lateral; DialogResult = DialogResult.OK; Close();
        }
        void Save()
        {
            if (result == null) return;
            using (var d = new SaveFileDialog { Filter = "Tyre property file|*.tir", FileName = DefaultName() })
            {
                if (d.ShowDialog(this) != DialogResult.OK) return;
                File.WriteAllText(d.FileName, result.TirText.Replace("\n", "\r\n"));
                status.Text = "Saved " + Path.GetFileName(d.FileName) + ".";
            }
        }
    }
}
