// EastDynamics - Simulate > Run setup: what every 15-DOF transient run carries besides the vehicle: the integrator, the run
// script (parameters, extra outputs, user states, events), imported channels (time or distance series that replace, add to or
// multiply the steering, steering torque, throttle, brake or wind), the state to start from, and the output and echo files.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Windows.Forms;
using EastLap.Analysis;
using EastLap.Dynamics;
using EastLap.IO;
using EastLap.Model;

namespace EastLap.UI
{
    public static class RunSetupDialog
    {
        const string ScriptHelp =
            "One statement per line, # starts a comment.\r\n" +
            "  PARAM  name = expr           a parameter, evaluated at the start\r\n" +
            "  OUTPUT name [unit] = expr    an extra channel recorded with the run\r\n" +
            "  STATE  name = initial  /  DERIV name = expr      a user state and its time derivative\r\n" +
            "  EVENT  condition : action ; action ...         once, when the condition becomes true (EVENT* every time)\r\n" +
            "         actions: throttle = e | brake = e | steer = e (deg) | steer_torque = e (N m) | throttle += e | release throttle|brake|steer|all\r\n" +
            "                  name = e (a PARAM or STATE) | STOP | MESSAGE \"text\" | WRITE ON | WRITE OFF\r\n" +
            "  WRITE  condition             keep only the samples where the condition holds\r\n" +
            "Variables: time, distance, speed (m/s), speed_kmh, lateral_velocity, yaw_rate, roll, pitch, roll_rate, pitch_rate (deg, deg/s), heave (mm), x, y, heading,\r\n" +
            "steering_wheel (deg), rack (mm), throttle, brake, ax, ay (g), wheel_speed_FL.. (km/h), travel_FL.. (mm), disc_temp_FL.. (deg C).";
        const string Example =
            "# brake test: full throttle to 80 km/h, then 60 % brake until stopped\r\nPARAM target = 80\r\nOUTPUT decel [g] = -ax\r\n" +
            "EVENT time > 0 : throttle = 1\r\nEVENT speed_kmh > target : throttle = 0 ; brake = 0.6 ; MESSAGE \"braking\"\r\nEVENT speed_kmh < 2 : STOP\r\n";

        public static void Show(MainForm owner)
        {
            var S = owner.S; var sim = S.Sim; sim.Imports = sim.Imports ?? new List<ImportChannel>(); sim.OutputChannels = sim.OutputChannels ?? new List<string>();
            var f = new Form { Text = "Run setup: integrator, script, imported channels, outputs", Width = Theme.Px(980), Height = Theme.Px(700), StartPosition = FormStartPosition.CenterParent, MinimizeBox = false, ShowInTaskbar = false, Font = Theme.UiFont, BackColor = Theme.Bg };
            var tabs = new TabControl { Dock = DockStyle.Fill };
            var mono = new Font(FontFamily.GenericMonospace, 9.5f);

            // ---------------------------------------------------------------- general
            var tGen = new TabPage("Solver and start") { BackColor = Theme.Bg, Padding = new Padding(Theme.Px(10)) };
            var integ = Theme.Combo(new[] { "Runge-Kutta 4 (default)", "Heun (Runge-Kutta 2)", "Euler", "Adams-Bashforth 2", "Adams-Bashforth-Moulton 2" }, (int)sim.Integrator, 260);
            var dt = Theme.Num(sim.TimeStep * 1000, 0.05, 10, 2, 0.1, 90);
            var startRuns = S.Store.Runs.OrderByDescending(r => r.Created).Take(200).ToList(); var withState = new List<RunMeta>();
            var start = Theme.Combo(new[] { "The analysis' own start (steady at its speed)" }, 0, 460);
            foreach (var m in startRuns)
            {
                // only runs that saved their final state (loaded lazily: the scalars are in the run file)
                SimResult r = null; try { r = S.Store.Load(m.Id); } catch { }
                if (RunScript.StateOf(r) == null) continue; withState.Add(m); start.Items.Add($"End of {m.Name}  ({m.Created}, {r.Scalars["state:time"]:F2} s, {r.Scalars["state:3"] * 3.6:F1} km/h)");
                if (withState.Count >= 40) break;
            }
            int si = withState.FindIndex(m => m.Id == sim.StartFromRunId); start.SelectedIndex = si < 0 ? 0 : si + 1;
            var gen = new TableLayoutPanel { Dock = DockStyle.Top, AutoSize = true, ColumnCount = 2 };
            void GRow(string l, Control c, string tip) { var lb = Theme.Lbl(l); gen.Controls.Add(lb); gen.Controls.Add(c); new ToolTip().SetToolTip(c, tip); new ToolTip().SetToolTip(lb, tip); }
            GRow("Integration method", integ, "Fixed-step method of the 15-DOF transient runs (laps, manoeuvres). The quasi-static calculations always use Runge-Kutta 4.");
            GRow("Time step [ms]", dt, "1 ms suits most cars; stiff frame twist or very light wheels may need less.");
            GRow("Start from", start, "Start transient manoeuvres from the final state of an earlier run (position, speeds, suspension, wheel spins, disc temperatures...). Every run saves its final state.");
            tGen.Controls.Add(gen);

            // ---------------------------------------------------------------- script
            var tScr = new TabPage("Run script") { BackColor = Theme.Bg, Padding = new Padding(Theme.Px(6)) };
            var script = new TextBox { Dock = DockStyle.Fill, Multiline = true, ScrollBars = ScrollBars.Both, WordWrap = false, AcceptsReturn = true, AcceptsTab = true, Font = mono, Text = (sim.Script ?? "").Replace("\r\n", "\n").Replace("\n", "\r\n") };
            var help = new TextBox { Dock = DockStyle.Bottom, Height = Theme.Px(150), Multiline = true, ReadOnly = true, Font = new Font(FontFamily.GenericMonospace, 8.5f), Text = ScriptHelp, BackColor = Theme.Surface, ForeColor = Theme.Muted, BorderStyle = BorderStyle.None, ScrollBars = ScrollBars.Vertical };
            var check = new Label { AutoSize = true, ForeColor = Theme.Muted, Margin = new Padding(8, 7, 3, 3) };
            var srow = Theme.Row(Theme.Btn("Check", (s, e) =>
            {
                RunScript rs; try { rs = new RunScript(S.Model(), script.Text, null); } catch (Exception ex) { check.Text = ex.Message; check.ForeColor = Theme.Muted; return; }
                check.Text = rs.Errors.Count == 0 ? "No errors." : string.Join("   ", rs.Errors.Take(4)); check.ForeColor = rs.Errors.Count == 0 ? Color.FromArgb(0, 110, 40) : Color.FromArgb(170, 20, 20);
            }), Theme.Btn("Insert example", (s, e) => { script.SelectedText = Example; }), Theme.Btn("Clear", (s, e) => script.Clear()), check);
            srow.Dock = DockStyle.Top;
            tScr.Controls.Add(script); tScr.Controls.Add(help); tScr.Controls.Add(srow);

            // ---------------------------------------------------------------- imported channels
            var tImp = new TabPage("Imported channels") { BackColor = Theme.Bg, Padding = new Padding(Theme.Px(6)) };
            var grid = new DataGridView { Dock = DockStyle.Fill, AllowUserToAddRows = false, RowHeadersVisible = false, AutoSizeColumnsMode = DataGridViewAutoSizeColumnsMode.Fill, BackgroundColor = Theme.Surface, SelectionMode = DataGridViewSelectionMode.FullRowSelect };
            grid.Columns.Add(new DataGridViewCheckBoxColumn { HeaderText = "On", FillWeight = 20 });
            grid.Columns.Add(new DataGridViewComboBoxColumn { HeaderText = "Acts on", DataSource = Enum.GetNames(typeof(ImportTarget)), FillWeight = 70 });
            grid.Columns.Add(new DataGridViewComboBoxColumn { HeaderText = "How", DataSource = Enum.GetNames(typeof(ImportMode)), FillWeight = 45 });
            grid.Columns.Add(new DataGridViewCheckBoxColumn { HeaderText = "By distance", FillWeight = 35 });
            grid.Columns.Add(new DataGridViewTextBoxColumn { HeaderText = "Gain", FillWeight = 30 });
            grid.Columns.Add(new DataGridViewTextBoxColumn { HeaderText = "Offset", FillWeight = 30 });
            grid.Columns.Add(new DataGridViewTextBoxColumn { HeaderText = "Source", ReadOnly = true, FillWeight = 160 });
            grid.Columns.Add(new DataGridViewTextBoxColumn { HeaderText = "Points", ReadOnly = true, FillWeight = 30 });
            var work = sim.Imports.Select(q => IO.Json.Clone(q)).ToList();
            void Fill() { grid.Rows.Clear(); foreach (var q in work) grid.Rows.Add(q.Enabled, q.Target.ToString(), q.Mode.ToString(), q.ByDistance, q.Gain.ToString("0.####", CultureInfo.InvariantCulture), q.Offset.ToString("0.####", CultureInfo.InvariantCulture), $"{q.Source} : {q.Channel}", q.X?.Length ?? 0); }
            void Read()
            {
                for (int i = 0; i < work.Count && i < grid.Rows.Count; i++)
                {
                    var c = grid.Rows[i].Cells; var q = work[i];
                    q.Enabled = c[0].Value is bool b && b; Enum.TryParse(c[1].Value as string, out q.Target); Enum.TryParse(c[2].Value as string, out q.Mode); q.ByDistance = c[3].Value is bool bd && bd;
                    if (double.TryParse(Convert.ToString(c[4].Value, CultureInfo.InvariantCulture), NumberStyles.Float, CultureInfo.InvariantCulture, out var g)) q.Gain = g;
                    if (double.TryParse(Convert.ToString(c[5].Value, CultureInfo.InvariantCulture), NumberStyles.Float, CultureInfo.InvariantCulture, out var o)) q.Offset = o;
                }
            }
            ImportTarget Guess(string ch)
            {
                var c = ch.ToLowerInvariant();
                return c.Contains("torque") ? ImportTarget.SteeringTorque : c.Contains("steer") || c.Contains("swa") ? ImportTarget.SteeringWheelDeg : c.Contains("brake") ? ImportTarget.Brake : c.Contains("wind") ? ImportTarget.WindKmh : ImportTarget.Throttle;
            }
            var fromCsv = Theme.Btn("Add from a CSV file...", (s, e) =>
            {
                Read();
                using (var d = new OpenFileDialog { Filter = "CSV / text|*.csv;*.txt|All files|*.*", Title = "Channel file (a row of names, then columns of numbers)" })
                {
                    if (d.ShowDialog(f) != DialogResult.OK) return;
                    try
                    {
                        var rows = Csv.Read(File.ReadAllText(d.FileName)); var head = rows[0]; var nums = rows.Skip(1).Where(r => r.Length == head.Length && double.TryParse(r[0], NumberStyles.Float, CultureInfo.InvariantCulture, out _)).ToList();
                        string xn = Pick(f, "Column for time or distance", head, 0); if (xn == null) return; string yn = Pick(f, "Column to import", head, Math.Min(1, head.Length - 1)); if (yn == null) return;
                        int xi = Array.IndexOf(head, xn), yi = Array.IndexOf(head, yn);
                        double P(string v) => double.TryParse(v, NumberStyles.Float, CultureInfo.InvariantCulture, out var q) ? q : double.NaN;
                        var pts = nums.Select(r => (x: P(r[xi]), y: P(r[yi]))).Where(p => !double.IsNaN(p.x) && !double.IsNaN(p.y)).OrderBy(p => p.x).ToList();
                        work.Add(new ImportChannel { Enabled = true, Target = Guess(yn), Mode = ImportMode.Replace, ByDistance = xn.ToLowerInvariant().Contains("dist"), Source = Path.GetFileName(d.FileName), Channel = yn, X = pts.Select(p => p.x).ToArray(), Y = pts.Select(p => p.y).ToArray() });
                        Fill();
                    }
                    catch (Exception ex) { MessageBox.Show(f, ex.Message, "Import", MessageBoxButtons.OK, MessageBoxIcon.Warning); }
                }
            });
            var fromRun = Theme.Btn("Add from a result...", (s, e) =>
            {
                Read();
                var runs = S.Store.Runs.OrderByDescending(r => r.Created).Take(100).ToList(); var label = Pick(f, "Result", runs.Select(r => $"{r.Name}  ({r.Created})").ToArray(), 0); if (label == null) return;
                var m = runs[runs.FindIndex(r => $"{r.Name}  ({r.Created})" == label)]; var res = S.Store.Load(m.Id); if (res == null) return;
                var ch = Pick(f, "Channel", res.Names.Where(n => n != "time" && n != "distance").ToArray(), Math.Max(0, res.Names.Where(n => n != "time" && n != "distance").ToList().IndexOf("steering_wheel"))); if (ch == null) return;
                bool byD = res["distance"] != null && MessageBox.Show(f, "Follow the channel by distance? (No = by time)", "Import", MessageBoxButtons.YesNo) == DialogResult.Yes;
                var xs = res[byD ? "distance" : "time"]; var ys = res[ch]; if (xs == null || ys == null) return;
                var pts = xs.Zip(ys, (x, y) => (x, y)).Where(p => !double.IsNaN(p.x) && !double.IsNaN(p.y)).GroupBy(p => p.x).Select(g => g.First()).OrderBy(p => p.x).ToList();
                work.Add(new ImportChannel { Enabled = true, Target = Guess(ch), Mode = ImportMode.Replace, ByDistance = byD, Source = m.Name, Channel = ch, X = pts.Select(p => p.x).ToArray(), Y = pts.Select(p => p.y).ToArray() }); Fill();
            });
            var remove = Theme.Btn("Remove", (s, e) => { Read(); if (grid.CurrentRow != null && grid.CurrentRow.Index < work.Count) { work.RemoveAt(grid.CurrentRow.Index); Fill(); } });
            var irow = Theme.Row(fromCsv, fromRun, remove, Theme.Lbl("Steering wheel in deg as the run records it; throttle and brake 0-1; steering torque N m; wind km/h.", null, Theme.Muted)); irow.Dock = DockStyle.Top;
            tImp.Controls.Add(grid); tImp.Controls.Add(irow); Fill();

            // ---------------------------------------------------------------- outputs
            var tOut = new TabPage("Output files") { BackColor = Theme.Bg, Padding = new Padding(Theme.Px(6)) };
            var write = new CheckBox { Text = "Write an output file after every run (Documents\\EastDynamics\\Outputs)", Checked = sim.WriteOutputFiles, AutoSize = true };
            var echo = new CheckBox { Text = "Write an echo file (every parameter, the inputs and the final state) with every run", Checked = sim.WriteEchoFiles, AutoSize = true };
            var fmt = Theme.Combo(new[] { "CSV (names and units rows)", "Binary (EastDynamics results file)" }, (int)sim.OutputFileFormat, 220);
            var hz = Theme.Num(sim.OutputHz, 0, 1000, 1, 10, 80); var cond = new TextBox { Text = sim.OutputCondition ?? "", Width = Theme.Px(260) };
            var orow = Theme.Row(Theme.Lbl("Format"), fmt, Theme.Lbl("Rate [Hz, 0 = every sample]"), hz, Theme.Lbl("Only where"), cond); new ToolTip().SetToolTip(cond, "An expression of the run's channels, e.g. speed > 10 && time > 2. Empty = every sample.");
            var list = new ListView { Dock = DockStyle.Fill, View = View.Details, CheckBoxes = true, FullRowSelect = true, BackColor = Theme.Surface };
            list.Columns.Add("Channel", Theme.Px(220)); list.Columns.Add("Unit", Theme.Px(80)); list.Columns.Add("What it is", Theme.Px(520));
            var find = new TextBox { Width = Theme.Px(200) }; var count = new Label { AutoSize = true, ForeColor = Theme.Muted, Margin = new Padding(8, 7, 3, 3) };
            var cat = new List<OutputVariable>(); try { cat = OutputCatalog.For(S.Model()); } catch { }
            var chosen = new HashSet<string>(sim.OutputChannels); bool filling = false;
            void FillList()
            {
                filling = true; list.BeginUpdate(); list.Items.Clear(); list.Groups.Clear(); var q = find.Text.Trim();
                foreach (var g in cat.Where(v => q == "" || (v.Name + " " + v.Description).IndexOf(q, StringComparison.OrdinalIgnoreCase) >= 0).GroupBy(v => v.Category))
                {
                    var grp = new ListViewGroup(g.Key); list.Groups.Add(grp);
                    foreach (var v in g) list.Items.Add(new ListViewItem(new[] { v.Name, v.Unit, v.Description }, grp) { Checked = chosen.Contains(v.Name) });
                }
                list.EndUpdate(); filling = false; count.Text = chosen.Count == 0 ? "No channel chosen: every channel is written." : $"{chosen.Count} channels chosen.";
            }
            list.ItemChecked += (s, e) => { if (filling) return; if (e.Item.Checked) chosen.Add(e.Item.Text); else chosen.Remove(e.Item.Text); count.Text = chosen.Count == 0 ? "No channel chosen: every channel is written." : $"{chosen.Count} channels chosen."; };
            find.TextChanged += (s, e) => FillList();
            var frow = Theme.Row(Theme.Lbl("Find"), find, Theme.Btn("None", (s, e) => { chosen.Clear(); FillList(); }), count);
            var top = new FlowLayoutPanel { Dock = DockStyle.Top, FlowDirection = FlowDirection.TopDown, AutoSize = true, WrapContents = false };
            top.Controls.Add(write); top.Controls.Add(echo); top.Controls.Add(orow); top.Controls.Add(frow);
            tOut.Controls.Add(list); tOut.Controls.Add(top); FillList();

            tabs.TabPages.Add(tGen); tabs.TabPages.Add(tScr); tabs.TabPages.Add(tImp); tabs.TabPages.Add(tOut);
            var ok = Theme.Btn("OK", (s, e) =>
            {
                Read();
                sim.Integrator = (IntegratorKind)Math.Max(0, integ.SelectedIndex); sim.TimeStep = (double)dt.Value / 1000;
                sim.StartFromRunId = start.SelectedIndex <= 0 ? "" : withState[start.SelectedIndex - 1].Id;
                sim.Script = script.Text.Replace("\r\n", "\n").TrimEnd(); sim.Imports = work;
                sim.WriteOutputFiles = write.Checked; sim.WriteEchoFiles = echo.Checked; sim.OutputFileFormat = (OutputFormat)Math.Max(0, fmt.SelectedIndex); sim.OutputHz = (double)hz.Value; sim.OutputCondition = cond.Text.Trim();
                sim.OutputChannels = chosen.ToList();
                S.MarkVehicleChanged(false); S.Dirty = true; f.DialogResult = DialogResult.OK; f.Close();
                var bits = new List<string>(); if (!string.IsNullOrWhiteSpace(sim.Script)) bits.Add("a run script"); if (work.Any(q => q.Enabled)) bits.Add($"{work.Count(q => q.Enabled)} imported channels"); if (sim.StartFromRunId != "") bits.Add("a saved start state");
                owner.Status("Run setup: " + sim.Integrator + (bits.Count > 0 ? ", " + string.Join(", ", bits) : ""));
            }, true);
            var cancel = Theme.Btn("Cancel", (s, e) => f.Close());
            var bottom = Theme.Row(ok, cancel); bottom.Dock = DockStyle.Bottom; bottom.FlowDirection = FlowDirection.RightToLeft;
            f.Controls.Add(tabs); f.Controls.Add(bottom); f.AcceptButton = null; f.CancelButton = cancel;
            f.ShowDialog(owner);
        }

        /// <summary>A small list picker; null when cancelled.</summary>
        public static string Pick(IWin32Window owner, string title, string[] items, int sel)
        {
            using (var f = new Form { Text = title, Width = Theme.Px(460), Height = Theme.Px(420), StartPosition = FormStartPosition.CenterParent, MinimizeBox = false, MaximizeBox = false, ShowInTaskbar = false, Font = Theme.UiFont })
            {
                var lb = new ListBox { Dock = DockStyle.Fill, IntegralHeight = false }; lb.Items.AddRange(items); if (items.Length > 0) lb.SelectedIndex = Math.Max(0, Math.Min(items.Length - 1, sel));
                var ok = new Button { Text = "OK", DialogResult = DialogResult.OK, Dock = DockStyle.Bottom, Height = Theme.Px(30) }; lb.DoubleClick += (s, e) => { f.DialogResult = DialogResult.OK; f.Close(); };
                f.Controls.Add(lb); f.Controls.Add(ok); f.AcceptButton = ok;
                return f.ShowDialog(owner) == DialogResult.OK && lb.SelectedItem != null ? (string)lb.SelectedItem : null;
            }
        }
    }
}
