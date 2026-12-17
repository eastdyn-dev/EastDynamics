// EastDynamics - logged data correlation: MoTeC i2 (.ld) or CSV logs, the channel mapping, laps split at the start / finish
// beacon, the car driven on the logged line (15-DOF, or the multibody car) and compared over distance, and a fit of the
// grip, aero and power scales so the simulation follows the logged speed.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Text;
using System.Windows.Forms;
using EastLap.Analysis;
using EastLap.Chrono;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.IO;
using EastLap.Model;

namespace EastLap.UI
{
    public sealed class LogPage : UserControl, IPage
    {
        public string Title => "Log correlation";
        readonly MainForm F; AppState S => F.S;
        readonly DataGridView map = Theme.Grid(false), stats = Theme.Grid(true);
        readonly ListBox laps = new ListBox { Dock = DockStyle.Fill, IntegralHeight = false };
        readonly PlotControl speed = new PlotControl { Dock = DockStyle.Fill, EmptyMessage = "Open a log (1 Log > Open log...) to compare it with the simulation.", Title = "Speed: log (solid) and simulation (dashed)", XLabel = "Distance [m]", YLabel = "Speed [km/h]" };
        readonly PlotControl slip = new PlotControl { Dock = DockStyle.Fill, EmptyMessage = "Open a log (1 Log > Open log...) to compare it with the simulation.", Title = "Time slip (simulation - log; + = simulation slower)", XLabel = "Distance [m]", YLabel = "[s]" };
        readonly PlotControl chan = new PlotControl { Dock = DockStyle.Fill, EmptyMessage = "Open a log (1 Log > Open log...) to compare it with the simulation.", Title = "Channel", XLabel = "Distance [m]" };
        readonly PlotControl line = new PlotControl { Dock = DockStyle.Fill, EmptyMessage = "Open a log (1 Log > Open log...) to compare it with the simulation.", Title = "Logged path (from speed and lateral acceleration), the driver target and the 15-DOF path", XLabel = "x [m]", YLabel = "y [m]", EqualAspect = true };
        readonly ComboBox channel = Theme.Combo(new[] { "ay", "ax", "yaw_rate", "steer_wheel", "throttle_pos" }, 0, 150);
        readonly CheckBox fitAero = new CheckBox { Text = "Fit ClA / CdA", AutoSize = true, Checked = false }, fitPower = new CheckBox { Text = "Fit power", AutoSize = true, Checked = false };
        readonly TextBox notes = new TextBox { Multiline = true, ReadOnly = true, Dock = DockStyle.Fill, ScrollBars = ScrollBars.Vertical, Font = Theme.Mono };
        readonly Label info = Theme.Lbl("Open a MoTeC i2 log (.ld) or a CSV export.", Theme.Small, Theme.Muted);
        readonly CheckBox withMb = new CheckBox { Text = "and the multibody car", AutoSize = true, Margin = new Padding(6, 7, 3, 3) };
        readonly Card card = new Card { Heading = "Correlation", Value = "-", Caption = "Open a log, then Compare", Dock = DockStyle.Top, Height = Theme.Px(170), Accent = Theme.Primary };
        MotecLog log; ChannelMap cmap; List<LoggedLap> lapList = new List<LoggedLap>();
        SimResult logLap, simLap, mbLap; Track logLine; PathMatch match; LogCompare cmp, cmpMb; LogFitResult fit;

        public LogPage(MainForm f)
        {
            F = f;
            map.AllowUserToAddRows = false;
            map.Columns.Add(Theme.Col("q", "Quantity", 120, true));
            map.Columns.Add(new DataGridViewComboBoxColumn { Name = "ch", HeaderText = "Log channel", Width = Theme.Px(190), FlatStyle = FlatStyle.Flat, DisplayStyle = DataGridViewComboBoxDisplayStyle.DropDownButton });
            map.Columns.Add(Theme.Col("k", "Scale", 60, false));
            map.CellValueChanged += (s, e) => { if (e.RowIndex >= 0 && log != null) ReadMap(); };
            map.CurrentCellDirtyStateChanged += (s, e) => { if (map.IsCurrentCellDirty) map.CommitEdit(DataGridViewDataErrorContexts.Commit); };
            map.DataError += (s, e) => { e.ThrowException = false; };
            foreach (var c in new[] { "Channel", "Unit", "RMS", "Bias (sim - log)", "r", "Sim mean", "Log mean", "Multibody RMS", "Multibody r" }) stats.Columns.Add(Theme.Col(c, c, c == "Channel" ? 120 : 90, true, c == "Channel" || c == "Unit" ? null : "G4"));
            info.AutoSize = false; info.Height = Theme.Px(38); info.Dock = DockStyle.Top;
            var mapBox = new Panel { Dock = DockStyle.Top, Height = Theme.Px(230) }; mapBox.Controls.Add(map);
            var lapBox = new Panel { Dock = DockStyle.Top, Height = Theme.Px(110) }; lapBox.Controls.Add(laps);
            var tools = UiBits.Menu("Tools", ("Use the logged path as the project track", () => UseLine()), ("Export the simulated lap as .ld...", () => ExportLd()), ("-", null), ("Split the laps again", () => Split()));
            var side = Theme.Stack(Theme.Header("1  Log"), Theme.Row(Theme.Btn("Open log...", (s, e) => Open(), true, 150), tools), info,
                Theme.Header("2  Channels"), UiBits.Hint("Detected from the channel names; change a channel or a scale if it is wrong."), mapBox,
                Theme.Header("3  Lap"), lapBox,
                Theme.Header("4  Compare"), Theme.Row(Theme.Btn("Compare", (s, e) => Compare(withMb.Checked), true, 150), withMb),
                Theme.Header("5  Fit"), Theme.Row(Theme.Btn("Fit to the log", (s, e) => Fit(), false, 150), fitAero, fitPower), Theme.Row(Theme.Btn("Apply the fit to the car", (s, e) => ApplyFit(), false, 200)),
                Theme.Header("Result"), card,
                UiBits.Hint("The car is driven on the path rebuilt from the log (speed and lateral acceleration), with its line matched so the path it drives is the logged one. Drop a .ld or .csv file on the page to open it."));
            var tabs = new SegTabs();
            tabs.Add("Speed && time slip", Theme.Split(Orientation.Horizontal, 340, speed, slip, false));
            var cp = new Panel { Dock = DockStyle.Fill }; cp.Controls.Add(chan); cp.Controls.Add(Theme.Row(Theme.Lbl("Channel"), channel)); tabs.Add("Channels", cp);
            tabs.Add("Statistics", Theme.Split(Orientation.Horizontal, 260, stats, notes, true));
            tabs.Add("Line", line);
            Controls.Add(Theme.Split(Orientation.Vertical, 430, side, tabs, true));
            channel.SelectedIndexChanged += (s, e) => DrawChannel();
            laps.DoubleClick += (s, e) => Compare(false);
            AllowDrop = true;
            DragEnter += (s, e) => { if (e.Data.GetDataPresent(DataFormats.FileDrop)) e.Effect = DragDropEffects.Copy; };
            DragDrop += (s, e) => { if (e.Data.GetData(DataFormats.FileDrop) is string[] files && files.Length > 0) OpenLog(files[0]); };
        }

        public void OnShown() { withMb.Enabled = ChronoEngine.Available; if (!withMb.Enabled) withMb.Checked = false; }

        void UpdateCard()
        {
            card.Lines.Clear();
            if (cmp != null)
            {
                card.Heading = "Lap against the log"; card.Value = $"{cmp.SimLapTime - cmp.LogLapTime:+0.000;-0.000} s"; card.Caption = $"15-DOF {cmp.SimLapTime:F3} s, log {cmp.LogLapTime:F3} s";
                var sp = cmp.Rows.FirstOrDefault(r => r.Channel == "speed_kmh"); if (sp != null) card.Lines.Add(("Speed RMS", $"{sp.Rms:F2} km/h (r {sp.R:F3})"));
                if (cmpMb != null) card.Lines.Add(("Multibody lap", $"{cmpMb.SimLapTime:F3} s"));
                if (match != null) card.Lines.Add(("Path match", $"{match.FinalRms:F3} m RMS"));
            }
            if (fit != null) { card.Lines.Add(("Fitted grip scale", $"{fit.GripScale:F4}")); card.Lines.Add(("Fit speed RMS", $"{fit.RmsBefore:F2} -> {fit.RmsAfter:F2} m/s")); if (cmp == null) { card.Heading = "Fit"; card.Value = $"{fit.GripScale:F4}"; card.Caption = "fitted tyre grip scale"; } }
            card.Invalidate();
        }

        // ------------------------------------------------------------------ log, mapping, laps
        /// <summary>Asks for a log file and opens it.</summary>
        public void Browse() => Open();
        void Open()
        {
            using (var d = new OpenFileDialog { Filter = "Logs (*.ld;*.csv)|*.ld;*.csv|MoTeC i2 (*.ld)|*.ld|CSV (*.csv)|*.csv|All files|*.*" })
            {
                if (d.ShowDialog(this) == DialogResult.OK) OpenLog(d.FileName);
            }
        }

        /// <summary>Opens a log (.ld or .csv): detects the channel mapping and splits the laps.</summary>
        public void OpenLog(string path)
        {
            try { log = MotecLog.Load(path); }
            catch (Exception ex) { MessageBox.Show(this, "Could not read the log: " + ex.Message, "Log", MessageBoxButtons.OK, MessageBoxIcon.Warning); return; }
            cmap = ChannelMap.Detect(log); FillMap(); Split();
            info.Text = $"{Path.GetFileName(path)}: {log.Channels.Count} channels, {log.Duration:F1} s" + (log.Venue != "" ? $", {log.Venue}" : "") + (log.Driver != "" ? $", {log.Driver}" : "")
                      + (log.Notes.Count > 0 ? "\r\n" + string.Join("\r\n", log.Notes) : "");
            logLap = simLap = mbLap = null; cmp = cmpMb = null; fit = null; logLine = null; match = null; stats.Rows.Clear(); notes.Text = ""; DrawAll();
            card.Heading = "Correlation"; card.Value = "-"; card.Caption = $"{lapList.Count} laps: pick one and press Compare"; card.Lines.Clear(); card.Invalidate();
        }

        void FillMap()
        {
            map.Rows.Clear(); var col = (DataGridViewComboBoxColumn)map.Columns["ch"]; col.Items.Clear(); col.Items.Add("");
            foreach (var c in log.Channels.Select(c => c.Name).Distinct().OrderBy(n => n)) col.Items.Add(c);
            foreach (var key in ChannelMap.Candidates.Keys)
                map.Rows.Add(key, cmap.Map.TryGetValue(key, out var v) ? v ?? "" : "", cmap.Scale.TryGetValue(key, out var k) ? k : 1.0);
        }

        void ReadMap()
        {
            foreach (DataGridViewRow r in map.Rows)
            {
                var key = Convert.ToString(r.Cells[0].Value); cmap.Map[key] = Convert.ToString(r.Cells[1].Value) ?? "";
                if (double.TryParse(Convert.ToString(r.Cells[2].Value), out var k) && Math.Abs(k - 1) > 1e-12) cmap.Scale[key] = k; else cmap.Scale.Remove(key);
            }
        }

        void Split()
        {
            if (log == null) return; ReadMap();
            try { lapList = LogCorrelation.SplitLaps(log, cmap); }
            catch (Exception ex) { lapList = new List<LoggedLap>(); F.Status("Lap split: " + ex.Message); }
            laps.Items.Clear(); foreach (var l in lapList) laps.Items.Add(l);
            var full = lapList.Where(l => l.Complete).ToList(); var best = (full.Count > 0 ? full : lapList).OrderBy(l => l.Time).FirstOrDefault();
            if (best != null) laps.SelectedItem = best;
            F.Status($"{lapList.Count} laps; mapping: {cmap.Describe()}");
        }

        LoggedLap Lap() => laps.SelectedItem as LoggedLap ?? lapList.Where(l => l.Complete).OrderBy(l => l.Time).FirstOrDefault() ?? lapList.FirstOrDefault();

        bool Have()
        {
            if (log == null) { MessageBox.Show(this, "Open a log first.", "Log correlation", MessageBoxButtons.OK, MessageBoxIcon.Information); return false; }
            if (Lap() == null) { MessageBox.Show(this, "No lap found: map the GPS latitude / longitude or a lap or distance channel, then Split laps.", "Log correlation", MessageBoxButtons.OK, MessageBoxIcon.Information); return false; }
            return true;
        }

        // ------------------------------------------------------------------ compare and fit
        void Compare(bool multibody)
        {
            if (!Have()) return; ReadMap();
            if (multibody && !ChronoEngine.Available) { MessageBox.Show(this, "The multibody engine (EastDynamicsChrono.dll) is not available; comparing with the 15-DOF model only. " + ChronoEngine.LastError, "Multibody engine"); multibody = false; }
            var lap = Lap(); var sim = Json.Clone(S.Sim); var lg = log; var mp = cmap;
            F.Run("Log comparison", (p, ct) =>
            {
                var m = S.Model(); p("Logged lap", 0);
                var ll = LogCorrelation.ToRun(lg, mp, 50, lap.T0, lap.T1, $"Log lap {lap.Number} ({lap.Time:F3} s)");
                var ln = LogCorrelation.LineFromLog(ll, sim.TrackWidth);
                var pm = LogCorrelation.MatchPath(m, sim, ln, 3, (msg, fr) => p(msg, 0.05 + 0.35 * fr), ct);
                var r = pm.Lap; var c = LogCorrelation.Compare(r.Transient, ll);
                SimResult mb = null; LogCompare c2 = null;
                if (multibody)
                {
                    var vref = r.Plan != null ? r.Plan.LineV : QssProfile.Speed(pm.Target, EnvelopeBuilder.Build(m, sim), 0);
                    using (var car = new ChronoCar(m))
                    {
                        var res = car.Run(ChronoSpecs.Lap(sim, pm.Target, vref, null), fr => { p("Multibody lap on the logged line", 0.4 + 0.6 * fr); return !ct.IsCancellationRequested; }, $"{S.Vehicle.Name} multibody on log lap {lap.Number}");
                        mb = res.Channels; if (mb["distance"] != null && mb.Length > 10) c2 = LogCorrelation.Compare(mb, ll);
                    }
                }
                return (ll, pm, r.Transient, c, mb, c2);
            }, res =>
            {
                logLap = res.ll; match = res.pm; logLine = match.Logged; simLap = res.Item3; cmp = res.c; mbLap = res.mb; cmpMb = res.c2;
                simLap.Name = $"{S.Vehicle.Name} 15-DOF on log lap {lap.Number}";
                S.AddResult(logLap, "Log"); S.AddResult(simLap, "15-DOF"); if (mbLap != null) S.AddResult(mbLap, "Multibody");
                ShowStats(); DrawAll(); UpdateCard();
                F.Status($"Log lap {cmp.LogLapTime:F3} s; 15-DOF {cmp.SimLapTime:F3} s" + (cmpMb != null ? $"; multibody {cmpMb.SimLapTime:F3} s" : "") + ".");
            });
        }

        void Fit()
        {
            if (!Have()) return; ReadMap();
            var lap = Lap(); var veh = Json.Clone(S.Vehicle); var sim = Json.Clone(S.Sim); var lg = log; var mp = cmap; bool aero = fitAero.Checked, power = fitPower.Checked;
            F.Run("Fit to the log", (p, ct) =>
            {
                var ll = LogCorrelation.ToRun(lg, mp, 50, lap.T0, lap.T1, $"Log lap {lap.Number} ({lap.Time:F3} s)");
                var ln = LogCorrelation.LineFromLog(ll, sim.TrackWidth);
                var fr = LogCorrelation.FitMatched(veh, sim, ln, ll, aero, power, 5, (msg, x) => p(msg, x), ct);
                return (ll, fr.Match, fr);
            }, res =>
            {
                logLap = res.ll; match = res.Item2; logLine = match.Logged; fit = res.fr;
                var sb = new StringBuilder($"Fit to log lap {lap.Number} ({fit.LogLap:F3} s), {fit.Evaluations} 15-DOF laps with the path-following driver on the logged path:\r\n");
                sb.AppendLine($"  tyre grip scale {veh.Tyres.GripScale:F4} -> {fit.GripScale:F4} (x {fit.GripScale / veh.Tyres.GripScale:F4})"
                            + (aero ? $"; ClA scale {veh.Aero.ClAScale:F4} -> {fit.ClAScale:F4}; CdA scale {veh.Aero.CdAScale:F4} -> {fit.CdAScale:F4}" : "") + (power ? $"; power x {fit.PowerScale / 100:F4}" : ""));
                sb.AppendLine($"  each pass re-matches the driver's line to the logged path for the car of that pass (last: {match?.FinalRms:F3} m RMS offset).");
                sb.AppendLine($"  speed RMS {fit.RmsBefore:F3} -> {fit.RmsAfter:F3} m/s; lap {fit.LapBefore:F3} -> {fit.LapAfter:F3} s (log {fit.LogLap:F3} s)");
                foreach (var n in fit.Notes) sb.AppendLine("  " + n);
                sb.AppendLine("\r\nApply the fit writes these scales into the vehicle (tyre grip scale, aero scales) and the environment (power scale). Compare again to see the fitted car against the log.");
                notes.Text = sb.ToString(); DrawAll(); UpdateCard();
                F.Status($"Fit: grip scale {veh.Tyres.GripScale:F3} -> {fit.GripScale:F3}, speed RMS {fit.RmsBefore:F2} -> {fit.RmsAfter:F2} m/s.");
            });
        }

        void ApplyFit()
        {
            if (fit?.Fitted == null) { MessageBox.Show(this, "Run Fit to the log first.", "Log correlation", MessageBoxButtons.OK, MessageBoxIcon.Information); return; }
            var v = S.Vehicle; v.Tyres.GripScale = fit.Fitted.Tyres.GripScale; v.Aero.ClAScale = fit.Fitted.Aero.ClAScale; v.Aero.CdAScale = fit.Fitted.Aero.CdAScale;
            if (fit.FittedSim?.Cond != null) { S.Sim.Cond = Json.Clone(fit.FittedSim.Cond); }
            S.MarkVehicleChanged(); S.Dirty = true;
            F.Status($"Applied: grip scale {v.Tyres.GripScale:F4}, ClA scale {v.Aero.ClAScale:F4}, CdA scale {v.Aero.CdAScale:F4}" + (S.Sim.Cond != null && S.Sim.Cond.Enabled ? $", power {S.Sim.Cond.PowerScalePct:F1} %" : "") + ".");
        }

        void UseLine()
        {
            if (logLine == null) { MessageBox.Show(this, "Compare or fit first: the line is built from the logged lap.", "Log correlation", MessageBoxButtons.OK, MessageBoxIcon.Information); return; }
            S.Sim.TrackCsv = logLine.ToCsv(); S.Sim.TrackName = "Logged line" + (log?.Venue != "" ? " - " + log.Venue : "") + $" (lap {Lap()?.Number})";
            S.MarkLoadedTrack(); S.Dirty = true; F.Status("The project track is now the logged line: " + S.Sim.TrackName);
        }

        void ExportLd()
        {
            var r = mbLap ?? simLap; if (r == null) { MessageBox.Show(this, "Compare first.", "Export", MessageBoxButtons.OK, MessageBoxIcon.Information); return; }
            using (var d = new SaveFileDialog { Filter = "MoTeC i2 (*.ld)|*.ld", FileName = "sim_lap.ld" })
            {
                if (d.ShowDialog(this) != DialogResult.OK) return;
                var t = r["time"]; double hz = Math.Round((t.Length - 1) / Math.Max(1e-9, t.Last() - t[0]));
                var lg = new MotecLog { Driver = "EastDynamics", Vehicle = S.Vehicle.Name, Venue = log?.Venue ?? "" };
                foreach (var k in r.Names) if (k != "time") lg.Channels.Add(new LogChannel { Name = k.Length > 31 ? k.Substring(0, 31) : k, Unit = r.Units.TryGetValue(k, out var u) ? u : "", Freq = hz, Data = r[k] });
                File.WriteAllBytes(d.FileName, MotecLog.WriteLd(lg)); F.Status($"{lg.Channels.Count} channels at {hz:F0} Hz written to {d.FileName}");
            }
        }

        // ------------------------------------------------------------------ display
        void ShowStats()
        {
            stats.Rows.Clear(); if (cmp == null) return;
            foreach (var r in cmp.Rows)
            {
                var m = cmpMb?.Rows.FirstOrDefault(x => x.Channel == r.Channel);
                stats.Rows.Add(r.Channel, r.Unit, r.Rms, r.Bias, r.R, r.SimMean, r.LogMean, m != null ? (object)m.Rms : "", m != null ? (object)m.R : "");
            }
            var sb = new StringBuilder();
            sb.AppendLine($"Log lap {cmp.LogLapTime:F3} s; 15-DOF on the logged line {cmp.SimLapTime:F3} s ({100 * (cmp.SimLapTime / cmp.LogLapTime - 1):+0.0;-0.0} %)"
                        + (cmpMb != null ? $"; multibody {cmpMb.SimLapTime:F3} s ({100 * (cmpMb.SimLapTime / cmpMb.LogLapTime - 1):+0.0;-0.0} %)." : "."));
            sb.AppendLine($"The logged path is dead-reckoned from the speed and the lateral acceleration (the course rate; the yaw rate at walking pace), closed on itself, which keeps the corner curvature that GPS smoothing loses.");
            if (match != null) sb.AppendLine($"The 15-DOF driver cuts inside the line it is given, so its target was moved until the path it drives matches the logged one: RMS offset {string.Join(" -> ", match.Rms.Select(x => x.ToString("F3")))} m (max {match.MaxOffset:F2} m). Without this the car is several per cent quick on its own log.");
            sb.AppendLine($"The logged distance is scaled by {cmp.DistanceScale:F4} to the simulated lap length so corners line up.");
            sb.AppendLine("Statistics are over distance: RMS and bias of simulation minus log, r = correlation coefficient.");
            if (fit != null) sb.AppendLine($"\r\nLast fit: grip scale {fit.GripScale:F4}, speed RMS {fit.RmsBefore:F3} -> {fit.RmsAfter:F3} m/s.");
            notes.Text = sb.ToString();
        }

        void DrawAll()
        {
            if (logLap != null)
            {
                var keep = channel.Text; var names = logLap.Names.Where(n => n != "time" && n != "distance" && n != "speed_kmh" && n != "speed").OrderBy(n => n).ToList();
                if (names.Count > 0 && !names.SequenceEqual(channel.Items.Cast<string>()))
                {
                    channel.BeginUpdate(); channel.Items.Clear(); foreach (var n in names) channel.Items.Add(n); channel.EndUpdate();
                    int k = names.IndexOf(keep); channel.SelectedIndex = k >= 0 ? k : Math.Max(0, names.IndexOf("ay"));
                }
            }
            DrawSpeed(); DrawChannel(); DrawLine();
        }

        double[] LogS() { var s = logLap?["distance"]; if (s == null) return null; double k = cmp?.DistanceScale ?? (logLine != null ? logLine.Length / Math.Max(1, s.Last() - s[0]) : 1); return s.Select(v => (v - s[0]) * k).ToArray(); }

        void DrawSpeed()
        {
            speed.Clear(); slip.Clear(); if (logLap == null) return; var ls = LogS();
            if (logLap["speed_kmh"] != null) speed.Add("log", ls, logLap["speed_kmh"], Theme.S(0));
            void Sim(SimResult r, string n, int c) { if (r?["distance"] == null || r["speed_kmh"] == null) return; var d0 = r["distance"][0]; var s = speed.Add(n, r["distance"].Select(v => v - d0).ToArray(), r["speed_kmh"], Theme.S(c)); s.Dashed = true; }
            Sim(simLap, "15-DOF", 1); Sim(mbLap, "multibody", 2);
            if (cmp != null) { var g0 = cmp.S[0]; slip.Add("15-DOF", cmp.S.Select(v => v - g0).ToArray(), cmp.TimeSlip, Theme.S(1)); }
            if (cmpMb != null) { var g0 = cmpMb.S[0]; slip.Add("multibody", cmpMb.S.Select(v => v - g0).ToArray(), cmpMb.TimeSlip, Theme.S(2)); }
            slip.RefH(0);
        }

        void DrawChannel()
        {
            chan.Clear(); if (logLap == null) return; var k = channel.Text; var ls = LogS();
            chan.YLabel = k + (logLap.Units.TryGetValue(k, out var u) && u != "" ? $" [{u}]" : ""); chan.Title = $"{k}: log (solid) and simulation (dashed)";
            if (logLap[k] != null) chan.Add("log", ls, logLap[k], Theme.S(0));
            void Sim(SimResult r, string n, int c) { if (r?["distance"] == null || r[k] == null) return; var d0 = r["distance"][0]; var s = chan.Add(n, r["distance"].Select(v => v - d0).ToArray(), r[k], Theme.S(c)); s.Dashed = true; }
            Sim(simLap, "15-DOF", 1); Sim(mbLap, "multibody", 2);
        }

        void DrawLine()
        {
            line.Clear(); if (logLine == null) return;
            line.Add("logged path", logLine.X, logLine.Y, Theme.S(0));
            if (match?.Target != null && match.Target != match.Logged) { var t = line.Add("driver target", match.Target.X, match.Target.Y, Theme.S(3)); t.Dashed = true; }
            if (simLap?["x"] != null) { var s = line.Add("15-DOF", simLap["x"], simLap["y"], Theme.S(1)); s.Dashed = true; }
        }
    }
}
