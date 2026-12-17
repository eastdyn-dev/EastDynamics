// EastDynamics - the dialog every analysis opens with (as Adams Car's Simulate dialogs): the output name, the engine, the
// analysis' inputs with units, a short explanation, and OK / Apply / Cancel. Inputs are remembered per analysis for
// the session; Apply runs the analysis and keeps the dialog open for the next variation.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using System.Windows.Forms;
using EastLap.Chrono;

namespace EastLap.UI
{
    public sealed class AnalysisDialog : Form
    {
        static readonly Dictionary<string, Dictionary<string, object>> remembered = new Dictionary<string, Dictionary<string, object>>();
        static readonly Dictionary<string, string> lastEngine = new Dictionary<string, string>();
        static readonly Dictionary<string, int> counter = new Dictionary<string, int>();
        readonly MainForm F; readonly AnalysisDef D; readonly List<AnalysisField> fields;
        readonly Dictionary<string, Control> inputs = new Dictionary<string, Control>();
        readonly TextBox output = new TextBox { Width = Theme.Px(260) };
        readonly Label note = new Label { AutoSize = true, ForeColor = Theme.Warn, Font = Theme.Small, MaximumSize = new Size(Theme.Px(520), 0), Margin = new Padding(3, 6, 3, 3) };
        readonly bool editOnly;

        public AnalysisDialog(MainForm f, AnalysisDef d, bool editOnly = false)
        {
            F = f; D = d; fields = d.Fields(f.S); this.editOnly = editOnly; Build();
        }

        /// <summary>An Adams-style dialog: the output and solver group, the inputs group (editable fields in yellow, units beside
        /// them), and OK / Apply / Cancel at the bottom right.</summary>
        void Build()
        {
            var d = D;
            Text = $"{d.Title}{(editOnly ? " - set up" : "")}  ({d.Menu}{(d.Sub != null ? " > " + d.Sub : "")})"; Font = Theme.UiFont; BackColor = Theme.Bg; ForeColor = Theme.Text;
            FormBorderStyle = FormBorderStyle.FixedDialog; MaximizeBox = MinimizeBox = false; ShowInTaskbar = false; StartPosition = FormStartPosition.CenterParent; AutoSize = true; AutoSizeMode = AutoSizeMode.GrowAndShrink;
            // explicit layout (nested auto-sizing group boxes run away): a fixed width, rows stacked top to bottom
            int W = Theme.Px(560), pad = Theme.Px(10), y = pad; var tip = new ToolTip();
            var icon = new PictureBox { Image = Icons.Get(d.Rig ? "rig" : "vehicle", Theme.Px(32)), SizeMode = PictureBoxSizeMode.AutoSize, Location = new Point(pad, y + Theme.Px(2)) }; Controls.Add(icon);
            int tx = pad + Theme.Px(42), tw = W - tx - pad;
            var title = new Label { Text = d.Title, Font = Theme.Title, ForeColor = Theme.Accent, AutoSize = true, Location = new Point(tx, y), UseMnemonic = false }; Controls.Add(title);
            int ah = TextRenderer.MeasureText(d.About ?? "", Theme.UiFont, new Size(tw, 0), TextFormatFlags.WordBreak).Height + Theme.Px(2);
            var about = new Label { Text = d.About, AutoSize = false, Width = tw, Height = ah, Location = new Point(tx, y + Theme.Px(18)), ForeColor = Theme.Text, UseMnemonic = false }; Controls.Add(about);
            y += Math.Max(Theme.Px(40), Theme.Px(18) + ah) + Theme.Px(6);
            int rowH = Theme.Px(25), lw = Theme.Px(200), cx = lw + Theme.Px(12);
            GroupBox Grp(string cap, int rows)
            {
                var g = new GroupBox { Text = cap, Location = new Point(pad, y), Width = W - 2 * pad, Height = Theme.Px(22) + Math.Max(1, rows) * rowH + Theme.Px(4), Font = Theme.UiFont, ForeColor = Theme.Accent, FlatStyle = FlatStyle.Standard };
                Controls.Add(g); y += g.Height + Theme.Px(6); return g;
            }
            void Row(GroupBox g, int i, string label, Control c, string unit = "", string help = "")
            {
                int ry = Theme.Px(19) + i * rowH;
                var l = new Label { Text = label, AutoSize = false, Width = lw, Height = Theme.Px(20), Location = new Point(Theme.Px(10), ry + Theme.Px(2)), TextAlign = ContentAlignment.MiddleLeft, ForeColor = Theme.Text, UseMnemonic = false };
                c.Location = new Point(cx, ry + Theme.Px(1)); g.Controls.Add(l); g.Controls.Add(c);
                if (!string.IsNullOrEmpty(unit)) g.Controls.Add(new Label { Text = unit, AutoSize = true, ForeColor = Theme.Muted, Location = new Point(cx + c.Width + Theme.Px(6), ry + Theme.Px(5)) });
                if (!string.IsNullOrEmpty(help)) { tip.SetToolTip(l, help); tip.SetToolTip(c, help); }
            }
            var g1 = Grp("Output and solver", 2);
            output.Text = NextName(F, d, false); output.BorderStyle = BorderStyle.Fixed3D; output.Width = Theme.Px(250);
            Row(g1, 0, "Output prefix", output, "", "The result's name in the results library and the postprocessor.");
            var eng = Theme.Combo(d.Engines, 0, 250); engineCombo = eng; eng.SelectedIndex = Math.Max(0, Array.IndexOf(d.Engines, EngineFor(d)));
            if (!ChronoEngine.Available && d.Engines.Any(e => e == Catalogue.Mb || e == Catalogue.MbRig)) note.Text = "The multibody engine (EastDynamicsChrono.dll) was not found, so the multibody options cannot run. " + ChronoEngine.LastError;
            Row(g1, 1, "Solver (engine)", eng, "", "Kinematic rig: Kernel A with the 15-DOF model's springs. Multibody: the Project Chrono car with its joints (and compliance, when set).");
            var g2 = Grp("Inputs", fields.Count);
            remembered.TryGetValue(d.Key, out var mem); int ri = 0;
            foreach (var fd in fields)
            {
                object v = mem != null && mem.TryGetValue(fd.Key, out var m) ? m : fd.Value; Control c;
                if (fd.IsChoice) c = Theme.Combo(fd.Choices, Convert.ToInt32(v), 250);
                else if (fd.IsText) c = new TextBox { Text = v as string ?? "", Width = Theme.Px(250), BorderStyle = BorderStyle.Fixed3D };
                else
                {
                    var nu = Theme.Num(Convert.ToDouble(v), fd.Min, fd.Max, fd.Decimals, fd.IsInt ? 1 : Math.Pow(10, -Math.Min(2, fd.Decimals)) * (fd.Decimals == 0 ? 5 : 1), 110);
                    if (fd.Decimals == 0 && !fd.IsInt) nu.Increment = 5; c = nu;
                }
                inputs[fd.Key] = c; Row(g2, ri++, fd.Label, c, fd.Unit, fd.Help);
            }
            if (fields.Count == 0) g2.Controls.Add(new Label { Text = "This analysis has no inputs.", AutoSize = true, ForeColor = Theme.Muted, Location = new Point(Theme.Px(10), Theme.Px(22)) });
            note.AutoSize = false; note.Width = W - 2 * pad; note.Location = new Point(pad, y);
            note.Height = string.IsNullOrEmpty(note.Text) ? 0 : TextRenderer.MeasureText(note.Text, note.Font, new Size(note.Width, 0), TextFormatFlags.WordBreak).Height + Theme.Px(4);
            Controls.Add(note); y += note.Height + (note.Height > 0 ? Theme.Px(4) : 0);
            // a separator and OK / Apply / Cancel at the bottom right
            var sep = new Label { BorderStyle = BorderStyle.Fixed3D, Height = 2, Width = W - 2 * pad, Location = new Point(pad, y + Theme.Px(2)) }; Controls.Add(sep); y += Theme.Px(10);
            var cancel = Theme.Btn("Cancel", (s, e) => Close(), false, 80); Button okb; var row = new List<Button>();
            if (editOnly) { okb = Theme.Btn("OK", (s, e) => { Store(); DialogResult = DialogResult.OK; Close(); }, true, 80); row.Add(okb); row.Add(cancel); tip.SetToolTip(okb, "Keep these inputs for Run Control (the analysis is not run)."); }
            else
            {
                var apply = Theme.Btn("Apply", (s, e) => Submit(false), false, 80); okb = Theme.Btn("OK", (s, e) => Submit(true), true, 80);
                row.Add(okb); row.Add(apply); row.Add(cancel);
                tip.SetToolTip(apply, "Run with these inputs and keep the dialog open."); tip.SetToolTip(okb, "Run with these inputs and close the dialog.");
            }
            int bx = W - pad; foreach (var b in Enumerable.Reverse(row)) { b.AutoSize = false; b.Size = new Size(Theme.Px(80), Theme.Px(24)); bx -= b.Width; b.Location = new Point(bx, y); Controls.Add(b); bx -= Theme.Px(6); }
            var help = Theme.LinkTo("Simulate menu: " + d.Menu + (d.Sub != null ? " > " + d.Sub : ""), null); help.LinkBehavior = LinkBehavior.NeverUnderline; help.LinkColor = Theme.Muted; help.Location = new Point(pad, y + Theme.Px(5)); Controls.Add(help);
            y += Theme.Px(24) + pad;
            AutoSize = false; ClientSize = new Size(W, y);
            AcceptButton = okb; CancelButton = cancel;
            eng.SelectedIndexChanged += (s, e) => UpdateNote(); UpdateNote();
            Theme.Apply(this);
        }
        ComboBox engineCombo;
        ComboBox Eng => engineCombo;
        /// <summary>Keeps the inputs and the engine (edit-only mode, for Run Control).</summary>
        void Store() { Read(); var eng = Eng?.SelectedItem as string; if (eng != null) lastEngine[D.Key] = eng; }

        // ------------------------------------------------------------------ shared with Run Control
        /// <summary>The analysis' inputs as last set in its dialog (this session), or its defaults.</summary>
        public static AnalysisInputs InputsFor(MainForm f, AnalysisDef d)
        {
            var a = new AnalysisInputs(); remembered.TryGetValue(d.Key, out var mem);
            foreach (var fd in d.Fields(f.S))
            {
                object v = mem != null && mem.TryGetValue(fd.Key, out var m) ? m : fd.Value;
                a.Set(fd.Key, fd.IsText ? (object)(v as string ?? "") : fd.IsChoice ? (object)Convert.ToInt32(v) : Convert.ToDouble(v)); if (fd.IsChoice) a.Choices(fd.Key, fd.Choices);
            }
            return a;
        }
        /// <summary>One line describing the inputs (Run Control's procedure summary).</summary>
        public static string Summary(MainForm f, AnalysisDef d) { var fs = d.Fields(f.S); return fs.Count == 0 ? "no inputs" : InputsFor(f, d).Describe(fs); }
        /// <summary>The engine last used for the analysis, or the first one that can run here.</summary>
        public static string EngineFor(AnalysisDef d)
        {
            if (lastEngine.TryGetValue(d.Key, out var le) && d.Engines.Contains(le) && (ChronoEngine.Available || (le != Catalogue.Mb && le != Catalogue.MbRig))) return le;
            var ok = d.Engines.Where(e => ChronoEngine.Available || (e != Catalogue.Mb && e != Catalogue.MbRig)).ToList();
            return ok.Count > 0 ? ok[0] : d.Engines.FirstOrDefault() ?? "";
        }
        public static void SetEngine(AnalysisDef d, string engine) { if (engine != null) lastEngine[d.Key] = engine; }
        /// <summary>The next output name (vehicle_prefix_n); consume counts the run.</summary>
        public static string NextName(MainForm f, AnalysisDef d, bool consume)
        {
            int n = counter.TryGetValue(d.Key, out var cnt) ? cnt + 1 : 1; if (consume) counter[d.Key] = n;
            return $"{Catalogue.Slug(f.S.Vehicle.Name)}_{d.Prefix}{(n > 1 ? "_" + n : "")}";
        }

        void UpdateNote()
        {
            var eng = Eng?.SelectedItem as string ?? "";
            bool mb = eng == Catalogue.Mb || eng == Catalogue.MbRig;
            if (mb && !ChronoEngine.Available) { note.Text = "The multibody engine (EastDynamicsChrono.dll) was not found next to EastDynamics.exe. Choose another engine, or reinstall."; return; }
            note.Text = mb && D.Vehicle ? "The multibody car takes about real time (a few seconds per simulated second on two cores); its animation plays live in the postprocessor while it computes." :
                        mb && D.Rig ? "The multibody rig takes a few seconds per sweep point." : "";
        }

        AnalysisInputs Read()
        {
            var a = new AnalysisInputs(); var mem = new Dictionary<string, object>();
            foreach (var fd in fields)
            {
                var c = inputs[fd.Key]; object v = c is ComboBox cb ? (object)Math.Max(0, cb.SelectedIndex) : c is TextBox tb ? (object)tb.Text : (double)((NumericUpDown)c).Value;
                a.Set(fd.Key, v); mem[fd.Key] = v; if (fd.IsChoice) a.Choices(fd.Key, fd.Choices);
            }
            remembered[D.Key] = mem; return a;
        }

        void Submit(bool close)
        {
            var eng = Eng?.SelectedItem as string ?? D.Engines.FirstOrDefault() ?? "";
            if ((eng == Catalogue.Mb || eng == Catalogue.MbRig) && !ChronoEngine.Available) { MessageBox.Show(this, "The multibody engine is not available. Choose another engine.", Text); return; }
            var name = string.IsNullOrWhiteSpace(output.Text) ? D.Prefix : output.Text.Trim();
            lastEngine[D.Key] = eng; counter[D.Key] = counter.TryGetValue(D.Key, out var c) ? c + 1 : 1;
            if (F.Busy) { MessageBox.Show(this, "Another analysis is running. Wait for it to finish or cancel it (the Cancel button in the status bar).", Text); return; }
            F.RunAnalysis(D, Read(), eng, name);
            if (close) Close();
            else { int n = counter[D.Key] + 1; output.Text = $"{Catalogue.Slug(F.S.Vehicle.Name)}_{D.Prefix}_{n}"; }
        }

        public static void Open(MainForm f, string key) => Open(f, key, false);
        /// <summary>Opens the analysis' dialog; editOnly keeps the inputs without running (Run Control's Set up).</summary>
        public static DialogResult Open(MainForm f, string key, bool editOnly)
        {
            var d = Catalogue.Find(key); if (d == null) return DialogResult.Cancel;
            if (!f.NeedVehicle(d.Title)) return DialogResult.Cancel;   // every analysis needs the car
            using (var dlg = new AnalysisDialog(f, d, editOnly)) return dlg.ShowDialog(f);
        }
    }
}
