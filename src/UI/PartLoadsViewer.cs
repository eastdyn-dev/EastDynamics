// EastDynamics - the part loads viewer (Review > Part loads viewer): every part of the car in 3-D at a point of a run, the
// selected part's nodal forces (green) and moments (purple) and its body force at T (blue) as arrows, the nodal loads in the
// part's own frame or the vehicle frame, the part's equilibrium check, a slider through the run, and the exports (the part's
// FEA load history, every part's, DaveLap3D's force files). Points are solved on demand from the run's channels.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Windows.Forms;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.Forces;

namespace EastLap.UI
{
    public sealed class PartLoadsViewer : Form
    {
        readonly MainForm F; readonly SimResult run; readonly PartLoadModel pm; readonly PartLoadModel.RunCache rc;
        readonly Viewer3D view = new Viewer3D { Dock = DockStyle.Fill };
        readonly ListBox parts = new ListBox { Dock = DockStyle.Fill, IntegralHeight = false };
        readonly DataGridView grid = Theme.Grid(true);
        readonly TrackBar slider = new TrackBar { Dock = DockStyle.Fill, TickStyle = TickStyle.None, Minimum = 0 };
        readonly Label pointLbl = new Label { AutoSize = true, Padding = new Padding(6, 6, 6, 0) }, check = new Label { Dock = DockStyle.Bottom, Height = Theme.Px(44), Padding = new Padding(6) };
        readonly CheckBox local = new CheckBox { Text = "Part frame", Checked = true, AutoSize = true, Margin = new Padding(8, 6, 4, 0) }, whole = new CheckBox { Text = "Whole car", Checked = true, AutoSize = true, Margin = new Padding(8, 6, 4, 0) };
        readonly TrackBar arrows = new TrackBar { Minimum = 1, Maximum = 40, Value = 10, Width = Theme.Px(120), TickStyle = TickStyle.None };
        readonly Timer timer = new Timer { Interval = 40 };
        readonly List<int> order = new List<int>(); PlPoint pt; int cur = 0;

        public static void Open(MainForm f, SimResult r)
        {
            if (r == null) { MessageBox.Show(f, "Open a part loads result or a 15-DOF run in Results first (or run Simulate > Full-Vehicle Analysis > Loads > Part Loads).", "Part loads viewer"); return; }
            PartLoadModel m; try { m = new PartLoadModel(f.S.Model(), r.Scalars.TryGetValue("springs_from_equilibrium", out var se) ? se > 0.5 : true); } catch (Exception ex) { MessageBox.Show(f, ex.Message, "Part loads viewer"); return; }
            if (!PartLoadAnalysis.Usable(r, m)) { MessageBox.Show(f, $"\"{r.Name}\" has no 15-DOF wheel channels (travel, tyre forces), so its part loads cannot be solved.", "Part loads viewer"); return; }
            new PartLoadsViewer(f, r, m).Show(f);
        }

        PartLoadsViewer(MainForm f, SimResult r, PartLoadModel m)
        {
            F = f; run = r; pm = m; rc = new PartLoadModel.RunCache(r, m);
            Text = "Part loads: " + r.Name; Size = new Size(Theme.Px(1300), Theme.Px(800)); StartPosition = FormStartPosition.CenterParent; Font = Theme.UiFont; Icon = f.Icon;
            foreach (var b in pm.Bodies.OrderBy(b => b.Corner < 0 ? 9 : b.Corner).ThenBy(b => b.Name)) { order.Add(b.Index); parts.Items.Add(Nice(b.Name) + (b.Ground ? " (ground)" : "")); }
            grid.Columns.Add(Theme.Col("n", "Node", 210, true));
            foreach (var c in new[] { "Fx", "Fy", "Fz", "|F|" }) grid.Columns.Add(Theme.Col(c, c + " [N]", 66, true, "F1"));
            foreach (var c in new[] { "Mx", "My", "Mz", "|M|" }) grid.Columns.Add(Theme.Col(c, c + " [N m]", 66, true, "F2"));
            slider.Maximum = Math.Max(0, r.Length - 1);
            var play = Theme.Btn("Play", (s, e) => { timer.Enabled = !timer.Enabled; ((Button)s).Text = timer.Enabled ? "Pause" : "Play"; });
            var worst = Theme.Btn("Worst point", (s, e) => GoWorst());
            var feaOne = Theme.Btn("FEA load history (this part)...", (s, e) => ExportOne());
            var feaAll = Theme.Btn("Every part...", (s, e) => ExportAll());
            var dl = Theme.Btn("DaveLap3D files...", (s, e) => ExportDaveLap());
            var top = Theme.Row(worst, local, whole, Theme.Lbl("Arrow size"), arrows, feaOne, feaAll, dl); top.Dock = DockStyle.Top; top.Height = Theme.Px(34); top.Padding = new Padding(4);
            var bottom = new TableLayoutPanel { Dock = DockStyle.Bottom, Height = Theme.Px(42), ColumnCount = 3 }; bottom.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize)); bottom.ColumnStyles.Add(new ColumnStyle(SizeType.Percent, 100)); bottom.ColumnStyles.Add(new ColumnStyle(SizeType.AutoSize));
            bottom.Controls.Add(play, 0, 0); bottom.Controls.Add(slider, 1, 0); bottom.Controls.Add(pointLbl, 2, 0);
            var right = new Panel { Dock = DockStyle.Fill }; right.Controls.Add(grid); right.Controls.Add(check);
            var mid = Theme.Split(Orientation.Vertical, 640, view, right, false);
            var main = Theme.Split(Orientation.Vertical, 210, parts, mid);
            Controls.Add(main); Controls.Add(bottom); Controls.Add(top);
            parts.SelectedIndexChanged += (s, e) => Redraw(); local.CheckedChanged += (s, e) => Redraw(); whole.CheckedChanged += (s, e) => Redraw(); arrows.ValueChanged += (s, e) => Redraw();
            slider.ValueChanged += (s, e) => { cur = slider.Value; SolveNow(); };
            timer.Tick += (s, e) => { slider.Value = (slider.Value + Math.Max(1, run.Length / 400)) % (slider.Maximum + 1); };
            FormClosed += (s, e) => timer.Dispose();
            Theme.Apply(this);
            int up = pm.Upright(0); parts.SelectedIndex = Math.Max(0, order.IndexOf(up >= 0 ? up : 0));
            SolveNow(); view.View("Iso");
        }

        static string Nice(string n)
        {
            foreach (var (k, v) in new[] { ("front_left_", "FL "), ("front_right_", "FR "), ("rear_left_", "RL "), ("rear_right_", "RR ") }) if (n.StartsWith(k)) return v + n.Substring(k.Length);
            return n;
        }
        int Sel => parts.SelectedIndex >= 0 && parts.SelectedIndex < order.Count ? order[parts.SelectedIndex] : 0;

        void SolveNow()
        {
            try { pt = pm.Solve(pm.InputFrom(run, cur, rc)); }
            catch (Exception ex) { pt = null; check.Text = "This point could not be solved: " + ex.Message; }
            var t = run["time"]; var d = run["distance"]; var v = run["speed_kmh"];
            pointLbl.Text = $"sample {cur + 1}/{run.Length}" + (t != null ? $"   t {t[cur]:F2} s" : "") + (d != null ? $"   s {d[cur]:F0} m" : "") + (v != null ? $"   {v[cur]:F0} km/h" : "");
            Redraw();
        }

        void Redraw()
        {
            view.Segs.Clear(); view.Pts.Clear(); view.Wheels.Clear(); grid.Rows.Clear();
            if (pt == null) { view.Invalidate(); return; }
            int sel = Sel; var P = pt.Pos;
            // the parts as wireframes
            foreach (var b in pm.Bodies)
            {
                if (!whole.Checked && b.Index != sel) continue;
                bool isSel = b.Index == sel; var col = isSel ? Color.FromArgb(255, 140, 0) : b.Ground ? Color.FromArgb(120, 130, 145) : b.Unsprung ? Color.FromArgb(70, 160, 230) : Color.FromArgb(200, 205, 215);
                var nodes = b.Nodes.Where(P.ContainsKey).Select(n => P[n]).ToList(); if (nodes.Count == 0) continue;
                if (b.Ground) { foreach (var p in nodes) view.Pts.Add(new Viewer3D.Pt { P = p, C = col, R = 3 }); continue; }
                if (b.Type == "WHEELHUB")
                {
                    var c = b.Corner; var ax = c < 2 ? pm.V.Front : pm.V.Rear; string side = c % 2 == 0 ? "left" : "right";
                    string wc = ax.NodeName(side, "wheelc"), bo = ax.NodeName(side, "brg_o"), bi = ax.NodeName(side, "brg_i"), cp = ax.NodeName(side, "contact");
                    if (P.ContainsKey(wc)) view.Wheels.Add((P[wc], (P[bo] - P[bi]).Normalized(), (P[wc] - P[cp]).Norm, isSel ? col : Color.FromArgb(110, 120, 135)));
                }
                // a fan from the first node, and a closing ring for three or more: enough to read the part's shape
                for (int k = 1; k < nodes.Count; k++) view.Segs.Add(new Viewer3D.Seg { A = nodes[0], B = nodes[k], C = col, W = isSel ? 3.2f : 1.6f });
                if (nodes.Count >= 3) for (int k = 1; k + 1 < nodes.Count; k++) view.Segs.Add(new Viewer3D.Seg { A = nodes[k], B = nodes[k + 1], C = Color.FromArgb(isSel ? 200 : 90, col), W = 1.1f });
            }
            foreach (var sp in pm.Springs) if (P.ContainsKey(sp.NodeA) && P.ContainsKey(sp.NodeB)) view.Segs.Add(new Viewer3D.Seg { A = P[sp.NodeA], B = P[sp.NodeB], C = Color.FromArgb(230, 180, 40), W = 2.2f, Dashed = true });
            // loads on the selected part
            var body = pm.Bodies[sel]; double maxF = 1;
            for (int k = 0; k < body.Nodes.Count; k++) maxF = Math.Max(maxF, pt.NF[sel][k].Norm); maxF = Math.Max(maxF, pt.BF[sel].Norm);
            double sF = arrows.Value * 15.0 / maxF, sM = arrows.Value * 15.0 / Math.Max(1, Enumerable.Range(0, body.Nodes.Count).Max(k => pt.NM[sel][k].Norm));
            for (int k = 0; k < body.Nodes.Count; k++)
            {
                if (!P.ContainsKey(body.Nodes[k])) continue; var at = P[body.Nodes[k]];
                Arrow(at, pt.NF[sel][k] * sF, Color.FromArgb(30, 170, 60), false); Arrow(at, pt.NM[sel][k] * sM, Color.FromArgb(150, 60, 190), true);
                view.Pts.Add(new Viewer3D.Pt { P = at, C = Color.FromArgb(255, 140, 0), R = 6, Label = ShortNode(body.Nodes[k]) });
            }
            Arrow(pt.T[sel], pt.BF[sel] * sF, Color.FromArgb(40, 90, 220), false); view.Pts.Add(new Viewer3D.Pt { P = pt.T[sel], C = Color.FromArgb(40, 90, 220), R = 7, Label = "T (body force)" });
            view.ShowLabels = !whole.Checked; view.Invalidate();
            // the table
            Func<Vec3, Vec3> fr = v => local.Checked ? pm.ToLocal(pt, sel, v) : v;
            void Row(string name, Vec3 f, Vec3 m) { grid.Rows.Add(name, f.X, f.Y, f.Z, f.Norm, m.X / 1000, m.Y / 1000, m.Z / 1000, m.Norm / 1000); }
            Row("Body force at T", fr(pt.BF[sel]), fr(pt.BM[sel]));
            for (int k = 0; k < body.Nodes.Count; k++) Row(ShortNode(body.Nodes[k]), fr(pt.NF[sel][k]), fr(pt.NM[sel][k]));
            var rF = pt.ResF[sel]; var rM = pt.ResM[sel];
            check.Text = $"{Nice(body.Name)}: {body.Type.ToLowerInvariant()}, {body.Mass:F2} kg. {(local.Checked ? "Part frame (x, y as DaveLap3D's local axes; z = x cross y)" : "Vehicle frame (x forward, y left, z up)")}.\r\n" +
                         $"Equilibrium check (body force + every node): |sum F| {rF.Norm:F2} N, |sum M about T| {rM.Norm / 1000:F3} N m. Whole car: |sum F| {pt.VehicleF.Norm:F1} N." + (pt.MaxStab > 0 ? $" Largest rod spin stabiliser moment {pt.MaxStab / 1000:F3} N m." : "");
        }

        static string ShortNode(string n) { foreach (var p in new[] { "front_left_", "front_right_", "rear_left_", "rear_right_" }) if (n.StartsWith(p)) return n.Substring(p.Length); return n; }

        void Arrow(Vec3 at, Vec3 v, Color c, bool dbl)
        {
            double L = v.Norm; if (L < 1) return; var tip = at + v; var u = v / L;
            var side = Vec3.Cross(u, Math.Abs(u.Z) < 0.9 ? Vec3.UnitZ : Vec3.UnitX).Normalized(); double h = Math.Min(25, 0.25 * L);
            view.Segs.Add(new Viewer3D.Seg { A = at, B = tip, C = c, W = 2.6f });
            view.Segs.Add(new Viewer3D.Seg { A = tip, B = tip - u * h + side * (0.5 * h), C = c, W = 2.2f }); view.Segs.Add(new Viewer3D.Seg { A = tip, B = tip - u * h - side * (0.5 * h), C = c, W = 2.2f });
            if (dbl) { var t2 = tip - u * h; view.Segs.Add(new Viewer3D.Seg { A = t2, B = t2 - u * h + side * (0.5 * h), C = c, W = 2.2f }); view.Segs.Add(new Viewer3D.Seg { A = t2, B = t2 - u * h - side * (0.5 * h), C = c, W = 2.2f }); }
        }

        void GoWorst()
        {
            int sel = Sel; double best = -1; int bi = cur; Cursor = Cursors.WaitCursor;
            try
            {
                int step = Math.Max(1, run.Length / 1500);
                for (int i = 0; i < run.Length; i += step) { var p = pm.Solve(pm.InputFrom(run, i, rc)); for (int k = 0; k < pm.Bodies[sel].Nodes.Count; k++) { double f = p.NF[sel][k].Norm; if (f > best) { best = f; bi = i; } } }
            }
            finally { Cursor = Cursors.Default; }
            slider.Value = bi; F.Status($"{Nice(pm.Bodies[sel].Name)}: largest nodal force {best:F0} N at sample {bi + 1}.");
        }

        string Folder(string sub)
        {
            using (var d = new FolderBrowserDialog { Description = "Folder for the " + sub, SelectedPath = Path.Combine(Environment.GetFolderPath(Environment.SpecialFolder.MyDocuments), "EastDynamics", "Part loads") })
            { try { Directory.CreateDirectory(d.SelectedPath); } catch { } return d.ShowDialog(this) == DialogResult.OK ? d.SelectedPath : null; }
        }
        void ExportOne()
        {
            int sel = Sel; using (var d = new SaveFileDialog { Filter = "CSV|*.csv", FileName = pm.Bodies[sel].Name + "_loads.csv" })
            {
                if (d.ShowDialog(this) != DialogResult.OK) return;
                Cursor = Cursors.WaitCursor; try { PartLoadAnalysis.ExportFea(pm, run, sel, d.FileName); F.Status("Wrote " + d.FileName); } catch (Exception ex) { MessageBox.Show(this, ex.Message, "Export"); } finally { Cursor = Cursors.Default; }
            }
        }
        void ExportAll()
        {
            var dir = Folder("FEA load history of every part"); if (dir == null) return;
            F.Run("Export part loads", (p, ct) => PartLoadAnalysis.ExportAllFea(pm, run, dir, 1, p, ct), files => F.Status($"Wrote {files.Count} part load histories to {dir}"));
        }
        void ExportDaveLap()
        {
            var dir = Folder("DaveLap3D force files"); if (dir == null) return;
            string name = new string((run.Name ?? "run").Select(ch => char.IsLetterOrDigit(ch) ? ch : '_').ToArray());
            F.Run("Export DaveLap3D force files", (p, ct) => PartLoadAnalysis.ExportDaveLap(pm, run, dir, name, 1, p, ct), files => F.Status($"Wrote {files.Count} files to {dir}: open them in DaveLap3D's Results Viewer"));
        }
    }
}
