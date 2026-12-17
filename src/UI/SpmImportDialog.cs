// EastDynamics - import of SusProg3D suspension files (.spm): pick which groups of points to take (steering, wishbones, wheel
// centre, rod and rocker, rack ratio), see each point's change, and the steering it gives (Ackermann, wheel angles at lock, and
// how far the rack can travel before a tie rod goes over centre) before anything changes.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Windows.Forms;
using EastLap.Core;
using EastLap.IO;
using EastLap.Model;

namespace EastLap.UI
{
    public sealed class SpmImportDialog : Form
    {
        readonly MainForm F; readonly SpmFile file; List<SpmImport.Group> groups = new List<SpmImport.Group>();
        readonly ComboBox axleBox = Theme.Combo(new[] { "Front axle", "Rear axle" }, 0, 110);
        readonly CheckedListBox list = new CheckedListBox { CheckOnClick = true, IntegralHeight = false, BorderStyle = BorderStyle.Fixed3D };
        readonly DataGridView grid = Theme.Grid(true);
        readonly Label note = new Label { AutoSize = false, Dock = DockStyle.Bottom, Height = Theme.Px(34), ForeColor = Theme.Muted, UseMnemonic = false };
        readonly Label steer = new Label { AutoSize = false, Dock = DockStyle.Fill, UseMnemonic = false, Padding = new Padding(Theme.Px(4)) };
        readonly CheckBox limit = new CheckBox { AutoSize = true, Dock = DockStyle.Bottom, Visible = false };
        double limitTo = double.NaN; bool filling;

        public SpmImportDialog(MainForm f, SpmFile spm)
        {
            F = f; file = spm;
            Text = "Import suspension hardpoints: " + spm.Name; Font = Theme.UiFont; BackColor = Theme.Bg; StartPosition = FormStartPosition.CenterParent; ShowInTaskbar = false; MinimizeBox = false;
            Size = new Size(Theme.Px(980), Theme.Px(640));
            axleBox.SelectedIndex = spm.Front ? 0 : 1;
            var head = new Label { AutoSize = true, Margin = new Padding(Theme.Px(6), Theme.Px(8), Theme.Px(6), 0), UseMnemonic = false,
                Text = $"SusProg3D file for the {(spm.Front ? "front" : "rear")} axle: {spm.Get("Suspension Type") ?? "?"}, {spm.Get("Configuration") ?? "?"} on the {(spm.Get("Mounting Point") ?? "?").ToLowerInvariant()}. Take it into the" };
            var top = Theme.Row(head, axleBox, Theme.Lbl("of " + f.S.Vehicle.Name + ".")); top.WrapContents = false; top.BackColor = Theme.Panel; top.Padding = new Padding(Theme.Px(4));
            grid.Columns.Add(Theme.Col("p", "Point", 220, true)); foreach (var c in new[] { "Now x", "y", "z", "New x", "y ", "z ", "Change" }) grid.Columns.Add(Theme.Col(c.Trim() + c.Length, c, c == "Change" ? 70 : 62, true, "0.0"));
            var listBox = Theme.Group("Points to take", list); listBox.Dock = DockStyle.Fill;
            var leftPane = new Panel { Dock = DockStyle.Fill }; leftPane.Controls.Add(listBox); leftPane.Controls.Add(note);
            var steerBox = Theme.Group("Steering with these points", null); var sp = new Panel { Dock = DockStyle.Fill }; sp.Controls.Add(steer); sp.Controls.Add(limit); steerBox.Controls.Add(sp); steerBox.Dock = DockStyle.Fill;
            var right = Theme.Split(Orientation.Horizontal, 300, Theme.Group("Point changes (vehicle frame, mm; the left side, the right mirrors it)", grid), steerBox, false);
            var body = Theme.Split(Orientation.Vertical, 330, leftPane, right, true);
            var ok = Theme.Btn("Import", (s, e) => { if (Apply()) { DialogResult = DialogResult.OK; Close(); } }, true, 90); var cancel = Theme.Btn("Cancel", (s, e) => Close(), false, 80);
            var bottom = new FlowLayoutPanel { Dock = DockStyle.Bottom, Height = Theme.Px(36), FlowDirection = FlowDirection.RightToLeft, Padding = new Padding(Theme.Px(6), Theme.Px(4), Theme.Px(6), 0), BackColor = Theme.Panel };
            bottom.Controls.Add(cancel); bottom.Controls.Add(ok);
            Controls.Add(body); Controls.Add(top); Controls.Add(bottom); CancelButton = cancel;
            axleBox.SelectedIndexChanged += (s, e) => Fill();
            list.ItemCheck += (s, e) => BeginInvoke((Action)Refresh2);
            list.SelectedIndexChanged += (s, e) => { var g = list.SelectedIndex >= 0 && list.SelectedIndex < groups.Count ? groups[list.SelectedIndex] : null; note.Text = g?.Note ?? ""; };
            Theme.Apply(this);
            Fill();
        }
        string Axle => axleBox.SelectedIndex == 1 ? "rear" : "front";
        void Fill()
        {
            filling = true;
            try
            {
                groups = SpmImport.Groups(file, F.S.Vehicle, Axle); list.Items.Clear();
                foreach (var g in groups) list.Items.Add(g.Title + (g.Points.Count > 0 ? $"  ({g.Points.Count} point{(g.Points.Count == 1 ? "" : "s")})" : ""), g.Default);
            }
            finally { filling = false; }
            Refresh2();
        }
        IEnumerable<SpmImport.Group> Chosen() => groups.Where((g, i) => list.GetItemChecked(i));
        /// <summary>The vehicle as it would be after the import (a copy).</summary>
        Vehicle Trial() { var v = Json.Clone(F.S.Vehicle); foreach (var g in Chosen()) SpmImport.Apply(v, Axle, g); return v; }
        void Refresh2()
        {
            if (filling) return;
            var veh = F.S.Vehicle; var ax = veh.Axle(Axle); grid.Rows.Clear();
            foreach (var g in Chosen())
                foreach (var (role, p) in g.Points)
                {
                    var r = Template.Role(role); var now = ax.P(role, true); double d = (p - now).Norm;
                    int i = grid.Rows.Add($"{r.Group} - {r.Label}", now.X, now.Y, now.Z, p.X, p.Y, p.Z, d);
                    if (d > 0.05) for (int c = 4; c <= 7; c++) grid.Rows[i].Cells[c].Style.ForeColor = Theme.Accent;
                }
            // the steering before and after
            try
            {
                var v1 = Trial(); string axS = SteeringGeometry.SteeredAxle(v1);
                if (axS == null || axS != Axle) { steer.Text = $"The {Axle} axle is not steered: no steering check."; limit.Visible = false; return; }
                double rt = veh.Steering.MaxRackTravel, oc0 = SteeringGeometry.OverCentre(veh, rt + 10, out _), oc1 = SteeringGeometry.OverCentre(v1, rt + 10, out var wh);
                double r45a = 45.0 / 360 * veh.Steering.RackMmPerRev, r45b = 45.0 / 360 * v1.Steering.RackMmPerRev;
                var a0 = SteeringGeometry.At(veh, r45a); var a1 = SteeringGeometry.At(v1, r45b);
                double lim1 = Stats.Finite(oc1) && oc1 <= rt + 1e-6 ? Math.Floor((oc1 - 1) * 4) / 4 : rt;
                var l0 = SteeringGeometry.At(veh, Stats.Finite(oc0) && oc0 <= rt ? Math.Floor((oc0 - 1) * 4) / 4 : rt); var l1 = SteeringGeometry.At(v1, lim1);
                string P(SteeringGeometry.LockPoint q) => q == null ? "-" : $"inner {q.Inner:F1}° / outer {q.Outer:F1}° (Ackermann {q.AckermannPct:F0} %)";
                steer.Text = $"Ackermann at 45° of steering wheel:  now {a0?.AckermannPct:F0} %  ->  {a1?.AckermannPct:F0} %   ({r45b:F1} mm of rack; % of the ideal split for the outer wheel's angle, static toe left out)\n\n" +
                    $"Road-wheel angles at full rack:\n   now ({Math.Min(rt, l0?.Rack ?? rt):F2} mm):  {P(l0)}\n   after ({lim1:F2} mm):  {P(l1)}\n\n" +
                    (Stats.Finite(oc1) ? $"The {wh} wheel's tie rod comes into line with its steering arm (over centre) at {oc1:F1} mm of rack." + (oc1 <= rt ? $" That is inside the rack travel of {rt:F2} mm: limit the travel or the linkage would lock (the kinematics stop solving there)." : "") : $"No tie rod goes over centre within {rt + 10:F0} mm of rack.");
                limitTo = lim1; limit.Visible = Stats.Finite(oc1) && oc1 <= rt + 1e-6; limit.Text = $"Limit the rack travel to {lim1:F2} mm (1 mm short of over centre; now {rt:F2} mm)"; if (limit.Visible) limit.Checked = true;
            }
            catch (Exception ex) { steer.Text = "Steering check failed: " + ex.Message; limit.Visible = false; }
        }
        bool Apply()
        {
            var v = F.S.Vehicle; var notes = new List<string>();
            foreach (var g in Chosen()) notes.AddRange(SpmImport.Apply(v, Axle, g));
            if (limit.Visible && limit.Checked && Stats.Finite(limitTo)) { notes.Add($"Max rack travel {v.Steering.MaxRackTravel:F2} -> {limitTo:F2} mm (tie rod over centre beyond it)"); v.Steering.MaxRackTravel = limitTo; }
            if (notes.Count == 0) { MessageBox.Show(this, "Nothing to change: tick a group of points.", "Import", MessageBoxButtons.OK, MessageBoxIcon.Information); return false; }
            F.S.MarkVehicleChanged();
            F.Messages.Add($"Imported from {file.Name} into the {Axle} axle of {v.Name}: " + string.Join("; ", notes) + ".", MessageWindow.Kind.Done);
            return true;
        }

        /// <summary>File > Import > Suspension hardpoints (.spm).</summary>
        public static void Run(MainForm f)
        {
            using (var d = new OpenFileDialog { Filter = "SusProg3D suspension|*.spm|All files|*.*" })
            {
                if (d.ShowDialog(f) != DialogResult.OK) return;
                SpmFile spm;
                try { spm = SpmFile.Parse(File.ReadAllText(d.FileName), Path.GetFileName(d.FileName)); }
                catch (Exception ex) { MessageBox.Show(f, ex.Message, "Import suspension hardpoints", MessageBoxButtons.OK, MessageBoxIcon.Error); return; }
                using (var dlg = new SpmImportDialog(f, spm)) dlg.ShowDialog(f);
            }
        }
    }
}
