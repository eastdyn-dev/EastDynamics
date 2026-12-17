// EastDynamics - parts UI: the parts list on the left (version and check status of every part), the part bar at the
// top of a part's page (name, version, history, Select / Save / Save As / Notes / Lock), the version pickers and the
// command palette (Ctrl+K).
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Linq;
using System.Windows.Forms;
using EastLap.Model;

namespace EastLap.UI
{
    /// <summary>Part operations with their prompts and messages.</summary>
    public static class PartOps
    {
        static void Changed(MainForm f, PartKind k)
        {
            if (k == PartKind.Track) f.S.MarkLoadedTrack();
            f.S.MarkVehicleChanged(k == PartKind.KinematicsFront || k == PartKind.KinematicsRear || k == PartKind.Chassis);
            f.S.MarkLibrary();
        }
        public static void Save(MainForm f, PartKind k)
        {
            var ok = Parts.Save(f.S.Project, k, out var msg); f.Status(msg);
            if (ok) f.S.MarkLibrary(); else if (msg.Contains("locked")) MessageBox.Show(f, msg, "Save part", MessageBoxButtons.OK, MessageBoxIcon.Information);
        }
        public static void SaveAs(MainForm f, PartKind k)
        {
            var r = Parts.Ref(f.S.Project, k); var name = Dialogs.Prompt(f, $"Save {Parts.Label(k).ToLowerInvariant()} as", "New name (starts at v1):", r == null ? Parts.DefaultName(f.S.Project, k) : r.Name + " copy");
            if (name == null) return;
            var ok = Parts.SaveAs(f.S.Project, k, name, out var msg); f.Status(msg);
            if (ok) f.S.MarkLibrary(); else MessageBox.Show(f, msg, "Save As", MessageBoxButtons.OK, MessageBoxIcon.Information);
        }
        public static bool ConfirmDiscard(MainForm f, PartKind k)
        {
            if (!Parts.Dirty(f.S.Project, k) || Parts.Ref(f.S.Project, k) == null) return true;
            var r = MessageBox.Show(f, $"The {Parts.Label(k).ToLowerInvariant()} has been modified. Save it first?", "Modified part", MessageBoxButtons.YesNoCancel, MessageBoxIcon.Question);
            if (r == DialogResult.Cancel) return false; if (r == DialogResult.Yes) { Save(f, k); return !Parts.Dirty(f.S.Project, k); } return true;
        }
        public static void Load(MainForm f, PartKind k, string name, int ver)
        {
            if (!ConfirmDiscard(f, k)) return;
            try { Parts.Select(f.S.Project, k, name, ver); Changed(f, k); f.Status($"{Parts.Label(k)}: loaded '{name}' v{ver}."); }
            catch (Exception ex) { MessageBox.Show(f, ex.Message, "Select part", MessageBoxButtons.OK, MessageBoxIcon.Error); }
        }
        public static void Select(MainForm f, PartKind k)
        {
            var pick = Dialogs.PickPart(f, k); if (pick == null) return;
            Load(f, k, pick.Name, pick.Version);
        }
        public static void Notes(MainForm f, PartKind k)
        {
            var c = Parts.Current(f.S.Project, k); if (c == null) { f.Status("Save the part first: notes belong to a saved version."); return; }
            var t = Dialogs.Prompt(f, $"Notes - {Parts.Label(k)} {c.Label}", "Notes for this version (no new version is made):", c.Notes, true);
            if (t == null) return; Parts.SetNotes(f.S.Project, k, t); f.S.MarkLibrary(); f.Status($"Notes saved on {c.Label}.");
        }
        public static void Lock(MainForm f, PartKind k)
        {
            var c = Parts.Current(f.S.Project, k); if (c == null) { f.Status("Save the part first."); return; }
            bool locked = Parts.ToggleLock(f.S.Project, k); f.S.MarkLibrary();
            f.Status(locked ? $"Locked {Parts.Label(k)} {c.Label}{(Parts.Latest(f.S.Project, k, c.Name) == c.Version ? ". New versions of this name are blocked; Save as still works" : "")}." : $"Unlocked {c.Label}.");
        }
        public static void SaveVehicle(MainForm f, bool asNew)
        {
            string name = null, notes = null;
            if (asNew) { name = Dialogs.Prompt(f, "Save vehicle as", "New vehicle name (starts at v1):", f.S.Vehicle.Name + " copy"); if (name == null) return; }
            else if (Parts.All.Any(k => Parts.Dirty(f.S.Project, k))) { notes = Dialogs.Prompt(f, "Save vehicle", "Notes for this version (optional):", "", true); if (notes == null) return; }
            var ok = Parts.SaveVehicle(f.S.Project, notes, out var msg, name); f.Status(msg);
            if (ok) { f.S.MarkLibrary(); f.S.MarkVehicleChanged(false); } else MessageBox.Show(f, msg, "Save vehicle", MessageBoxButtons.OK, MessageBoxIcon.Information);
        }
        public static void SelectVehicle(MainForm f)
        {
            var v = Dialogs.PickVehicle(f); if (v == null) return;
            if (Parts.All.Any(k => Parts.Dirty(f.S.Project, k)) && MessageBox.Show(f, "The current car has modified parts, which will be replaced. Continue?", "Load vehicle version", MessageBoxButtons.OKCancel, MessageBoxIcon.Question) != DialogResult.OK) return;
            try { Parts.SelectVehicle(f.S.Project, v.Name, v.Version); f.S.MarkLoadedTrack(); f.S.MarkVehicleChanged(); f.S.MarkLibrary(); f.Status($"Loaded vehicle {v.Label}."); }
            catch (Exception ex) { MessageBox.Show(f, ex.Message, "Select vehicle", MessageBoxButtons.OK, MessageBoxIcon.Error); }
        }
        public static void VehicleNotes(MainForm f)
        {
            var vv = Parts.CurrentVehicleVersion(f.S.Project); if (vv == null) { f.Status("Save the vehicle first."); return; }
            var t = Dialogs.Prompt(f, $"Notes - {vv.Label}", "Notes for this vehicle version:", vv.Notes, true); if (t == null) return; vv.Notes = t; f.S.MarkLibrary();
        }
    }

    public static class Dialogs
    {
        public static void About(IWin32Window owner) => AboutBox.Show(owner);
        public static string Prompt(IWin32Window owner, string title, string label, string value, bool multi = false)
        {
            var f = new Form { Text = title, Width = Theme.Px(multi ? 520 : 440), Height = Theme.Px(multi ? 300 : 170), StartPosition = FormStartPosition.CenterParent, FormBorderStyle = FormBorderStyle.FixedDialog, MinimizeBox = false, MaximizeBox = false };
            var tb = new TextBox { Text = value ?? "", Dock = DockStyle.Fill, Multiline = multi, ScrollBars = multi ? ScrollBars.Vertical : ScrollBars.None };
            var lbl = Theme.Lbl(label); lbl.Dock = DockStyle.Top; lbl.Padding = new Padding(6);
            var ok = Theme.Btn("OK", (s, e) => f.DialogResult = DialogResult.OK, true); var cancel = Theme.Btn("Cancel", (s, e) => f.DialogResult = DialogResult.Cancel);
            var bot = Theme.Row(ok, cancel); bot.Dock = DockStyle.Bottom; bot.FlowDirection = FlowDirection.RightToLeft;
            var mid = new Panel { Dock = DockStyle.Fill, Padding = new Padding(8) }; mid.Controls.Add(tb);
            f.Controls.Add(mid); f.Controls.Add(lbl); f.Controls.Add(bot); if (!multi) f.AcceptButton = ok; f.CancelButton = cancel; UiBits.Dialog(f);
            return f.ShowDialog(owner) == DialogResult.OK ? tb.Text : null;
        }

        /// <summary>Saved versions of a part: names on the left, the versions of the selected name on the right.</summary>
        public static PartVersion PickPart(MainForm owner, PartKind k)
        {
            var p = owner.S.Project; var cur = Parts.Ref(p, k);
            var f = new Form { Text = $"Load {Parts.Label(k).ToLowerInvariant()} version", Width = Theme.Px(860), Height = Theme.Px(520), StartPosition = FormStartPosition.CenterParent };
            var names = Theme.Grid(true); names.Dock = DockStyle.Fill; names.MultiSelect = false; names.SelectionMode = DataGridViewSelectionMode.FullRowSelect;
            names.Columns.Add(Theme.Col("n", "Name", 190, true)); names.Columns.Add(Theme.Col("v", "Latest", 60, true)); names.Columns.Add(Theme.Col("u", "Used by", 70, true));
            var vers = Theme.Grid(true); vers.Dock = DockStyle.Fill; vers.MultiSelect = false; vers.SelectionMode = DataGridViewSelectionMode.FullRowSelect;
            foreach (var (c, w) in new[] { ("Version", 64), ("Saved", 130), ("Notes", 260), ("Locked", 60), ("Current", 60) }) vers.Columns.Add(Theme.Col(c, c, w, true));
            vers.Columns[2].AutoSizeMode = DataGridViewAutoSizeColumnMode.Fill;
            var lib = Parts.Lib(p);
            foreach (var n in Parts.Names(p, k).OrderBy(q => q))
            {
                int used = lib.Vehicles.Count(v => v.Ref(k)?.Name == n);
                names.Rows.Add(n, "v" + Parts.Latest(p, k, n), used);
            }
            void FillVersions()
            {
                vers.Rows.Clear(); if (names.CurrentRow == null) return; var n = (string)names.CurrentRow.Cells[0].Value;
                foreach (var pv in Parts.History(p, k, n)) { int r = vers.Rows.Add("v" + pv.Version, pv.Saved, pv.Notes, pv.Locked ? "yes" : "", cur != null && cur.Name == n && cur.Version == pv.Version ? "yes" : ""); vers.Rows[r].Tag = pv; }
                if (vers.Rows.Count > 0) vers.CurrentCell = vers.Rows[0].Cells[0];
            }
            names.SelectionChanged += (s, e) => FillVersions();
            PartVersion result = null;
            var ok = Theme.Btn("Load", (s, e) => { result = vers.CurrentRow?.Tag as PartVersion; if (result != null) f.DialogResult = DialogResult.OK; }, true);
            vers.CellDoubleClick += (s, e) => { if (e.RowIndex >= 0) { result = vers.Rows[e.RowIndex].Tag as PartVersion; f.DialogResult = DialogResult.OK; } };
            var cancel = Theme.Btn("Cancel", (s, e) => f.DialogResult = DialogResult.Cancel);
            var bot = Theme.Row(ok, cancel); bot.Dock = DockStyle.Bottom; bot.FlowDirection = FlowDirection.RightToLeft;
            var hint = UiBits.Hint(Parts.Describe(k)); hint.Dock = DockStyle.Top;
            var split = Theme.Split(Orientation.Vertical, Theme.Px(330), names, vers, true);
            f.Controls.Add(split); f.Controls.Add(hint); f.Controls.Add(bot); f.CancelButton = cancel; UiBits.Dialog(f);
            f.Shown += (s, e) =>
            {
                if (cur != null) foreach (DataGridViewRow r in names.Rows) if ((string)r.Cells[0].Value == cur.Name) { names.CurrentCell = r.Cells[0]; break; }
                FillVersions();
            };
            return f.ShowDialog(owner) == DialogResult.OK ? result : null;
        }

        public static VehicleVersion PickVehicle(MainForm owner)
        {
            var p = owner.S.Project; var lib = Parts.Lib(p); var cur = lib.CurrentVehicle;
            var f = new Form { Text = "Load vehicle version", Width = Theme.Px(980), Height = Theme.Px(540), StartPosition = FormStartPosition.CenterParent };
            var grid = Theme.Grid(true); grid.Dock = DockStyle.Fill; grid.MultiSelect = false; grid.SelectionMode = DataGridViewSelectionMode.FullRowSelect;
            foreach (var (c, w) in new[] { ("Vehicle", 170), ("Version", 64), ("Saved", 125), ("Notes", 230), ("Parts", 300), ("Locked", 56) }) grid.Columns.Add(Theme.Col(c, c, w, true));
            grid.Columns[4].AutoSizeMode = DataGridViewAutoSizeColumnMode.Fill;
            foreach (var v in lib.Vehicles.OrderBy(q => q.Name).ThenByDescending(q => q.Version))
            {
                string parts = string.Join(", ", Parts.All.Select(k => v.Ref(k)).Where(r => r != null).Select(r => r.ToString()).Distinct().Take(6));
                int r = grid.Rows.Add(v.Name, "v" + v.Version, v.Saved, v.Notes, parts, v.Locked ? "yes" : ""); grid.Rows[r].Tag = v;
                if (cur != null && v.Name == cur.Name && v.Version == cur.Version) grid.Rows[r].DefaultCellStyle.Font = Theme.Bold;
            }
            VehicleVersion result = null;
            var ok = Theme.Btn("Load", (s, e) => { result = grid.CurrentRow?.Tag as VehicleVersion; if (result != null) f.DialogResult = DialogResult.OK; }, true);
            grid.CellDoubleClick += (s, e) => { if (e.RowIndex >= 0) { result = grid.Rows[e.RowIndex].Tag as VehicleVersion; f.DialogResult = DialogResult.OK; } };
            var cancel = Theme.Btn("Cancel", (s, e) => f.DialogResult = DialogResult.Cancel);
            var bot = Theme.Row(ok, cancel); bot.Dock = DockStyle.Bottom; bot.FlowDirection = FlowDirection.RightToLeft;
            var hint = UiBits.Hint("The current vehicle version is shown in bold."); hint.Dock = DockStyle.Top;
            f.Controls.Add(grid); f.Controls.Add(hint); f.Controls.Add(bot); f.CancelButton = cancel; UiBits.Dialog(f);
            return f.ShowDialog(owner) == DialogResult.OK ? result : null;
        }

        public static void Issues(MainForm owner, List<PartIssue> issues)
        {
            var f = new Form { Text = "Vehicle checks", Width = Theme.Px(820), Height = Theme.Px(460), StartPosition = FormStartPosition.CenterParent };
            var grid = Theme.Grid(true); grid.Dock = DockStyle.Fill;
            grid.Columns.Add(Theme.Col("k", "Part", 140, true)); grid.Columns.Add(Theme.Col("s", "Severity", 90, true)); grid.Columns.Add(Theme.Col("m", "Problem", 520, true)); grid.Columns[2].AutoSizeMode = DataGridViewAutoSizeColumnMode.Fill;
            foreach (var i in issues.OrderByDescending(q => q.Error)) { int r = grid.Rows.Add(Parts.Label(i.Kind), i.Error ? "Error" : "Note", i.Message); grid.Rows[r].DefaultCellStyle.ForeColor = i.Error ? Theme.Bad : Theme.Warn; grid.Rows[r].Tag = i.Kind; }
            grid.CellDoubleClick += (s, e) => { if (e.RowIndex >= 0 && grid.Rows[e.RowIndex].Tag is PartKind k) { f.Close(); owner.OpenPart(k); } };
            var hint = UiBits.Hint(issues.Count == 0 ? "No problems found." : "Errors make the simulation results unreliable. Double-click a row to open the part."); hint.Dock = DockStyle.Top;
            f.Controls.Add(grid); f.Controls.Add(hint); UiBits.Dialog(f); f.ShowDialog(owner);
        }
    }

    /// <summary>Strip under the page title on pages that edit a part: version, state, Save / Save as and a menu for the rest.</summary>
    public sealed class PartBar : Panel
    {
        readonly MainForm F; PartKind[] kinds = new PartKind[0]; readonly ToolTip tip = new ToolTip();
        readonly Timer t = new Timer { Interval = 350 };
        public PartBar(MainForm f) { F = f; Dock = DockStyle.Top; Height = 0; BackColor = Theme.Panel; Visible = false; F.S.Listen(this, AppState.On.Library | AppState.On.Project, Rebuild); F.S.Listen(this, AppState.On.Vehicle | AppState.On.Track, Later); t.Tick += (s, e) => { t.Stop(); if (!IsDisposed) Rebuild(); }; Disposed += (s, e) => t.Dispose(); Paint += (s, e) => { using (var pn = new Pen(Theme.GridLine)) e.Graphics.DrawLine(pn, 0, Height - 1, Width, Height - 1); }; }
        void Later() { if (kinds.Length > 0) { t.Stop(); t.Start(); } }
        public void Show(PartKind[] ks) { kinds = ks ?? new PartKind[0]; Rebuild(); }
        public void Rebuild()
        {
            SuspendLayout(); foreach (Control c in Controls.Cast<Control>().ToList()) { Controls.Remove(c); c.Dispose(); }
            Visible = kinds.Length > 0; Height = kinds.Length * Theme.Px(34) + (kinds.Length > 0 ? Theme.Px(6) : 0); Padding = new Padding(0, Theme.Px(3), 0, Theme.Px(3));
            var p = F.S.Project;
            foreach (var k in kinds.Reverse())
            {
                var r = Parts.Ref(p, k); var c = Parts.Current(p, k); bool dirty = Parts.Dirty(p, k); bool locked = c?.Locked ?? false; var kk = k;
                var row = new FlowLayoutPanel { Dock = DockStyle.Top, Height = Theme.Px(34), WrapContents = false, BackColor = Theme.Panel, Padding = new Padding(Theme.Px(14), Theme.Px(2), 0, 0) };
                var name = new Label { Text = Parts.Label(k), AutoSize = false, Width = Theme.Px(130), Height = Theme.Px(28), TextAlign = ContentAlignment.MiddleLeft, Font = Theme.Bold, ForeColor = Theme.Text, Margin = new Padding(0, 1, 6, 0), UseMnemonic = false };
                var ver = new Button { Text = r == null ? "Not saved" : $"{r.Name}  v{r.Version}", AutoSize = true, FlatStyle = FlatStyle.Flat, Height = Theme.Px(26), Font = Theme.UiFont, BackColor = Theme.Surface, ForeColor = Theme.Text, Margin = new Padding(0, 2, 8, 0), TextAlign = ContentAlignment.MiddleLeft, UseMnemonic = false };
                ver.FlatAppearance.BorderColor = Theme.Border;
                ver.Click += (s, e) =>
                {
                    var m = new ContextMenuStrip { Font = Theme.UiFont };
                    if (r != null) foreach (var pv in Parts.History(p, kk, r.Name).Take(25)) { var pvl = pv; m.Items.Add(new ToolStripMenuItem($"v{pv.Version}    {pv.Saved}{(pv.Locked ? "    locked" : "")}{(string.IsNullOrEmpty(pv.Notes) ? "" : "    " + pv.Notes)}", null, (a, b) => PartOps.Load(F, kk, pvl.Name, pvl.Version)) { Checked = pv.Version == r.Version }); }
                    if (m.Items.Count > 0) m.Items.Add(new ToolStripSeparator()); m.Items.Add("Other names...", null, (a, b) => PartOps.Select(F, kk)); m.Show(ver, 0, ver.Height);
                };
                tip.SetToolTip(ver, "Version history: click to load another version." + (c != null && !string.IsNullOrEmpty(c.Notes) ? "\nNotes: " + c.Notes : ""));
                var state = new Label { Text = r == null ? "Not saved" : dirty ? "Modified" : locked ? "Locked" : "Saved", AutoSize = true, Font = Theme.Small, ForeColor = dirty ? Theme.Warn : Theme.Muted, Margin = new Padding(0, 9, 14, 0) };
                var save = Small("Save", (s, e) => PartOps.Save(F, kk), dirty && !locked); save.Enabled = dirty || r == null;
                var saveAs = Small("Save as...", (s, e) => PartOps.SaveAs(F, kk));
                var more = UiBits.Menu("More", ("Load version...", () => PartOps.Select(F, kk)), ("Notes...", () => PartOps.Notes(F, kk)), (locked ? "Unlock" : "Lock", () => PartOps.Lock(F, kk)), ("-", null), ("Part versions", () => { F.Go("library"); F.PageOf<LibraryPage>()?.ShowKind(kk); }));
                more.Height = Theme.Px(26); more.Margin = new Padding(2, 2, 2, 0);
                tip.SetToolTip(save, "Save the changes as the next version of this part."); tip.SetToolTip(saveAs, "Save under a new name (starts at v1).");
                row.Controls.Add(name); row.Controls.Add(ver); row.Controls.Add(state); row.Controls.Add(save); row.Controls.Add(saveAs); row.Controls.Add(more);
                Controls.Add(row);
            }
            ResumeLayout(); Invalidate();
        }
        static Button Small(string text, EventHandler click, bool primary = false) { var b = Theme.Btn(text, click, primary); b.Height = Theme.Px(26); b.Margin = new Padding(2, 2, 2, 0); return b; }
    }

    /// <summary>Ctrl+K: jump to any page, part action or setting by typing.</summary>
    public sealed class CommandPalette : Form
    {
        public sealed class Item { public string Title, Sub; public Action Run; }
        readonly TextBox box = new TextBox { Dock = DockStyle.Top, Font = Theme.Face(11f) };
        readonly ListBox list = new ListBox { Dock = DockStyle.Fill, DrawMode = DrawMode.OwnerDrawFixed, ItemHeight = Theme.Px(40), IntegralHeight = false, BorderStyle = BorderStyle.None };
        readonly List<Item> items; List<Item> shown = new List<Item>();
        public CommandPalette(List<Item> items)
        {
            this.items = items; FormBorderStyle = FormBorderStyle.None; StartPosition = FormStartPosition.CenterParent; Width = Theme.Px(640); Height = Theme.Px(460); ShowInTaskbar = false; KeyPreview = true;
            list.ItemHeight = Theme.Px(40); Padding = new Padding(2); BackColor = Theme.Border;
            var inner = new Panel { Dock = DockStyle.Fill, BackColor = Theme.Surface, Padding = new Padding(Theme.Px(8)) };
            var hint = new Label { Dock = DockStyle.Bottom, Height = Theme.Px(22), Text = "Enter to open, Esc to close", ForeColor = Theme.Muted, Font = Theme.Small };
            inner.Controls.Add(list); inner.Controls.Add(new Panel { Dock = DockStyle.Top, Height = Theme.Px(6) }); inner.Controls.Add(box); inner.Controls.Add(hint); Controls.Add(inner);
            box.TextChanged += (s, e) => Filter(); list.DoubleClick += (s, e) => Go();
            list.DrawItem += (s, e) =>
            {
                if (e.Index < 0 || e.Index >= shown.Count) return; var it = shown[e.Index]; bool sel = (e.State & DrawItemState.Selected) != 0;
                using (var b = new SolidBrush(sel ? Theme.Selection : Theme.Surface)) e.Graphics.FillRectangle(b, e.Bounds);
                using (var b = new SolidBrush(Theme.Text)) e.Graphics.DrawString(it.Title, Theme.Bold, b, e.Bounds.X + 6, e.Bounds.Y + 3);
                using (var b = new SolidBrush(Theme.Muted)) e.Graphics.DrawString(it.Sub ?? "", Theme.Small, b, e.Bounds.X + 6, e.Bounds.Y + Theme.Px(20));
            };
            KeyDown += (s, e) =>
            {
                if (e.KeyCode == Keys.Escape) Close();
                else if (e.KeyCode == Keys.Enter) { Go(); e.Handled = true; e.SuppressKeyPress = true; }
                else if (e.KeyCode == Keys.Down && list.Items.Count > 0) { list.SelectedIndex = Math.Min(list.Items.Count - 1, list.SelectedIndex + 1); e.Handled = true; }
                else if (e.KeyCode == Keys.Up && list.Items.Count > 0) { list.SelectedIndex = Math.Max(0, list.SelectedIndex - 1); e.Handled = true; }
            };
            Deactivate += (s, e) => Close();
            Shown += (s, e) => { box.Select(); box.Focus(); };
            // typing while the list has focus goes to the search box
            list.KeyPress += (s, e) => { if (!char.IsControl(e.KeyChar)) { box.Focus(); box.AppendText(e.KeyChar.ToString()); e.Handled = true; } };
            Theme.Apply(this); Filter();
        }
        void Filter()
        {
            var q = box.Text.Trim(); var words = q.ToLowerInvariant().Split(new[] { ' ' }, StringSplitOptions.RemoveEmptyEntries);
            shown = items.Where(i => words.All(w => (i.Title + " " + i.Sub).ToLowerInvariant().Contains(w)))
                         .OrderBy(i => q.Length > 0 && i.Title.StartsWith(q, StringComparison.OrdinalIgnoreCase) ? 0 : 1).Take(60).ToList();
            list.Items.Clear(); foreach (var i in shown) list.Items.Add(i.Title); if (list.Items.Count > 0) list.SelectedIndex = 0;
        }
        void Go() { if (list.SelectedIndex < 0 || list.SelectedIndex >= shown.Count) return; var it = shown[list.SelectedIndex]; Close(); BeginInvokeSafe(it.Run); }
        void BeginInvokeSafe(Action a) { var o = Owner; if (o != null && !o.IsDisposed) o.BeginInvoke(a); else a(); }
    }
}
