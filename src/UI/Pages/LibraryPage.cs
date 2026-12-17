// EastDynamics - parts library: every saved version of every part and vehicle, load into the car, rename, lock,
// notes, delete unused versions, export / import part files, and a field-by-field comparison of any two (or of one
// against the live car) with only the differences highlighted and a CSV export.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.IO;
using System.Linq;
using System.Windows.Forms;
using EastLap.Core;
using EastLap.IO;
using EastLap.Model;

namespace EastLap.UI
{
    public sealed class LibraryPage : UserControl, IPage
    {
        public string Title => "Part versions";
        readonly MainForm F; AppState S => F.S; Project P => S.Project;
        readonly ListBox kinds = new ListBox { Dock = DockStyle.Fill, IntegralHeight = false, BorderStyle = BorderStyle.None, DrawMode = DrawMode.OwnerDrawFixed };
        readonly DataGridView grid = Theme.Grid(true), diff = Theme.Grid(true);
        readonly TextBox filter = new TextBox { Width = Theme.Px(200), Margin = new Padding(3, 6, 3, 3) };
        readonly CheckBox onlyDiff = new CheckBox { Text = "Only differences", Checked = true, AutoSize = true, Margin = new Padding(8, 7, 3, 3) };
        readonly Label diffTitle = new Label { AutoSize = true, Font = Theme.Bold, Margin = new Padding(6, 8, 3, 3) };
        readonly ToolTip tip = new ToolTip();
        readonly Label count = new Label { AutoSize = true, ForeColor = Theme.Muted, Margin = new Padding(8, 8, 3, 3) };
        const int VehiclesRow = 0;
        bool filling;

        public LibraryPage(MainForm f)
        {
            F = f; Dock = DockStyle.Fill; BackColor = Theme.Bg;
            kinds.ItemHeight = Theme.Px(30); kinds.Items.Add("Vehicles"); foreach (var k in Parts.All) kinds.Items.Add(Parts.Label(k));
            kinds.DrawItem += DrawKind; kinds.SelectedIndexChanged += (s, e) => { if (!filling) FillGrid(); };
            grid.MultiSelect = true; grid.SelectionMode = DataGridViewSelectionMode.FullRowSelect;
            grid.SelectionChanged += (s, e) => { if (!filling) Compare(); };
            grid.CellDoubleClick += (s, e) => { if (e.RowIndex >= 0) LoadSelected(); };
            filter.TextChanged += (s, e) => FillGrid(); UiBits.Cue(filter, "Name or notes");
            onlyDiff.CheckedChanged += (s, e) => Compare();
            foreach (var (c, w) in new[] { ("Part", 140), ("Parameter", 300), ("A", 170), ("B", 170), ("Change", 140) }) diff.Columns.Add(Theme.Col(c, c, w, true));
            diff.Columns[1].AutoSizeMode = DataGridViewAutoSizeColumnMode.Fill;

            var tools = Theme.Row(Theme.Lbl("Filter"), filter,
                Theme.Btn("Load", (s, e) => LoadSelected(), true),
                UiBits.Menu("More", ("Notes...", EditNotes), ("Lock / unlock", ToggleLock), ("Rename...", Rename), ("Delete (unused versions only)", DeleteSelected), ("-", null),
                    ("Export to a part file...", ExportSelected), ("Import part files...", ImportFiles)),
                count);
            tip.SetToolTip(grid, "Select one row to compare it with the current car, or two rows (Ctrl+click) to compare them. Double-click to load.");
            var top = new Panel { Dock = DockStyle.Fill }; tools.Dock = DockStyle.Top; top.Controls.Add(grid); top.Controls.Add(tools);
            var diffBar = Theme.Row(diffTitle, onlyDiff, UiBits.Menu("Export", ("Copy as CSV", () => CopyCsv(false)), ("Save as CSV...", () => CopyCsv(true)))); diffBar.Dock = DockStyle.Top;
            var bottom = new Panel { Dock = DockStyle.Fill }; bottom.Controls.Add(diff); bottom.Controls.Add(diffBar);
            var main = Theme.Split(Orientation.Horizontal, Theme.Px(330), top, bottom, false);
            var leftHdr = Theme.Header("Parts"); leftHdr.Dock = DockStyle.Top;
            var left = new Panel { Dock = DockStyle.Fill, BackColor = Theme.Panel, Padding = new Padding(Theme.Px(6)) }; left.Controls.Add(kinds); left.Controls.Add(leftHdr);
            var split = Theme.Split(Orientation.Vertical, Theme.Px(210), left, main, true);
            Controls.Add(split);
            S.LibraryChanged += () => { if (Visible) OnShown(); }; S.ProjectLoaded += () => { if (Visible) OnShown(); };
        }

        void DrawKind(object s, DrawItemEventArgs e)
        {
            if (e.Index < 0) return; bool sel = (e.State & DrawItemState.Selected) != 0;
            using (var b = new SolidBrush(sel ? Theme.Selection : Theme.Panel)) e.Graphics.FillRectangle(b, e.Bounds);
            if (sel) using (var b = new SolidBrush(Theme.Primary)) e.Graphics.FillRectangle(b, e.Bounds.X, e.Bounds.Y, Theme.Px(3), e.Bounds.Height);
            string n = kinds.Items[e.Index].ToString();
            int c = e.Index == VehiclesRow ? Parts.Lib(P).Vehicles.Count : Parts.Lib(P).Parts.Count(q => q.Kind == Parts.All[e.Index - 1]);
            bool dirty = e.Index == VehiclesRow ? Parts.VehicleDirty(P) : Parts.Dirty(P, Parts.All[e.Index - 1]);
            TextRenderer.DrawText(e.Graphics, n, sel ? Theme.Bold : Theme.UiFont, new Rectangle(e.Bounds.X + Theme.Px(10), e.Bounds.Y, e.Bounds.Width - Theme.Px(60), e.Bounds.Height), Theme.Text, TextFormatFlags.VerticalCenter | TextFormatFlags.EndEllipsis);
            TextRenderer.DrawText(e.Graphics, c + (dirty ? " *" : ""), Theme.Small, new Rectangle(e.Bounds.Right - Theme.Px(50), e.Bounds.Y, Theme.Px(44), e.Bounds.Height), dirty ? Theme.Warn : Theme.Muted, TextFormatFlags.VerticalCenter | TextFormatFlags.Right);
        }

        public void OnShown() { Parts.Ensure(P); if (kinds.SelectedIndex < 0) kinds.SelectedIndex = 0; kinds.Invalidate(); FillGrid(); }
        public void ShowKind(PartKind? k) { kinds.SelectedIndex = k.HasValue ? Array.IndexOf(Parts.All, k.Value) + 1 : 0; }
        public void SelectTop(int n) { grid.ClearSelection(); for (int i = 0; i < Math.Min(n, grid.Rows.Count); i++) grid.Rows[i].Selected = true; Compare(); }
        PartKind? Kind => kinds.SelectedIndex <= 0 ? (PartKind?)null : Parts.All[kinds.SelectedIndex - 1];

        void FillGrid()
        {
            filling = true;
            try
            {
                var keep = grid.SelectedRows.Cast<DataGridViewRow>().Select(r => Key(r.Tag)).ToList();
                grid.Rows.Clear(); grid.Columns.Clear(); var lib = Parts.Lib(P); string q = filter.Text.Trim();
                bool Match(string a, string b) => q.Length == 0 || (a + " " + b).IndexOf(q, StringComparison.OrdinalIgnoreCase) >= 0;
                if (Kind == null)
                {
                    foreach (var (c, w) in new[] { ("Vehicle", 170), ("Version", 64), ("Saved", 125), ("Notes", 260), ("Parts", 360), ("Locked", 56), ("Current", 60) }) grid.Columns.Add(Theme.Col(c, c, w, true));
                    var cur = lib.CurrentVehicle;
                    foreach (var v in lib.Vehicles.OrderBy(x => x.Name).ThenByDescending(x => x.Version))
                    {
                        if (!Match(v.Name, v.Notes)) continue;
                        string parts = string.Join(", ", Parts.All.Select(k => v.Ref(k)).Where(r => r != null).Select(r => r.ToString()).Distinct());
                        bool live = cur != null && cur.Name == v.Name && cur.Version == v.Version;
                        int r = grid.Rows.Add(v.Name, "v" + v.Version, v.Saved, v.Notes, parts, v.Locked ? "Yes" : "", live ? (Parts.VehicleDirty(P) ? "Yes *" : "Yes") : ""); grid.Rows[r].Tag = v;
                        if (live) grid.Rows[r].DefaultCellStyle.Font = Theme.Bold;
                    }
                    count.Text = $"{lib.Vehicles.Count} vehicle version(s)";
                }
                else
                {
                    var k = Kind.Value; var cur = Parts.Ref(P, k);
                    foreach (var (c, w) in new[] { ("Name", 190), ("Version", 64), ("Saved", 125), ("Notes", 300), ("Used by", 70), ("Locked", 56), ("Current", 60) }) grid.Columns.Add(Theme.Col(c, c, w, true));
                    foreach (var pv in lib.Parts.Where(x => x.Kind == k).OrderBy(x => x.Name).ThenByDescending(x => x.Version))
                    {
                        if (!Match(pv.Name, pv.Notes)) continue;
                        int used = lib.Vehicles.Count(v => v.Ref(k)?.Name == pv.Name && v.Ref(k)?.Version == pv.Version);
                        bool live = cur != null && cur.Name == pv.Name && cur.Version == pv.Version;
                        int r = grid.Rows.Add(pv.Name, "v" + pv.Version, pv.Saved, pv.Notes, used, pv.Locked ? "Yes" : "", live ? (Parts.Dirty(P, k) ? "Yes *" : "Yes") : ""); grid.Rows[r].Tag = pv;
                        if (live) grid.Rows[r].DefaultCellStyle.Font = Theme.Bold;
                    }
                    count.Text = $"{lib.Parts.Count(x => x.Kind == k)} version(s) of {Parts.Names(P, k).Count()} name(s). {Parts.Describe(k)}";
                }
                grid.Columns[3].AutoSizeMode = DataGridViewAutoSizeColumnMode.Fill;
                grid.ClearSelection();
                foreach (DataGridViewRow r in grid.Rows) if (keep.Contains(Key(r.Tag))) r.Selected = true;
                if (grid.SelectedRows.Count == 0 && grid.Rows.Count > 0)
                {
                    var live = grid.Rows.Cast<DataGridViewRow>().FirstOrDefault(r => ((string)r.Cells[6].Value ?? "").StartsWith("Yes")) ?? grid.Rows[0];
                    live.Selected = true; grid.CurrentCell = live.Cells[0];
                }
            }
            finally { filling = false; }
            kinds.Invalidate(); Compare();
        }
        static string Key(object o) => o is PartVersion p ? $"{p.Kind}|{p.Name}|{p.Version}" : o is VehicleVersion v ? $"V|{v.Name}|{v.Version}" : "";
        List<object> Selected => grid.SelectedRows.Cast<DataGridViewRow>().OrderBy(r => r.Index).Select(r => r.Tag).Where(t => t != null).ToList();

        // ------------------------------------------------------------------ comparison
        /// <summary>Field paths of one part's data (long text such as tyre files and track CSVs is summarised).</summary>
        static Dictionary<string, string> Fields(string data)
        {
            var o = new Dictionary<string, string>();
            if (string.IsNullOrEmpty(data)) return o;
            try { Flatten(Json.Parse(data), "", o); } catch (Exception ex) { o["(data)"] = "unreadable: " + ex.Message; }
            foreach (var k in o.Keys.ToList()) { var v = o[k] ?? ""; if (v.Length > 90) o[k] = $"{v.Length} characters, hash {(uint)v.GetHashCode():X8}"; }
            return o;
        }
        internal static void Flatten(object t, string path, Dictionary<string, string> outp)
        {
            if (t is Dictionary<string, object> d)
            {
                foreach (var kv in d)
                {
                    if (kv.Key == "FrontTirText" || kv.Key == "RearTirText" || kv.Key == "Notes") continue;
                    if (kv.Key == "Cases" && kv.Value is List<object> cl) { outp[path + ".Cases"] = $"{cl.Count} case(s)"; continue; }
                    Flatten(kv.Value, path == "" ? kv.Key : path + "." + kv.Key, outp);
                }
            }
            else if (t is List<object> l)
            {
                if (l.All(x => x is double) && l.Count <= 3) outp[path] = "(" + string.Join(", ", l.Select(x => Fmt.G((double)x, 6))) + ")";
                else if (l.All(x => x is double)) outp[path] = l.Count == 0 ? "[]" : $"[{string.Join(", ", l.Take(6).Select(x => Fmt.G((double)x, 4)))}{(l.Count > 6 ? $", ... {l.Count} values" : "")}]";
                else for (int i = 0; i < l.Count; i++) { var nm = l[i] is Dictionary<string, object> dd && dd.TryGetValue("Name", out var n) ? Convert.ToString(n) : i.ToString(); Flatten(l[i], $"{path}[{nm}]", outp); }
            }
            else outp[path] = t is double x ? Fmt.G(x, 6) : Convert.ToString(t);
        }
        string DataOf(PartKind k, PartRef r) => r == null ? null : Parts.Find(P, k, r.Name, r.Version)?.Data;
        List<string[]> rows = new List<string[]>();
        void Compare()
        {
            diff.Rows.Clear(); rows.Clear(); var sel = Selected; if (sel.Count == 0) { diffTitle.Text = "Select a row to compare"; return; }
            // two rows: A = the lower row (older version), B = the upper (newer); one row: A = the live car
            object a = sel.Count >= 2 ? sel[1] : null, b = sel[0];
            string la = a == null ? "Current car" : Label(a), lb = Label(b);
            diffTitle.Text = $"A = {la}    B = {lb}";
            diff.Columns[2].HeaderText = "A: " + la; diff.Columns[3].HeaderText = "B: " + lb;
            var ks = new[] { a, b }.OfType<PartVersion>().Select(x => x.Kind).Distinct().ToList();
            if (ks.Count > 1) { diffTitle.Text += "    (different kinds of part)"; return; }
            foreach (var k in ks.Count == 1 ? ks.ToArray() : Parts.All)
            {
                string da = DataFor(a, k), db = DataFor(b, k);
                if (da == null && db == null) continue;
                if (a is VehicleVersion || b is VehicleVersion || a == null && !(b is PartVersion))
                {
                    string ra = RefText(a, k), rb = RefText(b, k);
                    if (!onlyDiff.Checked || ra != rb) Add(Parts.Label(k), "Version used", ra, rb, ra == rb ? "" : "different version", ra != rb);
                }
                if (da == db) continue;
                var fa = Fields(da); var fb = Fields(db);
                foreach (var key in fa.Keys.Union(fb.Keys).OrderBy(x => x, StringComparer.Ordinal))
                {
                    fa.TryGetValue(key, out var x); fb.TryGetValue(key, out var y); bool same = x == y;
                    if (onlyDiff.Checked && same) continue;
                    string ch = "";
                    if (!same && double.TryParse(x, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var dx) && double.TryParse(y, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out var dy))
                        ch = $"{(dy - dx >= 0 ? "+" : "")}{Fmt.G(dy - dx, 4)}" + (Math.Abs(dx) > 1e-12 ? $"  ({(dy - dx) / Math.Abs(dx) * 100:+0.0;-0.0}%)" : "");
                    else if (!same) ch = x == null ? "added" : y == null ? "removed" : "changed";
                    Add(Parts.Label(k), key, x ?? "", y ?? "", ch, !same);
                }
            }
            if (diff.Rows.Count == 0) diffTitle.Text += onlyDiff.Checked ? "    (identical)" : "";
            else { int nd = rows.Count(r => r[4] != ""); diffTitle.Text += nd == 1 ? "    (1 difference)" : $"    ({nd} differences)"; }
        }
        void Add(string part, string field, string a, string b, string change, bool differs)
        {
            rows.Add(new[] { part, field, a, b, change });
            int r = diff.Rows.Add(part, field, a, b, change);
            if (differs) { diff.Rows[r].Cells[3].Style.ForeColor = Theme.Warn; diff.Rows[r].Cells[3].Style.Font = Theme.Bold; diff.Rows[r].Cells[4].Style.ForeColor = Theme.Warn; }
        }
        /// <summary>Part data of o for kind k: null = the live car, a part version (its own kind only) or a vehicle's part.</summary>
        string DataFor(object o, PartKind k) => o == null ? Parts.Data(P, k) : o is PartVersion p ? (p.Kind == k ? p.Data : null) : DataOf(k, ((VehicleVersion)o).Ref(k));
        string RefText(object o, PartKind k) => o == null ? (Parts.Ref(P, k)?.ToString() ?? "unsaved") + (Parts.Dirty(P, k) ? " (changed)" : "") : o is PartVersion p ? p.Label : ((VehicleVersion)o).Ref(k)?.ToString() ?? "-";
        static string Label(object o) => o is PartVersion p ? $"{Parts.Label(p.Kind)} {p.Label}" : o is VehicleVersion v ? $"Vehicle {v.Label}" : "Current car";
        void CopyCsv(bool file)
        {
            var all = new List<IEnumerable<object>> { new object[] { "Part", "Parameter", diff.Columns[2].HeaderText, diff.Columns[3].HeaderText, "Change" } };
            all.AddRange(rows.Select(r => r.Cast<object>()));
            var csv = Csv.Write(all);
            if (!file) { try { Clipboard.SetText(csv); F.Status($"Copied {rows.Count} row(s)."); } catch (Exception ex) { F.Status("Copy failed: " + ex.Message); } return; }
            using (var d = new SaveFileDialog { Filter = "CSV|*.csv", FileName = "comparison.csv" })
                if (d.ShowDialog(this) == DialogResult.OK) { File.WriteAllText(d.FileName, csv); F.Status("Saved " + d.FileName); }
        }

        // ------------------------------------------------------------------ actions
        void LoadSelected()
        {
            var sel = Selected; if (sel.Count == 0) return;
            if (sel[0] is PartVersion pv) PartOps.Load(F, pv.Kind, pv.Name, pv.Version);
            else if (sel[0] is VehicleVersion vv)
            {
                if (Parts.All.Any(k => Parts.Dirty(P, k)) && MessageBox.Show(this, "The current car has modified parts, which will be replaced. Continue?", "Load vehicle", MessageBoxButtons.OKCancel, MessageBoxIcon.Question) != DialogResult.OK) return;
                Parts.SelectVehicle(P, vv.Name, vv.Version); S.MarkLoadedTrack(); S.MarkVehicleChanged(); S.MarkLibrary(); F.Status($"Loaded vehicle {vv.Label}.");
            }
        }
        void EditNotes()
        {
            var sel = Selected; if (sel.Count != 1) { F.Status("Select one row."); return; }
            string cur = sel[0] is PartVersion p ? p.Notes : ((VehicleVersion)sel[0]).Notes;
            var t = Dialogs.Prompt(F, "Notes - " + Label(sel[0]), "Notes (editing notes does not make a new version):", cur, true); if (t == null) return;
            if (sel[0] is PartVersion p2) p2.Notes = t; else ((VehicleVersion)sel[0]).Notes = t; S.MarkLibrary();
        }
        void ToggleLock()
        {
            foreach (var o in Selected) { if (o is PartVersion p) p.Locked = !p.Locked; else if (o is VehicleVersion v) v.Locked = !v.Locked; }
            S.MarkLibrary();
        }
        void Rename()
        {
            var sel = Selected; if (sel.Count != 1) { F.Status("Select one row."); return; }
            if (sel[0] is PartVersion p)
            {
                var to = Dialogs.Prompt(F, "Rename part", $"New name for every version of '{p.Name}':", p.Name); if (to == null) return;
                if (Parts.Rename(P, p.Kind, p.Name, to, out var msg)) S.MarkLibrary(); F.Status(msg);
            }
            else
            {
                var v = (VehicleVersion)sel[0]; var lib = Parts.Lib(P);
                var to = Dialogs.Prompt(F, "Rename vehicle", $"New name for every version of '{v.Name}':", v.Name); if (to == null) return; to = to.Trim();
                if (to.Length == 0 || lib.Vehicles.Any(x => x.Name == to)) { F.Status("That name is empty or already used."); return; }
                if (lib.Vehicles.Any(x => x.Name == v.Name && x.Locked)) { F.Status("A locked vehicle cannot be renamed."); return; }
                string from = v.Name; foreach (var x in lib.Vehicles.Where(x => x.Name == from)) x.Name = to;
                if (lib.CurrentVehicle?.Name == from) { lib.CurrentVehicle.Name = to; P.Vehicle.Name = to; S.MarkVehicleChanged(false); }
                S.MarkLibrary(); F.Status($"Renamed vehicle '{from}' to '{to}'.");
            }
        }
        void DeleteSelected()
        {
            var sel = Selected; if (sel.Count == 0) return;
            if (MessageBox.Show(this, $"Delete {sel.Count} version(s)? Versions in the live car, used by a vehicle, or locked are kept.", "Delete", MessageBoxButtons.OKCancel, MessageBoxIcon.Warning) != DialogResult.OK) return;
            var msgs = new List<string>(); var lib = Parts.Lib(P);
            foreach (var o in sel)
            {
                if (o is PartVersion p) { Parts.Delete(P, p, out var m); msgs.Add($"{Label(p)}: {m}"); }
                else if (o is VehicleVersion v)
                {
                    if (lib.CurrentVehicle != null && lib.CurrentVehicle.Name == v.Name && lib.CurrentVehicle.Version == v.Version) msgs.Add($"{Label(v)}: it is the live vehicle.");
                    else if (v.Locked) msgs.Add($"{Label(v)}: it is locked.");
                    else { lib.Vehicles.Remove(v); msgs.Add($"{Label(v)}: deleted."); }
                }
            }
            S.MarkLibrary(); MessageBox.Show(this, string.Join("\n", msgs), "Delete", MessageBoxButtons.OK, MessageBoxIcon.Information);
        }
        void ExportSelected()
        {
            var sel = Selected; if (sel.Count == 0) return; var b = Parts.Bundle(P, sel.OfType<PartVersion>(), sel.OfType<VehicleVersion>());
            using (var d = new SaveFileDialog { Filter = "EastDynamics parts|*.eastparts", FileName = (sel[0] is PartVersion p0 ? p0.Name : ((VehicleVersion)sel[0]).Name) + ".eastparts" })
                if (d.ShowDialog(this) == DialogResult.OK) { File.WriteAllText(d.FileName, Json.Serialize(b)); F.Status($"Exported {b.Parts.Count} part version(s) and {b.Vehicles.Count} vehicle(s) to {d.FileName}"); }
        }
        public void ImportFiles()
        {
            using (var d = new OpenFileDialog { Filter = "EastDynamics parts|*.eastparts|All files|*.*", Multiselect = true })
            {
                if (d.ShowDialog(this) != DialogResult.OK) return; var notes = new List<string>();
                foreach (var file in d.FileNames)
                    try { notes.AddRange(Parts.Import(P, Json.Deserialize<PartBundle>(File.ReadAllText(file)))); }
                    catch (Exception ex) { notes.Add($"{Path.GetFileName(file)}: {ex.Message}"); }
                S.MarkLibrary(); MessageBox.Show(this, string.Join("\n", notes.Take(40)), "Import parts", MessageBoxButtons.OK, MessageBoxIcon.Information);
            }
        }
    }
}
