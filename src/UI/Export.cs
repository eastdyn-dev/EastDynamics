// EastDynamics - presentation exports. Every plot, chart, card and table can be copied or saved as a PNG and saved
// to Excel (.xlsx, written natively with the data and an editable Excel chart), and whole pages export as one image or one
// workbook with a sheet per table / plot. Exported images use a white background by default (View menu) so they drop
// straight onto slides.
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Drawing;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Windows.Forms;
using EastLap.Core;
using EastLap.IO;

namespace EastLap.UI
{
    public static class Export
    {
        public static Action<string> Status = s => { };

        public static string SafeFile(string n)
        {
            n = string.IsNullOrWhiteSpace(n) ? "export" : n.Trim(); foreach (var c in Path.GetInvalidFileNameChars()) n = n.Replace(c, '-');
            return n.Length > 80 ? n.Substring(0, 80) : n;
        }

        public static void CopyImage(Func<Bitmap> render) { using (var b = render()) Clipboard.SetImage(b); Status("Image copied to the clipboard."); }
        public static void SavePng(IWin32Window owner, string name, Func<Bitmap> render)
        {
            using (var d = new SaveFileDialog { Filter = "PNG image|*.png", FileName = SafeFile(name) + ".png", Title = "Save image" })
            {
                if (d.ShowDialog(owner) != DialogResult.OK) return;
                using (var b = render()) b.Save(d.FileName, System.Drawing.Imaging.ImageFormat.Png);
                Status("Saved " + d.FileName);
            }
        }
        public static void SaveExcel(IWin32Window owner, string name, Func<List<Sheet>> sheets)
        {
            List<Sheet> list; try { list = sheets(); } catch (Exception ex) { MessageBox.Show(owner, "Nothing to export: " + ex.Message, "Excel export"); return; }
            if (list == null || list.Count == 0) { MessageBox.Show(owner, "There is no data here to export yet.", "Excel export"); return; }
            using (var d = new SaveFileDialog { Filter = "Excel workbook|*.xlsx", FileName = SafeFile(name) + ".xlsx", Title = "Save to Excel" })
            {
                if (d.ShowDialog(owner) != DialogResult.OK) return;
                try
                {
                    Cursor.Current = Cursors.WaitCursor; Xlsx.Write(d.FileName, list); Cursor.Current = Cursors.Default;
                    Status($"Saved {d.FileName} ({list.Count} sheet{(list.Count == 1 ? "" : "s")}).");
                    if (MessageBox.Show(owner, $"Saved {Path.GetFileName(d.FileName)} with {list.Count} sheet{(list.Count == 1 ? "" : "s")}.\n\nOpen it now?", "Excel export", MessageBoxButtons.YesNo, MessageBoxIcon.Information) == DialogResult.Yes)
                        try { Process.Start(new ProcessStartInfo(d.FileName) { UseShellExecute = true }); } catch { }
                }
                catch (Exception ex) { Cursor.Current = Cursors.Default; MessageBox.Show(owner, "Could not write the workbook:\n" + ex.Message, "Excel export", MessageBoxButtons.OK, MessageBoxIcon.Error); }
            }
        }

        // ------------------------------------------------------------------ conversions to sheets
        static int Rgb(Color c) { return (c.R << 16) | (c.G << 8) | c.B; }
        static string Clean(string s) => string.IsNullOrWhiteSpace(s) ? "" : s.Trim();

        public static Sheet PlotSheet(PlotControl p, string name = null)
        {
            var ser = p.Data.Where(s => s.X != null && s.Y != null && s.X.Length > 0 && s.Y.Length > 0 && (s.ShowInLegend || s.Name != "")).ToList(); if (ser.Count == 0) return null;
            var sh = new Sheet(name ?? (Clean(p.Title) != "" ? p.Title : "Plot")) { NavyHeader = true, FreezeRows = 1 };
            string xl = Clean(p.XLabel) == "" ? "x" : p.XLabel, yl = Clean(p.YLabel) == "" ? "y" : p.YLabel;
            bool shared = ser.All(s => s.X == ser[0].X || (s.X.Length == ser[0].X.Length && s.X.Length < 200000 && s.X.SequenceEqual(ser[0].X)));
            var ch = new XlChart { Title = Clean(p.Title), XTitle = xl, YTitle = yl };
            int col = 0, n0 = 0;
            if (shared) { sh.Set(0, 0, xl); sh.Blocks.Add((0, 1, ser[0].X)); col = 1; n0 = ser[0].X.Length; }
            int k = 0;
            foreach (var s in ser)
            {
                int n = Math.Min(s.X.Length, s.Y.Length); string nm = s.Name == "" ? $"series {k + 1}" : s.Name; int xc;
                if (!shared) { sh.Set(0, col, $"{xl} ({nm})"); sh.Blocks.Add((col, 1, s.X.Take(n).ToArray())); xc = col++; } else xc = 0;
                sh.Set(0, col, s.Y2 != null ? $"{nm} lower" : nm); sh.Blocks.Add((col, 1, s.Y.Take(n).ToArray())); int yc = col++;
                ch.Series.Add(new XlSeries { Name = s.Y2 != null ? nm + " lower" : nm, XCol = xc, YCol = yc, Row0 = 1, Row1 = n, Rgb = Rgb(s.Color.IsEmpty ? Theme.S(k) : s.Color), Dashed = s.Dashed, Markers = s.Style == SeriesStyle.Points });
                if (s.Y2 != null) { sh.Set(0, col, $"{nm} upper"); sh.Blocks.Add((col, 1, s.Y2.Take(n).ToArray())); ch.Series.Add(new XlSeries { Name = nm + " upper", XCol = xc, YCol = col, Row0 = 1, Row1 = n, Rgb = Rgb(s.Color), Dashed = true }); col++; }
                if (s.ColorValues != null && s.ColorValues.Length >= n) { sh.Set(0, col, Clean(p.ColorLabel) == "" ? $"{nm} colour value" : p.ColorLabel); sh.Blocks.Add((col, 1, s.ColorValues.Take(n).ToArray())); col++; }
                k++;
            }
            ch.AnchorCol = col + 1; ch.WidthCols = 12; ch.HeightRows = 24;
            if (ser.Sum(s => s.X.Length) <= 400000) sh.Charts.Add(ch);
            for (int c = 0; c < col; c++) sh.ColWidths[c] = Math.Min(28, Math.Max(12, (sh.Str(0, c).Length + 2)));
            return sh;
        }

        public static Sheet GridSheet(DataGridView g, string name = null)
        {
            var cols = g.Columns.Cast<DataGridViewColumn>().Where(c => c.Visible).OrderBy(c => c.DisplayIndex).ToList(); if (cols.Count == 0 || g.Rows.Count == 0) return null;
            var sh = new Sheet(name ?? "Table") { NavyHeader = true, FreezeRows = 1 };
            for (int c = 0; c < cols.Count; c++) sh.Set(0, c, cols[c].HeaderText == "" ? cols[c].Name : cols[c].HeaderText);
            int r = 1;
            foreach (DataGridViewRow row in g.Rows)
            {
                if (row.IsNewRow || !row.Visible) continue;
                for (int c = 0; c < cols.Count; c++)
                {
                    var cell = row.Cells[cols[c].Index]; object v = cell.Value;
                    if (v is bool b) { sh.Set(r, c, b ? "yes" : "no"); continue; }
                    if (v is double || v is float || v is int || v is decimal || v is long) { sh.Set(r, c, Convert.ToDouble(v, CultureInfo.InvariantCulture)); continue; }
                    string t = Convert.ToString(cell.FormattedValue ?? v, CultureInfo.InvariantCulture) ?? "";
                    if (PdfText.TryNumber(t, out var d)) sh.Set(r, c, d); else if (t != "") sh.Set(r, c, t);
                }
                r++;
            }
            for (int c = 0; c < cols.Count; c++) { int w = sh.Str(0, c).Length; for (int i = 1; i < Math.Min(r, 300); i++) w = Math.Max(w, sh.Str(i, c).Length); sh.ColWidths[c] = Math.Min(60, Math.Max(8, w + 2)); }
            return sh;
        }

        public static Sheet HeatSheet(HeatMap h, string name = null)
        {
            if (h.Z == null || h.Xs == null || h.Ys == null) return null;
            var sh = new Sheet(name ?? (Clean(h.Title) == "" ? "Map" : h.Title)) { NavyHeader = true, FreezeRows = 1, FreezeCols = 1 };
            sh.Set(0, 0, $"{h.YLabel} \\ {h.XLabel}"); for (int i = 0; i < h.Xs.Length; i++) sh.Set(0, i + 1, h.Xs[i]);
            for (int j = 0; j < h.Ys.Length; j++) { sh.Set(j + 1, 0, h.Ys[j]); for (int i = 0; i < h.Xs.Length; i++) sh.Set(j + 1, i + 1, h.Z[j, i]); }
            sh.Set(h.Ys.Length + 2, 0, "Values: " + h.ZLabel); return sh;
        }

        public static Sheet BarSheet(HBarChart b, string name = null)
        {
            if (b.Categories.Count == 0 || b.Series.Count == 0) return null;
            var sh = new Sheet(name ?? (Clean(b.Title) == "" ? "Chart" : b.Title)) { NavyHeader = true, FreezeRows = 1 };
            sh.Set(0, 0, "Item"); for (int k = 0; k < b.Series.Count; k++) sh.Set(0, k + 1, b.Series[k].name + (b.Unit == "" ? "" : $" [{b.Unit}]"));
            for (int i = 0; i < b.Categories.Count; i++) { sh.Set(i + 1, 0, b.Categories[i]); for (int k = 0; k < b.Series.Count; k++) sh.Set(i + 1, k + 1, b.Series[k].values[i]); }
            var ch = new XlChart { Bar = true, Title = Clean(b.Title), YTitle = b.Unit, AnchorCol = b.Series.Count + 2, WidthCols = 12, HeightRows = Math.Max(16, Math.Min(60, b.Categories.Count + 6)) };
            for (int k = 0; k < b.Series.Count; k++) ch.Series.Add(new XlSeries { Name = b.Series[k].name, XCol = 0, YCol = k + 1, Row0 = 1, Row1 = b.Categories.Count, Rgb = Rgb(b.Series[k].color) });
            sh.Charts.Add(ch); sh.ColWidths[0] = Math.Min(60, Math.Max(12, b.Categories.Max(c => c.Length) + 2)); return sh;
        }

        public static Sheet ParallelSheet(ParallelCoords p, string name = null)
        {
            if (p.Rows.Count == 0) return null; var sh = new Sheet(name ?? "Parallel coordinates") { NavyHeader = true, FreezeRows = 1 };
            for (int a = 0; a < p.Axes.Count; a++) sh.Set(0, a, p.Axes[a]);
            for (int r = 0; r < p.Rows.Count; r++) for (int a = 0; a < p.Axes.Count; a++) sh.Set(r + 1, a, p.Rows[r][a]);
            return sh;
        }

        public static Sheet CardsSheet(IEnumerable<Card> cards, string name = "Summary")
        {
            var l = cards.ToList(); if (l.Count == 0) return null; var sh = new Sheet(name) { NavyHeader = true }; sh.SetRow(0, "Group", "Item", "Value"); int r = 1;
            foreach (var c in l)
            {
                if (c.Value != "") sh.SetRow(r++, c.Heading, c.Caption == "" ? c.Heading : c.Caption, c.Value);
                foreach (var (k, v) in c.Lines) { object val = PdfText.TryNumber(v, out var d) ? (object)d : v; sh.SetRow(r++, c.Heading, k, val); }
            }
            sh.ColWidths[0] = 22; sh.ColWidths[1] = 30; sh.ColWidths[2] = 34; return sh;
        }

        // ------------------------------------------------------------------ images
        /// <summary>Whole table (all rows, not just the visible ones) drawn as an image.</summary>
        public static Bitmap GridImage(DataGridView g, int maxRows = 600)
        {
            var cols = g.Columns.Cast<DataGridViewColumn>().Where(c => c.Visible).OrderBy(c => c.DisplayIndex).ToList();
            var rows = g.Rows.Cast<DataGridViewRow>().Where(r => !r.IsNewRow && r.Visible).Take(maxRows).ToList();
            var P = Theme.P; var hf = Theme.Bold; var cf = Theme.UiFont; int pad = 8, rh = Theme.Px(24);
            string Txt(DataGridViewRow r, DataGridViewColumn c) { var v = r.Cells[c.Index].Value; if (v is bool b) return b ? "Yes" : ""; return Convert.ToString(r.Cells[c.Index].FormattedValue ?? v, CultureInfo.InvariantCulture) ?? ""; }
            var widths = cols.Select(c => Math.Min(Theme.Px(360), Math.Max(TextRenderer.MeasureText(c.HeaderText, hf).Width, rows.Select(r => TextRenderer.MeasureText(Txt(r, c), cf).Width).DefaultIfEmpty(0).Max()) + 2 * pad)).ToArray();
            int W = Math.Max(100, widths.Sum() + 1), H = rh * (rows.Count + 1) + 1;
            var bmp = new Bitmap(W, H);
            using (var gr = Graphics.FromImage(bmp))
            {
                gr.Clear(P.Surface);
                using (var hb = new SolidBrush(P.HeaderBg)) gr.FillRectangle(hb, 0, 0, W, rh);
                int x = 0; for (int c = 0; c < cols.Count; c++) { TextRenderer.DrawText(gr, cols[c].HeaderText, hf, new Rectangle(x + pad, 0, widths[c] - 2 * pad, rh), Color.White, TextFormatFlags.VerticalCenter | TextFormatFlags.EndEllipsis | TextFormatFlags.NoPrefix); x += widths[c]; }
                for (int r = 0; r < rows.Count; r++)
                {
                    int y = rh * (r + 1); var rs = rows[r].DefaultCellStyle;
                    var bg = !rs.BackColor.IsEmpty ? rs.BackColor : r % 2 == 1 ? P.AltRow : P.Surface;
                    using (var bb = new SolidBrush(bg)) gr.FillRectangle(bb, 0, y, W, rh);
                    x = 0;
                    for (int c = 0; c < cols.Count; c++)
                    {
                        var cell = rows[r].Cells[cols[c].Index]; var fc = cell.HasStyle && !cell.Style.ForeColor.IsEmpty ? cell.Style.ForeColor : !rs.ForeColor.IsEmpty ? rs.ForeColor : P.Text;
                        var t = Txt(rows[r], cols[c]); bool num = PdfText.TryNumber(t, out _);
                        TextRenderer.DrawText(gr, t, rs.Font ?? cf, new Rectangle(x + pad, y, widths[c] - 2 * pad, rh), fc, TextFormatFlags.VerticalCenter | TextFormatFlags.EndEllipsis | TextFormatFlags.NoPrefix | (num ? TextFormatFlags.Right : TextFormatFlags.Left));
                        x += widths[c];
                    }
                    using (var lp = new Pen(P.GridLine)) gr.DrawLine(lp, 0, y + rh - 1, W, y + rh - 1);
                }
                using (var bp = new Pen(P.Border)) gr.DrawRectangle(bp, 0, 0, W - 1, H - 1);
            }
            return bmp;
        }
        public static Bitmap ControlImage(Control c, int scale = 1)
        {
            int w = Math.Max(10, c.Width), h = Math.Max(10, c.Height); var b = new Bitmap(w, h); c.DrawToBitmap(b, new Rectangle(0, 0, w, h)); return b;
        }

        // ------------------------------------------------------------------ menus
        public static ContextMenuStrip Menu(params (string label, Action act)[] items)
        {
            var m = new ContextMenuStrip { Font = Theme.UiFont, ShowImageMargin = false, Renderer = new ToolStripProfessionalRenderer(new Theme.StripColors()) };
            foreach (var (label, act) in items) { if (label == "-") { m.Items.Add(new ToolStripSeparator()); continue; } var a = act; m.Items.Add(label, null, (s, e) => a()); }
            m.Opening += (s, e) => { m.BackColor = Theme.Surface; foreach (ToolStripItem i in m.Items) i.ForeColor = Theme.Text; };
            return m;
        }
        public static void AttachGrid(DataGridView g)
        {
            g.ContextMenuStrip = Menu(
                ("Copy table", () => { var sh = GridSheet(g); if (sh == null) return; var sb = new StringBuilder(); foreach (var r in sh.ToRows()) sb.AppendLine(string.Join("\t", r)); Clipboard.SetText(sb.ToString()); Status("Table copied (paste into Excel or PowerPoint)."); }),
                ("Copy table as image", () => CopyImage(() => GridImage(g))),
                ("-", null),
                ("Save table to Excel...", () => SaveExcel(g.FindForm(), NameOf(g), () => new List<Sheet> { GridSheet(g, NameOf(g)) }.Where(x => x != null).ToList())),
                ("Save table as image (PNG)...", () => SavePng(g.FindForm(), NameOf(g), () => GridImage(g))));
        }
        /// <summary>Standard menu for a chart-like control: copy / save image, save data (and chart) to Excel.</summary>
        public static ContextMenuStrip ChartMenu(Control c, Func<Sheet> sheet, params (string, Action)[] extra)
        {
            var items = new List<(string, Action)>(extra);
            if (items.Count > 0) items.Add(("-", null));
            items.Add(("Copy image", () => CopyImage(() => ControlImage(c))));
            items.Add(("Save image (PNG)...", () => SavePng(c.FindForm(), NameOf(c), () => ControlImage(c))));
            items.Add(("Save data to Excel...", () => SaveExcel(c.FindForm(), NameOf(c), () => new List<Sheet> { sheet() }.Where(x => x != null).ToList())));
            return Menu(items.ToArray());
        }

        /// <summary>A readable name for a control: its own title, else the tab it sits on, else the page.</summary>
        public static string NameOf(Control c)
        {
            if (!string.IsNullOrWhiteSpace(c.AccessibleName)) return c.AccessibleName;
            string own = c is PlotControl p ? p.Title : c is HeatMap h ? h.Title : c is HBarChart b ? b.Title : c is Card cd ? cd.Heading : c is Plot3D p3 ? p3.Title : "";
            if (!string.IsNullOrWhiteSpace(own)) return own.Length > 60 ? own.Substring(0, 60) : own;
            for (var k = c; k != null; k = k.Parent)
            {
                if (k.Parent?.Parent is SegTabs st) { var t = st.TitleOf(k); if (t != null) return t; }
                if (k is IPage ip) return ip.Title;
            }
            return "export";
        }

        // ------------------------------------------------------------------ whole page
        /// <summary>Every table, plot, chart, card group and results text on a page (including inactive tabs) as sheets.</summary>
        public static List<Sheet> PageSheets(Control page, string pageTitle)
        {
            var sheets = new List<Sheet>(); var cards = new List<Card>(); var notes = new List<(string, string)>();
            void Walk(Control c)
            {
                try
                {
                    switch (c)
                    {
                        case DataGridView g: { var s = GridSheet(g, NameOf(g)); if (s != null) sheets.Add(s); return; }
                        case PlotControl p: { var s = PlotSheet(p, NameOf(p)); if (s != null) sheets.Add(s); return; }
                        case HeatMap h: { var s = HeatSheet(h, NameOf(h)); if (s != null) sheets.Add(s); return; }
                        case HBarChart b: { var s = BarSheet(b, NameOf(b)); if (s != null) sheets.Add(s); return; }
                        case ParallelCoords pc: { var s = ParallelSheet(pc, NameOf(pc)); if (s != null) sheets.Add(s); return; }
                        case Plot3D p3: { var s = p3.DataSheet(); if (s != null) sheets.Add(s); return; }
                        case Card cd: cards.Add(cd); return;
                        case TextBox tb when tb.Multiline && tb.ReadOnly && tb.Text.Trim() != "": notes.Add((NameOf(tb), tb.Text)); return;
                    }
                }
                catch { }
                // visual order (docked stacks are stored bottom-up); stable for hidden tab pages
                foreach (Control k in c.Controls.Cast<Control>().OrderBy(k => k.Visible ? k.Top : 0).ThenBy(k => k.Visible ? k.Left : 0).ToList()) Walk(k);
            }
            Walk(page);
            var cs = CardsSheet(cards); if (cs != null) sheets.Insert(0, cs);
            if (notes.Count > 0)
            {
                var ns = new Sheet("Notes") { NavyHeader = true }; ns.SetRow(0, "Section", "Text"); int r = 1;
                foreach (var (sec, txt) in notes) foreach (var line in txt.Replace("\r", "").Split('\n')) if (line.Trim() != "") ns.SetRow(r++, sec, line);
                ns.ColWidths[0] = 24; ns.ColWidths[1] = 120; sheets.Add(ns);
            }
            if (sheets.Count > 0) { var info = new Sheet("About") { HeaderRow = -1 }; info.SetRow(0, "EastDynamics export"); info.SetRow(1, "Page", pageTitle); info.SetRow(2, "Exported", DateTime.Now.ToString("yyyy-MM-dd HH:mm")); info.SetRow(3, "Version", AppInfo.Version); info.ColWidths[0] = 26; info.ColWidths[1] = 50; sheets.Add(info); }
            return sheets;
        }
    }
}
