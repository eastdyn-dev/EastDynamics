// EastDynamics - UI theme and small layout helpers: the engineering look of the multibody packages (Adams Car, CarSim,
// OptimumK). Light grey window chrome, Tahoma 8.25 pt, native buttons and borders, icon tool bars, white data areas with
// grey headers, editable data fields in pale yellow (CarSim's convention), a dark gradient behind the 3-D views with an
// axis triad, and white engineering plots with a black frame and dotted grid.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Linq;
using System.Windows.Forms;

namespace EastLap.UI
{
    /// <summary>The colour roles of the engineering look.</summary>
    public sealed class Palette
    {
        public Color Bg, Panel, Surface, Input, Edit, GridLine, Border, Text, Muted, Heading, Accent, HeaderBg, HeaderText, Selection, SelBorder, AltRow, Highlight, Highlight2, Hover,
            MenuBg, Good, Bad, Warn, Plot3dGrid, Point3d, Secondary, Link, Primary, ToolTop, ToolBottom, PlotBg,
            TabFace, TabLine, Caption, CaptionLine, CaptionText, Glyph;
        public Color[] Series;
        static Color C(int r, int g, int b) => Color.FromArgb(r, g, b);
        static Color H(int rgb) => Color.FromArgb((rgb >> 16) & 255, (rgb >> 8) & 255, rgb & 255);

        /// <summary>System greys, black text, blue selection, yellow editable fields, classic plot colours.</summary>
        public static readonly Palette Engineering = new Palette
        {
            Bg = H(0xF0F0F0), Panel = H(0xE9E9E9), Surface = Color.White, Input = H(0xFFFFFE), Edit = H(0xFFFBCF), GridLine = H(0xD6D6D6), Border = H(0xA0A0A0), Text = H(0x000000), Muted = H(0x6D6D6D),
            Heading = H(0x000001), Accent = H(0x0A54A8), HeaderBg = H(0xEDEDED), HeaderText = H(0x101010), Selection = H(0xCCE4F7), SelBorder = H(0x7EB4EA), AltRow = H(0xF7F9FB), Highlight = H(0xDDEBF7), Highlight2 = H(0xEEF5FB),
            Hover = H(0xE5F1FB), MenuBg = H(0xF5F6F7), Good = C(0, 128, 0), Bad = C(192, 0, 0), Warn = C(176, 96, 0),
            Plot3dGrid = H(0xDCDCDC), Point3d = H(0x202020), Secondary = H(0x404040), Link = H(0x0033CC), Primary = H(0x1E64C8), ToolTop = H(0xFAFAFA), ToolBottom = H(0xE6E6E6), PlotBg = H(0xFFFFFD),
            // the flat chrome: unselected tabs, caption bars (panel titles), drawn glyphs (fold boxes, close crosses, ticks)
            TabFace = H(0xE6E6E6), TabLine = H(0xACACAC), Caption = H(0xE3E8EE), CaptionLine = H(0xA9B3BF), CaptionText = H(0x141E2E), Glyph = H(0x2A2A2A),
            Series = new[] { H(0xD00000), H(0x0038D0), H(0x008A00), H(0xC000C0), H(0x009AAA), H(0xE07000), H(0x6A2FA0), H(0x7A5A00), H(0x303030), H(0x8A8A8A) }
        };
    }

    public static class Theme
    {
        public static readonly Palette P = Palette.Engineering;

        // brand colours (the logo and the About box)
        public static readonly Color BrandBlack = Color.FromArgb(0x0A, 0x0A, 0x0A), BrandCharcoal = Color.FromArgb(0x28, 0x29, 0x32), BrandGreen = Color.FromArgb(0x2E, 0x8C, 0x6A), BrandDeepGreen = Color.FromArgb(0x1A, 0x5D, 0x4D), BrandBone = Color.FromArgb(0xE0, 0xE0, 0xD4);
        /// <summary>Primary action and selection marker colour (engineering blue).</summary>
        public static Color Primary => P.Primary;
        public static readonly Color PrimaryHover = Color.FromArgb(0x2B, 0x78, 0xE4), OnPrimary = Color.White;
        /// <summary>Emphasis colour for data drawn against the accent (highlighted points, reference lines, modified marks): orange.</summary>
        public static readonly Color Contrast = Color.FromArgb(0xE0, 0x70, 0x00);
        public static Color Secondary => P.Secondary;
        // roles
        public static Color Heading => P.Heading; public static Color Accent => P.Accent;
        public static Color Bg => P.Bg; public static Color Panel => P.Panel; public static Color Surface => P.Surface; public static Color Input => P.Input;
        /// <summary>Background of an editable data field (yellow, as CarSim's data screens).</summary>
        public static Color EditBg => P.Edit;
        public static Color GridLine => P.GridLine; public static Color Border => P.Border; public static Color Text => P.Text; public static Color Muted => P.Muted;
        public static Color HeaderBg => P.HeaderBg; public static Color HeaderText => P.HeaderText; public static Color Selection => P.Selection; public static Color SelBorder => P.SelBorder; public static Color AltRow => P.AltRow; public static Color Highlight => P.Highlight; public static Color Highlight2 => P.Highlight2;
        public static Color Hover => P.Hover; public static Color MenuBg => P.MenuBg;
        public static Color Good => P.Good; public static Color Bad => P.Bad; public static Color Warn => P.Warn;
        public static Color Link => P.Link;
        public static Color TabFace => P.TabFace; public static Color TabLine => P.TabLine; public static Color Caption => P.Caption; public static Color CaptionLine => P.CaptionLine; public static Color CaptionText => P.CaptionText; public static Color Glyph => P.Glyph;
        /// <summary>A panel's caption bar (flat fill, hairline frame), as every panel title draws it.</summary>
        public static void PaintCaption(Graphics g, Rectangle r, bool frame = true)
        {
            using (var b = new SolidBrush(P.Caption)) g.FillRectangle(b, r);
            using (var p = new Pen(P.CaptionLine)) { if (frame) g.DrawRectangle(p, r.X, r.Y, r.Width - 1, r.Height - 1); else g.DrawLine(p, r.X, r.Bottom - 1, r.Right, r.Bottom - 1); }
        }
        /// <summary>Background of the trees and lists at the side.</summary>
        public static Color TreeBg => P.Surface;
        /// <summary>Background of charts and plots (paper white).</summary>
        public static Color ChartBg => P.PlotBg;
        /// <summary>Read-out boxes (plot cursors, hover values): tooltip yellow.</summary>
        public static readonly Color TipBg = Color.FromArgb(255, 255, 225);

        // ------------------------------------------------------------------ fonts
        static string Pick(params string[] names)
        {
            foreach (var n in names) { try { using (var f = new Font(n, 9f)) if (string.Equals(f.Name, n, StringComparison.OrdinalIgnoreCase)) return n; } catch { } }
            return names[names.Length - 1];
        }
        static readonly string UiFace = Pick("Tahoma", "Segoe UI", "Microsoft Sans Serif");
        static readonly string MonoFace = Pick("Consolas", "Lucida Console", "DejaVu Sans Mono", "Courier New");
        /// <summary>The mono face at another size (code and script editors). Cached, never dispose.</summary>
        public static Font MonoAt(float size) { lock (faces) { var k = (-size, FontStyle.Regular); if (!faces.TryGetValue(k, out var f)) faces[k] = f = new Font(MonoFace, size); return f; } }
        /// <summary>Plot lettering: Arial (as Adams PostProcessor and MATLAB figures).</summary>
        public static readonly string PlotFace = Pick("Arial", "Liberation Sans", "Tahoma");
        public static readonly Font UiFont = new Font(UiFace, 8.25f), Bold = new Font(UiFace, 8.25f, FontStyle.Bold), Small = new Font(UiFace, 8f), Title = new Font(UiFace, 9f, FontStyle.Bold),
            Mono = new Font(MonoFace, 8.25f), PlotFont = new Font(PlotFace, 8f), PlotTitle = new Font(PlotFace, 8.75f, FontStyle.Bold);
        /// <summary>A font of the UI face at another size (headings, big numbers).</summary>
        public static Font Face(float size, FontStyle st = FontStyle.Regular)
        {
            // cached: callers keep these fonts for the life of the app (never dispose one)
            lock (faces) { var k = (size, st); if (!faces.TryGetValue(k, out var f)) faces[k] = f = new Font(UiFace, size, st); return f; }
        }
        static readonly Dictionary<(float, FontStyle), Font> faces = new Dictionary<(float, FontStyle), Font>();

        /// <summary>Categorical series colours (red, blue, green, magenta, teal, orange ...).</summary>
        public static Color[] Series => P.Series;
        public static Color S(int i) => Series[((i % Series.Length) + Series.Length) % Series.Length];
        /// <summary>Display scale factor (system DPI / 96) applied to pixel sizes so layouts hold at 125-200 % scaling.</summary>
        public static readonly float K = DpiScale();
        static float DpiScale() { try { using (var b = new Bitmap(1, 1)) using (var g = Graphics.FromImage(b)) return Math.Max(1f, g.DpiX / 96f); } catch { return 1f; } }
        public static int Px(int v) => (int)Math.Round(v * K);

        /// <summary>Perceptually ordered sequential colour map (deep purple -> orange -> yellow).</summary>
        public static Color Map(double t)
        {
            if (double.IsNaN(t)) return Color.LightGray; t = Math.Max(0, Math.Min(1, t));
            Color[] stops = { Color.FromArgb(13, 8, 135), Color.FromArgb(84, 2, 163), Color.FromArgb(139, 10, 165), Color.FromArgb(185, 50, 137), Color.FromArgb(219, 92, 104), Color.FromArgb(244, 136, 73), Color.FromArgb(254, 188, 43), Color.FromArgb(240, 249, 33) };
            double f = t * (stops.Length - 1); int i = Math.Min(stops.Length - 2, (int)f); double u = f - i;
            return Color.FromArgb((int)(stops[i].R + (stops[i + 1].R - stops[i].R) * u), (int)(stops[i].G + (stops[i + 1].G - stops[i].G) * u), (int)(stops[i].B + (stops[i + 1].B - stops[i].B) * u));
        }
        /// <summary>Diverging map for signed values (blue - neutral - orange).</summary>
        public static Color Diverging(double t)
        {
            if (double.IsNaN(t)) return Color.LightGray; t = Math.Max(-1, Math.Min(1, t));
            Color a = Color.FromArgb(33, 102, 172), m = Color.FromArgb(247, 247, 247), b = Color.FromArgb(214, 96, 23);
            Color c0 = m, c1 = t < 0 ? a : b; double u = Math.Abs(t);
            return Color.FromArgb((int)(c0.R + (c1.R - c0.R) * u), (int)(c0.G + (c1.G - c0.G) * u), (int)(c0.B + (c1.B - c0.B) * u));
        }

        // ------------------------------------------------------------------ the 3-D viewport background (Settings > 3-D view background)
        /// <summary>0: dark gradient (the multibody packages' default), 1: light gradient, 2: plain white.</summary>
        public static int ViewMode = InitViewMode();
        static int InitViewMode() { var s = ReadSetting("viewbg", "dark"); return s == "light" ? 1 : s == "plain" ? 2 : 0; }
        public static void SetViewMode(int m) { ViewMode = Math.Max(0, Math.Min(2, m)); WriteSetting("viewbg", ViewMode == 0 ? "dark" : ViewMode == 1 ? "light" : "plain"); }
        public static readonly string[] ViewModes = { "Gradient, dark", "Gradient, light", "Plain" };
        /// <summary>The 3-D views draw light lines on a dark background.</summary>
        public static bool ViewDark => ViewMode == 0;
        public static Color ViewTop => ViewMode == 0 ? Color.FromArgb(10, 18, 36) : ViewMode == 1 ? Color.FromArgb(166, 184, 208) : Color.FromArgb(250, 250, 250);
        public static Color ViewBottom => ViewMode == 0 ? Color.FromArgb(74, 94, 128) : ViewMode == 1 ? Color.FromArgb(250, 251, 253) : ViewTop;
        /// <summary>A representative background colour of the 3-D views (fog, plain fills).</summary>
        public static Color ViewMid => Color.FromArgb((ViewTop.R + 2 * ViewBottom.R) / 3, (ViewTop.G + 2 * ViewBottom.G) / 3, (ViewTop.B + 2 * ViewBottom.B) / 3);
        public static Color ViewText => ViewDark ? Color.FromArgb(240, 242, 246) : Color.FromArgb(16, 18, 24);
        public static Color ViewMuted => ViewDark ? Color.FromArgb(170, 182, 200) : Color.FromArgb(90, 96, 108);
        /// <summary>Paints the 3-D viewport background.</summary>
        public static void PaintView(Graphics g, Rectangle r)
        {
            if (r.Width < 2 || r.Height < 2 || ViewTop.ToArgb() == ViewBottom.ToArgb()) { g.Clear(ViewTop); return; }
            using (var b = new LinearGradientBrush(new Rectangle(r.X, r.Y - 1, r.Width, r.Height + 2), ViewTop, ViewBottom, LinearGradientMode.Vertical)) g.FillRectangle(b, r);
        }
        /// <summary>The global axis triad in a 3-D view's corner (x red, y green, z blue, as every CAE package draws it). dir maps a
        /// world direction to screen pixels (x right, y down) for a unit length.</summary>
        public static void Triad(Graphics g, PointF o, Func<double, double, double, PointF> dir, float len = 0)
        {
            if (len <= 0) len = Px(28);
            var sm = g.SmoothingMode; g.SmoothingMode = SmoothingMode.AntiAlias;
            var axes = new[] { (x: 1.0, y: 0.0, z: 0.0, c: Color.FromArgb(230, 50, 40), n: "X"), (x: 0.0, y: 1.0, z: 0.0, c: Color.FromArgb(40, 180, 60), n: "Y"), (x: 0.0, y: 0.0, z: 1.0, c: Color.FromArgb(50, 110, 240), n: "Z") };
            using (var f = new Font(PlotFace, 7.5f, FontStyle.Bold))
                foreach (var a in axes)
                {
                    var d = dir(a.x, a.y, a.z); var e = new PointF(o.X + d.X * len, o.Y + d.Y * len);
                    using (var p = new Pen(a.c, 2f) { EndCap = LineCap.Round, StartCap = LineCap.Round }) g.DrawLine(p, o, e);
                    using (var b = new SolidBrush(a.c)) g.DrawString(a.n, f, b, e.X + (d.X >= 0 ? 1 : -9), e.Y + (d.Y >= 0 ? -1 : -11));
                }
            using (var b = new SolidBrush(ViewDark ? Color.FromArgb(220, 220, 220) : Color.FromArgb(60, 60, 60))) g.FillEllipse(b, o.X - 2.5f, o.Y - 2.5f, 5, 5);
            g.SmoothingMode = sm;
        }

        /// <summary>A small drawn double chevron (the "more tabs" button), centred in r.</summary>
        public static void Chevron(Graphics g, Rectangle r, Color c)
        {
            var sm = g.SmoothingMode; g.SmoothingMode = SmoothingMode.AntiAlias; int a = Px(3), cx = r.X + r.Width / 2, cy = r.Y + r.Height / 2;
            using (var p = new Pen(c, Math.Max(1f, K * 1.2f)))
                foreach (int dx in new[] { -Px(3), Px(1) }) { g.DrawLine(p, cx + dx - a / 2, cy - a, cx + dx + a / 2, cy); g.DrawLine(p, cx + dx + a / 2, cy, cx + dx - a / 2, cy + a); }
            g.SmoothingMode = sm;
        }

        /// <summary>A label in a 3-D view or map: text on a translucent plate of the view's background, so it stays readable
        /// where it crosses the geometry.</summary>
        public static void ViewLabel(Graphics g, string text, Font f, Color c, float x, float y)
        {
            var sz = g.MeasureString(text, f);
            using (var plate = new SolidBrush(Color.FromArgb(170, ViewMid))) g.FillRectangle(plate, x - 1, y, sz.Width, sz.Height - 1);
            using (var b = new SolidBrush(c)) g.DrawString(text, f, b, x, y);
        }

        // ------------------------------------------------------------------ settings (key=value lines in %APPDATA%\EastDynamics\settings.ini)
        static string SettingsPath => System.IO.Path.Combine(IO.AppInfo.DataDir(Environment.SpecialFolder.ApplicationData), "settings.ini");
        static Dictionary<string, string> ReadAll()
        {
            var d = new Dictionary<string, string>();
            try { if (System.IO.File.Exists(SettingsPath)) foreach (var l in System.IO.File.ReadAllLines(SettingsPath)) { int i = l.IndexOf('='); if (i > 0) d[l.Substring(0, i).Trim()] = l.Substring(i + 1).Trim(); } } catch { }
            return d;
        }
        public static string ReadSetting(string key, string def) => ReadAll().TryGetValue(key, out var v) ? v : def;
        public static void WriteSetting(string key, string value)
        {
            try { var d = ReadAll(); d[key] = value; System.IO.Directory.CreateDirectory(System.IO.Path.GetDirectoryName(SettingsPath)); System.IO.File.WriteAllLines(SettingsPath, d.Select(kv => kv.Key + "=" + kv.Value)); } catch { }
        }

        // ------------------------------------------------------------------ styling standard controls
        /// <summary>Styles the standard controls under root (native buttons and borders, grid headers, yellow editable cells, tool bar renderers).
        /// Custom-painted controls read the palette while painting.</summary>
        public static void Apply(Control root)
        {
            void Walk(Control c) { try { Style(c); } catch { } foreach (Control k in c.Controls) Walk(k); }
            Walk(root);
        }
        static void Style(Control c)
        {
            switch (c)
            {
                case DataGridView g:
                    g.BackgroundColor = P.Surface; g.GridColor = P.GridLine;
                    g.DefaultCellStyle.BackColor = P.Surface; g.DefaultCellStyle.ForeColor = P.Text; g.DefaultCellStyle.SelectionBackColor = P.Selection; g.DefaultCellStyle.SelectionForeColor = P.Text;
                    g.AlternatingRowsDefaultCellStyle.BackColor = P.AltRow; g.AlternatingRowsDefaultCellStyle.ForeColor = P.Text;
                    g.ColumnHeadersDefaultCellStyle.BackColor = P.HeaderBg; g.ColumnHeadersDefaultCellStyle.ForeColor = P.HeaderText; g.ColumnHeadersDefaultCellStyle.SelectionBackColor = P.HeaderBg; g.ColumnHeadersDefaultCellStyle.Font = UiFont;
                    g.RowHeadersDefaultCellStyle.BackColor = P.HeaderBg; g.RowHeadersDefaultCellStyle.ForeColor = P.Text; g.ColumnHeadersBorderStyle = DataGridViewHeaderBorderStyle.Single; EditCells(g);
                    foreach (DataGridViewColumn col in g.Columns) if (col is DataGridViewComboBoxColumn cc) cc.FlatStyle = FlatStyle.Standard;
                    NativeTheme(g); break;
                case PropertyGrid pg: StylePropertyGrid(pg); break;
                case TextBoxBase tb:
                    tb.BackColor = tb.ReadOnly ? (tb.Multiline ? P.Surface : P.Bg) : P.Input; tb.ForeColor = P.Text;
                    if (tb.BorderStyle == BorderStyle.FixedSingle) tb.BorderStyle = BorderStyle.Fixed3D; NativeTheme(tb); break;
                case ComboBox cb: cb.BackColor = P.Input; cb.ForeColor = P.Text; cb.FlatStyle = FlatStyle.Standard; NativeTheme(cb); break;
                case ListBox lb: lb.BackColor = P.Surface; lb.ForeColor = P.Text; lb.BorderStyle = BorderStyle.Fixed3D; NativeTheme(lb); break;
                case NumericUpDown nu: nu.BackColor = nu.Enabled ? P.Edit : P.Bg; nu.ForeColor = P.Text; nu.BorderStyle = BorderStyle.Fixed3D; DisabledLook(nu); break;
                case Button b: NativeButton(b); break;
                case GroupBox gb: gb.ForeColor = P.Accent; gb.FlatStyle = FlatStyle.Standard; break;
                case LinkLabel ll: ll.LinkColor = P.Link; ll.ActiveLinkColor = P.Accent; ll.VisitedLinkColor = P.Link; break;
                case ButtonBase bb: if (bb.FlatStyle == FlatStyle.Flat) bb.FlatStyle = FlatStyle.Standard; break;
                case MenuStrip ms: StyleStrip(ms); break;
                case StatusStrip ss: ss.BackColor = P.Panel; ss.ForeColor = P.Text; ss.Renderer = Renderer(); break;
                case ToolStrip ts: StyleStrip(ts); break;
                case SplitContainer sc: sc.BackColor = P.Bg; break;
                case ScrollBar sb: NativeTheme(sb); break;
                default: if (c is ScrollableControl sc2 && sc2.AutoScroll) NativeTheme(c); break;
            }
            if (c.ContextMenuStrip != null) StyleStrip(c.ContextMenuStrip);
        }
        static readonly HashSet<Control> disabledHooked = new HashSet<Control>();
        /// <summary>A disabled numeric field drops the yellow "editable" fill, so it does not look editable.</summary>
        static void DisabledLook(NumericUpDown n)
        {
            if (!disabledHooked.Add(n)) return;
            n.EnabledChanged += (s, e) => n.BackColor = n.Enabled ? P.Edit : P.Bg;
            n.Disposed += (s, e) => disabledHooked.Remove(n);
        }
        /// <summary>A native Windows push button.</summary>
        public static void NativeButton(Button b)
        {
            b.FlatStyle = FlatStyle.Standard; b.UseVisualStyleBackColor = true; b.BackColor = SystemColors.Control; b.ForeColor = SystemColors.ControlText;
            if (b.Font != null && b.Font.Bold && b.Tag as string == "primary") b.Font = UiFont;
        }
        static readonly HashSet<DataGridView> editHooked = new HashSet<DataGridView>();
        /// <summary>Editable cells of a grid are drawn on the edit colour (yellow), as CarSim's yellow fields.</summary>
        public static void EditCells(DataGridView g)
        {
            if (g == null || editHooked.Contains(g)) return; editHooked.Add(g);
            g.CellFormatting += (s, e) =>
            {
                if (e.RowIndex < 0 || e.ColumnIndex < 0 || g.ReadOnly) return;
                var col = g.Columns[e.ColumnIndex]; if (col.ReadOnly || col is DataGridViewCheckBoxColumn || col is DataGridViewButtonColumn) return;
                var cell = g.Rows[e.RowIndex].Cells[e.ColumnIndex]; if (cell.ReadOnly) return;
                var bc = e.CellStyle.BackColor.ToArgb(); if (bc == P.Surface.ToArgb() || bc == P.AltRow.ToArgb() || e.CellStyle.BackColor.IsEmpty) e.CellStyle.BackColor = P.Edit;
            };
            g.Disposed += (s, e) => editHooked.Remove(g);
        }
        /// <summary>The menu / tool bar renderer.</summary>
        public static ToolStripRenderer Renderer() => new ToolStripProfessionalRenderer(new StripColors()) { RoundedEdges = false };
        static void StyleStrip(ToolStrip ts)
        {
            ts.Renderer = Renderer();
            if (ts is MenuStrip) ts.BackColor = P.MenuBg; else if (ts is ToolStripDropDown) ts.BackColor = P.Surface; else ts.BackColor = P.Bg;
            ts.ForeColor = P.Text;
            void Items(ToolStripItemCollection items)
            {
                foreach (ToolStripItem i in items)
                {
                    if (!(i.Tag is string t && t == "keepcolor")) i.ForeColor = P.Text;
                    if (i is ToolStripControlHost h && h.Control != null) Style(h.Control);
                    if (i is ToolStripDropDownItem dd) { if (dd.DropDown != null) { dd.DropDown.BackColor = P.Surface; dd.DropDown.Renderer = ts.Renderer; } Items(dd.DropDownItems); }
                }
            }
            Items(ts.Items);
        }
        /// <summary>Menu and tool bar colours: a light gradient tool bar, Windows 10 hover blue, white drop-downs with a grey image margin.</summary>
        public sealed class StripColors : ProfessionalColorTable
        {
            static Color Mid(Color a, Color b) => Color.FromArgb((a.R + b.R) / 2, (a.G + b.G) / 2, (a.B + b.B) / 2);
            static readonly Color Margin = Color.FromArgb(240, 240, 240);
            public override Color MenuStripGradientBegin => P.MenuBg; public override Color MenuStripGradientEnd => P.MenuBg;
            public override Color ToolStripGradientBegin => P.ToolTop; public override Color ToolStripGradientEnd => P.ToolBottom; public override Color ToolStripGradientMiddle => Mid(P.ToolTop, P.ToolBottom);
            public override Color ToolStripContentPanelGradientBegin => P.Bg; public override Color ToolStripContentPanelGradientEnd => P.Bg;
            public override Color StatusStripGradientBegin => P.Panel; public override Color StatusStripGradientEnd => P.Panel;
            public override Color MenuItemSelected => P.Hover; public override Color MenuItemSelectedGradientBegin => P.Hover; public override Color MenuItemSelectedGradientEnd => P.Hover;
            public override Color MenuItemPressedGradientBegin => P.Surface; public override Color MenuItemPressedGradientMiddle => P.Surface; public override Color MenuItemPressedGradientEnd => P.Surface;
            public override Color MenuBorder => P.Border; public override Color MenuItemBorder => P.SelBorder;
            public override Color ToolStripDropDownBackground => Color.FromArgb(252, 252, 252);
            public override Color ImageMarginGradientBegin => Margin; public override Color ImageMarginGradientMiddle => Margin; public override Color ImageMarginGradientEnd => Margin;
            public override Color SeparatorDark => Color.FromArgb(200, 200, 200); public override Color SeparatorLight => Color.White; public override Color ToolStripBorder => Color.FromArgb(214, 214, 214);
            public override Color ButtonSelectedHighlight => P.Hover; public override Color ButtonSelectedGradientBegin => P.Hover; public override Color ButtonSelectedGradientMiddle => P.Hover; public override Color ButtonSelectedGradientEnd => P.Hover;
            public override Color ButtonSelectedBorder => P.SelBorder; public override Color ButtonPressedBorder => P.SelBorder; public override Color ButtonCheckedHighlightBorder => P.SelBorder;
            public override Color ButtonPressedGradientBegin => P.Selection; public override Color ButtonPressedGradientMiddle => P.Selection; public override Color ButtonPressedGradientEnd => P.Selection; public override Color ButtonPressedHighlight => P.Selection;
            public override Color ButtonCheckedGradientBegin => P.Selection; public override Color ButtonCheckedGradientMiddle => P.Selection; public override Color ButtonCheckedGradientEnd => P.Selection; public override Color ButtonCheckedHighlight => P.Selection;
            public override Color CheckBackground => P.Selection; public override Color CheckSelectedBackground => P.Selection; public override Color CheckPressedBackground => P.Selection;
            public override Color GripDark => Color.FromArgb(160, 160, 160); public override Color GripLight => Color.White;
            public override Color OverflowButtonGradientBegin => P.Panel; public override Color OverflowButtonGradientMiddle => P.Panel; public override Color OverflowButtonGradientEnd => P.Panel;
        }
        static void SetProp(object o, string name, object v) { try { var pi = o.GetType().GetProperty(name); if (pi != null && pi.CanWrite) pi.SetValue(o, v, null); } catch { } }
        /// <summary>The standard property editor, as in Adams and OptimumK: grey category rows, white values, help pane below.</summary>
        public static void StylePropertyGrid(PropertyGrid pg)
        {
            pg.BackColor = SystemColors.Control; pg.ForeColor = P.Text; pg.LineColor = Color.FromArgb(232, 232, 232);
            SetProp(pg, "ViewBackColor", Color.White); SetProp(pg, "ViewForeColor", P.Text); SetProp(pg, "HelpBackColor", SystemColors.Control); SetProp(pg, "HelpForeColor", P.Text);
            // CategoryForeColor stays at its default: Mono paints the category band with it
            SetProp(pg, "CategorySplitterColor", Color.FromArgb(232, 232, 232)); SetProp(pg, "CommandsBackColor", SystemColors.Control); SetProp(pg, "CommandsForeColor", P.Text);
            SetProp(pg, "SelectedItemWithFocusBackColor", SystemColors.Highlight); SetProp(pg, "SelectedItemWithFocusForeColor", SystemColors.HighlightText); SetProp(pg, "ViewBorderColor", P.Border); SetProp(pg, "HelpBorderColor", P.Border);
            SetProp(pg, "CommandsBorderColor", P.Border); SetProp(pg, "DisabledItemForeColor", P.Muted);
            foreach (Control k in pg.Controls) NativeTheme(k);
        }

        // ------------------------------------------------------------------ native (Explorer) scroll bars and lists on Windows 10 / 11; ignored elsewhere
        [System.Runtime.InteropServices.DllImport("uxtheme.dll", CharSet = System.Runtime.InteropServices.CharSet.Unicode)] static extern int SetWindowTheme(IntPtr h, string app, string id);
        static readonly bool Win = Environment.OSVersion.Platform == PlatformID.Win32NT;
        static void NativeTheme(Control c)
        {
            if (!Win) return;
            void Set() { try { SetWindowTheme(c.Handle, "Explorer", null); } catch { } }
            if (c.IsHandleCreated) Set(); else c.HandleCreated += (s, e) => Set();
        }

        // ------------------------------------------------------------------ control factories
        /// <summary>A native push button, 75 x 23 at least (the Windows dialog standard).</summary>
        public static Button Btn(string text, EventHandler click, bool primary = false, int width = 0)
        {
            var b = new Button { Text = text, AutoSize = width == 0, Height = Px(23), MinimumSize = new Size(Px(75), Px(23)), Margin = new Padding(3), Font = UiFont, Padding = new Padding(4, 0, 4, 0), Tag = primary ? "primary" : null };
            NativeButton(b); if (width > 0) b.Width = Px(Math.Max(width, 60));
            if (click != null) b.Click += click; return b;
        }
        /// <summary>Marks a button that opens a menu: a small drawn arrow after its text.</summary>
        public static Button DropButton(Button b)
        {
            b.Image = Icons.Get("dropdown"); b.TextImageRelation = TextImageRelation.TextBeforeImage; b.ImageAlign = ContentAlignment.MiddleRight; return b;
        }
        public static Label Lbl(string text, Font f = null, Color? c = null) => new Label { Text = text, AutoSize = true, UseMnemonic = false, Font = f ?? UiFont, ForeColor = c ?? Text, Margin = new Padding(3, 6, 3, 3) };
        public static Label Header(string text) => new Label { Text = text, AutoSize = true, UseMnemonic = false, Font = Title, ForeColor = Accent, Margin = new Padding(3, 6, 3, 3) };
        public static FlowLayoutPanel Row(params Control[] cs)
        {
            var f = new FlowLayoutPanel { AutoSize = true, AutoSizeMode = AutoSizeMode.GrowAndShrink, WrapContents = true, Dock = DockStyle.Top, Padding = new Padding(2), Margin = new Padding(0) };
            f.Controls.AddRange(cs); return f;
        }
        /// <summary>A numeric field: yellow (editable data), right-aligned on Windows (Mono's spin box clips right-aligned text).</summary>
        public static NumericUpDown Num(double value, double min, double max, int decimals = 2, double inc = 1, int width = 80)
        {
            var n = new NumericUpDown { Minimum = (decimal)min, Maximum = (decimal)max, DecimalPlaces = decimals, Increment = (decimal)inc, Width = Px(width), Margin = new Padding(3, 3, 3, 3), BackColor = EditBg, ForeColor = Text, BorderStyle = BorderStyle.Fixed3D, TextAlign = Win ? HorizontalAlignment.Right : HorizontalAlignment.Left };
            n.Value = (decimal)Math.Max(min, Math.Min(max, value)); DisabledLook(n); return n;
        }
        public static ComboBox Combo(IEnumerable<string> items, int sel = 0, int width = 160)
        {
            var c = new ComboBox { DropDownStyle = ComboBoxStyle.DropDownList, Width = Px(width), Margin = new Padding(3, 3, 3, 3), FlatStyle = FlatStyle.Standard, BackColor = Input, ForeColor = Text };
            foreach (var i in items) c.Items.Add(i); if (c.Items.Count > 0) c.SelectedIndex = Math.Max(0, Math.Min(c.Items.Count - 1, sel)); return c;
        }
        public static DataGridView Grid(bool readOnly = false)
        {
            var g = new DataGridView
            {
                Dock = DockStyle.Fill, AllowUserToAddRows = false, AllowUserToDeleteRows = false, RowHeadersVisible = false, ReadOnly = readOnly, BackgroundColor = Surface,
                BorderStyle = BorderStyle.None, SelectionMode = DataGridViewSelectionMode.CellSelect, AutoSizeColumnsMode = DataGridViewAutoSizeColumnsMode.None,
                ColumnHeadersHeightSizeMode = DataGridViewColumnHeadersHeightSizeMode.AutoSize, EnableHeadersVisualStyles = false, GridColor = GridLine, ColumnHeadersBorderStyle = DataGridViewHeaderBorderStyle.Single
            };
            g.ColumnHeadersDefaultCellStyle.BackColor = HeaderBg; g.ColumnHeadersDefaultCellStyle.ForeColor = HeaderText; g.ColumnHeadersDefaultCellStyle.Font = UiFont; g.ColumnHeadersDefaultCellStyle.SelectionBackColor = HeaderBg; g.ColumnHeadersDefaultCellStyle.WrapMode = DataGridViewTriState.True;
            g.DefaultCellStyle.Font = UiFont; g.DefaultCellStyle.SelectionBackColor = Selection; g.DefaultCellStyle.SelectionForeColor = Text; g.DefaultCellStyle.BackColor = Surface; g.DefaultCellStyle.ForeColor = Text;
            g.AlternatingRowsDefaultCellStyle.BackColor = AltRow; g.RowTemplate.Height = Px(19); Export.AttachGrid(g); EditCells(g);
            g.DataError += (s, e) => { e.ThrowException = false; };
            return g;
        }
        public static DataGridViewTextBoxColumn Col(string name, string header, int width = 80, bool ro = false, string fmt = null)
        {
            var c = new DataGridViewTextBoxColumn { Name = name, HeaderText = header, Width = Px(width), ReadOnly = ro, SortMode = DataGridViewColumnSortMode.NotSortable };
            if (fmt != null) c.DefaultCellStyle.Format = fmt; return c;
        }
        public static DataGridViewCheckBoxColumn Chk(string name, string header, int width = 50) => new DataGridViewCheckBoxColumn { Name = name, HeaderText = header, Width = Px(width), SortMode = DataGridViewColumnSortMode.NotSortable };

        public static SplitContainer Split(Orientation o, int distance, Control a, Control b, bool fixedFirst = true)
        {
            distance = Px(distance);
            var s = new SplitContainer { Dock = DockStyle.Fill, Orientation = o, SplitterWidth = 4, FixedPanel = fixedFirst ? FixedPanel.Panel1 : FixedPanel.None, BackColor = Bg };
            s.Panel1.BackColor = Bg; s.Panel2.BackColor = Bg;
            if (a != null) { a.Dock = DockStyle.Fill; s.Panel1.Controls.Add(a); }
            if (b != null) { b.Dock = DockStyle.Fill; s.Panel2.Controls.Add(b); }
            bool applied = false;
            EventHandler apply = (x, y) =>
            {
                int size = o == Orientation.Vertical ? s.Width : s.Height; if (applied || size < distance + 60) return;
                try { s.SplitterDistance = Math.Max(s.Panel1MinSize, Math.Min(distance, size - s.Panel2MinSize - 5)); applied = true; } catch { }
            };
            s.SizeChanged += apply; s.HandleCreated += apply;
            return s;
        }

        /// <summary>Scrollable vertical stack of controls (sidebar for inputs).</summary>
        public static Panel Stack(params Control[] cs)
        {
            var p = new Panel { Dock = DockStyle.Fill, AutoScroll = true, BackColor = Panel, Padding = new Padding(6) };
            foreach (var c in cs.Reverse()) { c.Dock = DockStyle.Top; p.Controls.Add(c); }
            return p;
        }
        public static TextBox Notes(int height = 90) => new TextBox { Multiline = true, ReadOnly = true, ScrollBars = ScrollBars.Vertical, Height = Px(height), Dock = DockStyle.Top, BackColor = Surface, ForeColor = Text, Font = UiFont, BorderStyle = BorderStyle.Fixed3D };

        /// <summary>A tool bar: 16 px icons (scaled), no grip, light gradient.</summary>
        public static ToolStrip ToolBar() => new ToolStrip { GripStyle = ToolStripGripStyle.Hidden, Renderer = Renderer(), ImageScalingSize = new Size(Px(16), Px(16)), Padding = new Padding(Px(3), Px(1), Px(3), Px(1)), Font = UiFont, Dock = DockStyle.Top, AutoSize = true, CanOverflow = true, BackColor = Bg, ForeColor = Text };
        /// <summary>An icon button for a tool bar (text shown beside the icon when showText).</summary>
        public static ToolStripButton Tool(string icon, string tip, Action click, string text = null, bool showText = false)
        {
            var b = new ToolStripButton { Image = Icons.Get(icon), ToolTipText = tip, Text = text ?? tip, DisplayStyle = showText ? ToolStripItemDisplayStyle.ImageAndText : ToolStripItemDisplayStyle.Image, ImageScaling = ToolStripItemImageScaling.None, Margin = new Padding(1, 1, 1, 1), AutoToolTip = false };
            if (click != null) b.Click += (s, e) => click(); return b;
        }
        /// <summary>A group box (blue caption, etched border) holding one control.</summary>
        public static GroupBox Group(string caption, Control content = null, int pad = 6)
        {
            var g = new GroupBox { Text = caption, Font = UiFont, ForeColor = Accent, Padding = new Padding(Px(pad), Px(pad + 2), Px(pad), Px(pad)), FlatStyle = FlatStyle.Standard, BackColor = Color.Transparent };
            if (content != null) { content.Dock = DockStyle.Fill; content.ForeColor = Text; g.Controls.Add(content); }
            return g;
        }
        /// <summary>A hyperlink (CarSim's blue links to datasets).</summary>
        public static LinkLabel LinkTo(string text, Action click, string tip = null)
        {
            var l = new LinkLabel { Text = text, AutoSize = true, UseMnemonic = false, Font = UiFont, LinkColor = Link, ActiveLinkColor = Accent, VisitedLinkColor = Link, LinkBehavior = LinkBehavior.AlwaysUnderline, Margin = new Padding(3, 3, 3, 3), BackColor = Color.Transparent };
            if (click != null) l.LinkClicked += (s, e) => click();
            if (tip != null) new ToolTip().SetToolTip(l, tip);
            return l;
        }
    }
}
