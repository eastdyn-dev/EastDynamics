// EastDynamics - shell controls: property-sheet tabs (with a >> menu when they overflow), drop-down action buttons and
// the report-panel "cards" of the overview. Custom painted so the look is identical on every Windows version.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Linq;
using System.Windows.Forms;

namespace EastLap.UI
{
    /// <summary>Flat tab strip (title row with an orange underline on the selected tab) above a content area.</summary>
    public sealed class SegTabs : Panel
    {
        readonly Strip strip; readonly Panel body = new Panel { Dock = DockStyle.Fill, BackColor = Theme.Bg };
        readonly List<(string title, Control c)> pages = new List<(string, Control)>();
        int sel = -1; public event Action<int> SelectedChanged;
        public SegTabs()
        {
            Dock = DockStyle.Fill; BackColor = Theme.Bg; strip = new Strip(this) { Dock = DockStyle.Top, Height = Theme.Px(25) };
            Controls.Add(body); Controls.Add(strip);
        }
        public int Count => pages.Count;
        public Control Page(int i) => i >= 0 && i < pages.Count ? pages[i].c : null;
        /// <summary>Removes every page (and disposes them).</summary>
        public void Clear() { foreach (var p in pages) { body.Controls.Remove(p.c); p.c.Dispose(); } pages.Clear(); sel = -1; strip.Invalidate(); }
        public void Add(string title, Control c)
        {
            c.Dock = DockStyle.Fill; c.Visible = false; body.Controls.Add(c); pages.Add((title.Replace("&&", "&"), c));
            if (sel < 0) SelectedIndex = 0; strip.Invalidate();
        }
        public int SelectedIndex
        {
            get => sel;
            set
            {
                if (value < 0 || value >= pages.Count) return; if (value == sel) return;
                if (sel >= 0) pages[sel].c.Visible = false; sel = value; pages[sel].c.Visible = true; pages[sel].c.BringToFront(); strip.Invalidate(); SelectedChanged?.Invoke(sel);
            }
        }
        public string SelectedTitle => sel >= 0 ? pages[sel].title : "";
        public string TitleOf(Control c) { var i = pages.FindIndex(p => p.c == c); return i >= 0 ? pages[i].title : null; }
        public void Select(string title) { int i = pages.FindIndex(p => p.title == title); if (i >= 0) SelectedIndex = i; }

        sealed class Strip : Control
        {
            readonly SegTabs o; int hover = -1; readonly List<Rectangle> rects = new List<Rectangle>();
            public Strip(SegTabs o) { this.o = o; DoubleBuffered = true; SetStyle(ControlStyles.ResizeRedraw | ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer, true); BackColor = Theme.Bg; Cursor = Cursors.Hand; }
            protected override void OnPaint(PaintEventArgs e) => PaintTabs(e.Graphics);
            /// <summary>Property-sheet tabs (the selected tab raised and joined to the page).</summary>
            Rectangle more = Rectangle.Empty;
            void PaintTabs(Graphics g)
            {
                rects.Clear(); g.Clear(Theme.Bg); int x = Theme.Px(4), H = Height; var f = Theme.UiFont;
                // narrow tabs when they do not fit, and a >> button listing every page when even those overflow
                int need = Theme.Px(8); foreach (var pg in o.pages) need += TextRenderer.MeasureText(g, pg.title, f, Size.Empty, TextFormatFlags.NoPrefix).Width + Theme.Px(15);
                int pad = need > Width ? Theme.Px(8) : Theme.Px(16); bool over = need - o.pages.Count * Theme.Px(8) > Width - Theme.Px(24);
                more = over ? new Rectangle(Width - Theme.Px(22), Theme.Px(3), Theme.Px(20), H - Theme.Px(5)) : Rectangle.Empty;
                using (var line = new Pen(Theme.Border)) g.DrawLine(line, 0, H - 1, Width, H - 1);
                Rectangle selR = Rectangle.Empty;
                for (int i = 0; i < o.pages.Count; i++)
                {
                    var sz = TextRenderer.MeasureText(g, o.pages[i].title, f, Size.Empty, TextFormatFlags.NoPrefix); int w = sz.Width + pad;
                    bool sel = i == o.sel; var r = new Rectangle(x, sel ? Theme.Px(2) : Theme.Px(4), w, H - (sel ? Theme.Px(2) : Theme.Px(4)));
                    rects.Add(new Rectangle(x, 0, w, H));
                    if (sel) selR = r;
                    else
                    {
                        using (var b = new LinearGradientBrush(new Rectangle(r.X, r.Y - 1, r.Width, r.Height + 2), i == hover ? Color.FromArgb(236, 244, 252) : Color.FromArgb(246, 246, 246), i == hover ? Theme.Hover : Color.FromArgb(226, 226, 226), LinearGradientMode.Vertical)) g.FillRectangle(b, r);
                        using (var p = new Pen(Color.FromArgb(172, 172, 172))) g.DrawRectangle(p, r.X, r.Y, r.Width - 1, r.Height - 1);
                        TextRenderer.DrawText(g, o.pages[i].title, f, r, Theme.Text, TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter | TextFormatFlags.NoPrefix);
                    }
                    x += w - 1;
                }
                if (selR != Rectangle.Empty)
                {
                    var r = new Rectangle(selR.X - Theme.Px(2), selR.Y, selR.Width + Theme.Px(4), selR.Height + 1);
                    using (var b = new SolidBrush(Theme.Bg)) g.FillRectangle(b, r);
                    using (var p = new Pen(Theme.Border)) { g.DrawLine(p, r.X, r.Bottom, r.X, r.Y); g.DrawLine(p, r.X, r.Y, r.Right - 1, r.Y); g.DrawLine(p, r.Right - 1, r.Y, r.Right - 1, r.Bottom); }
                    using (var b = new SolidBrush(Theme.Primary)) g.FillRectangle(b, r.X + 1, r.Y + 1, r.Width - 2, Theme.Px(2));
                    TextRenderer.DrawText(g, o.pages[o.sel].title, f, new Rectangle(r.X, r.Y + Theme.Px(1), r.Width, r.Height - Theme.Px(1)), Theme.Text, TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter | TextFormatFlags.NoPrefix);
                }
                if (more != Rectangle.Empty)
                {
                    using (var b = new SolidBrush(Theme.Bg)) g.FillRectangle(b, more.X - Theme.Px(4), 0, Width - more.X + Theme.Px(4), H - 1);
                    using (var b = new SolidBrush(Color.FromArgb(232, 232, 232))) g.FillRectangle(b, more); using (var p = new Pen(Theme.Border)) g.DrawRectangle(p, more.X, more.Y, more.Width - 1, more.Height - 1);
                    TextRenderer.DrawText(g, "»", Theme.Bold, more, Theme.Text, TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter | TextFormatFlags.NoPrefix);
                }
            }
            int Hit(Point p) => rects.FindIndex(r => r.Contains(p));
            protected override void OnMouseMove(MouseEventArgs e) { int h = Hit(e.Location); if (h != hover) { hover = h; Invalidate(); } }
            protected override void OnMouseLeave(EventArgs e) { hover = -1; Invalidate(); }
            protected override void OnMouseClick(MouseEventArgs e)
            {
                if (more.Contains(e.Location))
                {
                    var m = new ContextMenuStrip { Font = Theme.UiFont, Renderer = Theme.Renderer() };
                    for (int i = 0; i < o.pages.Count; i++) { int k = i; m.Items.Add(new ToolStripMenuItem(o.pages[i].title, null, (a, b) => o.SelectedIndex = k) { Checked = i == o.sel }); }
                    m.Show(this, new Point(more.Left, more.Bottom)); return;
                }
                int h = Hit(e.Location); if (h >= 0 && (more == Rectangle.Empty || e.X < more.X - Theme.Px(4))) o.SelectedIndex = h;
            }
        }
    }

    /// <summary>Optional page metadata shown in the header.</summary>
    public interface IPageInfo { string Subtitle { get; } }

    public static class UiBits
    {
        [System.Runtime.InteropServices.DllImport("user32.dll", CharSet = System.Runtime.InteropServices.CharSet.Unicode)] static extern IntPtr SendMessage(IntPtr h, int msg, IntPtr w, string l);
        /// <summary>Grey placeholder text in an empty text box (Windows).</summary>
        public static void Cue(TextBox tb, string text)
        {
            void Set() { try { if (Environment.OSVersion.Platform == PlatformID.Win32NT) SendMessage(tb.Handle, 0x1501, (IntPtr)1, text); } catch { } }
            if (tb.IsHandleCreated) Set(); else tb.HandleCreated += (s, e) => Set();
        }
        /// <summary>Button that opens a drop-down of secondary actions (keeps toolbars short).</summary>
        public static Button Menu(string text, params (string label, Action act)[] items)
        {
            var b = Theme.Btn(text + "  ▾", null); var m = new ContextMenuStrip { Font = Theme.UiFont, ShowImageMargin = false, Renderer = new ToolStripProfessionalRenderer(new Theme.StripColors()) };
            foreach (var (label, act) in items) { if (label == "-") { m.Items.Add(new ToolStripSeparator()); continue; } var a = act; m.Items.Add(label, null, (s, e) => a()); }
            b.Click += (s, e) => { m.BackColor = Theme.Surface; foreach (ToolStripItem i in m.Items) i.ForeColor = Theme.Text; m.Show(b, new Point(0, b.Height)); }; return b;
        }
        /// <summary>Modal property editor for advanced settings (keeps pages free of solver knobs).</summary>
        public static void Settings(IWin32Window owner, string title, object obj, Action changed)
        {
            using (var f = new Form { Text = title, Width = Theme.Px(560), Height = Theme.Px(640), StartPosition = FormStartPosition.CenterParent, Font = Theme.UiFont, MinimizeBox = false, ShowInTaskbar = false })
            {
                var g = Props.Grid(obj, changed); g.Dock = DockStyle.Fill;
                var ok = Theme.Btn("Close", (s, e) => f.Close(), true, 90); var bar = Theme.Row(ok); bar.Dock = DockStyle.Bottom; bar.FlowDirection = FlowDirection.RightToLeft;
                f.Controls.Add(g); f.Controls.Add(bar); Dialog(f); f.ShowDialog(owner);
            }
        }
        /// <summary>Applies the current look to a dialog before it is shown.</summary>
        public static void Dialog(Form f) { f.BackColor = Theme.Bg; f.ForeColor = Theme.Text; Theme.Apply(f); }
        /// <summary>Muted one-line hint (wraps) for the top of a panel.</summary>
        public static Label Hint(string text)
        {
            var l = new Label { Text = text, AutoSize = false, UseMnemonic = false, Dock = DockStyle.Top, Height = Theme.Px(36), Font = Theme.Small, ForeColor = Theme.Muted, Padding = new Padding(Theme.Px(6), Theme.Px(4), Theme.Px(6), Theme.Px(2)) };
            EventHandler fit = (s, e) => { if (l.Width > 20) { var h = TextRenderer.MeasureText(l.Text, l.Font, new Size(l.Width - l.Padding.Horizontal, 2000), TextFormatFlags.WordBreak).Height + l.Padding.Vertical + 2; if (Math.Abs(h - l.Height) > 1) l.Height = h; } };
            l.Resize += fit; l.TextChanged += fit; return l;
        }
        /// <summary>Centered message with an optional action button, shown when a page has nothing to display yet.</summary>
        public static Panel Empty(string message, string action = null, Action click = null)
        {
            var p = new Panel { Dock = DockStyle.Fill, BackColor = Theme.Bg };
            var l = new Label { Text = message, AutoSize = false, TextAlign = ContentAlignment.MiddleCenter, Font = Theme.Face(9.5f), ForeColor = Theme.Muted, Height = Theme.Px(60) };
            p.Controls.Add(l); Button b = null;
            if (action != null) { b = Theme.Btn(action, (s, e) => click?.Invoke(), true); p.Controls.Add(b); }
            p.Resize += (s, e) => { l.Width = p.Width - Theme.Px(40); l.Location = new Point(Theme.Px(20), p.Height / 2 - Theme.Px(60)); if (b != null) b.Location = new Point((p.Width - b.Width) / 2, l.Bottom + Theme.Px(6)); };
            return p;
        }
    }

    /// <summary>Overview tile: title, big value, small caption and a status colour bar.</summary>
    public sealed class Card : Control
    {
        public string Heading = "", Value = "", Caption = ""; public Color Accent = Theme.Secondary; public List<(string k, string v)> Lines = new List<(string, string)>();
        public Card() { DoubleBuffered = true; SetStyle(ControlStyles.ResizeRedraw | ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer, true); BackColor = Theme.Surface; Margin = new Padding(Theme.Px(6)); ContextMenuStrip = Export.ChartMenu(this, () => Export.CardsSheet(new[] { this }, Heading)); }
        protected override void OnPaint(PaintEventArgs e) => PaintCard(e.Graphics);
        static readonly Font ValueFont = Theme.Face(12f, FontStyle.Bold);
        /// <summary>A panel with a grey caption bar and a two-column read-out, as a CAE report panel.</summary>
        void PaintCard(Graphics g)
        {
            var r = new Rectangle(0, 0, Width - 1, Height - 1); const TextFormatFlags np = TextFormatFlags.NoPrefix;
            using (var b = new SolidBrush(Color.White)) g.FillRectangle(b, r);
            int capH = Theme.Px(20); var cap = new Rectangle(0, 0, Width, capH);
            using (var b = new LinearGradientBrush(new Rectangle(0, -1, Width, capH + 2), Color.FromArgb(250, 250, 250), Color.FromArgb(222, 226, 232), LinearGradientMode.Vertical)) g.FillRectangle(b, cap);
            using (var p = new Pen(Theme.Border)) { g.DrawRectangle(p, r); g.DrawLine(p, 0, capH, Width, capH); }
            using (var b = new SolidBrush(Accent)) g.FillRectangle(b, Theme.Px(6), (capH - Theme.Px(8)) / 2, Theme.Px(8), Theme.Px(8));
            TextRenderer.DrawText(g, Heading, Theme.Bold, new Rectangle(Theme.Px(19), 0, Width - Theme.Px(24), capH), Theme.Text, np | TextFormatFlags.VerticalCenter | TextFormatFlags.EndEllipsis);
            int x = Theme.Px(8), y = capH + Theme.Px(5);
            if (!string.IsNullOrEmpty(Value)) { TextRenderer.DrawText(g, Value, ValueFont, new Rectangle(x - Theme.Px(1), y, Width - x - Theme.Px(6), Theme.Px(22)), Theme.Text, np | TextFormatFlags.EndEllipsis); y += Theme.Px(23); }
            if (!string.IsNullOrEmpty(Caption)) { TextRenderer.DrawText(g, Caption, Theme.UiFont, new Rectangle(x, y, Width - x - Theme.Px(8), Theme.Px(15)), Theme.Muted, TextFormatFlags.EndEllipsis | np); y += Theme.Px(17); }
            using (var dot = new Pen(Color.FromArgb(214, 214, 214)) { DashStyle = DashStyle.Dot })
                foreach (var (k, v) in Lines)
                {
                    if (y > Height - Theme.Px(16)) break;
                    TextRenderer.DrawText(g, k, Theme.UiFont, new Rectangle(x, y, Width / 2, Theme.Px(16)), Theme.Muted, np | TextFormatFlags.EndEllipsis);
                    TextRenderer.DrawText(g, v, Theme.UiFont, new Rectangle(Width / 2, y, Width / 2 - Theme.Px(8), Theme.Px(16)), Theme.Text, TextFormatFlags.Right | TextFormatFlags.EndEllipsis | np);
                    y += Theme.Px(16); g.DrawLine(dot, x, y - 1, Width - Theme.Px(8), y - 1);
                }
        }
    }
}
