// EastDynamics - the owner-drawn tree for the side panels (the model browser and the results library), drawn as the CAE
// packages' tree views: folders with expand boxes, dotted connector lines, a 16 px icon per row, check boxes for overlays,
// a grey value or time on the right, a status dot, Windows-blue selection and a thin scroll thumb.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Linq;
using System.Windows.Forms;

namespace EastLap.UI
{
    public sealed class SlimList : Control
    {
        public enum RowKind { Header, Item, More }
        public sealed class Row
        {
            public RowKind Kind = RowKind.Item; public string Text = "", Sub, Right, Tip; public object Tag;
            /// <summary>A small status dot left of the right-hand text (modified, error...).</summary>
            public Color? Dot; public Color? TextColor; public bool Bold, Selected;
            /// <summary>An on / off ring at the right edge (overlay this result).</summary>
            public bool Toggle, ToggleOn;
            /// <summary>Header rows: folded.</summary>
            public bool Folded;
            /// <summary>Tree depth and icon (Icons.Get name).</summary>
            public int Level; public string Icon;
            /// <summary>Header rows that can also be selected (a click on the expander folds, elsewhere selects).</summary>
            public bool Selectable;
            internal int Y, H;
        }

        public event Action<Row> RowClick, ToggleClick, HeaderClick, RowDoubleClick;
        public event Action<Row, Point> RowRightClick;
        public string EmptyText = "";
        List<Row> rows = new List<Row>(); int scroll, total, hover = -1; bool dragThumb; int dragY0, dragScroll0;
        readonly ToolTip tip = new ToolTip { InitialDelay = 600, ReshowDelay = 200 }; Row tipRow;

        public SlimList()
        {
            DoubleBuffered = true; SetStyle(ControlStyles.ResizeRedraw | ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.Selectable, true);
            BackColor = Theme.TreeBg; Font = Theme.UiFont; Cursor = Cursors.Default;
        }

        public IReadOnlyList<Row> Rows => rows;
        /// <summary>Replace the rows, keeping the scroll position.</summary>
        public void SetRows(IEnumerable<Row> r) { rows = r.ToList(); Layout_(); Invalidate(); }

        int HeaderH => Theme.Px(19); int ItemH(Row r) => Theme.Px(19); int MoreH => Theme.Px(19);
        void Layout_()
        {
            int y = Theme.Px(4);
            foreach (var r in rows) { r.Y = y; r.H = r.Kind == RowKind.Header ? HeaderH : r.Kind == RowKind.More ? MoreH : ItemH(r); y += r.H; }
            total = y + Theme.Px(6); Clamp();
        }
        void Clamp() { scroll = Math.Max(0, Math.Min(Math.Max(0, total - Height), scroll)); }
        protected override void OnResize(EventArgs e) { base.OnResize(e); Clamp(); }

        public void EnsureVisible(Row r)
        {
            if (r == null || !rows.Contains(r)) return;
            if (r.Y < scroll) scroll = r.Y - Theme.Px(4); else if (r.Y + r.H > scroll + Height) scroll = r.Y + r.H - Height + Theme.Px(4);
            Clamp(); Invalidate();
        }

        Rectangle ToggleRect(Row r)
        {
            int s = Theme.Px(13);
            return new Rectangle(Indent(r) + Theme.Px(16), r.Y - scroll + (r.H - s) / 2, s, s);
        }
        // a row at depth d (a header's depth is its Level, an item's is its Level + 1, under the header of that Level) owns the
        // column [4 + 16 d, 4 + 16 d + 16) for its expand box (blank for items); its icon and text follow, so a folder and a
        // leaf at the same depth line up as in a Windows tree view
        int Indent(Row r) => Theme.Px(4) + Theme.Px(16) * (r.Kind == RowKind.Header ? r.Level : r.Level + 1);
        Rectangle Thumb()
        {
            if (total <= Height) return Rectangle.Empty;
            int h = Math.Max(Theme.Px(24), Height * Height / total), y = (int)((Height - h) * (double)scroll / (total - Height));
            return new Rectangle(Width - Theme.Px(5), y, Theme.Px(3), h);
        }

        protected override void OnPaint(PaintEventArgs e) => PaintTree(e.Graphics);


        // ------------------------------------------------------------------ a classic tree view: expand boxes, dotted connector lines, icons, check boxes
        void PaintTree(Graphics g)
        {
            g.Clear(Theme.TreeBg); g.SmoothingMode = SmoothingMode.None;
            if (rows.Count == 0 && EmptyText != "")
                TextRenderer.DrawText(g, EmptyText, Theme.UiFont, new Rectangle(Theme.Px(8), Theme.Px(8), Width - Theme.Px(16), Theme.Px(80)), Theme.Muted, TextFormatFlags.WordBreak | TextFormatFlags.NoPrefix);
            int ico = Theme.Px(16), padR = Theme.Px(6) + (total > Height ? Theme.Px(6) : 0);
            const TextFormatFlags L = TextFormatFlags.Left | TextFormatFlags.VerticalCenter | TextFormatFlags.NoPrefix | TextFormatFlags.EndEllipsis;
            using (var dots = new Pen(Color.FromArgb(160, 160, 160)) { DashStyle = DashStyle.Dot })
            {
                // the connector lines: from each row's parent expander down to the row
                for (int i = 0; i < rows.Count; i++)
                {
                    var r = rows[i]; if (r.Level <= 0 && r.Kind == RowKind.Header) continue;
                    int depth = r.Kind == RowKind.Header ? r.Level - 1 : r.Level; int pj = -1;
                    for (int j = i - 1; j >= 0; j--) if (rows[j].Kind == RowKind.Header && rows[j].Level == depth) { pj = j; break; }
                    if (pj < 0) continue; var pr = rows[pj];
                    int x = Theme.Px(4) + Theme.Px(16) * depth + Theme.Px(8), y0 = pr.Y - scroll + pr.H / 2 + Theme.Px(5), y1 = r.Y - scroll + r.H / 2;
                    if (y1 < 0 || y0 > Height) { if (!(y0 < 0 && y1 > Height)) continue; }
                    g.DrawLine(dots, x, y0, x, y1); g.DrawLine(dots, x, y1, x + Theme.Px(r.Kind == RowKind.Header ? 12 : 22), y1);
                }
            }
            for (int i = 0; i < rows.Count; i++)
            {
                var r = rows[i]; int y = r.Y - scroll; if (y + r.H < 0 || y > Height) continue;
                int x = Indent(r);
                if (r.Kind == RowKind.Header)
                {
                    // expander box, folder icon, name, count on the right
                    int bx = x + Theme.Px(4), by = y + (r.H - Theme.Px(9)) / 2, bs = Theme.Px(8);
                    using (var b = new SolidBrush(Color.White)) g.FillRectangle(b, bx, by, bs, bs);
                    using (var p = new Pen(Color.FromArgb(145, 145, 145))) g.DrawRectangle(p, bx, by, bs, bs);
                    using (var p = new Pen(Color.FromArgb(40, 40, 40))) { g.DrawLine(p, bx + 2, by + bs / 2, bx + bs - 2, by + bs / 2); if (r.Folded) g.DrawLine(p, bx + bs / 2, by + 2, bx + bs / 2, by + bs - 2); }
                    int tx = x + Theme.Px(16);
                    g.DrawImage(Icons.Get(r.Icon ?? (r.Folded ? "folder" : "folderopen")), tx, y + (r.H - ico) / 2, ico, ico); tx += ico + Theme.Px(4);
                    int rw = 0; if (!string.IsNullOrEmpty(r.Right)) { var sz = TextRenderer.MeasureText(r.Right, Theme.UiFont); rw = sz.Width + Theme.Px(4); TextRenderer.DrawText(g, r.Right, Theme.UiFont, new Rectangle(Width - padR - sz.Width, y, sz.Width, r.H), Theme.Muted, L); }
                    if (r.Dot.HasValue) { int d = Theme.Px(7); rw += d + Theme.Px(5); g.SmoothingMode = SmoothingMode.AntiAlias; using (var b = new SolidBrush(r.Dot.Value)) g.FillEllipse(b, Width - padR - rw, y + (r.H - d) / 2, d, d); g.SmoothingMode = SmoothingMode.None; }
                    var hr = new Rectangle(tx - Theme.Px(2), y + 1, Math.Min(Width - padR - rw - tx + Theme.Px(2), TextRenderer.MeasureText(r.Text, r.Bold ? Theme.Bold : Theme.UiFont).Width + Theme.Px(4)), r.H - 2);
                    if (r.Selected) { using (var b = new SolidBrush(Theme.Selection)) g.FillRectangle(b, hr); using (var p = new Pen(Theme.SelBorder)) g.DrawRectangle(p, hr.X, hr.Y, hr.Width - 1, hr.Height - 1); }
                    else if (i == hover) using (var b = new SolidBrush(Theme.Hover)) g.FillRectangle(b, hr);
                    TextRenderer.DrawText(g, r.Text, r.Bold ? Theme.Bold : Theme.UiFont, new Rectangle(tx, y, Width - padR - rw - tx, r.H), r.TextColor ?? Theme.Text, L);
                    continue;
                }
                if (r.Kind == RowKind.More) { TextRenderer.DrawText(g, r.Text, Theme.UiFont, new Rectangle(x, y, Width - x - padR, r.H), Theme.Link, L); continue; }
                int cx = x + Theme.Px(16);
                if (r.Toggle)
                {
                    var tr = ToggleRect(r);
                    using (var b = new SolidBrush(Color.White)) g.FillRectangle(b, tr); using (var p = new Pen(Color.FromArgb(112, 112, 112))) g.DrawRectangle(p, tr.X, tr.Y, tr.Width - 1, tr.Height - 1);
                    if (r.ToggleOn) { g.SmoothingMode = SmoothingMode.AntiAlias; using (var p = new Pen(Color.FromArgb(30, 30, 30), 1.6f)) g.DrawLines(p, new[] { new PointF(tr.X + tr.Width * 0.22f, tr.Y + tr.Height * 0.52f), new PointF(tr.X + tr.Width * 0.42f, tr.Y + tr.Height * 0.72f), new PointF(tr.X + tr.Width * 0.78f, tr.Y + tr.Height * 0.28f) }); g.SmoothingMode = SmoothingMode.None; }
                    cx += tr.Width + Theme.Px(4);
                }
                if (!string.IsNullOrEmpty(r.Icon)) { g.DrawImage(Icons.Get(r.Icon), cx, y + (r.H - ico) / 2, ico, ico); cx += ico + Theme.Px(4); }
                // right-hand text (version, or the run's engine and time)
                int right = Width - padR; string rt = !string.IsNullOrEmpty(r.Right) ? r.Right : r.Sub;
                var f = r.Bold ? Theme.Bold : Theme.UiFont; int tw = TextRenderer.MeasureText(r.Text, f).Width;
                if (!string.IsNullOrEmpty(rt))
                {
                    var sz = TextRenderer.MeasureText(rt, Theme.UiFont); int avail = right - cx - tw - Theme.Px(12);
                    if (avail > Theme.Px(30)) { int w = Math.Min(sz.Width, avail); TextRenderer.DrawText(g, rt, Theme.UiFont, new Rectangle(right - w, y, w, r.H), Theme.Muted, L); right -= w + Theme.Px(6); }
                }
                if (r.Dot.HasValue) { int d = Theme.Px(7); g.SmoothingMode = SmoothingMode.AntiAlias; using (var b = new SolidBrush(r.Dot.Value)) g.FillEllipse(b, right - d, y + (r.H - d) / 2, d, d); g.SmoothingMode = SmoothingMode.None; right -= d + Theme.Px(5); }
                var box = new Rectangle(cx - Theme.Px(2), y + 1, Math.Max(Theme.Px(10), Math.Min(right - cx + Theme.Px(2), tw + Theme.Px(5))), r.H - 2);
                if (r.Selected) { using (var b = new SolidBrush(Theme.Selection)) g.FillRectangle(b, box); using (var p = new Pen(Theme.SelBorder)) g.DrawRectangle(p, box.X, box.Y, box.Width - 1, box.Height - 1); }
                else if (i == hover) using (var b = new SolidBrush(Theme.Hover)) g.FillRectangle(b, box);
                TextRenderer.DrawText(g, r.Text, f, new Rectangle(cx, y, Math.Max(10, right - cx), r.H), r.TextColor ?? Theme.Text, L);
            }
            var th = Thumb(); if (th != Rectangle.Empty) { th = new Rectangle(Width - Theme.Px(7), th.Y, Theme.Px(5), th.Height); using (var b = new SolidBrush(Color.FromArgb(dragThumb ? 140 : 90, 0, 0, 0))) g.FillRectangle(b, th); }
            using (var p = new Pen(Theme.Border)) g.DrawRectangle(p, 0, 0, Width - 1, Height - 1);
        }

        int RowAt(Point p) { int y = p.Y + scroll; for (int i = 0; i < rows.Count; i++) if (y >= rows[i].Y && y < rows[i].Y + rows[i].H) return i; return -1; }
        protected override void OnMouseMove(MouseEventArgs e)
        {
            base.OnMouseMove(e);
            if (dragThumb) { var t = Thumb(); double k = (total - Height) / (double)Math.Max(1, Height - t.Height); scroll = dragScroll0 + (int)((e.Y - dragY0) * k); Clamp(); Invalidate(); return; }
            int h = RowAt(e.Location); if (h != hover) { hover = h; Invalidate(); }
            var r = h >= 0 ? rows[h] : null;
            if (r != tipRow) { tipRow = r; tip.SetToolTip(this, r?.Tip ?? ""); }
        }
        protected override void OnMouseLeave(EventArgs e) { base.OnMouseLeave(e); hover = -1; Invalidate(); }
        protected override void OnMouseDown(MouseEventArgs e)
        {
            base.OnMouseDown(e); Focus();
            var t = Thumb(); if (t != Rectangle.Empty && e.X >= Width - Theme.Px(10)) { dragThumb = true; dragY0 = e.Y; dragScroll0 = scroll; Capture = true; return; }
        }
        protected override void OnMouseUp(MouseEventArgs e)
        {
            base.OnMouseUp(e);
            if (dragThumb) { dragThumb = false; Capture = false; Invalidate(); return; }
            int i = RowAt(e.Location); if (i < 0) return; var r = rows[i];
            if (e.Button == MouseButtons.Right) { if (r.Kind == RowKind.Item || r.Selectable) RowRightClick?.Invoke(r, e.Location); return; }
            if (e.Button != MouseButtons.Left) return;
            if (r.Kind == RowKind.Header)
            {
                if (r.Selectable && e.X > Indent(r) + Theme.Px(14)) { RowClick?.Invoke(r); return; }
                HeaderClick?.Invoke(r); return;
            }
            if (r.Toggle) { var tr = ToggleRect(r); tr.Inflate(Theme.Px(6), Theme.Px(6)); if (tr.Contains(e.Location)) { ToggleClick?.Invoke(r); return; } }
            RowClick?.Invoke(r);
        }
        protected override void OnMouseDoubleClick(MouseEventArgs e)
        {
            base.OnMouseDoubleClick(e); if (e.Button != MouseButtons.Left) return;
            int i = RowAt(e.Location); if (i < 0) return; var r = rows[i]; if (r.Kind == RowKind.Item || (r.Selectable && e.X > Indent(r) + Theme.Px(14))) RowDoubleClick?.Invoke(r);
        }
        protected override void OnKeyDown(KeyEventArgs e)
        {
            base.OnKeyDown(e);
            var sel = rows.FindIndex(q => q.Selected); if (sel < 0) return;
            if (e.KeyCode == Keys.Enter) { RowDoubleClick?.Invoke(rows[sel]); e.Handled = true; }
        }
        protected override void OnMouseWheel(MouseEventArgs e) { base.OnMouseWheel(e); scroll -= Math.Sign(e.Delta) * Theme.Px(60); Clamp(); Invalidate(); }
    }

    /// <summary>A search box with grey placeholder text (drawn by the box itself, so it works on every platform).</summary>
    public sealed class SearchBox : TextBox
    {
        readonly string cue; bool showingCue;
        public SearchBox(string placeholder)
        {
            cue = placeholder; BorderStyle = BorderStyle.FixedSingle; BackColor = Theme.Input; Font = Theme.UiFont;
            ShowCue(true);
            GotFocus += (s, e) => { if (showingCue) ShowCue(false); };
            LostFocus += (s, e) => { if (base.Text == "") ShowCue(true); };
        }
        void ShowCue(bool on) { showingCue = on; base.Text = on ? cue : ""; ForeColor = on ? Theme.Muted : Theme.Text; }
        /// <summary>The typed text (empty while the placeholder shows).</summary>
        public string Query => showingCue ? "" : base.Text;
    }
}
