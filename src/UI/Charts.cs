// EastDynamics - extra charts: horizontal grouped bars (aero part breakdown, sensitivity tornado) and parallel
// coordinates (sweep results).
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Linq;
using System.Windows.Forms;
using EastLap.Core;

namespace EastLap.UI
{
    public sealed class HBarChart : Control
    {
        public string Title = "", Unit = "", EmptyMessage = "Nothing to show yet.";
        public List<string> Categories = new List<string>();
        public List<(string name, double[] values, Color color)> Series = new List<(string, double[], Color)>();
        public bool SortByFirst = true; public int MaxRows = 40;
        public HBarChart() { DoubleBuffered = true; SetStyle(ControlStyles.ResizeRedraw | ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer, true); BackColor = Theme.ChartBg; Font = Theme.UiFont; ContextMenuStrip = Export.ChartMenu(this, () => Export.BarSheet(this)); }
        public void Clear() { Categories.Clear(); Series.Clear(); Invalidate(); }
        protected override void OnPaint(PaintEventArgs e)
        {
            var g = e.Graphics; g.SmoothingMode = SmoothingMode.AntiAlias; const TextFormatFlags np = TextFormatFlags.NoPrefix; g.Clear(Theme.ChartBg);
            TextRenderer.DrawText(g, Title, Theme.Bold, new Point(Theme.Px(10), Theme.Px(6)), Theme.Heading, np);
            if (Categories.Count == 0 || Series.Count == 0) { TextRenderer.DrawText(g, EmptyMessage, Theme.UiFont, ClientRectangle, Theme.Muted, TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter | np); return; }
            var idx = Enumerable.Range(0, Categories.Count).ToList();
            if (SortByFirst) idx = idx.OrderByDescending(i => Math.Abs(Series[0].values[i])).ToList();
            idx = idx.Take(MaxRows).ToList();
            // legend
            int lx = Theme.Px(10) + TextRenderer.MeasureText(Title, Theme.Bold).Width + Theme.Px(20);
            foreach (var s in Series) { using (var b = new SolidBrush(s.color)) g.FillRectangle(b, lx, Theme.Px(10), Theme.Px(12), Theme.Px(10)); TextRenderer.DrawText(g, s.name, Theme.Small, new Point(lx + Theme.Px(16), Theme.Px(7)), Theme.Text, np); lx += Theme.Px(30) + TextRenderer.MeasureText(s.name, Theme.Small).Width; }
            int top = Theme.Px(30), labW = Math.Min(Width / 3, idx.Max(i => TextRenderer.MeasureText(Categories[i], Theme.UiFont).Width) + Theme.Px(16));
            int left = labW, right = Width - Theme.Px(60), bottom = Height - Theme.Px(24);
            double lo = Math.Min(0, Series.SelectMany(s => idx.Select(i => s.values[i])).Where(Stats.Finite).DefaultIfEmpty(0).Min()), hi = Math.Max(0, Series.SelectMany(s => idx.Select(i => s.values[i])).Where(Stats.Finite).DefaultIfEmpty(1).Max());
            if (hi - lo < 1e-12) hi = lo + 1; double span0 = hi - lo; if (lo < 0) lo -= 0.18 * span0; hi += 0.12 * span0;
            Func<double, float> X = v => (float)(left + (v - lo) / (hi - lo) * (right - left));
            float rowH = Math.Max(Theme.Px(14), Math.Min(Theme.Px(34), (bottom - top) / (float)idx.Count)); float barH = Math.Max(3, (rowH - Theme.Px(6)) / Series.Count);
            // grid + zero
            using (var gp = new Pen(Theme.GridLine))
                foreach (var t in Ticks(lo, hi)) { float x = X(t); g.DrawLine(gp, x, top, x, top + rowH * idx.Count); TextRenderer.DrawText(g, Fmt.G(t, 3), Theme.Small, new Point((int)x - Theme.Px(14), (int)(top + rowH * idx.Count) + Theme.Px(2)), Theme.Muted, np); }
            using (var zp = new Pen(Theme.Muted)) g.DrawLine(zp, X(0), top, X(0), top + rowH * idx.Count);
            for (int r = 0; r < idx.Count; r++)
            {
                int i = idx[r]; float y = top + r * rowH;
                TextRenderer.DrawText(g, Categories[i], Theme.UiFont, new Rectangle(0, (int)y, labW - Theme.Px(6), (int)rowH), Theme.Text, TextFormatFlags.Right | TextFormatFlags.VerticalCenter | TextFormatFlags.EndEllipsis | np);
                for (int k = 0; k < Series.Count; k++)
                {
                    double v = Series[k].values[i]; if (!Stats.Finite(v)) continue; float x0 = X(0), x1 = X(v), by = y + Theme.Px(3) + k * barH;
                    using (var b = new SolidBrush(Series[k].color)) g.FillRectangle(b, Math.Min(x0, x1), by, Math.Max(1, Math.Abs(x1 - x0)), barH - 1);
                    var txt = Fmt.G(v, 3) + (Unit == "" ? "" : " " + Unit);
                    var tw = TextRenderer.MeasureText(txt, Theme.Small).Width;
                    TextRenderer.DrawText(g, txt, Theme.Small, new Point(v >= 0 ? (int)x1 + 3 : (int)x1 - tw - 3, (int)by - 2), Theme.Muted, np);
                }
            }
        }
        static IEnumerable<double> Ticks(double lo, double hi)
        {
            double span = hi - lo, step = Math.Pow(10, Math.Floor(Math.Log10(span / 5))); foreach (var m in new[] { 1, 2, 5, 10 }) if (span / (step * m) <= 7) { step *= m; break; }
            for (double t = Math.Ceiling(lo / step) * step; t <= hi + 1e-9; t += step) yield return Math.Abs(t) < step * 1e-6 ? 0 : t;
        }
    }

    /// <summary>Parallel coordinates: one vertical axis per column, one polyline per row coloured by the colour column.</summary>
    public sealed class ParallelCoords : Control
    {
        public List<string> Axes = new List<string>(); public List<double[]> Rows = new List<double[]>(); public int ColorAxis = -1; public int Highlight = -1; public bool LowIsGood = true;
        public string EmptyMessage = "Run a sweep to see the combinations here.";
        public event Action<int> RowClicked;
        public ParallelCoords() { DoubleBuffered = true; SetStyle(ControlStyles.ResizeRedraw | ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer, true); BackColor = Theme.ChartBg; ContextMenuStrip = Export.ChartMenu(this, () => Export.ParallelSheet(this)); }
        (double lo, double hi) Range(int a) { var v = Rows.Select(r => r[a]).Where(Stats.Finite).ToList(); if (v.Count == 0) return (0, 1); double lo = v.Min(), hi = v.Max(); if (hi - lo < 1e-12) { lo -= 0.5; hi += 0.5; } return (lo, hi); }
        PointF P(int row, int a, Rectangle plot)
        {
            var (lo, hi) = Range(a); float x = plot.Left + (Axes.Count == 1 ? 0.5f : a / (float)(Axes.Count - 1)) * plot.Width;
            double v = Rows[row][a]; float y = Stats.Finite(v) ? (float)(plot.Bottom - (v - lo) / (hi - lo) * plot.Height) : plot.Bottom + Theme.Px(10); return new PointF(x, y);
        }
        Rectangle Plot => new Rectangle(Theme.Px(50), Theme.Px(34), Math.Max(10, Width - Theme.Px(100)), Math.Max(10, Height - Theme.Px(70)));
        protected override void OnPaint(PaintEventArgs e)
        {
            var g = e.Graphics; g.SmoothingMode = SmoothingMode.AntiAlias; const TextFormatFlags np = TextFormatFlags.NoPrefix; g.Clear(Theme.ChartBg);
            if (Axes.Count == 0 || Rows.Count == 0) { TextRenderer.DrawText(g, EmptyMessage, Theme.UiFont, ClientRectangle, Theme.Muted, TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter | np); return; }
            var plot = Plot; var cr = ColorAxis >= 0 ? Range(ColorAxis) : (0, 1);
            for (int r = 0; r < Rows.Count; r++)
            {
                if (r == Highlight) continue; double cv = ColorAxis >= 0 ? Rows[r][ColorAxis] : 0; double t = (cv - cr.Item1) / (cr.Item2 - cr.Item1); if (LowIsGood) t = 1 - t;
                using (var p = new Pen(Color.FromArgb(150, Theme.Map(Stats.Finite(t) ? t : 0)), 1.4f)) g.DrawLines(p, Enumerable.Range(0, Axes.Count).Select(a => P(r, a, plot)).ToArray().Concat(Axes.Count == 1 ? new[] { P(r, 0, plot) } : new PointF[0]).ToArray());
            }
            if (Highlight >= 0 && Highlight < Rows.Count && Axes.Count > 1) using (var p = new Pen(Theme.Primary, 3.2f)) g.DrawLines(p, Enumerable.Range(0, Axes.Count).Select(a => P(Highlight, a, plot)).ToArray());
            for (int a = 0; a < Axes.Count; a++)
            {
                var (lo, hi) = Range(a); float x = plot.Left + (Axes.Count == 1 ? 0.5f : a / (float)(Axes.Count - 1)) * plot.Width;
                using (var p = new Pen(Theme.Heading, 1.5f)) g.DrawLine(p, x, plot.Top, x, plot.Bottom);
                var name = Axes[a]; var sz = TextRenderer.MeasureText(name, Theme.Bold);
                TextRenderer.DrawText(g, name, a == ColorAxis ? Theme.Bold : Theme.UiFont, new Point((int)x - sz.Width / 2, Theme.Px(8)), a == ColorAxis ? Theme.Primary : Theme.Heading, np);
                TextRenderer.DrawText(g, Fmt.G(hi, 4), Theme.Small, new Point((int)x + 3, plot.Top - Theme.Px(2)), Theme.Muted, np);
                TextRenderer.DrawText(g, Fmt.G(lo, 4), Theme.Small, new Point((int)x + 3, plot.Bottom - Theme.Px(12)), Theme.Muted, np);
            }
        }
        protected override void OnMouseClick(MouseEventArgs e)
        {
            if (Rows.Count == 0 || Axes.Count < 2) return; var plot = Plot; int best = -1; double bd = 12;
            for (int r = 0; r < Rows.Count; r++)
                for (int a = 0; a + 1 < Axes.Count; a++)
                {
                    var p1 = P(r, a, plot); var p2 = P(r, a + 1, plot); if (e.X < p1.X || e.X > p2.X) continue;
                    double t = (e.X - p1.X) / Math.Max(1e-6, p2.X - p1.X); double y = p1.Y + t * (p2.Y - p1.Y); double d = Math.Abs(y - e.Y); if (d < bd) { bd = d; best = r; }
                }
            if (best >= 0) { Highlight = best; Invalidate(); RowClicked?.Invoke(best); }
        }
    }
}
