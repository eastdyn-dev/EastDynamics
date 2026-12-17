// EastDynamics - lightweight 2-D plotting control: lines, markers, bars, shaded bands, colour-mapped lines
// (track maps coloured by speed), reference lines, legend, nice ticks, box zoom, hover read-out, equal aspect,
// linked x axes, PNG / CSV export. Pure GDI+ so it behaves the same on .NET Framework and Mono.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Windows.Forms;
using EastLap.IO;

namespace EastLap.UI
{
    public enum SeriesStyle { Line, Points, LinePoints, Bars, Step }

    public sealed class Series
    {
        public string Name = ""; public double[] X, Y; public Color Color = Color.Empty; public SeriesStyle Style = SeriesStyle.Line; public float Width = 1.6f; public float MarkerSize = 4;
        public double[] ColorValues; public double CMin = double.NaN, CMax = double.NaN; public bool Dashed; public bool ShowInLegend = true;
        public double[] Y2; // with Y: shaded band between Y and Y2
        public int Alpha = 255;
    }

    public sealed class RefLine { public bool Vertical; public double Value; public Color Color = Color.Gray; public string Label = ""; public bool Dashed = true; }
    public sealed class PlotText { public double X, Y; public string Text; public Color Color = Color.Black; }

    public class PlotControl : Control
    {
        public string Title = "", XLabel = "", YLabel = "", ColorLabel = "";
        public List<Series> Data = new List<Series>(); public List<RefLine> Refs = new List<RefLine>(); public List<PlotText> Texts = new List<PlotText>();
        public bool EqualAspect, LogX, ShowLegend = true, ShowColorBar = true, HideXTitle; public double? FixXMin, FixXMax, FixYMin, FixYMax;
        /// <summary>Category names for a bar chart: x = 0, 1, 2 ... are labelled with these (written upwards under the axis) instead of numbers.</summary>
        public string[] XCategories;
        public event Action<double, double> XRangeChanged;
        /// <summary>Cursor mode: a vertical cursor follows the mouse (or CursorX set by a linked plot) with every series' value at that x.</summary>
        public bool CursorMode; public double? CursorX; public event Action<double?> CursorMoved;
        public string EmptyMessage = "Run an analysis to see results here.";
        double x0, x1, y0, y1; bool zoomed; Point? dragStart; Point dragNow; Point? hover; Rectangle plotRect;
        readonly ContextMenuStrip menu = new ContextMenuStrip();

        public PlotControl()
        {
            DoubleBuffered = true; SetStyle(ControlStyles.ResizeRedraw | ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer, true);
            BackColor = Theme.ChartBg; Font = Theme.PlotFont; MinimumSize = new Size(120, 100); ContextMenuStrip = menu; menu.Renderer = Theme.Renderer();
            menu.Items.Add("Reset zoom", null, (s, e) => ResetZoom());
            menu.Items.Add(new ToolStripSeparator());
            menu.Items.Add("Copy image", null, (s, e) => Export.CopyImage(() => Render(Math.Max(1000, Width), Math.Max(560, Height), 2)));
            menu.Items.Add("Save image (PNG)...", null, (s, e) => Export.SavePng(FindForm(), Export.NameOf(this), () => Render(Math.Max(1200, Width), Math.Max(680, Height), 2)));
            menu.Items.Add("Save data and chart to Excel...", null, (s, e) => Export.SaveExcel(FindForm(), Export.NameOf(this), () => new List<Sheet> { Export.PlotSheet(this, Export.NameOf(this)) }.Where(x => x != null).ToList()));
            menu.Items.Add("Save data (CSV)...", null, (s, e) => SaveCsv());
            menu.Opening += (s, e) => { menu.BackColor = Theme.Surface; foreach (ToolStripItem i in menu.Items) i.ForeColor = Theme.Text; };
            ContextMenuStrip = menu;
        }

        public void Clear() { Data.Clear(); Refs.Clear(); Texts.Clear(); zoomed = false; Invalidate(); }
        public Series Add(string name, double[] x, double[] y, Color? c = null, SeriesStyle st = SeriesStyle.Line, float width = 1.6f)
        {
            var s = new Series { Name = name, X = x, Y = y, Color = c ?? Theme.S(Data.Count(q => q.ShowInLegend)), Style = st, Width = width }; Data.Add(s); Invalidate(); return s;
        }
        public Series Band(string name, double[] x, double[] lo, double[] hi, Color c, int alpha = 60) { var s = new Series { Name = name, X = x, Y = lo, Y2 = hi, Color = c, Alpha = alpha }; Data.Add(s); Invalidate(); return s; }
        public void RefV(double v, string label = "", Color? c = null) { Refs.Add(new RefLine { Vertical = true, Value = v, Label = label, Color = c ?? Color.Gray }); Invalidate(); }
        public void RefH(double v, string label = "", Color? c = null) { Refs.Add(new RefLine { Vertical = false, Value = v, Label = label, Color = c ?? Color.Gray }); Invalidate(); }
        public void ResetZoom() { zoomed = false; Invalidate(); XRangeChanged?.Invoke(double.NaN, double.NaN); }
        public void SetXRange(double a, double b) { if (double.IsNaN(a)) { zoomed = false; Invalidate(); return; } AutoRange(); x0 = a; x1 = b; FitY(); zoomed = true; Invalidate(); }

        double TX(double x) => LogX ? Math.Log10(Math.Max(1e-12, x)) : x;
        void AutoRange()
        {
            double a = double.MaxValue, b = double.MinValue, c = double.MaxValue, d = double.MinValue;
            foreach (var s in Data)
            {
                if (s.X == null || s.Y == null) continue; int n = Math.Min(s.X.Length, s.Y.Length);
                for (int i = 0; i < n; i++)
                {
                    double x = TX(s.X[i]), y = s.Y[i]; if (!Fin(x)) continue;
                    if (Fin(y)) { a = Math.Min(a, x); b = Math.Max(b, x); c = Math.Min(c, y); d = Math.Max(d, y); }
                    if (s.Y2 != null && i < s.Y2.Length && Fin(s.Y2[i])) { c = Math.Min(c, s.Y2[i]); d = Math.Max(d, s.Y2[i]); }
                }
                if (s.Style == SeriesStyle.Bars) { c = Math.Min(c, 0); d = Math.Max(d, 0); }
            }
            foreach (var r in Refs) { if (r.Vertical) { a = Math.Min(a, TX(r.Value)); b = Math.Max(b, TX(r.Value)); } else { c = Math.Min(c, r.Value); d = Math.Max(d, r.Value); } }
            if (a > b) { a = 0; b = 1; c = 0; d = 1; }
            if (b - a < 1e-12) { a -= 0.5; b += 0.5; }
            if (d - c < 1e-12) Flat(ref c, ref d);
            double py = 0.05 * (d - c); x0 = a; x1 = b; y0 = c - py; y1 = d + py;
            if (FixXMin.HasValue) x0 = TX(FixXMin.Value); if (FixXMax.HasValue) x1 = TX(FixXMax.Value); if (FixYMin.HasValue) y0 = FixYMin.Value; if (FixYMax.HasValue) y1 = FixYMax.Value;
            if (Data.Any(s => s.Style == SeriesStyle.Bars)) { var xs = Data.Where(s => s.Style == SeriesStyle.Bars && s.X != null && s.X.Length > 1).SelectMany(s => s.X).OrderBy(q => q).ToArray(); if (xs.Length > 1) { double w = (xs[xs.Length - 1] - xs[0]) / (xs.Length - 1); x0 -= w; x1 += w; } }
        }
        void FitY()
        {
            double c = double.MaxValue, d = double.MinValue;
            foreach (var s in Data) { if (s.X == null || s.Y == null) continue; int n = Math.Min(s.X.Length, s.Y.Length); for (int i = 0; i < n; i++) { double x = TX(s.X[i]); if (x < x0 || x > x1) continue; if (Fin(s.Y[i])) { c = Math.Min(c, s.Y[i]); d = Math.Max(d, s.Y[i]); } } }
            if (c <= d) { if (d - c < 1e-12) Flat(ref c, ref d); double p = 0.05 * (d - c); y0 = c - p; y1 = d + p; }
        }
        static bool Fin(double v) => !double.IsNaN(v) && !double.IsInfinity(v);
        /// <summary>The y range of a constant series: from zero to the value plus 10 % (a flat 80 kW reads as 80 on a 0-88 axis,
        /// not as a line through a 76-84 axis), or +/- 1 around zero.</summary>
        static void Flat(ref double c, ref double d)
        {
            if (c > 0) { d = c * 1.1; c = 0; } else if (d < 0) { c = d * 1.1; d = 0; } else { c = -1; d = 1; }
        }

        static double[] Ticks(double a, double b, int target)
        {
            double span = b - a; if (span <= 0 || !Fin(span)) return new double[0];
            double raw = span / Math.Max(1, target), mag = Math.Pow(10, Math.Floor(Math.Log10(raw))), r = raw / mag;
            double step = (r < 1.5 ? 1 : r < 3 ? 2 : r < 7 ? 5 : 10) * mag; var l = new List<double>();
            for (double t = Math.Ceiling(a / step) * step; t <= b + step * 1e-9; t += step) l.Add(Math.Abs(t) < step * 1e-9 ? 0 : t);
            return l.ToArray();
        }
        static string TickLabel(double v, double step)
        {
            double a = Math.Abs(v); if (a >= 1e5 || (a < 1e-3 && a > 0)) return v.ToString("0.##E+0", CultureInfo.InvariantCulture);
            int dec = step >= 1 ? 0 : (int)Math.Ceiling(-Math.Log10(step) + 1e-9); return v.ToString("F" + Math.Min(6, dec), CultureInfo.InvariantCulture);
        }

        // A plot with a cursor (the postprocessor's, following an animation) repaints many times a second while its data stay
        // the same: the axes and curves are kept as a picture and only the cursor, legend and drag box are drawn over it.
        Bitmap layer; string layerKey; bool emptyLayer;
        /// <summary>Discard the cached picture of the curves (after changing series data in place).</summary>
        public void InvalidateLayer() { layerKey = null; Invalidate(); }
        string LayerKey(int W, int H)
        {
            var sb = new System.Text.StringBuilder();
            sb.Append(W).Append('x').Append(H).Append('|').Append(zoomed);
            if (zoomed) sb.Append(x0).Append(',').Append(x1).Append(',').Append(y0).Append(',').Append(y1);
            sb.Append('|').Append(Title).Append('|').Append(XLabel).Append('|').Append(YLabel).Append('|').Append(LogX).Append(EqualAspect).Append(ShowColorBar).Append(HideXTitle).Append(XCategories == null ? "" : string.Join("\u0001", XCategories))
              .Append(FixXMin).Append(FixXMax).Append(FixYMin).Append(FixYMax).Append('|').Append(Refs.Count).Append('|').Append(Texts.Count);
            foreach (var s in Data)
                sb.Append('|').Append(System.Runtime.CompilerServices.RuntimeHelpers.GetHashCode(s)).Append(s.Name).Append(s.Color.ToArgb()).Append(s.Dashed).Append(s.Alpha).Append(s.Width)
                  .Append(s.Style).Append(s.ShowInLegend).Append(s.X == null ? 0 : System.Runtime.CompilerServices.RuntimeHelpers.GetHashCode(s.X)).Append(',').Append(s.X?.Length ?? 0)
                  .Append(',').Append(s.Y == null ? 0 : System.Runtime.CompilerServices.RuntimeHelpers.GetHashCode(s.Y));
            return sb.ToString();
        }
        protected override void OnPaint(PaintEventArgs e)
        {
            int W = ClientSize.Width, H = ClientSize.Height;
            if (!CursorMode || W < 10 || H < 10) { Draw(e.Graphics, W, H, true); return; }
            var key = LayerKey(W, H);
            if (layer == null || key != layerKey || layer.Width != W || layer.Height != H)
            {
                layer?.Dispose(); layer = new Bitmap(W, H);
                using (var g = Graphics.FromImage(layer)) emptyLayer = !Draw(g, W, H, true, 1);
                layerKey = key;
            }
            e.Graphics.DrawImageUnscaled(layer, 0, 0);
            if (!emptyLayer) Draw(e.Graphics, W, H, true, 2);
        }
        protected override void Dispose(bool disposing) { if (disposing) { layer?.Dispose(); layer = null; } base.Dispose(disposing); }

        public Bitmap Render(int w, int h, float scale = 1)
        {
            w = Math.Max(10, w); h = Math.Max(10, h); var b = new Bitmap((int)(w * scale), (int)(h * scale));
            using (var g = Graphics.FromImage(b)) { g.Clear(Theme.ChartBg); g.ScaleTransform(scale, scale); g.TextRenderingHint = System.Drawing.Text.TextRenderingHint.AntiAliasGridFit; Draw(g, w, h, false); }
            return b;
        }

        /// <summary>part 0: the whole plot; 1: axes and curves only (the cached picture); 2: the overlays only. False when there is nothing to plot.</summary>
        bool Draw(Graphics g, int W, int H, bool interactive, int part = 0)
        {
            g.SmoothingMode = SmoothingMode.AntiAlias; g.TextRenderingHint = System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;
            if (part == 2) { DrawOverlays(g, W, interactive); return true; }
            g.Clear(Theme.ChartBg);
            if (!zoomed) AutoRange();
            bool hasColor = Data.Any(s => s.ColorValues != null) && ShowColorBar;
            float K = Theme.K; int left = (int)(62 * K), right = (int)((hasColor ? 74 : 14) * K), top = (int)((string.IsNullOrEmpty(Title) ? 10 : 28) * K), bottom = (int)((string.IsNullOrEmpty(XLabel) || HideXTitle ? 24 : 40) * K);
            if (XCategories != null && XCategories.Length > 0) bottom += (int)Math.Min(XCategories.Max(c => g.MeasureString(c ?? "", Font).Width) + 6 * K, H * 0.45);
            plotRect = new Rectangle(left, top, Math.Max(10, W - left - right), Math.Max(10, H - top - bottom));
            if (EqualAspect && Data.Count > 0)
            {
                double sx = (x1 - x0) / plotRect.Width, sy = (y1 - y0) / plotRect.Height;
                if (sx > sy) { double c = 0.5 * (y0 + y1), hh = sx * plotRect.Height / 2; y0 = c - hh; y1 = c + hh; } else { double c = 0.5 * (x0 + x1), hw = sy * plotRect.Width / 2; x0 = c - hw; x1 = c + hw; }
            }
            if (!string.IsNullOrEmpty(Title))
            {
                var tsz = g.MeasureString(Title, Theme.PlotTitle); using (var hb = new SolidBrush(Color.Black)) g.DrawString(Title, Theme.PlotTitle, hb, Math.Max(2, plotRect.Left + plotRect.Width / 2 - tsz.Width / 2), 5 * K);
            }
            var xt = Ticks(x0, x1, Math.Max(3, plotRect.Width / 80)); var yt = Ticks(y0, y1, Math.Max(4, plotRect.Height / 38));
            using (var gp = new Pen(Color.FromArgb(190, 190, 190)) { DashStyle = DashStyle.Dot }) using (var tb = new SolidBrush(Color.Black)) using (var tk = new Pen(Color.Black))
            {
                double xs = xt.Length > 1 ? xt[1] - xt[0] : 1, ys = yt.Length > 1 ? yt[1] - yt[0] : 1; float tl = 4 * K;
                if (XCategories != null && XCategories.Length > 0)
                {
                    xt = new double[0];
                    for (int i = 0; i < XCategories.Length; i++)
                    {
                        if (i < x0 - 1e-9 || i > x1 + 1e-9) continue; float px = PX(i); g.DrawLine(tk, px, plotRect.Bottom, px, plotRect.Bottom - tl);
                        var st = g.Save(); g.TranslateTransform(px, plotRect.Bottom + 3 * K); g.RotateTransform(-90); var sz = g.MeasureString(XCategories[i] ?? "", Font);
                        g.DrawString(XCategories[i] ?? "", Font, tb, -sz.Width, -sz.Height / 2); g.Restore(st);
                    }
                }
                foreach (var t in xt) { float px = PX(t); g.DrawLine(gp, px, plotRect.Top, px, plotRect.Bottom); g.DrawLine(tk, px, plotRect.Bottom, px, plotRect.Bottom - tl); g.DrawLine(tk, px, plotRect.Top, px, plotRect.Top + tl); string s = LogX ? FmtLog(t) : TickLabel(t, xs); var sz = g.MeasureString(s, Font); g.DrawString(s, Font, tb, px - sz.Width / 2, plotRect.Bottom + 3); }
                foreach (var t in yt) { float py = PY(t); g.DrawLine(gp, plotRect.Left, py, plotRect.Right, py); g.DrawLine(tk, plotRect.Left, py, plotRect.Left + tl, py); g.DrawLine(tk, plotRect.Right, py, plotRect.Right - tl, py); string s = TickLabel(t, ys); var sz = g.MeasureString(s, Font); g.DrawString(s, Font, tb, plotRect.Left - sz.Width - 3, py - sz.Height / 2); }
            }
            using (var ab = new SolidBrush(Theme.Text))
            {
                if (!string.IsNullOrEmpty(XLabel) && !HideXTitle) { var sz = g.MeasureString(XLabel, Font); g.DrawString(XLabel, Font, ab, plotRect.Left + plotRect.Width / 2 - sz.Width / 2, H - sz.Height - 2); }
                if (!string.IsNullOrEmpty(YLabel)) { var st = g.Save(); g.TranslateTransform(10, plotRect.Top + plotRect.Height / 2); g.RotateTransform(-90); var sz = g.MeasureString(YLabel, Font); g.DrawString(YLabel, Font, ab, -sz.Width / 2, -6); g.Restore(st); }
            }
            using (var bp = new Pen(Color.Black)) g.DrawRectangle(bp, plotRect);
            if (Data.Count == 0 || Data.All(s => s.X == null || s.X.Length == 0))
            {
                var sz = g.MeasureString(EmptyMessage, Theme.UiFont); using (var mb = new SolidBrush(Theme.Muted)) g.DrawString(EmptyMessage, Theme.UiFont, mb, plotRect.Left + plotRect.Width / 2 - sz.Width / 2, plotRect.Top + plotRect.Height / 2 - 8); return false;
            }
            var clip = g.Clip; g.SetClip(plotRect);
            foreach (var s in Data.Where(q => q.Y2 != null)) DrawBand(g, s);
            foreach (var r in Refs)
                using (var p = new Pen(r.Color, 1f) { DashStyle = r.Dashed ? DashStyle.Dash : DashStyle.Solid })
                {
                    if (r.Vertical) { float px = PX(TX(r.Value)); g.DrawLine(p, px, plotRect.Top, px, plotRect.Bottom); if (r.Label != "") using (var lb = new SolidBrush(r.Color)) g.DrawString(r.Label, Font, lb, px + 2, plotRect.Top + 2); }
                    else { float py = PY(r.Value); g.DrawLine(p, plotRect.Left, py, plotRect.Right, py); if (r.Label != "") using (var lb = new SolidBrush(r.Color)) g.DrawString(r.Label, Font, lb, plotRect.Left + 4, py - 14); }
                }
            foreach (var s in Data.Where(q => q.Y2 == null)) DrawSeries(g, s);
            foreach (var t in Texts) using (var lb = new SolidBrush(t.Color.ToArgb() == Color.Black.ToArgb() ? Theme.Text : t.Color)) g.DrawString(t.Text, Font, lb, PX(TX(t.X)) + 3, PY(t.Y) - 6);
            g.Clip = clip;
            if (hasColor) DrawColorBar(g, W);
            if (part == 0) DrawOverlays(g, W, interactive);
            return true;
        }
        void DrawOverlays(Graphics g, int W, bool interactive)
        {
            // with a cursor the readout names every series in its colour, so it stands in for the legend
            if (ShowLegend && !(CursorMode && interactive && CursorX.HasValue && px0In())) DrawLegend(g);
            if (interactive && dragStart.HasValue)
            {
                var r = Rect(dragStart.Value, dragNow); using (var b = new SolidBrush(Color.FromArgb(40, Theme.Accent))) g.FillRectangle(b, r); using (var rp = new Pen(Theme.Accent)) g.DrawRectangle(rp, r);
            }
            if (CursorMode) { if (interactive && CursorX.HasValue) DrawCursor(g); }
            else if (interactive && hover.HasValue && plotRect.Contains(hover.Value)) DrawHover(g);
        }
        static double At(Series s, double x)
        {
            int n = Math.Min(s.X.Length, s.Y.Length); if (n == 0) return double.NaN;
            int lo = 0, hi = n - 1; if (x <= s.X[0]) return s.Y[0]; if (x >= s.X[n - 1]) return s.Y[n - 1];
            while (hi - lo > 1) { int m = (lo + hi) / 2; if (s.X[m] <= x) lo = m; else hi = m; }
            double t = (x - s.X[lo]) / Math.Max(1e-12, s.X[hi] - s.X[lo]); return s.Y[lo] + t * (s.Y[hi] - s.Y[lo]);
        }
        bool px0In() { float px = PX(TX(CursorX.Value)); return px >= plotRect.Left && px <= plotRect.Right && Data.Any(q => q.X != null && q.Y != null && q.Y2 == null && q.ShowInLegend && q.X.Length > 1 && q.Style != SeriesStyle.Points); }
        void DrawCursor(Graphics g)
        {
            double x = CursorX.Value; float px = PX(TX(x)); if (px < plotRect.Left || px > plotRect.Right) return;
            using (var p = new Pen(Color.FromArgb(170, Theme.Text), 1f) { DashStyle = DashStyle.Dot }) g.DrawLine(p, px, plotRect.Top, px, plotRect.Bottom);
            var items = Data.Where(q => q.X != null && q.Y != null && q.Y2 == null && q.ShowInLegend && q.X.Length > 1 && q.Style != SeriesStyle.Points).ToList(); if (items.Count == 0) return;
            var lines = new List<(string t, Color c)> { ($"x {Core.Fmt.G(x, 5)}", Theme.Text) };
            foreach (var s in items) { double y = At(s, x); if (!Fin(y)) continue; float py = PY(y); using (var b = new SolidBrush(s.Color)) g.FillEllipse(b, px - 3, py - 3, 6, 6); lines.Add(($"{s.Name}: {Core.Fmt.G(y, 5)}", s.Color)); }
            float lh = Font.GetHeight(g) + 1, w = lines.Max(l => g.MeasureString(l.t, Font).Width) + 8, h = lines.Count * lh + 4;
            float bx = px + 10 + w > plotRect.Right ? px - 10 - w : px + 10, by = plotRect.Top + 4;
            bx = Math.Max(plotRect.Left + 2, Math.Min(plotRect.Right - w - 2, bx));
            using (var bg = new SolidBrush(Color.FromArgb(248, Theme.TipBg))) g.FillRectangle(bg, bx, by, w, h); using (var lp = new Pen(Color.Black)) g.DrawRectangle(lp, bx, by, w, h);
            for (int i = 0; i < lines.Count; i++) using (var tb = new SolidBrush(lines[i].c)) g.DrawString(lines[i].t, Font, tb, bx + 4, by + 2 + i * lh);
        }
        static string FmtLog(double t) { double v = Math.Pow(10, t); return v >= 1 ? v.ToString("0.##", CultureInfo.InvariantCulture) : v.ToString("0.###", CultureInfo.InvariantCulture); }
        float PX(double x) => (float)(plotRect.Left + (x - x0) / (x1 - x0) * plotRect.Width);
        float PY(double y) => (float)(plotRect.Bottom - (y - y0) / (y1 - y0) * plotRect.Height);
        double DX(int px) => x0 + (px - plotRect.Left) / (double)plotRect.Width * (x1 - x0);
        double DY(int py) => y0 + (plotRect.Bottom - py) / (double)plotRect.Height * (y1 - y0);
        static Rectangle Rect(Point a, Point b) => new Rectangle(Math.Min(a.X, b.X), Math.Min(a.Y, b.Y), Math.Abs(a.X - b.X), Math.Abs(a.Y - b.Y));

        void DrawBand(Graphics g, Series s)
        {
            int n = Math.Min(s.X.Length, Math.Min(s.Y.Length, s.Y2.Length)); var pts = new List<PointF>();
            for (int i = 0; i < n; i++) if (Fin(s.Y[i]) && Fin(s.Y2[i])) pts.Add(new PointF(PX(TX(s.X[i])), PY(s.Y[i])));
            for (int i = n - 1; i >= 0; i--) if (Fin(s.Y[i]) && Fin(s.Y2[i])) pts.Add(new PointF(PX(TX(s.X[i])), PY(s.Y2[i])));
            if (pts.Count >= 3) using (var b = new SolidBrush(Color.FromArgb(s.Alpha, s.Color))) g.FillPolygon(b, pts.ToArray());
        }

        void DrawSeries(Graphics g, Series s)
        {
            if (s.X == null || s.Y == null) return; int n = Math.Min(s.X.Length, s.Y.Length); if (n == 0) return;
            var col = Color.FromArgb(s.Alpha, s.Color);
            double cmin = s.CMin, cmax = s.CMax;
            if (s.ColorValues != null && (double.IsNaN(cmin) || double.IsNaN(cmax))) { var v = s.ColorValues.Where(Fin).ToArray(); if (v.Length > 0) { cmin = v.Min(); cmax = v.Max(); } }
            using (var pen = new Pen(col, s.Width) { DashStyle = s.Dashed ? DashStyle.Dash : DashStyle.Solid, LineJoin = LineJoin.Round })
            using (var br = new SolidBrush(col))
            {
                if (s.Style == SeriesStyle.Bars)
                {
                    double w = n > 1 ? Math.Abs(TX(s.X[n - 1]) - TX(s.X[0])) / (n - 1) * 0.8 : 1;
                    for (int i = 0; i < n; i++) { if (!Fin(s.Y[i])) continue; float xa = PX(TX(s.X[i]) - w / 2), xb = PX(TX(s.X[i]) + w / 2), ya = PY(Math.Max(0, s.Y[i])), yb = PY(Math.Min(0, s.Y[i])); var bb = s.ColorValues != null ? new SolidBrush(Theme.Map((s.ColorValues[i] - cmin) / Math.Max(1e-12, cmax - cmin))) : br; g.FillRectangle(bb, xa, ya, Math.Max(1, xb - xa), Math.Max(1, yb - ya)); if (bb != br) bb.Dispose(); }
                    return;
                }
                if (s.Style != SeriesStyle.Points)
                {
                    // decimate dense series to ~2 points per pixel column (min/max envelope)
                    var seg = new List<PointF>(); int step = Math.Max(1, n / Math.Max(200, plotRect.Width * 2));
                    for (int i = 0; i < n; i += step)
                    {
                        double x = TX(s.X[i]), y = s.Y[i];
                        if (!Fin(x) || !Fin(y)) { Flush(g, pen, seg); continue; }
                        var pt = new PointF(PX(x), PY(y));
                        if (s.ColorValues != null && seg.Count > 0) { using (var cp = new Pen(Theme.Map((s.ColorValues[i] - cmin) / Math.Max(1e-12, cmax - cmin)), s.Width)) g.DrawLine(cp, seg[seg.Count - 1], pt); seg.Clear(); seg.Add(pt); continue; }
                        if (s.Style == SeriesStyle.Step && seg.Count > 0) seg.Add(new PointF(pt.X, seg[seg.Count - 1].Y));
                        seg.Add(pt);
                    }
                    if (s.ColorValues == null) Flush(g, pen, seg);
                }
                if (s.Style == SeriesStyle.Points || s.Style == SeriesStyle.LinePoints)
                {
                    float r = s.MarkerSize; int step = Math.Max(1, n / 6000);
                    for (int i = 0; i < n; i += step)
                    {
                        double x = TX(s.X[i]), y = s.Y[i]; if (!Fin(x) || !Fin(y)) continue;
                        var b = s.ColorValues != null ? new SolidBrush(Theme.Map((s.ColorValues[i] - cmin) / Math.Max(1e-12, cmax - cmin))) : br;
                        g.FillEllipse(b, PX(x) - r / 2, PY(y) - r / 2, r, r); if (b != br) b.Dispose();
                    }
                }
            }
        }
        static void Flush(Graphics g, Pen p, List<PointF> seg) { if (seg.Count >= 2) g.DrawLines(p, seg.ToArray()); seg.Clear(); }

        void DrawLegend(Graphics g)
        {
            var items = Data.Where(s => s.ShowInLegend && !string.IsNullOrEmpty(s.Name)).ToList(); if (items.Count == 0 || (items.Count == 1 && Data.Count == 1 && items[0].ColorValues != null)) return;
            float lh = Font.GetHeight(g) + 2; float w = items.Max(s => g.MeasureString(s.Name, Font).Width) + 28 * Theme.K, h = items.Count * lh + 6; float x = plotRect.Right - w - 6, y = plotRect.Top + 6;
            // the corner where the box hides the fewest data points (top right wins a tie)
            int best = int.MaxValue;
            foreach (var (cx, cy) in new[] { (plotRect.Right - w - 6, plotRect.Top + 6f), (plotRect.Left + 6f, plotRect.Top + 6f), (plotRect.Right - w - 6, plotRect.Bottom - h - 6), (plotRect.Left + 6f, plotRect.Bottom - h - 6) })
            {
                var box = new RectangleF(cx, cy, w, h); int hidden = 0;
                foreach (var q in Data)
                {
                    if (q.X == null || q.Y == null) continue; int n = Math.Min(q.X.Length, q.Y.Length), step = Math.Max(1, n / 400);
                    for (int i = 0; i < n; i += step) { double tx = TX(q.X[i]); if (Fin(tx) && Fin(q.Y[i]) && box.Contains(PX(tx), PY(q.Y[i]))) hidden++; }
                }
                if (hidden < best) { best = hidden; x = cx; y = cy; }
                if (hidden == 0) break;
            }
            using (var bg = new SolidBrush(Color.FromArgb(240, 255, 255, 255))) g.FillRectangle(bg, x, y, w, h); using (var lp = new Pen(Color.Black)) g.DrawRectangle(lp, x, y, w, h);
            for (int i = 0; i < items.Count; i++)
            {
                var s = items[i]; float yy = y + 4 + i * lh;
                using (var p = new Pen(Color.FromArgb(Math.Max(120, s.Alpha), s.Color), s.Y2 != null ? 7 : 2.2f) { DashStyle = s.Dashed ? DashStyle.Dash : DashStyle.Solid }) g.DrawLine(p, x + 4, yy + 7, x + 20, yy + 7);
                using (var tb = new SolidBrush(Theme.Text)) g.DrawString(s.Name, Font, tb, x + 23 * Theme.K, yy);
            }
        }
        void DrawColorBar(Graphics g, int W)
        {
            var s = Data.First(q => q.ColorValues != null); var v = s.ColorValues.Where(Fin).ToArray(); if (v.Length == 0) return;
            double a = double.IsNaN(s.CMin) ? v.Min() : s.CMin, b = double.IsNaN(s.CMax) ? v.Max() : s.CMax;
            int x = plotRect.Right + 10, h = plotRect.Height;
            for (int i = 0; i < h; i++) using (var p = new Pen(Theme.Map(1 - i / (double)h))) g.DrawLine(p, x, plotRect.Top + i, x + 12, plotRect.Top + i);
            using (var bp = new Pen(Theme.Border)) g.DrawRectangle(bp, x, plotRect.Top, 12, h);
            using (var tb = new SolidBrush(Theme.Text))
            {
                g.DrawString(Core.Fmt.G(b, 3), Font, tb, x + 14, plotRect.Top - 2); g.DrawString(Core.Fmt.G(a, 3), Font, tb, x + 14, plotRect.Bottom - 12);
                if (ColorLabel != "") { var st = g.Save(); g.TranslateTransform(x + 50, plotRect.Top + h / 2); g.RotateTransform(-90); var sz = g.MeasureString(ColorLabel, Font); g.DrawString(ColorLabel, Font, tb, -sz.Width / 2, -6); g.Restore(st); }
            }
        }
        void DrawHover(Graphics g)
        {
            var hp = hover.Value; double best = 20 * 20; Series bs = null; int bi = -1;
            foreach (var s in Data)
            {
                if (s.X == null || s.Y == null || s.Y2 != null) continue; int n = Math.Min(s.X.Length, s.Y.Length); int step = Math.Max(1, n / 20000);
                for (int i = 0; i < n; i += step) { double x = TX(s.X[i]), y = s.Y[i]; if (!Fin(x) || !Fin(y)) continue; float dx = PX(x) - hp.X, dy = PY(y) - hp.Y; double d = dx * dx + dy * dy; if (d < best) { best = d; bs = s; bi = i; } }
            }
            string txt; PointF at;
            if (bs != null)
            {
                txt = $"{(bs.Name == "" ? "" : bs.Name + ": ")}x {Core.Fmt.G(bs.X[bi], 5)}, y {Core.Fmt.G(bs.Y[bi], 5)}" + (bs.ColorValues != null ? $", {ColorLabel} {Core.Fmt.G(bs.ColorValues[bi], 4)}" : "");
                at = new PointF(PX(TX(bs.X[bi])), PY(bs.Y[bi])); using (var db = new SolidBrush(Theme.Text)) g.FillEllipse(db, at.X - 3, at.Y - 3, 6, 6);
            }
            else { txt = $"x {Core.Fmt.G(LogX ? Math.Pow(10, DX(hp.X)) : DX(hp.X), 5)}, y {Core.Fmt.G(DY(hp.Y), 5)}"; at = hp; }
            var sz = g.MeasureString(txt, Font); float tx = Math.Min(at.X + 8, plotRect.Right - sz.Width - 4), ty = Math.Max(plotRect.Top + 2, at.Y - sz.Height - 6);
            using (var bg = new SolidBrush(Color.FromArgb(240, Theme.TipBg))) g.FillRectangle(bg, tx - 2, ty - 1, sz.Width + 4, sz.Height + 2);
            using (var bp = new Pen(Color.Black)) g.DrawRectangle(bp, tx - 2, ty - 1, sz.Width + 4, sz.Height + 2); using (var tb = new SolidBrush(Theme.Text)) g.DrawString(txt, Font, tb, tx, ty);
        }

        protected override void OnMouseDown(MouseEventArgs e) { base.OnMouseDown(e); if (e.Button == MouseButtons.Left && plotRect.Contains(e.Location)) { dragStart = e.Location; dragNow = e.Location; } }
        protected override void OnMouseMove(MouseEventArgs e)
        {
            base.OnMouseMove(e); hover = e.Location; if (dragStart.HasValue) dragNow = e.Location;
            if (CursorMode && plotRect.Contains(e.Location)) { var x = DX(e.X); CursorX = LogX ? Math.Pow(10, x) : x; CursorMoved?.Invoke(CursorX); }
            Invalidate();
        }
        protected override void OnMouseLeave(EventArgs e) { base.OnMouseLeave(e); hover = null; Invalidate(); }
        protected override void OnMouseUp(MouseEventArgs e)
        {
            base.OnMouseUp(e);
            if (dragStart.HasValue && e.Button == MouseButtons.Left)
            {
                var r = Rect(dragStart.Value, e.Location); dragStart = null;
                if (r.Width > 6 && r.Height > 6)
                {
                    double nx0 = DX(r.Left), nx1 = DX(r.Right), ny0 = DY(r.Bottom), ny1 = DY(r.Top); x0 = nx0; x1 = nx1; y0 = ny0; y1 = ny1; zoomed = true;
                    XRangeChanged?.Invoke(LogX ? Math.Pow(10, x0) : x0, LogX ? Math.Pow(10, x1) : x1);
                }
                else if (r.Width > 6) { x0 = DX(r.Left); x1 = DX(r.Right); FitY(); zoomed = true; XRangeChanged?.Invoke(x0, x1); }
                Invalidate();
            }
        }
        protected override void OnMouseDoubleClick(MouseEventArgs e) { base.OnMouseDoubleClick(e); ResetZoom(); }

        void SavePng()
        {
            using (var d = new SaveFileDialog { Filter = "PNG image|*.png", FileName = (Title == "" ? "plot" : Title).Replace("/", "-") + ".png" })
                if (d.ShowDialog() == DialogResult.OK) using (var b = Render(Math.Max(1200, Width), Math.Max(700, Height))) b.Save(d.FileName, System.Drawing.Imaging.ImageFormat.Png);
        }
        void SaveCsv()
        {
            using (var d = new SaveFileDialog { Filter = "CSV|*.csv", FileName = (Title == "" ? "plot" : Title).Replace("/", "-") + ".csv" })
            {
                if (d.ShowDialog() != DialogResult.OK) return;
                var sb = new StringBuilder();
                foreach (var s in Data) { if (s.X == null) continue; sb.AppendLine($"# {s.Name}"); sb.AppendLine($"{XLabel},{(s.Y2 != null ? "lower,upper" : YLabel)}"); for (int i = 0; i < Math.Min(s.X.Length, s.Y.Length); i++) sb.AppendLine(string.Join(",", new[] { s.X[i], s.Y[i] }.Concat(s.Y2 != null ? new[] { s.Y2[i] } : new double[0]).Select(v => v.ToString("R", CultureInfo.InvariantCulture)))); }
                File.WriteAllText(d.FileName, sb.ToString());
            }
        }
    }

    /// <summary>Heat map of Z[ny, nx] over (xs, ys) with a colour bar and hover read-out.</summary>
    public sealed class HeatMap : Control
    {
        public double[] Xs, Ys; public double[,] Z; public string Title = "", XLabel = "", YLabel = "", ZLabel = ""; public bool Diverging; public (double x, double y)? Marker;
        Point? hover; Rectangle pr;
        public HeatMap() { DoubleBuffered = true; SetStyle(ControlStyles.ResizeRedraw | ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer, true); BackColor = Theme.ChartBg; Font = Theme.PlotFont; ContextMenuStrip = Export.ChartMenu(this, () => Export.HeatSheet(this)); }
        protected override void OnMouseMove(MouseEventArgs e) { hover = e.Location; Invalidate(); }
        protected override void OnMouseLeave(EventArgs e) { hover = null; Invalidate(); }
        protected override void OnPaint(PaintEventArgs e) { using (var TB = new SolidBrush(Theme.Text)) using (var GP = new Pen(Color.Black)) PaintMap(e.Graphics, TB, GP); }
        void PaintMap(Graphics g, SolidBrush TB, Pen GP)
        {
            g.Clear(Theme.ChartBg); g.SmoothingMode = SmoothingMode.AntiAlias;
            float K = Theme.K; pr = new Rectangle((int)(62 * K), (int)(28 * K), Math.Max(10, Width - (int)(142 * K)), Math.Max(10, Height - (int)(70 * K)));
            using (var hb = new SolidBrush(Theme.Heading)) g.DrawString(Title, Theme.PlotTitle, hb, 62, 6);
            if (Z == null || Xs == null || Ys == null) { using (var mb = new SolidBrush(Theme.Muted)) g.DrawString("Run a map to see results here.", Theme.UiFont, mb, pr.Left + 20, pr.Top + 20); return; }
            int nx = Xs.Length, ny = Ys.Length; double zmin = double.MaxValue, zmax = double.MinValue;
            foreach (var v in Z) if (!double.IsNaN(v)) { zmin = Math.Min(zmin, v); zmax = Math.Max(zmax, v); }
            if (zmin > zmax) return; double amax = Math.Max(Math.Abs(zmin), Math.Abs(zmax));
            float cw = pr.Width / (float)nx, ch = pr.Height / (float)ny;
            for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++)
                {
                    double v = Z[j, i]; var c = Diverging ? Theme.Diverging(amax > 0 ? v / amax : 0) : Theme.Map((v - zmin) / Math.Max(1e-12, zmax - zmin));
                    using (var b = new SolidBrush(c)) g.FillRectangle(b, pr.Left + i * cw, pr.Bottom - (j + 1) * ch, cw + 1, ch + 1);
                    if (cw > 34 && ch > 14) { var s = Core.Fmt.G(v, 3); var sz = g.MeasureString(s, Font); var lum = c.R * 0.3 + c.G * 0.59 + c.B * 0.11; g.DrawString(s, Font, lum < 130 ? Brushes.White : Brushes.Black, pr.Left + i * cw + cw / 2 - sz.Width / 2, pr.Bottom - (j + 1) * ch + ch / 2 - sz.Height / 2); }
                }
            g.DrawRectangle(GP, pr);
            for (int i = 0; i < nx; i += Math.Max(1, nx / 8)) { var s = Core.Fmt.G(Xs[i], 4); g.DrawString(s, Font, TB, pr.Left + i * cw + cw / 2 - g.MeasureString(s, Font).Width / 2, pr.Bottom + 3); }
            for (int j = 0; j < ny; j += Math.Max(1, ny / 8)) { var s = Core.Fmt.G(Ys[j], 4); g.DrawString(s, Font, TB, pr.Left - g.MeasureString(s, Font).Width - 3, pr.Bottom - (j + 0.5f) * ch - 6); }
            g.DrawString(XLabel, Font, TB, pr.Left + pr.Width / 2 - g.MeasureString(XLabel, Font).Width / 2, Height - 16);
            { var st = g.Save(); g.TranslateTransform(10, pr.Top + pr.Height / 2); g.RotateTransform(-90); g.DrawString(YLabel, Font, TB, -g.MeasureString(YLabel, Font).Width / 2, -6); g.Restore(st); }
            int x = pr.Right + 10;
            for (int i = 0; i < pr.Height; i++) { double t = 1 - i / (double)pr.Height; using (var p = new Pen(Diverging ? Theme.Diverging(2 * t - 1) : Theme.Map(t))) g.DrawLine(p, x, pr.Top + i, x + 12, pr.Top + i); }
            g.DrawString(Core.Fmt.G(Diverging ? amax : zmax, 3), Font, TB, x + 14, pr.Top - 2); g.DrawString(Core.Fmt.G(Diverging ? -amax : zmin, 3), Font, TB, x + 14, pr.Bottom - 12);
            { var st = g.Save(); g.TranslateTransform(x + 56, pr.Top + pr.Height / 2); g.RotateTransform(-90); g.DrawString(ZLabel, Font, TB, -g.MeasureString(ZLabel, Font).Width / 2, -6); g.Restore(st); }
            if (Marker.HasValue)
            {
                double fx = (Marker.Value.x - Xs[0]) / Math.Max(1e-12, Xs[nx - 1] - Xs[0]), fy = (Marker.Value.y - Ys[0]) / Math.Max(1e-12, Ys[ny - 1] - Ys[0]);
                float mx = pr.Left + (float)(fx * (nx - 1) + 0.5) * cw, my = pr.Bottom - (float)(fy * (ny - 1) + 0.5) * ch; using (var mp = new Pen(Theme.Text, 2)) g.DrawEllipse(mp, mx - 6, my - 6, 12, 12);
            }
            if (hover.HasValue && pr.Contains(hover.Value))
            {
                int i = Math.Min(nx - 1, (int)((hover.Value.X - pr.Left) / cw)), j = Math.Min(ny - 1, (int)((pr.Bottom - hover.Value.Y) / ch));
                var s = $"{XLabel} {Core.Fmt.G(Xs[i], 4)}, {YLabel} {Core.Fmt.G(Ys[j], 4)}: {Core.Fmt.G(Z[j, i], 4)}"; var sz = g.MeasureString(s, Font);
                using (var hb = new SolidBrush(Theme.Input)) g.FillRectangle(hb, hover.Value.X + 8, hover.Value.Y - 20, sz.Width + 4, sz.Height + 2); g.DrawString(s, Font, TB, hover.Value.X + 10, hover.Value.Y - 19);
            }
        }
    }
}
