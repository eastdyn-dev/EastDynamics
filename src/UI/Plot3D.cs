// EastDynamics - simple 3-D line chart (orbit with the mouse, wheel to zoom, double-click to reset): used for the
// 3-D yaw moment diagram (ay, Cn, speed). Exports PNG and the line data to Excel like every other chart.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Linq;
using System.Windows.Forms;
using EastLap.Core;
using EastLap.IO;

namespace EastLap.UI
{
    public sealed class Plot3D : Control
    {
        public sealed class Line3 { public string Name = ""; public double[] X, Y, Z; public Color Color; public float Width = 1.2f; public bool Dashed; public int Alpha = 255; public bool InLegend = true; }
        public List<Line3> Lines = new List<Line3>();
        public string Title = "", XLabel = "x", YLabel = "y", ZLabel = "z", EmptyMessage = "Run an analysis to see results here.";
        public double Azimuth = -55, Elevation = 25, Zoom = 1;
        Point? drag; double az0, el0;
        public Plot3D()
        {
            DoubleBuffered = true; SetStyle(ControlStyles.ResizeRedraw | ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer, true);
            BackColor = Theme.ChartBg; Font = Theme.Small;
            ContextMenuStrip = Export.ChartMenu(this, () => DataSheet(), ("Reset view", () => { Azimuth = -55; Elevation = 25; Zoom = 1; Invalidate(); }), ("Front view (ay - Cn, all speeds overlaid)", () => { Azimuth = 0; Elevation = 0; Invalidate(); }), ("Top view (ay - speed)", () => { Azimuth = 0; Elevation = 89; Invalidate(); }));
        }
        public void Clear() { Lines.Clear(); Invalidate(); }

        public Sheet DataSheet()
        {
            if (Lines.Count == 0) return null; var s = new Sheet(string.IsNullOrEmpty(Title) ? "3-D chart" : (Title.Length > 28 ? Title.Substring(0, 28) : Title)) { NavyHeader = true };
            s.SetRow(0, "Line", XLabel, YLabel, ZLabel); int r = 1;
            foreach (var l in Lines) for (int i = 0; i < l.X.Length; i++) s.SetRow(r++, l.Name, l.X[i], l.Y[i], l.Z[i]);
            return s;
        }

        protected override void OnMouseDown(MouseEventArgs e) { if (e.Button == MouseButtons.Left) { drag = e.Location; az0 = Azimuth; el0 = Elevation; } base.OnMouseDown(e); }
        protected override void OnMouseMove(MouseEventArgs e) { if (drag.HasValue) { Azimuth = az0 + (e.X - drag.Value.X) * 0.5; Elevation = Stats.Clamp(el0 + (e.Y - drag.Value.Y) * 0.4, -89, 89); Invalidate(); } }
        protected override void OnMouseUp(MouseEventArgs e) { drag = null; }
        protected override void OnMouseWheel(MouseEventArgs e) { Zoom = Stats.Clamp(Zoom * (e.Delta > 0 ? 1.1 : 1 / 1.1), 0.3, 5); Invalidate(); }
        protected override void OnDoubleClick(EventArgs e) { Azimuth = -55; Elevation = 25; Zoom = 1; Invalidate(); }

        (double lo, double hi) Range(Func<Line3, double[]> sel)
        {
            var v = Lines.SelectMany(l => sel(l)).Where(Stats.Finite).ToList(); if (v.Count == 0) return (0, 1);
            double lo = v.Min(), hi = v.Max(); if (hi - lo < 1e-9) { lo -= 0.5; hi += 0.5; } double p = 0.04 * (hi - lo); return (lo - p, hi + p);
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            var g = e.Graphics; g.SmoothingMode = SmoothingMode.AntiAlias; g.Clear(Theme.ChartBg); const TextFormatFlags np = TextFormatFlags.NoPrefix;
            TextRenderer.DrawText(g, Title, Theme.Bold, new Point(Theme.Px(10), Theme.Px(6)), Theme.Heading, np);
            if (Lines.Count == 0) { TextRenderer.DrawText(g, EmptyMessage, Theme.UiFont, ClientRectangle, Theme.Muted, TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter | np); return; }
            var rx = Range(l => l.X); var ry = Range(l => l.Y); var rz = Range(l => l.Z);
            double a = Azimuth * Geo.Deg, el = Elevation * Geo.Deg, ca = Math.Cos(a), sa = Math.Sin(a), ce = Math.Cos(el), se = Math.Sin(el);
            int legendW = Theme.Px(170); var area = new Rectangle(Theme.Px(10), Theme.Px(30), Math.Max(50, Width - legendW - Theme.Px(20)), Math.Max(50, Height - Theme.Px(40)));
            double scale = 0.36 * Math.Min(area.Width, area.Height) * Zoom; double cx = area.Left + area.Width / 2.0, cy = area.Top + area.Height / 2.0;
            // world: horizontal = X data (ay), depth = Z data (speed), up = Y data (Cn); each normalised to [-1, 1]
            Func<double, double, double, PointF> Pt = (xd, zd, yd) =>
            {
                double X = 2 * (xd - rx.lo) / (rx.hi - rx.lo) - 1, D = 2 * (zd - rz.lo) / (rz.hi - rz.lo) - 1, U = 2 * (yd - ry.lo) / (ry.hi - ry.lo) - 1;
                double xr = X * ca - D * sa, dr = X * sa + D * ca; double up = U * ce - dr * se;
                return new PointF((float)(cx + scale * xr), (float)(cy - scale * up));
            };
            // box and ticks (Pt takes x data, z data, y data)
            using (var bp = new Pen(Theme.GridLine))
            {
                double[] xs = { rx.lo, rx.hi }, zs = { rz.lo, rz.hi }, ys = { ry.lo, ry.hi };
                foreach (var x in xs) foreach (var z in zs) g.DrawLine(bp, Pt(x, z, ys[0]), Pt(x, z, ys[1]));
                foreach (var x in xs) foreach (var y in ys) g.DrawLine(bp, Pt(x, zs[0], y), Pt(x, zs[1], y));
                foreach (var z in zs) foreach (var y in ys) g.DrawLine(bp, Pt(xs[0], z, y), Pt(xs[1], z, y));
            }
            void Ticks(double lo, double hi, Func<double, PointF> at, string fmt)
            {
                double span = hi - lo, step = Math.Pow(10, Math.Floor(Math.Log10(span / 4))); foreach (var m in new[] { 1, 2, 5, 10 }) if (span / (step * m) <= 6) { step *= m; break; }
                for (double t = Math.Ceiling(lo / step) * step; t <= hi; t += step) { var p = at(t); TextRenderer.DrawText(g, t.ToString(fmt), Theme.Small, new Point((int)p.X + 2, (int)p.Y), Theme.Muted, np); }
            }
            Ticks(rx.lo, rx.hi, t => Pt(t, rz.lo, ry.lo), "0.0#"); Ticks(rz.lo, rz.hi, t => Pt(rx.hi, t, ry.lo), "0.#"); Ticks(ry.lo, ry.hi, t => Pt(rx.lo, rz.lo, t), "0.0##");
            var xl = Pt(0.5 * (rx.lo + rx.hi), rz.lo, ry.lo); TextRenderer.DrawText(g, XLabel, Theme.Bold, new Point((int)xl.X - 30, (int)xl.Y + Theme.Px(14)), Theme.Text, np);
            var zl2 = Pt(rx.hi, 0.5 * (rz.lo + rz.hi), ry.lo); TextRenderer.DrawText(g, ZLabel, Theme.Bold, new Point(Math.Min(Width - Theme.Px(90), (int)zl2.X + Theme.Px(24)), (int)zl2.Y), Theme.Text, np);
            var yl = Pt(rx.lo, rz.lo, ry.hi); TextRenderer.DrawText(g, YLabel, Theme.Bold, new Point(Math.Max(2, (int)yl.X - 20), Math.Max(Theme.Px(24), (int)yl.Y - Theme.Px(18))), Theme.Text, np);
            // zero plane outline (Y = 0, i.e. Cn = 0) to read balance
            if (ry.lo < 0 && ry.hi > 0) using (var zp = new Pen(Color.FromArgb(120, Theme.Muted)) { DashStyle = DashStyle.Dash }) g.DrawPolygon(zp, new[] { Pt(rx.lo, rz.lo, 0), Pt(rx.hi, rz.lo, 0), Pt(rx.hi, rz.hi, 0), Pt(rx.lo, rz.hi, 0) });
            foreach (var l in Lines)
            {
                var pts = new List<PointF>();
                for (int i = 0; i < l.X.Length; i++) { if (!Stats.Finite(l.X[i]) || !Stats.Finite(l.Y[i]) || !Stats.Finite(l.Z[i])) { Flush(); continue; } pts.Add(Pt(l.X[i], l.Z[i], l.Y[i])); }
                Flush();
                void Flush() { if (pts.Count > 1) using (var p = new Pen(Color.FromArgb(l.Alpha, l.Color), Theme.Px(1) * l.Width) { DashStyle = l.Dashed ? DashStyle.Dash : DashStyle.Solid }) g.DrawLines(p, pts.ToArray()); pts.Clear(); }
            }
            // legend
            int ly = Theme.Px(34), lx = Width - legendW;
            foreach (var l in Lines.Where(q => q.InLegend && q.Name != "").GroupBy(q => q.Name).Select(q => q.First()).Take(24))
            {
                using (var p = new Pen(l.Color, 2.5f) { DashStyle = l.Dashed ? DashStyle.Dash : DashStyle.Solid }) g.DrawLine(p, lx, ly + 7, lx + Theme.Px(18), ly + 7);
                TextRenderer.DrawText(g, l.Name, Theme.Small, new Point(lx + Theme.Px(22), ly), Theme.Text, np); ly += Theme.Px(16);
            }
            TextRenderer.DrawText(g, "drag to rotate, wheel to zoom, double-click to reset", Theme.Small, new Point(Theme.Px(10), Height - Theme.Px(18)), Theme.Muted, np);
        }
    }
}
