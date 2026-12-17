// EastDynamics - the track view of the Track tab and the track builder: the course in plan (Flat) or in perspective (3-D)
// on the viewport background - the corridor between the edges, the centre line, the raw points, the cones (struck cones in
// red), the start line, the sectors, the racing line coloured by speed, the wind, and a cursor shared with the traces.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Globalization;
using System.Linq;
using System.Windows.Forms;
using EastLap.Core;
using EastLap.Dynamics;

namespace EastLap.UI
{
    public sealed class TrackView : Control
    {
        public Track Track; public string Title = "", Sub = "", Message = "";
        /// <summary>Sector split stations (m), the racing line and its speed (m/s), cones struck by it, the wind (km/h, from deg).</summary>
        public double[] Splits = new double[0]; public Track Line; public double[] LineV; public HashSet<int> Struck = new HashSet<int>();
        public double WindKmh, WindFromDeg;
        /// <summary>Text labels on the map (track builder features).</summary>
        public List<(double x, double y, string text)> Labels = new List<(double, double, string)>();
        public bool ThreeD, ShowSectors = true, ShowWind = true, ShowCones = true, ShowRaw, ShowCentre = true, ShowEdges = true, ShowLine = true, ShowStart = true;
        /// <summary>Cursor station (m) shared with the traces; NaN = none.</summary>
        public double CursorS = double.NaN;
        public event Action<double> HoverS;

        double zoom = 1, panX, panY, az = -120 * Math.PI / 180, el = 38 * Math.PI / 180; Point last; MouseButtons btn; bool dragged;
        double mx, my, mz, size = 100, z0;
        readonly ToolTip tip = new ToolTip { InitialDelay = 200, ReshowDelay = 100 }; string tipText = "";

        public TrackView()
        {
            DoubleBuffered = true; SetStyle(ControlStyles.ResizeRedraw | ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.Selectable, true);
            MouseEnter += (s, e) => Focus();
        }

        /// <summary>New track: frame it and reset the camera.</summary>
        public void Fit()
        {
            zoom = 1; panX = panY = 0;
            var t = Track; if (t == null || t.N < 2) { Invalidate(); return; }
            double x0 = t.X.Min(), x1 = t.X.Max(), y0 = t.Y.Min(), y1 = t.Y.Max();
            mx = 0.5 * (x0 + x1); my = 0.5 * (y0 + y1); size = Math.Max(20, Math.Max(x1 - x0, y1 - y0) + 10);
            z0 = t.Z != null ? t.Z.Min() : 0; mz = t.Z != null ? 0.5 * (t.Z.Max() - z0) : 0;
            Invalidate();
        }
        public void SetThreeD(bool on) { ThreeD = on; zoom = 1; panX = panY = 0; Invalidate(); }

        // ------------------------------------------------------------------ projection
        double Zw(int i) => Track?.Z != null && i >= 0 && i < Track.Z.Length ? Track.Z[i] - z0 : 0;
        double Sc => Math.Min(Width, Height) * 0.9 / size * zoom;
        Vec3 eye, fw, rt, up; double focal;
        void Camera()
        {
            double dist = 1.0 * size / zoom; var target = new Vec3(mx, my, mz);
            eye = target + dist * new Vec3(Math.Cos(el) * Math.Cos(az), Math.Cos(el) * Math.Sin(az), Math.Sin(el));
            fw = (target - eye).Normalized(); rt = Vec3.Cross(fw, Vec3.UnitZ); if (rt.Norm < 1e-6) rt = Vec3.UnitX; rt = rt.Normalized(); up = Vec3.Cross(rt, fw);
            focal = 0.95 * Math.Min(Width, Height);
        }
        bool Front(Vec3 w) => Vec3.Dot(w - eye, fw) > 0.5;
        PointF P(double x, double y, double z = 0)
        {
            if (!ThreeD) return new PointF((float)(Width / 2.0 + (x - mx) * Sc + panX), (float)(Height / 2.0 - (y - my) * Sc + panY));
            var d = new Vec3(x, y, z) - eye; double zc = Math.Max(0.5, Vec3.Dot(d, fw));
            return new PointF((float)(Width / 2.0 + focal * Vec3.Dot(d, rt) / zc + panX), (float)(Height / 2.0 - focal * Vec3.Dot(d, up) / zc + panY));
        }
        double PxPerM(double x, double y, double z = 0) { if (!ThreeD) return Sc; double zc = Math.Max(0.5, Vec3.Dot(new Vec3(x, y, z) - eye, fw)); return focal / zc; }
        /// <summary>A world direction as a screen direction (unit length, y down).</summary>
        PointF Dir(double dx, double dy, double dz)
        {
            if (!ThreeD) { double n = Math.Sqrt(dx * dx + dy * dy) + 1e-12; return new PointF((float)(dx / n), (float)(-dy / n)); }
            var v = new Vec3(dx, dy, dz); double a = Vec3.Dot(v, rt), b = -Vec3.Dot(v, up), n2 = Math.Sqrt(a * a + b * b) + 1e-12; return new PointF((float)(a / n2), (float)(b / n2));
        }

        // ------------------------------------------------------------------ painting
        protected override void OnPaint(PaintEventArgs e)
        {
            var g = e.Graphics; Theme.PaintView(g, ClientRectangle);
            var t = Track; Color txt = Theme.ViewText, muted = Theme.ViewMuted;
            if (t == null || t.N < 2)
            {
                TextRenderer.DrawText(g, string.IsNullOrEmpty(Message) ? "No track." : Message, Theme.UiFont, ClientRectangle, txt, TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter | TextFormatFlags.WordBreak);
                return;
            }
            if (size <= 20.0001 && mx == 0 && my == 0) Fit();
            if (ThreeD) Camera();
            g.SmoothingMode = SmoothingMode.AntiAlias;
            Grid(g);
            int n = t.N; bool closed = t.Closed;
            var L = new PointF[n]; var R = new PointF[n]; var C = new PointF[n];
            for (int i = 0; i < n; i++)
            {
                double ps = t.Psi[i], el_ = t.EL_(i), er_ = t.ER_(i), z = Zw(i);
                L[i] = P(t.X[i] - el_ * Math.Sin(ps), t.Y[i] + el_ * Math.Cos(ps), z); R[i] = P(t.X[i] - er_ * Math.Sin(ps), t.Y[i] + er_ * Math.Cos(ps), z); C[i] = P(t.X[i], t.Y[i], z);
            }
            // height curtain in 3-D (the road above the ground plane)
            if (ThreeD && t.Z != null)
                using (var cp = new Pen(Color.FromArgb(Theme.ViewDark ? 40 : 60, 150, 170, 200)))
                    for (int i = 0; i < n; i += 3) g.DrawLine(cp, C[i], P(t.X[i], t.Y[i], 0));
            // the corridor between the edges
            using (var path = new GraphicsPath(FillMode.Alternate))
            {
                if (closed) { path.AddPolygon(L); path.AddPolygon(R); }
                else path.AddPolygon(L.Concat(R.Reverse()).ToArray());
                using (var b = new SolidBrush(Theme.ViewDark ? Color.FromArgb(120, 150, 162, 180) : Color.FromArgb(110, 120, 128, 140))) g.FillPath(b, path);
            }
            if (ShowEdges)
                using (var ep = new Pen(Theme.ViewDark ? Color.FromArgb(220, 222, 230, 240) : Color.FromArgb(200, 70, 76, 86), 1.2f))
                { if (closed) { g.DrawPolygon(ep, L); g.DrawPolygon(ep, R); } else { g.DrawLines(ep, L); g.DrawLines(ep, R); } }
            // sectors: the centre line in each sector's colour, a bar across at each split
            var sp = Splits ?? new double[0];
            if (ShowCentre)
            {
                using (var cp = new Pen(Color.FromArgb(200, 255, 170, 60), 1f) { DashStyle = DashStyle.Dash })
                {
                    if (ShowSectors && sp.Length > 0)
                        for (int i = 0; i < n - 1 + (closed ? 1 : 0); i++) { int j = (i + 1) % n; cp.Color = SectorColor(SectorOf(t.S[i])); g.DrawLine(cp, C[i], C[j]); }
                    else if (closed) g.DrawPolygon(cp, C); else g.DrawLines(cp, C);
                }
            }
            if (ShowRaw && t.RawX != null && t.RawY != null)
                using (var rb = new SolidBrush(Color.FromArgb(210, 80, 170, 255)))
                    for (int i = 0; i < t.RawX.Length; i++) { var q = P(t.RawX[i], t.RawY[i], 0); g.FillEllipse(rb, q.X - 1.8f, q.Y - 1.8f, 3.6f, 3.6f); }
            if (ShowSectors)
                for (int k = 0; k < sp.Length; k++) Across(g, t, sp[k], SectorColor(k + 1), 2.5f, $"S{k + 2}");
            // the racing line, by speed
            var ln = Line; double vMin = 0, vMax = 1;
            if (ShowLine && ln != null && ln.N > 2)
            {
                var v = LineV != null && LineV.Length == ln.N ? LineV : null;
                if (v != null) { vMin = v.Where(Stats.Finite).Min(); vMax = Math.Max(vMin + 0.1, v.Where(Stats.Finite).Max()); }
                var pts = new PointF[ln.N]; for (int i = 0; i < ln.N; i++) pts[i] = P(ln.X[i], ln.Y[i], LineZ(ln, i));
                float w = Math.Max(2f, Theme.Px(3));
                for (int i = 0; i < ln.N - 1 + (ln.Closed ? 1 : 0); i++)
                {
                    int j = (i + 1) % ln.N; var c = v == null ? Color.FromArgb(70, 200, 255) : Theme.Map((v[i] - vMin) / (vMax - vMin));
                    using (var lp = new Pen(c, w) { StartCap = LineCap.Round, EndCap = LineCap.Round }) g.DrawLine(lp, pts[i], pts[j]);
                }
            }
            // cones (struck in red)
            if (ShowCones && t.Cones != null)
            {
                double cr = t.ConeRadius > 0 ? t.ConeRadius : 0.15;
                using (var ob = new SolidBrush(Color.FromArgb(245, 140, 30))) using (var rb = new SolidBrush(Color.FromArgb(235, 40, 40))) using (var op = new Pen(Color.FromArgb(120, 60, 20), 1f))
                    for (int k = 0; k < t.Cones.Count; k++)
                    {
                        var c = t.Cones[k]; if (c == null || c.Length < 2) continue; double z = ConeZ(t, c[0], c[1]);
                        if (ThreeD && !Front(new Vec3(c[0], c[1], z))) continue;
                        var q = P(c[0], c[1], z); bool hit = Struck != null && Struck.Contains(k);
                        float r = (float)Math.Max(hit ? 3.2 : 1.6, Math.Min(9, cr * PxPerM(c[0], c[1], z)));
                        if (ThreeD) { float h = r * 2.6f; var tri = new[] { new PointF(q.X - r, q.Y), new PointF(q.X + r, q.Y), new PointF(q.X, q.Y - h) }; g.FillPolygon(hit ? rb : ob, tri); }
                        else { g.FillEllipse(hit ? rb : ob, q.X - r, q.Y - r, 2 * r, 2 * r); if (r > 3) g.DrawEllipse(op, q.X - r, q.Y - r, 2 * r, 2 * r); }
                        if (hit) using (var xp = new Pen(Color.White, 1.4f)) { g.DrawLine(xp, q.X - r * 0.6f, q.Y - r * 0.6f, q.X + r * 0.6f, q.Y + r * 0.6f); g.DrawLine(xp, q.X - r * 0.6f, q.Y + r * 0.6f, q.X + r * 0.6f, q.Y - r * 0.6f); }
                    }
            }
            // start line and direction
            if (ShowStart)
            {
                Across(g, t, 0, Color.FromArgb(40, 220, 110), 3f, null);
                int a = 0, b2 = Math.Min(n - 1, Math.Max(1, (int)Math.Round(6 / Math.Max(0.1, t.Length / n))));
                var p0 = C[a]; var p1 = C[b2]; double ang = Math.Atan2(p1.Y - p0.Y, p1.X - p0.X);
                var tipP = new PointF(p0.X + (float)(Theme.Px(20) * Math.Cos(ang)), p0.Y + (float)(Theme.Px(20) * Math.Sin(ang)));
                using (var ap = new Pen(Color.FromArgb(40, 220, 110), 2.4f) { CustomEndCap = new AdjustableArrowCap(4, 5) }) g.DrawLine(ap, p0, tipP);
                double ps = t.Psi[0]; var lab = P(t.X[0] - (t.EL_(0) + 2.5) * Math.Sin(ps), t.Y[0] + (t.EL_(0) + 2.5) * Math.Cos(ps), Zw(0));
                using (var f = new Font(Theme.PlotFace, 8f, FontStyle.Bold)) using (var bb = new SolidBrush(Color.FromArgb(40, 220, 110))) g.DrawString("START", f, bb, lab.X + 2, lab.Y - 7);
            }
            if (ShowSectors && sp.Length > 0)
                using (var f = new Font(Theme.PlotFace, 8f, FontStyle.Bold))
                    for (int k = 0; k <= sp.Length; k++)
                    {
                        double s0 = k == 0 ? 0 : sp[k - 1], s1 = k < sp.Length ? sp[k] : t.Length, sm = 0.5 * (s0 + s1); int i = Idx(t, sm); double ps = t.Psi[i], off = t.EL_(i) + 4;
                        var q = P(t.X[i] - off * Math.Sin(ps), t.Y[i] + off * Math.Cos(ps), Zw(i));
                        using (var bb = new SolidBrush(SectorColor(k))) g.DrawString($"S{k + 1}", f, bb, q.X - 8, q.Y - 7);
                    }
            foreach (var lb in Labels)
            {
                var q = P(lb.x, lb.y, ConeZ(t, lb.x, lb.y));
                using (var f = new Font(Theme.PlotFace, 7.5f)) { var sz = g.MeasureString(lb.text, f); using (var bb = new SolidBrush(Color.FromArgb(Theme.ViewDark ? 170 : 210, Theme.ViewDark ? 10 : 255, Theme.ViewDark ? 18 : 255, Theme.ViewDark ? 36 : 255))) g.FillRectangle(bb, q.X + 6, q.Y - 8, sz.Width + 2, sz.Height); using (var tb = new SolidBrush(txt)) g.DrawString(lb.text, f, tb, q.X + 7, q.Y - 8); }
            }
            // the cursor
            if (Stats.Finite(CursorS))
            {
                PointF q; if (ShowLine && ln != null && ln.N > 2) { int i = Idx(ln, CursorS * ln.Length / Math.Max(1e-9, t.Length)); q = P(ln.X[i], ln.Y[i], LineZ(ln, i)); } else { int i = Idx(t, CursorS); q = C[i]; }
                float r = Theme.Px(5); using (var b = new SolidBrush(Color.FromArgb(255, 120, 0))) g.FillEllipse(b, q.X - r, q.Y - r, 2 * r, 2 * r); using (var p = new Pen(Color.White, 1.5f)) g.DrawEllipse(p, q.X - r, q.Y - r, 2 * r, 2 * r);
            }
            g.SmoothingMode = SmoothingMode.None;
            Overlay(g, t, vMin, vMax);
        }
        double LineZ(Track ln, int i) { var t = Track; if (t?.Z == null) return 0; return Zw(Idx(t, ln.S[i] * t.Length / Math.Max(1e-9, ln.Length))) + 0.05; }
        double ConeZ(Track t, double x, double y) { if (t.Z == null) return 0; double b = double.MaxValue; int j = 0; for (int i = 0; i < t.N; i += 2) { double d = (t.X[i] - x) * (t.X[i] - x) + (t.Y[i] - y) * (t.Y[i] - y); if (d < b) { b = d; j = i; } } return Zw(j); }
        static int Idx(Track t, double s) { int i = (int)Math.Round(t.Wrap(s) / Math.Max(1e-9, t.Length) * (t.Closed ? t.N : t.N - 1)); return Math.Max(0, Math.Min(t.N - 1, i % Math.Max(1, t.N))); }
        int SectorOf(double s) { var sp = Splits ?? new double[0]; int k = 0; while (k < sp.Length && s >= sp[k]) k++; return k; }
        static Color SectorColor(int k) { Color[] c = { Color.FromArgb(255, 196, 60), Color.FromArgb(80, 200, 255), Color.FromArgb(200, 120, 255), Color.FromArgb(110, 230, 140), Color.FromArgb(255, 120, 150), Color.FromArgb(255, 255, 255) }; return c[((k % c.Length) + c.Length) % c.Length]; }
        /// <summary>A bar across the course at station s (start line, sector splits).</summary>
        void Across(Graphics g, Track t, double s, Color c, float w, string label)
        {
            int i = Idx(t, s); double ps = t.Psi[i], z = Zw(i);
            var a = P(t.X[i] - (t.EL_(i) + 0.8) * Math.Sin(ps), t.Y[i] + (t.EL_(i) + 0.8) * Math.Cos(ps), z); var b = P(t.X[i] - (t.ER_(i) - 0.8) * Math.Sin(ps), t.Y[i] + (t.ER_(i) - 0.8) * Math.Cos(ps), z);
            using (var p = new Pen(c, w)) g.DrawLine(p, a, b);
        }
        void Grid(Graphics g)
        {
            double step = size > 600 ? 100 : size > 150 ? 50 : 10, half = 0.75 * size + step; double gx0 = Math.Floor((mx - half) / step) * step, gy0 = Math.Floor((my - half) / step) * step;
            using (var p = new Pen(Theme.ViewDark ? Color.FromArgb(40, 255, 255, 255) : Color.FromArgb(40, 0, 0, 0)))
                for (double v = 0; v <= 2 * half + 1e-6; v += step)
                {
                    g.DrawLine(p, P(gx0 + v, gy0, 0), P(gx0 + v, gy0 + 2 * half, 0));
                    g.DrawLine(p, P(gx0, gy0 + v, 0), P(gx0 + 2 * half, gy0 + v, 0));
                }
        }
        /// <summary>Caption, scale / triad, wind, legend and the speed bar.</summary>
        void Overlay(Graphics g, Track t, double vMin, double vMax)
        {
            Color txt = Theme.ViewText, muted = Theme.ViewMuted; int pad = Theme.Px(10);
            TextRenderer.DrawText(g, Title, Theme.Bold, new Point(pad, pad), txt, TextFormatFlags.NoPrefix);
            if (!string.IsNullOrEmpty(Sub)) TextRenderer.DrawText(g, Sub, Theme.UiFont, new Point(pad, pad + Theme.Px(16)), muted, TextFormatFlags.NoPrefix);
            var sm = g.SmoothingMode; g.SmoothingMode = SmoothingMode.AntiAlias;
            // triad (3-D) or scale bar (flat)
            if (ThreeD) Theme.Triad(g, new PointF(pad + Theme.Px(26), Height - pad - Theme.Px(30)), (x, y, z) => Dir(x, y, z));
            else
            {
                double m = Math.Pow(10, Math.Floor(Math.Log10(Theme.Px(110) / Sc))); double bar = new[] { 5, 2, 1 }.Select(k => k * m).First(v => v * Sc <= Theme.Px(120));
                float x0 = pad, y0 = Height - pad - Theme.Px(6), w = (float)(bar * Sc);
                using (var p = new Pen(txt, 2f)) { g.DrawLine(p, x0, y0, x0 + w, y0); g.DrawLine(p, x0, y0 - 4, x0, y0 + 2); g.DrawLine(p, x0 + w, y0 - 4, x0 + w, y0 + 2); }
                TextRenderer.DrawText(g, $"{bar:0.##} m", Theme.Small, new Point((int)(x0 + w + 6), (int)y0 - Theme.Px(8)), txt);
            }
            // wind
            if (ShowWind)
            {
                float r = Theme.Px(14), cx = Width - pad - Theme.Px(118), cy = pad + Theme.Px(22) + r;
                using (var p = new Pen(Color.FromArgb(160, txt), 1.2f)) g.DrawEllipse(p, cx - r, cy - r, 2 * r, 2 * r);
                double a = WindFromDeg * Math.PI / 180; var d = Dir(-Math.Cos(a), -Math.Sin(a), 0);
                if (WindKmh > 0.05)
                    using (var p = new Pen(Color.FromArgb(90, 170, 255), 2.4f) { CustomEndCap = new AdjustableArrowCap(4, 4) })
                        g.DrawLine(p, cx - d.X * r * 0.9f, cy - d.Y * r * 0.9f, cx + d.X * r * 0.9f, cy + d.Y * r * 0.9f);
                TextRenderer.DrawText(g, "Wind", Theme.Small, new Point((int)(cx + r + 6), (int)(cy - r - 1)), muted);
                TextRenderer.DrawText(g, $"{WindKmh / 3.6:F1} m/s", Theme.Bold, new Point((int)(cx + r + 6), (int)(cy - r + Theme.Px(11))), txt);
                TextRenderer.DrawText(g, $"from {WindFromDeg:F0}°", Theme.Small, new Point((int)(cx + r + 6), (int)(cy - r + Theme.Px(25))), muted);
            }
            // legend
            var items = new List<(Color c, string s, bool dash)>();
            if (ShowRaw && t.RawX != null) items.Add((Color.FromArgb(80, 170, 255), $"Raw points ({t.RawX.Length})", false));
            items.Add((Theme.ViewDark ? Color.FromArgb(200, 210, 222) : Color.FromArgb(90, 96, 108), t.HasEdges ? "Course between the cone lines" : $"Processed corridor ({t.W.Average():F1} m)", false));
            if (ShowCentre) items.Add((Color.FromArgb(255, 170, 60), "Centre line", true));
            if (ShowCones && t.Cones != null && t.Cones.Count > 0) items.Add((Color.FromArgb(245, 140, 30), $"Cones ({t.Cones.Count})", false));
            if (ShowCones && Struck != null && Struck.Count > 0) items.Add((Color.FromArgb(235, 40, 40), $"Struck by the line ({Struck.Count})", false));
            if (ShowLine && Line != null) items.Add((Theme.Map(0.8), "Racing line (speed)", false));
            int lh = Theme.Px(17), lw = Theme.Px(210), lx = Width - lw - pad, ly = Height - pad - items.Count * lh - Theme.Px(8) - (ShowLine && Line != null && LineV != null ? Theme.Px(34) : 0);
            using (var b = new SolidBrush(Theme.ViewDark ? Color.FromArgb(170, 8, 14, 28) : Color.FromArgb(200, 255, 255, 255))) g.FillRectangle(b, lx, ly, lw, items.Count * lh + Theme.Px(8) + (ShowLine && Line != null && LineV != null ? Theme.Px(34) : 0));
            using (var p = new Pen(Color.FromArgb(90, txt))) g.DrawRectangle(p, lx, ly, lw, items.Count * lh + Theme.Px(8) + (ShowLine && Line != null && LineV != null ? Theme.Px(34) : 0));
            for (int k = 0; k < items.Count; k++)
            {
                int y = ly + Theme.Px(4) + k * lh;
                using (var p = new Pen(items[k].c, 3f) { DashStyle = items[k].dash ? DashStyle.Dash : DashStyle.Solid }) g.DrawLine(p, lx + Theme.Px(8), y + lh / 2, lx + Theme.Px(26), y + lh / 2);
                TextRenderer.DrawText(g, items[k].s, Theme.UiFont, new Rectangle(lx + Theme.Px(32), y, lw - Theme.Px(34), lh), txt, TextFormatFlags.VerticalCenter | TextFormatFlags.NoPrefix | TextFormatFlags.EndEllipsis);
            }
            if (ShowLine && Line != null && LineV != null)
            {
                int y = ly + Theme.Px(8) + items.Count * lh, bw = lw - Theme.Px(16);
                for (int i = 0; i < bw; i++) using (var p = new Pen(Theme.Map((double)i / bw))) g.DrawLine(p, lx + Theme.Px(8) + i, y, lx + Theme.Px(8) + i, y + Theme.Px(8));
                TextRenderer.DrawText(g, $"{vMin * 3.6:F0}", Theme.Small, new Point(lx + Theme.Px(6), y + Theme.Px(10)), muted);
                TextRenderer.DrawText(g, "speed [km/h]", Theme.Small, new Rectangle(lx, y + Theme.Px(10), lw, Theme.Px(14)), muted, TextFormatFlags.HorizontalCenter);
                var mt = $"{vMax * 3.6:F0}"; TextRenderer.DrawText(g, mt, Theme.Small, new Point(lx + lw - Theme.Px(8) - TextRenderer.MeasureText(mt, Theme.Small).Width, y + Theme.Px(10)), muted);
            }
            var hint = ThreeD ? "Drag to orbit   ·   right-drag to pan   ·   wheel to zoom   ·   double-click to fit" : "Drag to pan   ·   wheel to zoom   ·   double-click to fit";
            TextRenderer.DrawText(g, hint, Theme.Small, new Point(pad, pad + Theme.Px(32)), Color.FromArgb(150, muted), TextFormatFlags.NoPrefix);
            g.SmoothingMode = sm;
        }

        // ------------------------------------------------------------------ mouse
        protected override void OnMouseDown(MouseEventArgs e) { base.OnMouseDown(e); last = e.Location; btn = e.Button; dragged = false; Focus(); }
        protected override void OnMouseUp(MouseEventArgs e) { base.OnMouseUp(e); btn = MouseButtons.None; }
        protected override void OnMouseMove(MouseEventArgs e)
        {
            base.OnMouseMove(e);
            if (btn != MouseButtons.None)
            {
                int dx = e.X - last.X, dy = e.Y - last.Y; last = e.Location; if (Math.Abs(dx) + Math.Abs(dy) > 0) dragged = true;
                if (ThreeD && btn == MouseButtons.Left) { az -= dx * 0.008; el = Stats.Clamp(el + dy * 0.006, 0.05, 1.5); }
                else { panX += dx; panY += dy; }
                Invalidate(); return;
            }
            // hover: the nearest station of the track
            var t = Track; if (t == null || t.N < 2) return;
            if (ThreeD) Camera();
            double best = double.MaxValue; int bi = -1;
            for (int i = 0; i < t.N; i++) { var q = P(t.X[i], t.Y[i], Zw(i)); double d = (q.X - e.X) * (q.X - e.X) + (q.Y - e.Y) * (q.Y - e.Y); if (d < best) { best = d; bi = i; } }
            if (bi >= 0 && best < Theme.Px(30) * Theme.Px(30))
            {
                CursorS = t.S[bi]; HoverS?.Invoke(CursorS); Invalidate();
                var s = $"s = {t.S[bi]:F1} m   ·   R = {(Math.Abs(t.K[bi]) > 1e-4 ? (1 / Math.Abs(t.K[bi])).ToString("F1", CultureInfo.InvariantCulture) + " m" : "straight")}   ·   width {t.EL_(bi) - t.ER_(bi):F2} m";
                if (s != tipText) { tipText = s; tip.SetToolTip(this, s); }
            }
        }
        protected override void OnMouseWheel(MouseEventArgs e)
        {
            base.OnMouseWheel(e); double f = e.Delta > 0 ? 1.15 : 1 / 1.15;
            if (!ThreeD) { double ax = e.X - Width / 2.0 - panX, ay = e.Y - Height / 2.0 - panY; panX -= ax * (f - 1); panY -= ay * (f - 1); }
            zoom = Stats.Clamp(zoom * f, 0.2, 60); Invalidate();
        }
        protected override void OnMouseDoubleClick(MouseEventArgs e) { base.OnMouseDoubleClick(e); zoom = 1; panX = panY = 0; if (ThreeD) { az = -120 * Math.PI / 180; el = 38 * Math.PI / 180; } Invalidate(); }

        /// <summary>The view as a picture (Save image).</summary>
        public Bitmap Snapshot() { var b = new Bitmap(Math.Max(1, Width), Math.Max(1, Height)); DrawToBitmap(b, new Rectangle(0, 0, b.Width, b.Height)); return b; }
    }

    /// <summary>Stacked traces against distance with a shared cursor and a range bar (zoom on distance).</summary>
    public sealed class TraceStack : Control
    {
        public sealed class Trace { public string Name, Unit, Fmt = "F2"; public Color Color; public double[] S, V; public bool Visible = true; }
        /// <summary>About n tick values at round steps (1, 2, 5 x 10^k) inside [lo, hi].</summary>
        static IEnumerable<double> RoundTicks(double lo, double hi, int n)
        {
            double raw = (hi - lo) / Math.Max(1, n); if (!(raw > 0) || double.IsInfinity(raw)) yield break;
            double mag = Math.Pow(10, Math.Floor(Math.Log10(raw))), r = raw / mag, step = (r < 1.5 ? 1 : r < 3 ? 2 : r < 7 ? 5 : 10) * mag;
            for (double t = Math.Ceiling(lo / step) * step; t <= hi + step * 1e-9; t += step) yield return Math.Abs(t) < step * 1e-9 ? 0 : t;
        }
        public readonly List<Trace> Traces = new List<Trace>();
        public double Length = 100; public double[] Splits = new double[0];
        public double CursorS = double.NaN; double x0 = 0, x1 = double.NaN;
        public event Action<double> HoverS;
        int drag = 0; int dragX; double dragA, dragB;

        public TraceStack() { DoubleBuffered = true; SetStyle(ControlStyles.ResizeRedraw | ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer, true); Font = Theme.PlotFont; }
        public void ResetZoom() { x0 = 0; x1 = Length; Invalidate(); }
        double X1 => double.IsNaN(x1) || x1 <= x0 ? Length : x1;
        int L => Theme.Px(46); int Rg => Theme.Px(8); int Bar => Theme.Px(30);
        float Xs(double s) => (float)(L + (s - x0) / Math.Max(1e-9, X1 - x0) * (Width - L - Rg));
        double Sx(int px) => x0 + (px - L) / (double)Math.Max(1, Width - L - Rg) * (X1 - x0);

        protected override void OnPaint(PaintEventArgs e)
        {
            var g = e.Graphics; g.Clear(Theme.ChartBg);
            var vis = Traces.Where(q => q.Visible && q.S != null && q.V != null && q.V.Length > 1).ToList();
            if (vis.Count == 0) { TextRenderer.DrawText(g, "No traces.", Theme.UiFont, ClientRectangle, Theme.Muted, TextFormatFlags.HorizontalCenter | TextFormatFlags.VerticalCenter); return; }
            int top = Theme.Px(4), h = Math.Max(Theme.Px(40), (Height - top - Bar - Theme.Px(18)) / vis.Count);
            using (var grid = new Pen(Theme.GridLine)) using (var axis = new Pen(Color.FromArgb(150, 150, 150)))
            using (var fT = new Font(Theme.PlotFace, 8.25f, FontStyle.Bold)) using (var fN = new Font(Theme.PlotFace, 7.5f))
            {
                // sector shading
                var sp = Splits ?? new double[0];
                for (int k = 0; k <= sp.Length; k++)
                {
                    if (k % 2 == 0) continue; double a = k == 0 ? 0 : sp[k - 1], b = k < sp.Length ? sp[k] : Length;
                    using (var br = new SolidBrush(Color.FromArgb(14, 0, 60, 160))) g.FillRectangle(br, Math.Max(L, Xs(a)), top, Math.Min(Width - Rg, Xs(b)) - Math.Max(L, Xs(a)), vis.Count * h);
                }
                for (int k = 0; k < vis.Count; k++)
                {
                    var tr = vis[k]; int y0 = top + k * h, y1 = y0 + h - Theme.Px(16), yt = y0 + Theme.Px(14);
                    double lo = double.MaxValue, hi = double.MinValue;
                    for (int i = 0; i < tr.V.Length; i++) { if (!Stats.Finite(tr.V[i]) || tr.S[i] < x0 || tr.S[i] > X1) continue; lo = Math.Min(lo, tr.V[i]); hi = Math.Max(hi, tr.V[i]); }
                    if (lo > hi) { lo = 0; hi = 1; }
                    if (hi - lo < 1e-9) { lo -= 0.5; hi += 0.5; }
                    double padv = 0.08 * (hi - lo); lo -= padv; hi += padv;
                    Func<double, float> Ys = v => (float)(y1 - (v - lo) / (hi - lo) * (y1 - yt));
                    // title with the value at the cursor
                    string val = Stats.Finite(CursorS) ? At(tr, CursorS).ToString(tr.Fmt, CultureInfo.InvariantCulture) : "";
                    using (var b = new SolidBrush(tr.Color)) g.FillRectangle(b, L + 2, y0 + Theme.Px(3), Theme.Px(8), Theme.Px(8));
                    TextRenderer.DrawText(g, $"{tr.Name}" + (tr.Unit != "" ? $" [{tr.Unit}]" : "") + (val != "" ? "   " + val : ""), fT, new Point(L + Theme.Px(12), y0), Theme.Text, TextFormatFlags.NoPrefix);
                    // y ticks
                    foreach (var v in RoundTicks(lo, hi, 3))
                    {
                        float y = Ys(v); g.DrawLine(grid, L, y, Width - Rg, y);
                        TextRenderer.DrawText(g, Nice(v), fN, new Rectangle(0, (int)y - 7, L - 3, 14), Theme.Muted, TextFormatFlags.Right | TextFormatFlags.VerticalCenter);
                    }
                    g.DrawRectangle(axis, L, yt, Width - L - Rg, y1 - yt);
                    // the trace
                    var pts = new List<PointF>(); var sm = g.SmoothingMode; g.SmoothingMode = SmoothingMode.AntiAlias;
                    using (var p = new Pen(tr.Color, 1.4f))
                    {
                        for (int i = 0; i < tr.V.Length; i++)
                        {
                            if (!Stats.Finite(tr.V[i]) || tr.S[i] < x0 - 2 || tr.S[i] > X1 + 2) { if (pts.Count > 1) g.DrawLines(p, pts.ToArray()); pts.Clear(); continue; }
                            pts.Add(new PointF(Xs(tr.S[i]), Ys(tr.V[i])));
                        }
                        if (pts.Count > 1) { g.SetClip(new Rectangle(L, yt, Width - L - Rg, y1 - yt)); g.DrawLines(p, pts.ToArray()); g.ResetClip(); }
                    }
                    g.SmoothingMode = sm;
                }
                // distance axis
                int ya = top + vis.Count * h - Theme.Px(14);
                double span = X1 - x0, st = Math.Pow(10, Math.Floor(Math.Log10(span / 4))); if (span / st > 8) st *= 2; if (span / st > 8) st *= 2.5;
                for (double s = Math.Ceiling(x0 / st) * st; s <= X1 + 1e-6; s += st) { float x = Xs(s); g.DrawLine(axis, x, ya, x, ya + 3); TextRenderer.DrawText(g, s.ToString("0", CultureInfo.InvariantCulture), fN, new Rectangle((int)x - 30, ya + 3, 60, 14), Theme.Muted, TextFormatFlags.HorizontalCenter); }
                TextRenderer.DrawText(g, "Distance [m]", fT, new Rectangle(L, ya + Theme.Px(15), Width - L - Rg, Theme.Px(14)), Theme.Text, TextFormatFlags.HorizontalCenter);
                // cursor
                if (Stats.Finite(CursorS) && CursorS >= x0 && CursorS <= X1) using (var cp = new Pen(Color.FromArgb(255, 120, 0), 1.2f)) g.DrawLine(cp, Xs(CursorS), top, Xs(CursorS), ya);
                // range bar
                int yb = Height - Theme.Px(12) - 2; var rb = new Rectangle(L, yb, Width - L - Rg, Theme.Px(10));
                using (var b = new SolidBrush(Color.FromArgb(225, 228, 232))) g.FillRectangle(b, rb); g.DrawRectangle(axis, rb);
                float a0 = (float)(L + x0 / Math.Max(1e-9, Length) * rb.Width), a1 = (float)(L + X1 / Math.Max(1e-9, Length) * rb.Width);
                using (var b = new SolidBrush(Color.FromArgb(150, Theme.Primary))) g.FillRectangle(b, a0, yb, Math.Max(3, a1 - a0), rb.Height);
                using (var b = new SolidBrush(Theme.Accent)) { g.FillRectangle(b, a0 - 2, yb - 2, 4, rb.Height + 4); g.FillRectangle(b, a1 - 2, yb - 2, 4, rb.Height + 4); }
            }
        }
        static string Nice(double v) { double a = Math.Abs(v); return a >= 100 ? v.ToString("F0", CultureInfo.InvariantCulture) : a >= 10 ? v.ToString("F1", CultureInfo.InvariantCulture) : a >= 0.1 ? v.ToString("F2", CultureInfo.InvariantCulture) : v.ToString("G2", CultureInfo.InvariantCulture); }
        static double At(Trace t, double s) { int n = Math.Min(t.S.Length, t.V.Length); if (n < 2) return double.NaN; if (s <= t.S[0]) return t.V[0]; if (s >= t.S[n - 1]) return t.V[n - 1]; int i = Array.BinarySearch(t.S, 0, n, s); if (i >= 0) return t.V[i]; i = ~i; double f = (s - t.S[i - 1]) / Math.Max(1e-12, t.S[i] - t.S[i - 1]); return t.V[i - 1] + f * (t.V[i] - t.V[i - 1]); }

        bool InBar(Point p) => p.Y >= Height - Theme.Px(18);
        protected override void OnMouseDown(MouseEventArgs e)
        {
            base.OnMouseDown(e); if (e.Button != MouseButtons.Left) return;
            dragX = e.X; dragA = x0; dragB = X1;
            if (InBar(e.Location))
            {
                float a0 = (float)(L + x0 / Math.Max(1e-9, Length) * (Width - L - Rg)), a1 = (float)(L + X1 / Math.Max(1e-9, Length) * (Width - L - Rg));
                drag = Math.Abs(e.X - a0) < 6 ? 1 : Math.Abs(e.X - a1) < 6 ? 2 : (e.X > a0 && e.X < a1) ? 3 : 0;
                if (drag == 0) { double c = (e.X - L) / (double)Math.Max(1, Width - L - Rg) * Length, w = X1 - x0; x0 = Stats.Clamp(c - w / 2, 0, Length - w); x1 = x0 + w; drag = 3; dragA = x0; dragB = X1; Invalidate(); }
            }
            else drag = 4;
        }
        protected override void OnMouseUp(MouseEventArgs e) { base.OnMouseUp(e); drag = 0; }
        protected override void OnMouseMove(MouseEventArgs e)
        {
            base.OnMouseMove(e);
            double perPx = Length / Math.Max(1, Width - L - Rg);
            if (drag == 1) { x0 = Stats.Clamp(dragA + (e.X - dragX) * perPx, 0, X1 - 5); Invalidate(); return; }
            if (drag == 2) { x1 = Stats.Clamp(dragB + (e.X - dragX) * perPx, x0 + 5, Length); Invalidate(); return; }
            if (drag == 3) { double w = dragB - dragA, a = Stats.Clamp(dragA + (e.X - dragX) * perPx, 0, Length - w); x0 = a; x1 = a + w; Invalidate(); return; }
            if (drag == 4) { double d = -(e.X - dragX) * (dragB - dragA) / Math.Max(1, Width - L - Rg), w = dragB - dragA, a = Stats.Clamp(dragA + d, 0, Length - w); x0 = a; x1 = a + w; Invalidate(); return; }
            Cursor = InBar(e.Location) ? Cursors.SizeWE : Cursors.Cross;
            if (e.X >= L && e.X <= Width - Rg && !InBar(e.Location)) { CursorS = Sx(e.X); HoverS?.Invoke(CursorS); Invalidate(); }
        }
        protected override void OnMouseWheel(MouseEventArgs e)
        {
            base.OnMouseWheel(e); double c = Stats.Finite(CursorS) ? CursorS : 0.5 * (x0 + X1), f = e.Delta > 0 ? 0.8 : 1.25, w = Stats.Clamp((X1 - x0) * f, 10, Length);
            double a = Stats.Clamp(c - (c - x0) * w / Math.Max(1e-9, X1 - x0), 0, Length - w); x0 = a; x1 = a + w; Invalidate();
        }
        protected override void OnMouseDoubleClick(MouseEventArgs e) { base.OnMouseDoubleClick(e); ResetZoom(); }
    }
}
