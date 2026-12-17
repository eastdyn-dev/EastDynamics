// EastDynamics - 3-D wireframe view of the suspension hardpoints (orthographic, mouse orbit / zoom / pan),
// with front / side / top / iso presets, wheel discs, CG and highlighted selection. Optional posed geometry overlay
// (e.g. optimised vs baseline).
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Linq;
using System.Windows.Forms;
using EastLap.Core;
using EastLap.Model;

namespace EastLap.UI
{
    public sealed class Viewer3D : Control
    {
        public sealed class Seg { public Vec3 A, B; public Color C; public float W = 2; public bool Dashed; }
        public sealed class Pt { public Vec3 P; public Color C; public string Label; public float R = 4; }
        public List<Seg> Segs = new List<Seg>(); public List<Pt> Pts = new List<Pt>(); public List<(Vec3 c, Vec3 axis, double r, Color col)> Wheels = new List<(Vec3, Vec3, double, Color)>();
        public string Highlight; public bool ShowLabels;
        const double IsoYaw = 0.6, IsoPitch = 0.45; // front-left, above
        double yaw = IsoYaw, pitch = IsoPitch, scale = 0.35; PointF pan; Point last; MouseButtons btn; Vec3 centre = new Vec3(700, 0, 250);

        bool fitted, moved;
        /// <summary>Centres the view on the geometry and scales it to fill the control (not before the control has a usable size:
        /// a fit at zero height gave a zero scale, which collapsed the car onto one point).</summary>
        public void Fit()
        {
            var all = Pts.Select(p => p.P).Concat(Segs.SelectMany(q => new[] { q.A, q.B })).ToList(); if (all.Count == 0 || Width < 50 || Height < 50) return;
            double x0 = all.Min(p => p.X), x1 = all.Max(p => p.X), y0 = all.Min(p => p.Y), y1 = all.Max(p => p.Y), z0 = all.Min(p => p.Z), z1 = all.Max(p => p.Z);
            centre = new Vec3(0.5 * (x0 + x1), 0.5 * (y0 + y1), 0.5 * (z0 + z1)); pan = PointF.Empty;
            double span = Math.Max(x1 - x0, Math.Max(y1 - y0, z1 - z0)) + 200; scale = 0.85 * Math.Min(Width, Height) / Math.Max(100, span); fitted = true;
        }
        // refit while the layout settles, until the user orbits, pans or zooms
        protected override void OnSizeChanged(EventArgs e) { base.OnSizeChanged(e); if (!fitted || !moved) { Fit(); } Invalidate(); }
        public Viewer3D() { DoubleBuffered = true; SetStyle(ControlStyles.ResizeRedraw | ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer, true); BackColor = Theme.ViewTop; Font = Theme.Small; }

        public void View(string v)
        {
            // camera direction (from the car towards the eye): (sin yaw cos pitch, cos yaw cos pitch, sin pitch); x forward, y left, z up
            switch (v) { case "Front": yaw = Math.PI / 2; pitch = 0; break; case "Side": yaw = 0; pitch = 0; break; case "Top": yaw = -Math.PI / 2; pitch = Math.PI / 2; break; default: yaw = IsoYaw; pitch = IsoPitch; break; }
            moved = false; Fit(); Invalidate();
        }

        public void FromVehicle(Vehicle v, Vehicle overlay = null)
        {
            Segs.Clear(); Pts.Clear(); Wheels.Clear();
            Add(v, false); if (overlay != null) Add(overlay, true);
            try
            {
                var d = VehicleDerived.Compute(v); Pts.Add(new Pt { P = d.CG, C = Theme.Contrast, Label = "CG", R = 8 });
            }
            catch { }
            if (!fitted) Fit();
            Invalidate();
        }

        void Add(Vehicle v, bool ghost)
        {
            foreach (var ax in new[] { v.Front, v.Rear })
                foreach (var left in new[] { true, false })
                {
                    Func<string, Vec3?> P = r => ax.Has(r) ? ax.P(r, left) : (Vec3?)null;
                    bool vd = Theme.ViewDark;
                    Color cw = ghost ? Theme.Contrast : vd ? Color.FromArgb(90, 196, 255) : Theme.Accent, ct = ghost ? Theme.Contrast : vd ? Color.FromArgb(226, 230, 236) : Theme.Secondary, cr = ghost ? Theme.Contrast : vd ? Color.FromArgb(186, 140, 240) : Color.FromArgb(142, 94, 194);
                    void L(string a, string b, Color c, float w = 2.2f) { var pa = P(a); var pb = P(b); if (pa.HasValue && pb.HasValue) Segs.Add(new Seg { A = pa.Value, B = pb.Value, C = c, W = w, Dashed = ghost }); }
                    L("uwb_f", "uwb_o", cw); L("uwb_r", "uwb_o", cw); L("lwb_f", "lwb_o", cw); L("lwb_r", "lwb_o", cw);
                    L("toe_i", "toe_o", ct); L("rod_w", "rod_r", cr); L("uwb_o", "lwb_o", Color.Gray, 3);
                    L("rk_f", "rk_r", cr, 1.5f); L("rod_r", "rk_f", cr, 1.5f); L("rod_r", "rk_r", cr, 1.5f);
                    if (ax.Layout.Springs == SpringLayout.Corner) L("spr_r", "spr_c", Theme.Contrast, 2.5f); else { L("heave", "rk_f", cr, 1.2f); L("roll", "rk_f", cr, 1.2f); }
                    if (!ghost)
                    {
                        foreach (var kv in ax.Points) { var p = left ? kv.Value.L : kv.Value.Right; Pts.Add(new Pt { P = p, C = kv.Key == Highlight ? Theme.Contrast : Theme.ViewDark ? Color.FromArgb(240, 240, 240) : Theme.P.Point3d, Label = $"{ax.Axle} {kv.Key}", R = kv.Key == Highlight ? 7 : 3.5f }); }
                        var wc = P("wheelc"); var bo = P("brg_o"); var bi = P("brg_i"); var cp = P("contact");
                        if (wc.HasValue && bo.HasValue && bi.HasValue && cp.HasValue) Wheels.Add((wc.Value, (bo.Value - bi.Value).Normalized(), (wc.Value - cp.Value).Norm, (Theme.ViewDark ? Color.FromArgb(170, 182, 200) : Color.FromArgb(70, 70, 70))));
                    }
                }
            // the steering column (steering wheel, shafts, joints, bevel box, pinion) and the rack it drives
            if (!ghost)
            {
                SteeringColumnGeometry.Nodes col = null; try { col = SteeringColumnGeometry.Resolve(v); } catch { }
                if (col != null)
                {
                    bool vd = Theme.ViewDark; Color cc = vd ? Color.FromArgb(64, 214, 200) : Color.FromArgb(0, 150, 140), cb = vd ? Color.FromArgb(255, 96, 176) : Color.FromArgb(206, 40, 128);
                    var ax = v.Axle(SteeringGeometry.SteeredAxle(v));
                    Segs.Add(new Seg { A = ax.P("toe_i", true), B = ax.P("toe_i", false), C = Color.Gray, W = 3 });
                    foreach (var (a, b, k) in SteeringColumnGeometry.Segments(col, 0))
                        Segs.Add(new Seg { A = a, B = b, C = k == SteeringColumnGeometry.Kind.BevelBox ? cb : k == SteeringColumnGeometry.Kind.Joint ? Color.Gray : cc, W = k == SteeringColumnGeometry.Kind.Shaft ? 2.6f : k == SteeringColumnGeometry.Kind.BevelBox ? 2f : 1.5f });
                    Pts.Add(new Pt { P = col.Wheel, C = cc, Label = "steering wheel", R = 5 });
                    foreach (var (jp, type) in col.Joints) Pts.Add(new Pt { P = jp, C = type == ColumnJoint.BevelBox ? cb : cc, Label = type == ColumnJoint.BevelBox ? "bevel box" : "universal joint", R = type == ColumnJoint.BevelBox ? 7 : 5 });
                    Pts.Add(new Pt { P = col.Pinion, C = cc, Label = "pinion", R = 5 });
                }
            }
            if (!ghost && v.Front.Has("heave") && v.Front.Layout.Springs == SpringLayout.HeaveRoll)
                foreach (var ax in new[] { v.Front, v.Rear }) { if (ax.Has("heave")) Segs.Add(new Seg { A = ax.P("heave", true), B = ax.P("heave", false), C = Theme.Contrast, W = 2.5f }); if (ax.Has("roll")) Segs.Add(new Seg { A = ax.P("roll", true), B = ax.P("roll", false), C = Color.FromArgb(200, 60, 70), W = 2f }); }
        }

        /// <summary>Orthographic projection for an eye in the direction (sin yaw cos pitch, cos yaw cos pitch, sin pitch) from the car:
        /// screen up is z tilted by the pitch and screen right is up x towards-the-eye, so the view is right-handed and seen from above for
        /// pitch > 0 (until 2.6 the screen x had the wrong sign, which showed the car from underneath).</summary>
        PointF Proj(Vec3 p)
        {
            var q = p - centre; double cy = Math.Cos(yaw), sy = Math.Sin(yaw), cp = Math.Cos(pitch), sp = Math.Sin(pitch);
            double x1 = q.X * cy - q.Y * sy, y1 = q.X * sy + q.Y * cy; // rotate about z: y1 = horizontal distance towards the eye
            double sx = -x1, sz = q.Z * cp - y1 * sp; // screen right = (-cos yaw, sin yaw, 0), screen up = z tilted
            return new PointF((float)(Width / 2 + pan.X + sx * scale), (float)(Height / 2 + pan.Y - sz * scale));
        }
        double Depth(Vec3 p) { var q = p - centre; double cy = Math.Cos(yaw), sy = Math.Sin(yaw); double y1 = q.X * sy + q.Y * cy; return y1 * Math.Cos(pitch) + q.Z * Math.Sin(pitch); }

        protected override void OnPaint(PaintEventArgs e)
        {
            var g = e.Graphics; Theme.PaintView(g, ClientRectangle); g.SmoothingMode = SmoothingMode.AntiAlias;
            if (!(scale > 1e-9) || double.IsInfinity(scale)) { if (!fitted) return; scale = 0.35; }
            // ground grid
            var gridC = Theme.ViewDark ? Color.FromArgb(58, 76, 106) : Theme.P.Plot3dGrid;
            using (var gp = new Pen(gridC))
                for (int i = -10; i <= 30; i++) { g.DrawLine(gp, Proj(new Vec3(i * 100, -1000, 0)), Proj(new Vec3(i * 100, 1000, 0))); }
            using (var gp = new Pen(gridC)) for (int j = -10; j <= 10; j++) g.DrawLine(gp, Proj(new Vec3(-1000, j * 100, 0)), Proj(new Vec3(3000, j * 100, 0)));
            foreach (var w in Wheels)
            {
                var a = w.axis; var u = Vec3.Cross(a, new Vec3(0, 0, 1)); if (u.Norm < 1e-6) u = new Vec3(1, 0, 0); u = u.Normalized(); var v = Vec3.Cross(a, u).Normalized();
                var pts = new PointF[37]; for (int i = 0; i <= 36; i++) { double t = i * Math.PI / 18; pts[i] = Proj(w.c + (u * Math.Cos(t) + v * Math.Sin(t)) * w.r); }
                using (var p = new Pen(Color.FromArgb(150, w.col), 1.5f)) g.DrawLines(p, pts);
                using (var b = new SolidBrush(Color.FromArgb(18, w.col))) g.FillPolygon(b, pts);
            }
            foreach (var s in Segs.OrderBy(q => Depth((q.A + q.B) * 0.5)))
                using (var p = new Pen(s.C, s.W) { DashStyle = s.Dashed ? DashStyle.Dash : DashStyle.Solid }) g.DrawLine(p, Proj(s.A), Proj(s.B));
            foreach (var p in Pts)
            {
                var q = Proj(p.P); using (var b = new SolidBrush(p.C)) g.FillEllipse(b, q.X - p.R / 2, q.Y - p.R / 2, p.R, p.R);
                if ((ShowLabels || p.R > 5) && p.Label != null) using (var tb = new SolidBrush(Theme.ViewText)) g.DrawString(p.Label, Font, tb, q.X + 4, q.Y - 12);
            }
            // the mouse hint, wrapped (bottom-aligned, right of the triad) when the view is narrow
            using (var hb = new SolidBrush(Theme.ViewMuted)) using (var sf = new StringFormat { LineAlignment = StringAlignment.Far })
                g.DrawString("Drag: orbit   Right-drag: pan   Wheel: zoom   Double-click: reset", Font, hb, new RectangleF(Theme.Px(78), 0, Math.Max(10, Width - Theme.Px(84)), Height - Theme.Px(3)), sf);
            // axis triad
            var c0 = centre; var a0 = Proj(c0);
            Theme.Triad(g, new PointF(Theme.Px(36), Height - Theme.Px(36)), (x, y, z) => { var b = Proj(c0 + new Vec3(x, y, z) * (1 / scale)); return new PointF(b.X - a0.X, b.Y - a0.Y); });
        }
        protected override void OnMouseDown(MouseEventArgs e) { last = e.Location; btn = e.Button; moved = true; Focus(); }
        protected override void OnMouseMove(MouseEventArgs e)
        {
            if (btn == MouseButtons.Left) { yaw += (e.X - last.X) * 0.01; pitch = Math.Max(-1.55, Math.Min(1.55, pitch + (e.Y - last.Y) * 0.01)); Invalidate(); }
            else if (btn == MouseButtons.Right || btn == MouseButtons.Middle) { pan = new PointF(pan.X + e.X - last.X, pan.Y + e.Y - last.Y); Invalidate(); }
            last = e.Location;
        }
        protected override void OnMouseUp(MouseEventArgs e) { btn = MouseButtons.None; }
        protected override void OnMouseWheel(MouseEventArgs e) { moved = true; scale *= e.Delta > 0 ? 1.15 : 1 / 1.15; Invalidate(); }
        protected override void OnMouseDoubleClick(MouseEventArgs e) { View("Iso"); Fit(); Invalidate(); }
    }
}
