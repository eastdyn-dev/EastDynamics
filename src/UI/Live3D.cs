// EastDynamics - the Live view's 3-D car: the whole car posed from each sample of a run and drawn in perspective as it drives,
// with a chase camera (or side, front, above, corner close-up and trackside cameras) that can be orbited with the mouse.
// Both engines drive the same picture: the body takes the run's position, heading, roll and pitch, and every corner is posed
// from its wheel travel and the rack through the kinematic tables the 15-DOF model runs on (Kernel A): wishbones, uprights,
// toe links, push / pull rods, rockers, springs and dampers and the steering rack, with a thin outline through the chassis
// pickups for the body's motion, and tyres that steer, camber, spin at the wheel speed and can be coloured by load, with
// tyre force arrows, and the steering column (steering wheel, shafts, joints, bevel box and pinion) turning with the rack.
// Nothing else of the car is drawn: the view is for the kinematics, the steering and the tyres.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Linq;
using System.Windows.Forms;
using EastLap.Core;
using EastLap.IO;
using EastLap.Dynamics;
using EastLap.Kinematics;
using EastLap.Model;

namespace EastLap.UI
{
    /// <summary>The car's geometry and how to pose it from a run's sample (design frame: x forward, y left, z up, mm).</summary>
    public sealed class CarRig
    {
        public sealed class CornerPose
        {
            public Vec3 CLF, CLA, CUF, CUA, LBJ, UBJ, TieI, TieO, RodW, RodR, WC, CP, BrgI, BrgO;
            /// <summary>Spin axis (unit, pointing to the car's left).</summary>
            public Vec3 Axis;
            public Vec3 PivF, PivR, Hev, Rol;
            public bool Rocker, Rod, RolOnRocker;
            public double Spin, Omega, Fz, Fx, Fy, Camber, Slip, Travel;
        }

        public sealed class Pose
        {
            public Mat3 R = Mat3.Identity; public Vec3 O; public CornerPose[] C = new CornerPose[4];
            public double Speed, Yaw;
            /// <summary>Steering wheel angle for the column (deg, + = to the left), from the rack.</summary>
            public double WheelDeg;
            /// <summary>A design point (mm, car frame) in the world (m).</summary>
            public Vec3 W(Vec3 mm) => O + R * (mm * 0.001);
            public Vec3 Dir(Vec3 d) => R * d;
        }

        public VehicleTables T; public Vec3 CG; public string Name = "";
        public double[] Rw = new double[4], Kt = new double[4], Fz0 = new double[4];
        public double TyreW = 0.19, Wheelbase = 1530, XFront, XRear;
        readonly Vec3[] lbj0 = new Vec3[4], brgI = new Vec3[4], brgO = new Vec3[4], rodR0 = new Vec3[4];
        readonly bool[] hasRod = new bool[4]; readonly Mat3[] f0t = new Mat3[4];
        /// <summary>Chassis outline: segments through the inboard pickups (design frame, mm), so the body's roll, pitch and heave show.</summary>
        public readonly List<(Vec3 a, Vec3 b)> Chassis = new List<(Vec3, Vec3)>(); public bool Steered;
        /// <summary>The steering column (null when the vehicle has none entered), the rack travel per steering-wheel turn, and +1 when
        /// + rack steers the car to the left (-1 otherwise).</summary>
        public SteeringColumnGeometry.Nodes Column; public double RackMmPerRev = double.NaN; public int LeftSign = 1;
        public double WheelDegFor(double rack) => SteeringColumnGeometry.WheelDegForRack(rack, RackMmPerRev, LeftSign);

        public static CarRig From(Vehicle v, VehicleModel m)
        {
            var r = new CarRig { T = m.T, CG = m.D.SprungCG, Name = v.Name ?? "" };
            for (int i = 0; i < 4; i++)
            {
                r.Rw[i] = m.Rw[i] > 0.05 ? m.Rw[i] : 0.2; r.Kt[i] = m.Kt[i] > 1000 ? m.Kt[i] : 1e5; r.Fz0[i] = m.Fz0[i] > 10 ? m.Fz0[i] : 700;
            }
            try { r.TyreW = Stats.Clamp(Chrono.ChronoEngine.TyreWidthMm(v) / 1000, 0.1, 0.4); } catch { }
            for (int i = 0; i < 4; i++)
            {
                var ct = m.T.C[i]; var d = ct.Def; var ax = v.Axle(i < 2 ? "front" : "rear"); bool left = i % 2 == 0;
                r.lbj0[i] = d.PL; r.f0t[i] = Frame(d.PL, d.PU, d.PS).Transpose();
                var sp = d.SP0.Norm > 0.5 ? d.SP0.Normalized() : new Vec3(0, left ? 1 : -1, 0);   // outboard
                r.brgO[i] = ax.Has("brg_o") ? ax.P("brg_o", left) : d.WC - sp * 25;
                r.brgI[i] = ax.Has("brg_i") ? ax.P("brg_i", left) : d.WC - sp * 75;
                r.hasRod[i] = ax.Has("rod_w") && ax.Has("rod_r"); if (r.hasRod[i]) r.rodR0[i] = ax.P("rod_r", left);
            }
            r.BuildChassis();
            try { r.Column = SteeringColumnGeometry.Resolve(v); r.RackMmPerRev = v.Steering.RackMmPerRev; r.LeftSign = r.RackLeftSign(); } catch { r.Column = null; }
            return r;
        }

        /// <summary>Orthonormal frame (columns) from three points of a rigid body.</summary>
        static Mat3 Frame(Vec3 a, Vec3 b, Vec3 c)
        {
            var e1 = (b - a).Normalized(); var q = c - a; var e2 = (q - e1 * Vec3.Dot(q, e1)).Normalized(); var e3 = Vec3.Cross(e1, e2);
            return new Mat3 { M00 = e1.X, M10 = e1.Y, M20 = e1.Z, M01 = e2.X, M11 = e2.Y, M21 = e2.Z, M02 = e3.X, M12 = e3.Y, M22 = e3.Z };
        }

        /// <summary>Which way the rack moves for a left turn: + rack turns the steered front-left (or rear-left) wheel's heading left?</summary>
        int RackLeftSign()
        {
            int i = T.C[0].Steered ? 0 : T.C[2].Steered ? 2 : -1; if (i < 0) return 1; var ct = T.C[i];
            double d = Math.Max(0.2, Math.Min(2, 0.25 * Math.Min(Math.Abs(ct.Rack[0]), Math.Abs(ct.Rack[ct.NR - 1]))));
            Func<double, double> heading = rk => { var a = PoseCorner(i, 0, rk).Axis; return Math.Atan2(-a.X, a.Y); };   // the spin axis points left: its heading
            double h = heading(d) - heading(-d); return h >= 0 ? 1 : -1;
        }

        void BuildChassis()
        {
            var C = T.C;
            XFront = 0.5 * (C[0].Def.WC.X + C[1].Def.WC.X); XRear = 0.5 * (C[2].Def.WC.X + C[3].Def.WC.X); Wheelbase = Math.Max(800, XFront - XRear);
            Steered = C[0].Steered;
            // a box through the outermost pickups: lower and upper rails front to rear, cross members and posts at each end
            Func<int, Vec3> lf = k => C[k].Def.CLF, uf = k => C[k].Def.CUF, lr = k => C[2 + k].Def.CLA, ur = k => C[2 + k].Def.CUA;
            for (int s = 0; s < 2; s++) { Chassis.Add((lf(s), lr(s))); Chassis.Add((uf(s), ur(s))); Chassis.Add((lf(s), uf(s))); Chassis.Add((lr(s), ur(s))); }
            Chassis.Add((lf(0), lf(1))); Chassis.Add((uf(0), uf(1))); Chassis.Add((lr(0), lr(1))); Chassis.Add((ur(0), ur(1)));
        }

        /// <summary>The car at a sample: body pose from position, heading, roll and pitch (roll, pitch and wheel travel scaled by
        /// k to exaggerate the motion), height so the tyres meet the ground, and every corner from its travel and the rack.
        /// at / yaw override the position and heading (a car drawn alongside another).</summary>
        public Pose Posed(double[] s, double k = 1, Vec3? at = null, double? yaw = null)
        {
            var p = new Pose();
            double V(int j, double dflt = 0) => s != null && j < s.Length && !double.IsNaN(s[j]) && !double.IsInfinity(s[j]) ? s[j] : dflt;
            double rack = V(LiveRun.Rack);
            for (int i = 0; i < 4; i++)
            {
                var c = PoseCorner(i, V(LiveRun.Trv + i) * k, rack);
                c.Spin = V(LiveRun.Spin + i); c.Omega = V(LiveRun.Wsp + i, V(LiveRun.U) * 3.6) / 3.6 / Rw[i];
                c.Fz = V(LiveRun.Fz + i, Fz0[i]); c.Fx = V(LiveRun.Fxw + i); c.Fy = V(LiveRun.Fyw + i);
                c.Camber = V(LiveRun.Cam + i, double.NaN); c.Slip = V(LiveRun.Sa + i, double.NaN);
                p.C[i] = c;
            }
            const double D2R = Math.PI / 180;
            double ps = yaw ?? V(LiveRun.Head) * D2R;
            p.R = Mat3.RotZ(ps) * Mat3.RotY(V(LiveRun.Pitch) * k * D2R) * Mat3.RotX(V(LiveRun.Roll) * k * D2R); p.Yaw = ps;
            var cg = p.R * (CG * 0.001); var xy = at ?? new Vec3(V(LiveRun.X), V(LiveRun.Y), 0);
            double z = 0;
            for (int i = 0; i < 4; i++) { double defl = Stats.Clamp((p.C[i].Fz - Fz0[i]) / Kt[i], -0.03, 0.03); z += -defl - (p.R * (p.C[i].CP * 0.001)).Z; }
            p.O = new Vec3(xy.X - cg.X, xy.Y - cg.Y, z / 4);
            p.Speed = V(LiveRun.U); p.WheelDeg = WheelDegFor(rack);
            return p;
        }

        /// <summary>The car on a K&amp;C rig: the body held at its design position (world = design frame), each corner at its
        /// travel and the rack, and the wheels turned further by any compliance deflection (deg, scaled for visibility).</summary>
        public Pose PosedRig(double[] travel, double rack, double[] fz, double[] steerDelta = null, double[] camberDelta = null, double deltaScale = 1)
        {
            var p = new Pose { R = Mat3.Identity, O = Vec3.Zero, Yaw = 0, WheelDeg = WheelDegFor(Stats.Finite(rack) ? rack : 0) };
            for (int i = 0; i < 4; i++)
            {
                var c = PoseCorner(i, travel != null && Stats.Finite(travel[i]) ? travel[i] : 0, Stats.Finite(rack) ? rack : 0);
                c.Fz = fz != null && Stats.Finite(fz[i]) ? fz[i] : Fz0[i]; c.Camber = c.Slip = double.NaN;
                double ds = steerDelta != null && Stats.Finite(steerDelta[i]) ? steerDelta[i] * deltaScale : 0, dc = camberDelta != null && Stats.Finite(camberDelta[i]) ? camberDelta[i] * deltaScale : 0;
                if (Math.Abs(ds) > 1e-6 || Math.Abs(dc) > 1e-6)
                {
                    // compliance: the wheel and upright turn about the wheel centre (steer about the vertical, camber about the forward axis; + = top out)
                    const double D2R = Math.PI / 180; bool left = i % 2 == 0;
                    var Rm = Mat3.RotX((left ? -dc : dc) * D2R) * Mat3.RotZ(ds * D2R); var wc = c.WC;
                    Func<Vec3, Vec3> T = q => wc + Rm * (q - wc);
                    c.UBJ = T(c.UBJ); c.LBJ = T(c.LBJ); c.TieO = T(c.TieO); c.BrgI = T(c.BrgI); c.BrgO = T(c.BrgO); c.CP = T(c.CP); c.Axis = (Rm * c.Axis).Normalized();
                }
                p.C[i] = c;
            }
            return p;
        }

        /// <summary>One corner at a wheel travel (mm) and rack (mm), from the kinematic tables and the rocker.</summary>
        CornerPose PoseCorner(int i, double travelMm, double rack)
        {
            var ct = T.C[i]; var d = ct.Def; var c = new CornerPose();
            double tr = Stats.Clamp(travelMm, T.ZMin, T.ZMax); c.Travel = tr;
            double rk = ct.Steered ? Stats.Clamp(rack, ct.Rack[0], ct.Rack[ct.NR - 1]) : 0;
            var w = ct.Weights(tr, rk);
            c.UBJ = CornerTable.E(ct.UBJ, w); c.LBJ = CornerTable.E(ct.LBJ, w); c.TieO = CornerTable.E(ct.TieO, w); c.RodW = CornerTable.E(ct.RodW, w);
            c.WC = new Vec3(CornerTable.E(ct.WcX, w), CornerTable.E(ct.WcY, w), CornerTable.E(ct.WcZ, w));
            c.CP = new Vec3(CornerTable.E(ct.CpX, w), CornerTable.E(ct.CpY, w), CornerTable.E(ct.CpZ, w));
            var n = new Vec3(CornerTable.E(ct.Nx, w), CornerTable.E(ct.Ny, w), CornerTable.E(ct.Nz, w)).Normalized(); if (n.Y < 0) n = -n; c.Axis = n;
            c.CLF = d.CLF; c.CLA = d.CLA; c.CUF = d.CUF; c.CUA = d.CUA;
            c.TieI = ct.Steered ? d.TIE0 + d.RackAxis * rk : d.TIE0;
            var ru = Frame(c.LBJ, c.UBJ, c.TieO) * f0t[i]; var lb = c.LBJ; var l0 = lbj0[i];
            Func<Vec3, Vec3> U = q => lb + ru * (q - l0);
            c.BrgI = U(brgI[i]); c.BrgO = U(brgO[i]);
            var ro = T.Rockers[i / 2]; int side = i % 2;
            if (ro != null)
            {
                var rd = ro.Def(side); double th;
                if (ro.TableZ != null) th = ro.ThetaFast(side, tr); else if (!ro.SolveTheta(side, tr, out th)) th = 0;
                // the rocker tables follow wheel travel only; steering moves the rod's wheel end a little too, so the angle is
                // refined to keep the rod its true length against the posed wheel end (a fraction of a degree)
                double L0 = Vec3.Dist(rd.RodRocker, rd.RodWheel);
                for (int it = 0; it < 4 && L0 > 1; it++)
                {
                    double f = Vec3.Dist(ro.RotatePoint(side, rd.RodRocker, th), c.RodW) - L0; if (Math.Abs(f) < 1e-4) break;
                    double df = (Vec3.Dist(ro.RotatePoint(side, rd.RodRocker, th + 1e-4), c.RodW) - L0 - f) / 1e-4; if (Math.Abs(df) < 1e-6) break;
                    th -= Stats.Clamp(f / df, -0.05, 0.05);
                }
                c.Rocker = c.Rod = true; c.PivF = rd.PivFor; c.PivR = rd.PivAft;
                c.RodR = ro.RotatePoint(side, rd.RodRocker, th); c.Hev = ro.RotatePoint(side, rd.HevPnt, th);
                c.RolOnRocker = !ro.Corner; c.Rol = ro.Corner ? rd.RolPnt : ro.RotatePoint(side, rd.RolPnt, th);
            }
            else if (hasRod[i]) { c.Rod = true; c.RodR = rodR0[i]; }
            return c;
        }

        /// <summary>A sample of the car standing still at (x, y) with heading psi (deg): for the view before a run.</summary>
        public double[] StaticSample(double x, double y, double psiDeg)
        {
            var s = new double[LiveRun.Spin + 4]; for (int i = 0; i < s.Length; i++) s[i] = 0;
            s[LiveRun.X] = x; s[LiveRun.Y] = y; s[LiveRun.Head] = psiDeg; for (int i = 0; i < 4; i++) { s[LiveRun.Fz + i] = Fz0[i]; s[LiveRun.Cam + i] = double.NaN; s[LiveRun.Sa + i] = double.NaN; }
            return s;
        }
    }

    /// <summary>The 3-D view: the followed car (and the other one as a ghost, or alongside for comparison) on the track.</summary>
    public sealed class Live3DView : Control
    {
        public readonly List<LiveRun> Runs = new List<LiveRun>(); public double Time; public int FollowIndex; public CarRig Rig;
        public Track Track, Line; public double[] Preview;
        public int Preset; public double Exaggerate = 1; public bool Forces = true, LoadColours = true, WheelData, Minimap = true;
        /// <summary>Driver HUD (speed, pedals, steering wheel, g-g trace) and skid marks of sliding tyres.</summary>
        public bool Hud, SkidMarks = true;
        /// <summary>A body shape (OBJ) drawn on the sprung mass of every car; null = the wireframe chassis only.</summary>
        public BodyMesh Body;
        /// <summary>The other car: 0 hidden, 1 a ghost where it is on track, 2 alongside the followed car (same moment, side by side).</summary>
        public int Other = 1;
        /// <summary>Simulated seconds per displayed frame (for motion blur of the wheels).</summary>
        public double FrameDt = 1 / 30.0;
        public string Message = "Choose a track and press Drive the lap.";
        /// <summary>Time the last frame took to draw (ms).</summary>
        public double LastPaintMs;
        public static readonly string[] Presets = { "Chase", "Side", "Front", "Above", "Front-left corner", "Front axle, low", "Trackside (TV)" };

        /// <summary>A still scene (model view) or one step of a K&amp;C rig sweep: the posed car, the pads under the wheels (top z,
        /// m; NaN = no pad under that wheel), the loads applied at the contact patches (N, world) and aligning moments (N m).</summary>
        public sealed class RigFrame
        {
            public CarRig.Pose Pose; public bool Pads = true; public double[] PadTop = { double.NaN, double.NaN, double.NaN, double.NaN };
            public Vec3[] Force = new Vec3[4]; public double[] Mz = new double[4]; public int ActiveAxle = -1; public string Title = "", Sub = "";
        }
        /// <summary>When set, the view shows this frame in the studio (on a floor, or on the rig's pads) instead of a run on a track.</summary>
        public Func<RigFrame> Studio;
        public static readonly string[] StudioPresets = { "Iso", "Front", "Side", "Top", "Rear", "Wheel corner", "Axle, low" };
        static readonly double[][] StudioOrbit = { new[] { 35.0, 22, 3.7 }, new[] { 0.0, 6, 3.8 }, new[] { 90.0, 5, 4.4 }, new[] { 180.0, 84, 4.8 }, new[] { 180.0, 10, 3.8 }, new[] { 40.0, 14, 1.7 }, new[] { 0.0, 2, 2.8 } };
        public int StudioPreset;

        // ------------------------------------------------------------------ parts: picking and highlighting (the model view)
        /// <summary>A body that can be clicked in the studio: its wireframe and its centre of mass (mm, car frame).</summary>
        public sealed class Pickable { public object Tag; public string Name; public List<(Vec3 a, Vec3 b)> Segs = new List<(Vec3, Vec3)>(); public Vec3 Cm; public double Mass; }
        public List<Pickable> Pickables = new List<Pickable>();
        /// <summary>The selected part (its Tag), drawn highlighted with its centre-of-mass symbol.</summary>
        public object Selected;
        /// <summary>Draw every part's centre-of-mass symbol (and make them clickable).</summary>
        public bool ShowCms;
        /// <summary>A part was clicked (null: empty space), or double-clicked.</summary>
        public event Action<object> Picked, PickedDouble;
        CarRig.Pose pickPose; Pickable hoverPick; Point downAt; readonly ToolTip pickTip = new ToolTip { InitialDelay = 300 }; string pickTipText = "";
        bool PickArmed => Studio != null && pickPose != null && Pickables.Count > 0;
        static double SegDist(PointF p, PointF a, PointF b)
        {
            double dx = b.X - a.X, dy = b.Y - a.Y, l2 = dx * dx + dy * dy, t = l2 < 1e-9 ? 0 : Math.Max(0, Math.Min(1, ((p.X - a.X) * dx + (p.Y - a.Y) * dy) / l2));
            double ex = a.X + t * dx - p.X, ey = a.Y + t * dy - p.Y; return Math.Sqrt(ex * ex + ey * ey);
        }
        /// <summary>The part under the mouse: the nearest wireframe line (or shown centre of mass) within a few pixels, the nearer one on a tie.</summary>
        Pickable PickAt(Point pt)
        {
            if (!PickArmed) return null; var pose = pickPose; Pickable best = null; double bd = Theme.Px(7), bz = double.MaxValue;
            foreach (var pk in Pickables)
            {
                foreach (var (a, b) in pk.Segs)
                {
                    Vec3 wa = pose.W(a), wb = pose.W(b); if (Depth(wa) < Near || Depth(wb) < Near) continue;
                    double d = SegDist(pt, P(wa), P(wb)), z = 0.5 * (Depth(wa) + Depth(wb));
                    if (d < bd - 0.5 || d < bd + 0.5 && z < bz) { best = pk; bd = d; bz = z; }
                }
                if (ShowCms || Equals(pk.Tag, Selected) || pk.Segs.Count == 0 && ShowCms)
                {
                    var w = pose.W(pk.Cm); if (Depth(w) < Near) continue; var q = P(w);
                    double d = Math.Sqrt((q.X - pt.X) * (q.X - pt.X) + (q.Y - pt.Y) * (q.Y - pt.Y)) - Theme.Px(2);
                    if (d < bd) { best = pk; bd = d; bz = Depth(w); }
                }
            }
            return best;
        }
        /// <summary>The centre-of-mass symbol: a circle in quarters, alternately filled.</summary>
        static void CmSymbol(Graphics g, PointF c, float r, Color fill, Color edge)
        {
            var sm = g.SmoothingMode; g.SmoothingMode = SmoothingMode.AntiAlias; var box = new RectangleF(c.X - r, c.Y - r, 2 * r, 2 * r);
            using (var w = new SolidBrush(Color.White)) g.FillEllipse(w, box);
            using (var b = new SolidBrush(fill)) { g.FillPie(b, box.X, box.Y, box.Width, box.Height, 0, 90); g.FillPie(b, box.X, box.Y, box.Width, box.Height, 180, 90); }
            using (var p = new Pen(edge, 1.2f)) g.DrawEllipse(p, box);
            g.SmoothingMode = sm;
        }
        void PaintPicks(Graphics g, CarRig.Pose pose)
        {
            pickPose = pose; if (Pickables.Count == 0) return;
            var sm = g.SmoothingMode; g.SmoothingMode = SmoothingMode.AntiAlias;
            Color hot = Theme.Contrast, hov = Dk ? Color.FromArgb(255, 214, 120) : Color.FromArgb(240, 150, 40);
            void Lines(Pickable pk, Color c, float w)
            {
                using (var pen = new Pen(c, w) { StartCap = LineCap.Round, EndCap = LineCap.Round })
                    foreach (var (a, b) in pk.Segs) { Vec3 wa = pose.W(a), wb = pose.W(b); if (Depth(wa) < Near || Depth(wb) < Near) continue; g.DrawLine(pen, P(wa), P(wb)); }
            }
            if (ShowCms)
                foreach (var pk in Pickables) { var w = pose.W(pk.Cm); if (Depth(w) >= Near && pk.Mass > 0) CmSymbol(g, P(w), Math.Max(3f, Math.Min(7f, (float)(2.2 + Math.Sqrt(pk.Mass)))), Dk ? Color.FromArgb(40, 40, 40) : Color.FromArgb(30, 30, 30), Dk ? Color.FromArgb(230, 230, 230) : Color.FromArgb(30, 30, 30)); }
            if (hoverPick != null && !Equals(hoverPick.Tag, Selected)) Lines(hoverPick, Color.FromArgb(200, hov), Math.Max(2.5f, Theme.Px(3)));
            var sel = Pickables.FirstOrDefault(q => Equals(q.Tag, Selected));
            if (sel != null)
            {
                Lines(sel, hot, Math.Max(3.5f, Theme.Px(4)));
                var w = pose.W(sel.Cm);
                if (Depth(w) >= Near)
                {
                    var c = P(w); CmSymbol(g, c, Theme.Px(7), hot, Color.FromArgb(60, 30, 0));
                    var label = $"{sel.Name}  {sel.Mass:0.###} kg"; var sz = g.MeasureString(label, Theme.Bold);
                    var box = new RectangleF(c.X + Theme.Px(10), c.Y - sz.Height - Theme.Px(6), sz.Width + Theme.Px(6), sz.Height + Theme.Px(2));
                    if (box.Right > Width - 4) box.X = c.X - Theme.Px(10) - box.Width; if (box.Y < 4) box.Y = c.Y + Theme.Px(8);
                    using (var b = new SolidBrush(Color.FromArgb(235, 255, 255, 225))) g.FillRectangle(b, box);
                    using (var p = new Pen(Color.FromArgb(120, 120, 120))) g.DrawRectangle(p, box.X, box.Y, box.Width, box.Height);
                    using (var tb = new SolidBrush(Color.Black)) g.DrawString(label, Theme.Bold, tb, box.X + Theme.Px(3), box.Y + Theme.Px(1));
                }
            }
            g.SmoothingMode = sm;
        }
        /// <summary>The axle the studio camera frames (0 front, 1 rear, 2 the whole car): a single-axle rig is shown close up.</summary>
        public int StudioAxle = 2;
        public void SetStudioPreset(int i)
        {
            StudioPreset = Math.Max(0, Math.Min(StudioPresets.Length - 1, i)); var o = StudioOrbit[StudioPreset]; az = o[0]; el = o[1]; dist = o[2];
            if (StudioAxle == 1 && (StudioPreset == 5 || StudioPreset == 6)) az = 180 - az;   // look at the rear corner and axle from behind
            if (StudioAxle == 0 || StudioAxle == 1) { if (StudioPreset <= 4) dist *= 0.7; }
            Invalidate();
        }
        readonly double[] wheelGround = { 0.001, 0.001, 0.001, 0.001 }; bool shadows = true;
        static readonly double[][] PresetOrbit =
        {   // azimuth (deg, 0 = ahead of the car, 90 = its left), elevation (deg), distance (m)
            new[] { 180.0, 12, 4.2 }, new[] { 90.0, 6, 3.5 }, new[] { 0.0, 9, 3.7 }, new[] { 180.0, 70, 4.6 }, new[] { 38.0, 12, 1.6 }, new[] { 0.0, 3, 3.0 }, new[] { 0.0, 0, 0 },
        };
        double az = 180, el = 12, dist = 4.2; bool orbited; Point last; MouseButtons btn;
        double camYaw = double.NaN, lastTime = double.NaN; int lastPreset = -1; int trackIdx = -1;
        PointF[] mini; RectangleF miniBounds;

        public Live3DView()
        {
            DoubleBuffered = true; SetStyle(ControlStyles.ResizeRedraw | ControlStyles.AllPaintingInWmPaint | ControlStyles.UserPaint | ControlStyles.OptimizedDoubleBuffer | ControlStyles.Selectable, true);
            MouseEnter += (s, e) => Focus();
        }

        /// <summary>Cones the shown run strikes (index into Track.Cones, race time): drawn red and knocked over from that time on.</summary>
        public List<ConeHit> StruckCones;
        public void SetTrack(Track tr, Track line)
        {
            Track = tr; Line = line; trackIdx = -1; mini = null; StruckCones = null;
            if (tr != null && tr.N > 2)
            {
                int step = Math.Max(1, tr.N / 400); mini = Enumerable.Range(0, tr.N / step).Select(i => new PointF((float)tr.X[i * step], (float)tr.Y[i * step])).ToArray();
                float x0 = mini.Min(p => p.X), x1 = mini.Max(p => p.X), y0 = mini.Min(p => p.Y), y1 = mini.Max(p => p.Y);
                miniBounds = new RectangleF(x0, y0, Math.Max(1, x1 - x0), Math.Max(1, y1 - y0));
            }
            Invalidate();
        }

        public void SetPreset(int i) { Preset = Math.Max(0, Math.Min(Presets.Length - 1, i)); var o = PresetOrbit[Preset]; az = o[0]; el = o[1]; dist = o[2]; orbited = false; Invalidate(); }

        // ------------------------------------------------------------------ mouse: orbit about the car, zoom
        protected override void OnMouseDown(MouseEventArgs e) { base.OnMouseDown(e); last = downAt = e.Location; btn = e.Button; Focus(); }
        protected override void OnMouseUp(MouseEventArgs e)
        {
            base.OnMouseUp(e); var was = btn; btn = MouseButtons.None;
            // a click (no drag) on a part selects it; on empty space, clears the selection
            if (was == MouseButtons.Left && PickArmed && Math.Abs(e.X - downAt.X) + Math.Abs(e.Y - downAt.Y) <= Theme.Px(4)) Picked?.Invoke(PickAt(e.Location)?.Tag);
        }
        protected override void OnMouseLeave(EventArgs e) { base.OnMouseLeave(e); if (hoverPick != null) { hoverPick = null; Invalidate(); } }
        protected override void OnMouseMove(MouseEventArgs e)
        {
            base.OnMouseMove(e);
            if (btn == MouseButtons.None && PickArmed)
            {
                var h = PickAt(e.Location); if (h != hoverPick) { hoverPick = h; Cursor = h != null ? Cursors.Hand : Cursors.Default; Invalidate(); }
                var t = h == null ? "" : $"{h.Name}  ({h.Mass:0.###} kg)\nClick to select, double-click to modify.";
                if (t != pickTipText) { pickTipText = t; pickTip.SetToolTip(this, t); }
            }
            if (btn == MouseButtons.Left && (Preset != 6 || Studio != null))
            {
                az -= (e.X - last.X) * 0.45; el = Math.Max(1, Math.Min(85, el + (e.Y - last.Y) * 0.3)); orbited = true; Invalidate();
            }
            last = e.Location;
        }
        protected override void OnMouseWheel(MouseEventArgs e)
        {
            base.OnMouseWheel(e); if (Preset == 6 && Studio == null) return;
            dist = Math.Max(0.8, Math.Min(60, dist * Math.Pow(0.88, e.Delta / 120.0))); orbited = true; Invalidate();
        }
        protected override void OnMouseDoubleClick(MouseEventArgs e)
        {
            base.OnMouseDoubleClick(e);
            var pk = e.Button == MouseButtons.Left ? PickAt(e.Location) : null; if (pk != null) { btn = MouseButtons.None; PickedDouble?.Invoke(pk.Tag); return; }
            if (Studio != null) SetStudioPreset(StudioPreset); else SetPreset(Preset);
        }

        // ------------------------------------------------------------------ camera
        Vec3 E, Fw, Rt, Up; double focal, cx, cy; const double Near = 0.12;
        static double Clamp(double v) => v < -3e5 ? -3e5 : v > 3e5 ? 3e5 : v;
        PointF P(Vec3 w) { var d = w - E; double z = Math.Max(Near * 0.999, Vec3.Dot(d, Fw)); return new PointF((float)Clamp(cx + focal * Vec3.Dot(d, Rt) / z), (float)Clamp(cy - focal * Vec3.Dot(d, Up) / z)); }
        double Depth(Vec3 w) => Vec3.Dot(w - E, Fw);
        /// <summary>Pixels per metre at a point.</summary>
        double Px(Vec3 w) => focal / Math.Max(Near, Depth(w));

        PointF[] ClipPoly(IList<Vec3> poly)
        {
            var o = new List<PointF>(poly.Count + 2); int n = poly.Count;
            for (int i = 0; i < n; i++)
            {
                var a = poly[i]; var b = poly[(i + 1) % n]; double da = Depth(a) - Near, db = Depth(b) - Near;
                if (da >= 0) o.Add(P(a));
                if ((da >= 0) != (db >= 0)) o.Add(P(a + (b - a) * (da / (da - db))));
            }
            return o.Count >= 3 ? o.ToArray() : null;
        }
        bool ClipLine(ref Vec3 a, ref Vec3 b)
        {
            double da = Depth(a) - Near, db = Depth(b) - Near;
            if (da < 0 && db < 0) return false;
            if (da < 0) a = a + (b - a) * (da / (da - db)); else if (db < 0) b = a + (b - a) * (da / (da - db));
            return true;
        }

        void SetCamera(Vec3 eye, Vec3 target, double fovDeg = 52)
        {
            E = eye; Fw = (target - eye).Normalized(); if (Fw.Norm < 0.5) Fw = Vec3.UnitX;
            Rt = Vec3.Cross(Fw, Vec3.UnitZ); if (Rt.Norm < 1e-6) Rt = new Vec3(Math.Sin(camYaw), -Math.Cos(camYaw), 0); Rt = Rt.Normalized(); Up = Vec3.Cross(Rt, Fw);
            cx = Width / 2.0; cy = Height / 2.0; focal = (Height / 2.0) / Math.Tan(fovDeg * Math.PI / 360);
        }

        // ------------------------------------------------------------------ scene palette
        static Color Mix(Color a, Color b, double t) { t = t < 0 ? 0 : t > 1 ? 1 : t; return Color.FromArgb((int)(a.A + (b.A - a.A) * t), (int)(a.R + (b.R - a.R) * t), (int)(a.G + (b.G - a.G) * t), (int)(a.B + (b.B - a.B) * t)); }
        static Color Shade(Color c, double f) { f = Math.Max(0, f); return Color.FromArgb(c.A, Math.Min(255, (int)(c.R * f)), Math.Min(255, (int)(c.G * f)), Math.Min(255, (int)(c.B * f))); }
        static Color Alpha(Color c, double a) => Color.FromArgb(Math.Max(0, Math.Min(255, (int)(c.A * a))), c.R, c.G, c.B);
        static readonly Vec3 Sun = new Vec3(0.35, 0.25, 0.9).Normalized();
        static double Lit(Vec3 n) => 0.55 + 0.45 * Math.Max(0, Vec3.Dot(n, Sun));
        static readonly Color SkyTop = Color.FromArgb(118, 166, 214), Horizon = Color.FromArgb(214, 226, 236), Grass = Color.FromArgb(104, 146, 84), Asphalt = Color.FromArgb(118, 120, 124);
        Color Fog(Color c, double d) => Mix(c, BgCol, Math.Min(0.92, Math.Max(0, (d - 30) / 150)));

        // wireframe palette: every part is drawn as lines in its own colour, on a plain background with a floor grid
        static bool Dk => Theme.ViewDark;
        static Color BgCol => Theme.ViewMid;
        static Color GridCol => Dk ? Color.FromArgb(58, 76, 106) : Color.FromArgb(218, 221, 225);
        static Color GridAxis => Dk ? Color.FromArgb(96, 116, 150) : Color.FromArgb(190, 194, 200);
        static Color WireCol => Dk ? Color.FromArgb(200, 206, 214) : Color.FromArgb(60, 66, 76);
        static Color DimCol => Dk ? Color.FromArgb(104, 110, 118) : Color.FromArgb(156, 161, 168);
        static Color TitleCol => Dk ? Color.White : Color.FromArgb(24, 26, 30);
        static Color CWishbone => WireCol; static Color CChassis => DimCol; static Color CUpright => WireCol; static Color CRim => DimCol; static Color CDamper => DimCol;
        static readonly Color CToe = Color.FromArgb(70, 160, 230), CRod = Color.FromArgb(236, 140, 40), CRocker = Color.FromArgb(160, 118, 215), CRoll = Color.FromArgb(220, 70, 70),
            CFz = Color.FromArgb(46, 170, 100), CFxy = Color.FromArgb(240, 140, 30), CLight = Color.FromArgb(60, 120, 255), CHeavy = Color.FromArgb(240, 80, 40);
        static Color CSpring => Dk ? Color.FromArgb(236, 202, 50) : Color.FromArgb(190, 146, 10);
        /// <summary>The steering column (wheel, shafts, joints, pinion) and its bevel box.</summary>
        static Color CColumn => Dk ? Color.FromArgb(64, 214, 200) : Color.FromArgb(0, 150, 140);
        static Color CBevel => Dk ? Color.FromArgb(255, 96, 176) : Color.FromArgb(206, 40, 128);
        static Color TyreCol => Dk ? Color.FromArgb(160, 166, 174) : Color.FromArgb(92, 96, 104);

        // ------------------------------------------------------------------ painting
        readonly List<(double depth, Action<Graphics> draw)> prims = new List<(double, Action<Graphics>)>();

        protected override void OnPaint(PaintEventArgs e)
        {
            var g = e.Graphics; var sw = System.Diagnostics.Stopwatch.StartNew();
            try { Paint3D(g); }
            catch (Exception ex) { g.ResetTransform(); g.Clear(Theme.Bg); using (var b = new SolidBrush(Theme.Muted)) g.DrawString("3D view: " + ex.Message, Theme.UiFont, b, 10, 10); }
            LastPaintMs = sw.Elapsed.TotalMilliseconds;
        }

        int Follow => Math.Max(0, Math.Min(Runs.Count - 1, FollowIndex));

        void Paint3D(Graphics g)
        {
            g.SmoothingMode = SmoothingMode.AntiAlias;
            for (int i = 0; i < 4; i++) wheelGround[i] = 0.001; shadows = true;
            if (Studio != null) { PaintStudio(g); return; }
            double[] focus = Runs.Count > 0 ? Runs[Follow].At(Time) : Preview;
            if (Rig == null || focus == null)
            {
                Theme.PaintView(g, ClientRectangle);
                using (var b = new SolidBrush(Theme.ViewMuted)) { var sz = g.MeasureString(Message, Theme.UiFont); g.DrawString(Message, Theme.UiFont, b, (Width - sz.Width) / 2, (Height - sz.Height) / 2); }
                return;
            }
            var pose = Rig.Posed(focus, Exaggerate);
            // camera yaw follows the heading with a short lag (snaps after a jump in time or a new camera)
            double yawNow = pose.Yaw, dtSim = double.IsNaN(lastTime) ? 1e9 : Math.Abs(Time - lastTime);
            if (double.IsNaN(camYaw) || dtSim > 0.6 || lastPreset != Preset || Runs.Count == 0) camYaw = yawNow;
            else { double d = yawNow - camYaw; while (d > Math.PI) d -= 2 * Math.PI; while (d < -Math.PI) d += 2 * Math.PI; camYaw += d * (1 - Math.Exp(-dtSim / 0.28)); }
            lastTime = Time; lastPreset = Preset;
            var cgW = pose.W(Rig.CG); var fwd = new Vec3(Math.Cos(camYaw), Math.Sin(camYaw), 0); var leftv = new Vec3(-fwd.Y, fwd.X, 0);
            Vec3 target = new Vec3(cgW.X, cgW.Y, 0.32) + fwd * 0.15; double fov = 52;
            if (Preset == 4) target = pose.W(pose.C[0].WC);
            else if (Preset == 5) { var fa = 0.5 * (pose.W(pose.C[0].WC) + pose.W(pose.C[1].WC)); target = new Vec3(fa.X, fa.Y, 0.25); }
            if (Preset == 6 && Track != null && Track.N > 2)
            {
                var (eye, tvFocalScale) = Trackside(cgW);
                SetCamera(eye, new Vec3(cgW.X, cgW.Y, 0.3), fov); focal *= tvFocalScale;
            }
            else
            {
                double a = az * Math.PI / 180, ev = el * Math.PI / 180, dd = dist > 0.5 ? dist : 5.4;
                if (Other == 2 && Runs.Count > 1 && (Preset == 0 || Preset == 2 || Preset == 3)) { target = target + leftv * (-1.05); dd *= 1.2; }
                var dir = fwd * (Math.Cos(a) * Math.Cos(ev)) + leftv * (Math.Sin(a) * Math.Cos(ev)) + Vec3.UnitZ * Math.Sin(ev);
                var eye = target + dir * dd; if (eye.Z < 0.05) eye = new Vec3(eye.X, eye.Y, 0.05);
                SetCamera(eye, target, fov);
            }

            Theme.PaintView(g, ClientRectangle);
            DrawTrack(g, cgW);
            if (SkidMarks) DrawSkids(g);
            // the cars
            prims.Clear();
            int fi = Follow;
            if (Runs.Count > 1 && Other > 0)
                for (int i = 0; i < Runs.Count; i++)
                {
                    if (i == fi) continue; var s = Runs[i].At(Time); if (s == null) continue;
                    if (Other == 1) { var pg = Rig.Posed(s, Exaggerate); AddCar(g, pg, 0.33, Runs[i], 1650, Runs[i].Name + " (ghost)"); }
                    else
                    {
                        var at = Preset == 1 ? cgW + fwd * 3.6 : cgW + leftv * (-2.1); var pa = Rig.Posed(s, Exaggerate, new Vec3(at.X, at.Y, 0), pose.Yaw);
                        AddCar(g, pa, 1, Runs[i], 1350, Runs[i].Name + ", drawn beside to compare");
                    }
                }
            AddCar(g, pose, 1, Runs.Count > 0 ? Runs[fi] : null);
            AddCones(cgW);
            foreach (var pr in prims.OrderByDescending(q => q.depth)) { try { pr.draw(g); } catch { } }
            prims.Clear();
            Overlays(g, pose, focus);
        }

        // ------------------------------------------------------------------ studio and K&C rig
        void PaintStudio(Graphics g)
        {
            var fr = Studio(); var rig = Rig;
            if (fr?.Pose == null || rig == null)
            {
                Theme.PaintView(g, ClientRectangle);
                using (var b = new SolidBrush(Theme.ViewMuted)) { var msg = string.IsNullOrEmpty(Message) ? "Building the car..." : Message; var sz = g.MeasureString(msg, Theme.UiFont); g.DrawString(msg, Theme.UiFont, b, (Width - sz.Width) / 2, (Height - sz.Height) / 2); }
                return;
            }
            var pose = fr.Pose; shadows = !fr.Pads; camYaw = 0;
            double xm = 0.5 * (rig.XFront + rig.XRear);
            int axl = fr.ActiveAxle; bool one = axl == 0 || axl == 1; double xa = axl == 1 ? rig.XRear : rig.XFront;
            Vec3 target = pose.W(new Vec3(one ? 0.75 * xa + 0.25 * xm : xm, 0, one ? 230 : 260));
            if (StudioPreset == 5) target = pose.W(pose.C[axl == 1 ? 2 : 0].WC);
            else if (StudioPreset == 6) target = pose.W(new Vec3(xa, 0, 200));
            double a = az * Math.PI / 180, ev = el * Math.PI / 180;
            var dir = new Vec3(Math.Cos(a) * Math.Cos(ev), Math.Sin(a) * Math.Cos(ev), Math.Sin(ev));
            SetCamera(target + dir * Math.Max(0.6, dist), target, 48);
            double floorZ = fr.Pads ? -0.34 : 0;
            // a plain background and a floor grid
            Theme.PaintView(g, ClientRectangle);
            var c0 = pose.W(new Vec3(xm, 0, 0));
            for (int k = -12; k <= 12; k++)
            {
                double gx = Math.Round(c0.X * 2) / 2 + k * 0.5, gy = Math.Round(c0.Y * 2) / 2 + k * 0.5;
                Seg3(g, new Vec3(gx, c0.Y - 6, floorZ), new Vec3(gx, c0.Y + 6, floorZ), k == 0 ? GridAxis : GridCol, 0, 1f);
                Seg3(g, new Vec3(c0.X - 6, gy, floorZ), new Vec3(c0.X + 6, gy, floorZ), k == 0 ? GridAxis : GridCol, 0, 1f);
            }
            prims.Clear();
            // the rig's pads, floating under the tyres (the actuators and the chassis clamps are not drawn)
            if (fr.Pads)
                for (int i = 0; i < 4; i++)
                {
                    var cp = pose.W(pose.C[i].CP); double top = Stats.Finite(fr.PadTop[i]) ? fr.PadTop[i] : cp.Z; wheelGround[i] = top + 0.0005;
                    AddPad(new Vec3(cp.X, cp.Y, top), floorZ, fr.ActiveAxle == 2 || fr.ActiveAxle == i / 2);
                }
            AddCar(g, pose, 1, null);
            // loads applied at the contact patches (and the aligning moments as arcs)
            for (int i = 0; i < 4; i++)
            {
                var cp = pose.W(pose.C[i].CP); var f = fr.Force[i]; var at = new Vec3(cp.X, cp.Y, (fr.Pads && Stats.Finite(fr.PadTop[i]) ? fr.PadTop[i] : cp.Z) + 0.012);
                if (f.Norm > 5) Arrow(at, at + f / 2600.0, CFxy, 1);
                if (Math.Abs(fr.Mz[i]) > 1)
                {
                    double span = Stats.Clamp(fr.Mz[i] / 100.0 * 110, -170, 170) * Math.PI / 180, a0 = Math.PI / 2, rr = 0.17;
                    var pts = Enumerable.Range(0, 17).Select(k => at + new Vec3(Math.Cos(a0 + span * k / 16) * rr, Math.Sin(a0 + span * k / 16) * rr, 0)).ToArray();
                    double dep = Depth(at);
                    if (dep > Near) prims.Add((dep - 0.03, gg =>
                    {
                        if (pts.Any(q => Depth(q) < Near)) return;
                        using (var pen = new Pen(CFxy, 2f)) { pen.CustomEndCap = new AdjustableArrowCap(3.2f, 3.6f, true); gg.DrawLines(pen, pts.Select(P).ToArray()); }
                    }));
                }
            }
            foreach (var pr in prims.OrderByDescending(q => q.depth)) { try { pr.draw(g); } catch { } }
            prims.Clear();
            // title, legend and hint: plain text
            var items = new List<(Color, string)>();
            if (LoadColours) { items.Add((CLight, "tyre lightly loaded")); items.Add((CHeavy, "tyre heavily loaded (vs static)")); }
            if (Forces) items.Add((CFz, "wheel load"));
            if (fr.Force.Any(v => v.Norm > 5) || fr.Mz.Any(v => Math.Abs(v) > 1)) items.Add((CFxy, "load applied at the contact patch"));
            ColumnLegend(items);
            PaintPicks(g, pose);
            if (ShowCms) items.Add((Color.FromArgb(30, 30, 30), "part centre of mass"));
            if (Selected != null && Pickables.Any(q => Equals(q.Tag, Selected))) items.Add((Theme.Contrast, "selected part"));
            Captions(g, fr.Title ?? "", fr.Sub ?? "", Theme.Primary, items, Pickables.Count > 0 ? "Click a part to select it   ·   double-click to modify   ·   drag to orbit   ·   wheel to zoom" : "Drag to orbit   ·   wheel to zoom   ·   double-click to reset");
        }

        /// <summary>The view's title and subtitle (top left), the legend (bottom right) and the hint (bottom left), as plain text.</summary>
        static readonly Font CapFont = Theme.Face(10f, FontStyle.Bold); static readonly Font SpeedFont = Theme.Face(16f, FontStyle.Bold);
        void Captions(Graphics g, string t1, string t2, Color mark, List<(Color c, string t)> items, string hint)
        {
            var f = CapFont; var muted = Theme.ViewMuted;
            var s1 = g.MeasureString(t1, f);
            if (t1 != "" || t2 != "")
            {
                using (var cb = new SolidBrush(Dk ? Color.FromArgb(120, 190, 255) : mark)) g.FillRectangle(cb, 10, 12, 3, s1.Height + (t2 != "" ? 14 : 0));
                using (var tb = new SolidBrush(TitleCol)) g.DrawString(t1, f, tb, 17, 10);
                using (var tb = new SolidBrush(muted)) g.DrawString(t2, Theme.Small, tb, 18, 11 + s1.Height);
            }
            if (items.Count > 0)
            {
                float w = items.Max(q => g.MeasureString(q.t, Theme.Small).Width) + 26, y = Height - 14 - items.Count * 15, x = Width - w - 8;
                foreach (var (col, txt) in items)
                {
                    using (var p = new Pen(col, 2f)) g.DrawLine(p, x, y + 8, x + 14, y + 8);
                    using (var b = new SolidBrush(muted)) g.DrawString(txt, Theme.Small, b, x + 20, y + 1); y += 15;
                }
            }
            using (var b = new SolidBrush(muted)) g.DrawString(hint, Theme.Small, b, 78, Height - 18);
            // the global axis triad (bottom left), from the camera's right and up vectors
            var rt = Rt; var up = Up;
            Theme.Triad(g, new PointF(Theme.Px(36), Height - Theme.Px(36)), (x, y, z) => new PointF((float)(x * rt.X + y * rt.Y + z * rt.Z), (float)-(x * up.X + y * up.Y + z * up.Z)));
        }

        /// <summary>A rig pad: an outline under the tyre (it floats; the actuator is not drawn).</summary>
        void AddPad(Vec3 top, double floorZ, bool active)
        {
            double hx = 0.23, hy = 0.2; var col = active ? Theme.Primary : DimCol;
            var q = new[] { new Vec3(-hx, -hy, 0), new Vec3(hx, -hy, 0), new Vec3(hx, hy, 0), new Vec3(-hx, hy, 0) }.Select(v => top + v).ToArray();
            Loop(q, col, 1.4f, 1, 0.05);
        }

        /// <summary>Trackside camera: posts every 45 m along the track, alternately left and right, the one just ahead of the car; zoom keeps the car a steady size.</summary>
        (Vec3 eye, double zoom) Trackside(Vec3 car)
        {
            var tr = Track; int n = tr.N;
            int best = -1; double bd = double.MaxValue;
            if (trackIdx >= 0) for (int k = -60; k <= 60; k++) { int i = ((trackIdx + k) % n + n) % n; double d = Sq(tr.X[i] - car.X) + Sq(tr.Y[i] - car.Y); if (d < bd) { bd = d; best = i; } }
            if (best < 0 || bd > 100) for (int i = 0; i < n; i++) { double d = Sq(tr.X[i] - car.X) + Sq(tr.Y[i] - car.Y); if (d < bd) { bd = d; best = i; } }
            trackIdx = best;
            double sCar = tr.S[best], spacing = 45; int post = (int)Math.Ceiling((sCar - 12) / spacing); double sPost = post * spacing; if (tr.Closed && sPost > tr.Length) sPost -= tr.Length;
            int j = Array.BinarySearch(tr.S, sPost); if (j < 0) j = ~j; j = Math.Max(0, Math.Min(n - 1, j));
            double nx = -Math.Sin(tr.Psi[j]), ny = Math.Cos(tr.Psi[j]); bool leftSide = post % 2 == 0; double off = leftSide ? tr.EL_(j) + 4.5 : tr.ER_(j) - 4.5;
            var eye = new Vec3(tr.X[j] + nx * off, tr.Y[j] + ny * off, 1.7);
            double dd = Math.Sqrt(Sq(eye.X - car.X) + Sq(eye.Y - car.Y) + Sq(eye.Z - 0.3));
            return (eye, Math.Max(1, Math.Min(9, dd / 6.5)));
        }
        static double Sq(double v) => v * v;

        /// <summary>The track as lines: both edges, a cross line every 10 m (they stream past and show the speed), the racing
        /// line and the start line. Lines fade into the background with distance.</summary>
        void DrawTrack(Graphics g, Vec3 car)
        {
            var tr = Track; if (tr == null || tr.N < 3) { DrawPad(g, car); return; } int n = tr.N; const double R = 170;
            Func<int, Vec3> L = i => { double nx = -Math.Sin(tr.Psi[i]), ny = Math.Cos(tr.Psi[i]), l = tr.EL_(i); return new Vec3(tr.X[i] + nx * l, tr.Y[i] + ny * l, 0); };
            Func<int, Vec3> Rr = i => { double nx = -Math.Sin(tr.Psi[i]), ny = Math.Cos(tr.Psi[i]), r = tr.ER_(i); return new Vec3(tr.X[i] + nx * r, tr.Y[i] + ny * r, 0); };
            bool[] near = new bool[n]; for (int i = 0; i < n; i++) near[i] = Sq(tr.X[i] - E.X) + Sq(tr.Y[i] - E.Y) < R * R;
            int seg = n - (tr.Closed ? 0 : 1); const int chunk = 6;
            for (int i0 = 0; i0 < seg; i0 += chunk)
            {
                int i1 = Math.Min(seg, i0 + chunk); bool any = false; for (int i = i0; i <= i1 && !any; i++) any = near[i % n]; if (!any) continue;
                double d = Math.Sqrt(Sq(tr.X[(i0 + i1) / 2 % n] - E.X) + Sq(tr.Y[(i0 + i1) / 2 % n] - E.Y)); var ec = Fog(WireCol, d);
                var le = new List<Vec3>(); var re = new List<Vec3>(); for (int i = i0; i <= i1; i++) { le.Add(L(i % n)); re.Add(Rr(i % n)); }
                Strip(g, le, 0, ec, 0); Strip(g, re, 0, ec, 0);
            }
            for (int i = 0; i < seg; i++)
            {
                int j = (i + 1) % n; if (!near[i]) continue;
                if (Math.Floor(tr.S[i] / 10) == Math.Floor(tr.S[j] / 10)) continue;
                double d = Math.Sqrt(Sq(tr.X[i] - E.X) + Sq(tr.Y[i] - E.Y)); if (d > 110) continue;
                Strip(g, new List<Vec3> { L(i), Rr(i) }, 0, Fog(GridAxis, d), 0);
            }
            if (Line != null && Line.N > 2)
            {
                var rc = Alpha(Theme.Contrast, 0.5);
                for (int i0 = 0; i0 + 1 < Line.N; i0 += chunk)
                {
                    if (Sq(Line.X[i0] - E.X) + Sq(Line.Y[i0] - E.Y) > 90 * 90) continue;
                    var pl = new List<Vec3>(); for (int i = i0; i <= Math.Min(Line.N - 1, i0 + chunk); i++) pl.Add(new Vec3(Line.X[i], Line.Y[i], 0));
                    Strip(g, pl, 0, rc, 0);
                }
            }
            if (near[0]) Strip(g, new List<Vec3> { L(0), Rr(0) }, 0, Theme.Primary, 0);
        }
        static Vec3 Lerp(Vec3 a, Vec3 b, double t) => a + (b - a) * t;

        /// <summary>An open test area for events without a track: a 2 m grid on the ground around the car.</summary>
        void DrawPad(Graphics g, Vec3 car)
        {
            double cx = Math.Round(car.X / 2) * 2, cy = Math.Round(car.Y / 2) * 2;
            for (int k = -20; k <= 20; k++)
            {
                double gx = cx + k * 2, gy = cy + k * 2; var c = Math.Abs(Math.IEEERemainder(gx, 10)) < 0.01 ? GridAxis : GridCol; var c2 = Math.Abs(Math.IEEERemainder(gy, 10)) < 0.01 ? GridAxis : GridCol;
                Strip(g, new List<Vec3> { new Vec3(gx, cy - 40, 0), new Vec3(gx, cy + 40, 0) }, 0, Fog(c, Math.Abs(gx - E.X)), 0);
                Strip(g, new List<Vec3> { new Vec3(cx - 40, gy, 0), new Vec3(cx + 40, gy, 0) }, 0, Fog(c2, Math.Abs(gy - E.Y)), 0);
            }
        }

        /// <summary>A line on the ground along a polyline, shifted sideways by off (m, + left of travel).</summary>
        void Strip(Graphics g, List<Vec3> pl, double w, Color c, double off)
        {
            if (pl.Count < 2) return; int m = pl.Count; var q = new Vec3[m];
            for (int i = 0; i < m; i++) { var d = pl[Math.Min(m - 1, i + 1)] - pl[Math.Max(0, i - 1)]; var nn = new Vec3(-d.Y, d.X, 0).Normalized(); q[i] = pl[i] + nn * off; }
            using (var pen = new Pen(c, 1f))
                for (int i = 0; i + 1 < m; i++) { var a = q[i]; var b = q[i + 1]; if (ClipLine(ref a, ref b)) g.DrawLine(pen, P(a), P(b)); }
        }

        /// <summary>A 3-D segment as a line of a real-world width (m), clipped at the near plane.</summary>
        void Seg3(Graphics g, Vec3 a, Vec3 b, Color c, double widthM, float minPx = 1f)
        {
            if (!ClipLine(ref a, ref b)) return;
            float w = (float)Math.Max(minPx, Math.Min(40, widthM * Px(0.5 * (a + b))));
            using (var p = new Pen(c, w) { StartCap = LineCap.Round, EndCap = LineCap.Round }) g.DrawLine(p, P(a), P(b));
        }

        void AddCones(Vec3 car)
        {
            var tr = Track; if (tr?.Cones == null) return;
            Dictionary<int, double> hit = null; if (StruckCones != null) { hit = new Dictionary<int, double>(); foreach (var h in StruckCones) hit[h.Cone] = h.Time; }
            for (int ci = 0; ci < tr.Cones.Count; ci++)
            {
                var c = tr.Cones[ci]; if (c == null || c.Length < 2) continue; var p = new Vec3(c[0], c[1], 0);
                if (Sq(p.X - E.X) + Sq(p.Y - E.Y) > 90 * 90) continue; double dep = Depth(p); if (dep < Near) continue;
                // struck: red, and knocked over once the car has reached it
                double ht = double.NaN; bool struck = hit != null && hit.TryGetValue(ci, out ht), down = struck && (double.IsNaN(ht) || Time >= ht);
                prims.Add((dep, gg =>
                {
                    var side = Rt * 0.12; var apex = down ? p + new Vec3(0.3 * Fw.X, 0.3 * Fw.Y, 0.05) : p + new Vec3(0, 0, 0.3); var d = Math.Sqrt(Sq(p.X - E.X) + Sq(p.Y - E.Y));
                    var col = struck ? Color.FromArgb(235, 40, 40) : Color.FromArgb(240, 128, 24);
                    using (var pen = new Pen(Fog(col, d), struck ? 2f : 1.2f)) gg.DrawPolygon(pen, new[] { P(p - side), P(p + side), P(apex) });
                }));
            }
        }

        // ------------------------------------------------------------------ the car
        /// <summary>A link or tube: a line in its colour (thicker for the main members).</summary>
        void Tube(CarRig.Pose p, Vec3 aMm, Vec3 bMm, Color c, double dia, double alpha, bool outline = true) => Wire(p.W(aMm), p.W(bMm), c, dia >= 0.015 ? 1.8f : 1.2f, alpha);

        void Wire(Vec3 a, Vec3 b, Color c, float w, double alpha, double bias = 0)
        {
            double dep = Depth(0.5 * (a + b)); if (Depth(a) < Near && Depth(b) < Near) return;
            prims.Add((dep + bias, g => { var aa = a; var bb = b; if (!ClipLine(ref aa, ref bb)) return; using (var pen = new Pen(Alpha(c, alpha), w)) g.DrawLine(pen, P(aa), P(bb)); }));
        }
        /// <summary>A closed polyline (null-safe at the near plane).</summary>
        void Loop(Vec3[] pts, Color c, float w, double alpha, double bias = 0)
        {
            if (pts.Length < 2) return; var mid = pts.Aggregate(Vec3.Zero, (q, v) => q + v) / pts.Length; double dep = Depth(mid);
            if (pts.Any(q => Depth(q) < Near)) { for (int k = 0; k < pts.Length; k++) Wire(pts[k], pts[(k + 1) % pts.Length], c, w, alpha, bias); return; }
            prims.Add((dep + bias, g => { using (var pen = new Pen(Alpha(c, alpha), w)) g.DrawPolygon(pen, pts.Select(P).ToArray()); }));
        }

        void Joint(CarRig.Pose p, Vec3 mm, double rM, Color c, double alpha)
        {
            var w = p.W(mm); double dep = Depth(w); if (dep < Near) return;
            prims.Add((dep - 0.004, g => { var q = P(w); float r = 2.6f; using (var pen = new Pen(Alpha(WireCol, alpha), 1f)) g.DrawEllipse(pen, q.X - r, q.Y - r, 2 * r, 2 * r); }));
        }

        /// <summary>Coil-over or element: the damper as a line, the spring as a helix over the middle.</summary>
        void Coil(CarRig.Pose p, Vec3 aMm, Vec3 bMm, Color coil, double alpha, bool damper = true, double radius = 0.024, int turns = 7)
        {
            var a = p.W(aMm); var b = p.W(bMm); var ax = b - a; double L = ax.Norm; if (L < 1e-3) return; var u = ax / L;
            var e1 = Vec3.Cross(u, Vec3.UnitZ); if (e1.Norm < 1e-3) e1 = Vec3.Cross(u, Vec3.UnitX); e1 = e1.Normalized(); var e2 = Vec3.Cross(u, e1);
            if (damper) Wire(a, b, CDamper, 1f, alpha);
            double dep = Depth(0.5 * (a + b)); if (dep < Near) return;
            prims.Add((dep, g =>
            {
                int m = turns * 12; var pts = new List<PointF>(m + 1);
                for (int k = 0; k <= m; k++)
                {
                    double t = 0.12 + 0.76 * k / m, ph = 2 * Math.PI * turns * k / m;
                    var q = a + ax * t + (e1 * Math.Cos(ph) + e2 * Math.Sin(ph)) * radius; if (Depth(q) < Near) return;
                    pts.Add(P(q));
                }
                using (var pc = new Pen(Alpha(coil, alpha), 1.2f)) g.DrawLines(pc, pts.ToArray());
            }));
        }

        /// <summary>A flat part through some points (rocker, upright): the outline of their projections.</summary>
        void Plate(CarRig.Pose p, Vec3[] mm, Color c, double alpha, double bias = 0)
        {
            var w = mm.Select(p.W).ToArray(); var mid = w.Aggregate(Vec3.Zero, (s, q) => s + q) / w.Length; double dep = Depth(mid); if (w.Any(q => Depth(q) < Near)) return;
            prims.Add((dep + bias, g =>
            {
                var hull = Hull(w.Select(P).ToArray()); if (hull.Length < 3) return;
                using (var o = new Pen(Alpha(c, alpha), 1.4f)) g.DrawPolygon(o, hull);
            }));
        }

        static PointF[] Hull(PointF[] pts)
        {
            var s = pts.Distinct().OrderBy(q => q.X).ThenBy(q => q.Y).ToArray(); if (s.Length < 3) return s;
            Func<PointF, PointF, PointF, double> cr = (o, a, b) => (a.X - o.X) * (double)(b.Y - o.Y) - (a.Y - o.Y) * (double)(b.X - o.X);
            var h = new PointF[2 * s.Length]; int k = 0;
            for (int i = 0; i < s.Length; i++) { while (k >= 2 && cr(h[k - 2], h[k - 1], s[i]) <= 0) k--; h[k++] = s[i]; }
            for (int i = s.Length - 2, t = k + 1; i >= 0; i--) { while (k >= t && cr(h[k - 2], h[k - 1], s[i]) <= 0) k--; h[k++] = s[i]; }
            return h.Take(Math.Max(0, k - 1)).ToArray();
        }

        void Arrow(Vec3 a, Vec3 b, Color c, double alpha)
        {
            double dep = Depth(0.5 * (a + b)); if (dep < Near || (b - a).Norm < 0.02) return;
            prims.Add((dep - 0.02, g =>
            {
                var aa = a; var bb = b; if (!ClipLine(ref aa, ref bb)) return;
                using (var pen = new Pen(Alpha(c, alpha), 2f)) { pen.CustomEndCap = new AdjustableArrowCap(4f, 4.5f, true); g.DrawLine(pen, P(aa), P(bb)); }
            }));
        }

        void AddCar(Graphics g, CarRig.Pose p, double alpha, LiveRun run, double tagZ = 1350, string tag = null)
        {
            var rig = Rig;
            if (Body != null) AddBody(p, alpha * Body.Opacity, run?.Color);
            // shadow on the ground (drawn straight away: it is under everything)
            for (int i = 0; i < 4; i++)
            {
                var c = p.C[i];
                Tube(p, c.CLF, c.LBJ, CWishbone, 0.019, alpha); Tube(p, c.CLA, c.LBJ, CWishbone, 0.019, alpha);
                Tube(p, c.CUF, c.UBJ, CWishbone, 0.017, alpha); Tube(p, c.CUA, c.UBJ, CWishbone, 0.017, alpha);
                Tube(p, c.TieI, c.TieO, CToe, 0.014, alpha);
                if (c.Rod) Tube(p, c.RodW, c.RodR, CRod, 0.016, alpha);
                Plate(p, new[] { c.UBJ, c.LBJ, c.TieO, c.BrgI }, CUpright, alpha * 0.96);
                Tube(p, c.BrgI, c.BrgO, Color.FromArgb(120, 124, 132), 0.05, alpha, false);
                foreach (var j in new[] { c.UBJ, c.LBJ, c.TieO }) Joint(p, j, 0.012, Color.FromArgb(30, 30, 34), alpha);
                if (c.Rocker)
                {
                    var piv = 0.5 * (c.PivF + c.PivR);
                    Plate(p, c.RolOnRocker ? new[] { piv, c.RodR, c.Hev, c.Rol } : new[] { piv, c.RodR, c.Hev }, CRocker, alpha * 0.92);
                    Tube(p, c.PivF, c.PivR, Color.FromArgb(60, 60, 66), 0.012, alpha, false);
                    if (!c.RolOnRocker) Coil(p, c.Hev, c.Rol, CSpring, alpha);
                }
                AddWheel(p, i, alpha);
                if (Forces && alpha > 0.5)
                {
                    var cp = p.W(c.CP); cp = new Vec3(cp.X, cp.Y, Math.Max(0.003, cp.Z));
                    Arrow(cp, cp + new Vec3(0, 0, c.Fz / 3200.0), CFz, alpha);
                    var ax = p.Dir(c.Axis); var f = Vec3.Cross(ax, Vec3.UnitZ).Normalized(); var l = Vec3.Cross(Vec3.UnitZ, f);
                    var fxy = (f * c.Fx + l * c.Fy) / 4500.0; if (fxy.Norm > 0.03) Arrow(cp + new Vec3(0, 0, 0.01), cp + new Vec3(0, 0, 0.01) + fxy, CFxy, alpha);
                }
            }
            // heave and roll elements between the rockers
            for (int a = 0; a < 2; a++)
            {
                var L = p.C[2 * a]; var R = p.C[2 * a + 1]; if (!L.Rocker || !R.Rocker || !L.RolOnRocker) continue;
                Coil(p, L.Hev, R.Hev, CSpring, alpha, true, 0.026, 8);
                Coil(p, L.Rol, R.Rol, CRoll, alpha, true, 0.018, 9);
            }
            // steering rack, the steering column to it and the chassis outline through the pickups
            if (rig.Steered) Tube(p, p.C[0].TieI, p.C[1].TieI, Color.FromArgb(150, 154, 162), 0.024, alpha);
            if (rig.Column != null && alpha > 0.2) AddColumn(p, alpha);
            foreach (var (ca, cb) in rig.Chassis) Tube(p, ca, cb, Alpha(CChassis, 0.55), 0.007, alpha, false);
            // name tag over a car when two are shown
            if (run != null && Runs.Count > 1 && Other > 0)
            {
                var top = p.W(new Vec3(0.5 * (rig.XFront + rig.XRear), 0, tagZ)); double dep = Depth(top);
                if (dep > Near) prims.Add((-1e9 + dep, gg =>
                {
                    var q = P(top); var txt = tag ?? run.Name; var sz = gg.MeasureString(txt, Theme.Bold);
                    var box = new RectangleF(q.X - sz.Width / 2 - 5, Math.Max(62, q.Y - sz.Height - 2), sz.Width + 10, sz.Height + 2);
                    using (var b = new SolidBrush(Color.FromArgb((int)(200 * Math.Max(0.5, alpha)), 0, 0, 0))) gg.FillRectangle(b, box);
                    using (var b = new SolidBrush(run.Color)) gg.FillRectangle(b, box.X, box.Bottom - 2, box.Width, 2);
                    using (var b = new SolidBrush(Color.White)) gg.DrawString(txt, Theme.Bold, b, box.X + 5, box.Y + 1);
                }));
            }
        }



        /// <summary>The steering column on the body: the steering wheel turned by the rack, the shafts (each with a tick that turns
        /// with it), the joints, the bevel box and the pinion on the rack.</summary>
        void AddColumn(CarRig.Pose p, double alpha)
        {
            foreach (var (a, b, k) in SteeringColumnGeometry.Segments(Rig.Column, p.WheelDeg))
            {
                var col = k == SteeringColumnGeometry.Kind.BevelBox ? CBevel : k == SteeringColumnGeometry.Kind.Joint ? WireCol : CColumn;
                float w = k == SteeringColumnGeometry.Kind.Shaft ? 2.4f : k == SteeringColumnGeometry.Kind.BevelBox ? 2f : 1.6f;
                Wire(p.W(a), p.W(b), col, w, alpha, -0.002);
            }
        }
        void ColumnLegend(List<(Color, string)> items)
        {
            if (Rig?.Column == null) return;
            items.Add((CColumn, "steering column")); if (Rig.Column.HasBevel) items.Add((CBevel, "bevel box"));
        }

        /// <summary>The tyre as a wire cage: the two tread edges, cross lines that turn with the wheel, the rim and five spokes.
        /// The cage is flattened where it meets the ground (the tyre's deflection), and coloured by load against static.</summary>
        void AddWheel(CarRig.Pose p, int i, double alpha)
        {
            double gz = wheelGround[i];
            var rig = Rig; var c = p.C[i]; double R = rig.Rw[i], W = rig.TyreW; bool leftWheel = i % 2 == 0;
            Vec3 C = p.W(c.WC), a = p.Dir(c.Axis).Normalized(), outv = leftWheel ? a : -a;
            var e1 = Vec3.Cross(a, Vec3.UnitZ); if (e1.Norm < 1e-6) e1 = p.Dir(Vec3.UnitX); e1 = e1.Normalized(); var e2 = Vec3.Cross(a, e1);
            double phi = c.Spin, dep = Depth(C); if (dep < Near + R) return;
            var col = TyreCol;
            if (LoadColours) { double ratio = c.Fz / Math.Max(1, rig.Fz0[i]); col = ratio < 1 ? Mix(TyreCol, CLight, 0.85 * (1 - Math.Max(0, ratio))) : Mix(TyreCol, CHeavy, 0.85 * Math.Min(1, ratio - 1)); }
            bool blurred = Math.Abs(c.Omega) * FrameDt > 0.45;
            prims.Add((dep, g =>
            {
                Func<double, double, double, Vec3> rp = (th, rr, off) => { var q = C + outv * off + (e1 * Math.Cos(th) + e2 * Math.Sin(th)) * rr; return q.Z < gz ? new Vec3(q.X, q.Y, gz) : q; };
                const int N = 32; double face = 0.42 * W, rimR = 0.66 * R;
                PointF[] Ring(double rr, double off) => Enumerable.Range(0, N).Select(k => P(rp(2 * Math.PI * k / N, rr, off))).ToArray();
                using (var pen = new Pen(Alpha(col, alpha), 1.5f)) { g.DrawPolygon(pen, Ring(R, face)); g.DrawPolygon(pen, Ring(R, -face)); }
                using (var pen = new Pen(Alpha(col, alpha * (blurred ? 0.35 : 0.8)), 1f))
                    for (int k = 0; k < 12; k++) { double th = phi + 2 * Math.PI * k / 12; g.DrawLine(pen, P(rp(th, R, face)), P(rp(th, R, -face))); }
                using (var pen = new Pen(Alpha(CRim, alpha), 1f))
                {
                    g.DrawPolygon(pen, Ring(rimR, face * 0.9));
                    if (!blurred) for (int k = 0; k < 5; k++) { double th = phi + 2 * Math.PI * k / 5; g.DrawLine(pen, P(rp(th, 0.15 * R, face * 0.95)), P(rp(th, rimR, face * 0.9))); }
                    g.DrawPolygon(pen, Enumerable.Range(0, 10).Select(k => P(rp(2 * Math.PI * k / 10, 0.15 * R, face * 0.95))).ToArray());
                }
            }));
        }

        // ------------------------------------------------------------------ overlays: title, wheel data, legend, minimap
        void Overlays(Graphics g, CarRig.Pose pose, double[] s)
        {
            var run = Runs.Count > 0 ? Runs[Follow] : null;
            string title = run != null ? $"{run.Name} car   {s[LiveRun.U] * 3.6:F0} km/h" : "Standing on the start line";
            string sub = Presets[Preset] + " camera" + (Exaggerate > 1.01 ? $"   ·   body and wheel motion shown x{Exaggerate:0}" : "");
            if (Other == 2 && Runs.Count > 1) sub += $"\n{string.Join(", ", Runs.Where((r, i) => i != Follow).Select(r => r.Name))} car drawn 2.1 m beside for comparison, not at its track position";
            if (WheelData)
            {
                string[] nm = { "FL", "FR", "RL", "RR" }; var mid = P(pose.W(Rig.CG)); var boxes = new List<RectangleF>();
                foreach (int i in new[] { 0, 1, 2, 3 }.OrderBy(i => Depth(pose.W(pose.C[i].WC))))
                {
                    var c = pose.C[i]; var wc = pose.W(c.WC); if (Depth(wc) < Near) continue; var q = P(wc);
                    var txt = $"{nm[i]}  {c.Fz:F0} N\n" + (double.IsNaN(c.Camber) ? "" : $"camber {c.Camber:+0.0;-0.0}°  ") + (double.IsNaN(c.Slip) ? "" : $"slip {c.Slip:+0.0;-0.0}°") + $"\ntravel {c.Travel / Math.Max(1e-9, Exaggerate):+0.0;-0.0} mm";
                    var sz = g.MeasureString(txt, Theme.Small); float rr = (float)(Rig.Rw[i] * Px(wc));
                    bool right = q.X >= mid.X; var box = new RectangleF(right ? q.X + rr + 8 : q.X - rr - 8 - sz.Width - 8, q.Y - rr - sz.Height, sz.Width + 8, sz.Height + 4);
                    for (int pass = 0; pass < 4; pass++) foreach (var o in boxes) if (o.IntersectsWith(box)) box.Y = o.Bottom + 3;
                    box.X = Math.Max(2, Math.Min(Width - box.Width - 2, box.X)); box.Y = Math.Max(48, Math.Min(Height - box.Height - 2, box.Y)); boxes.Add(box);
                    using (var pen = new Pen(Color.FromArgb(170, 255, 255, 255), 1f)) g.DrawLine(pen, right ? box.Left : box.Right, box.Y + box.Height / 2, q.X, q.Y);
                    using (var b = new SolidBrush(Color.FromArgb(185, 0, 0, 0))) g.FillRectangle(b, box);
                    using (var b = new SolidBrush(Color.White)) g.DrawString(txt, Theme.Small, b, box.X + 4, box.Y + 2);
                }
            }
            var items = new List<(Color, string)>();
            if (LoadColours) { items.Add((CLight, "tyre lightly loaded")); items.Add((CHeavy, "tyre heavily loaded (vs static)")); }
            if (Forces) { items.Add((CFz, "vertical load")); items.Add((CFxy, "tyre force (ground plane)")); }
            ColumnLegend(items);
            Captions(g, title, sub, run?.Color ?? Theme.Primary, items, Preset == 6 ? "Trackside camera: posts along the track" : "Drag to orbit   ·   wheel to zoom   ·   double-click to reset");
            if (Minimap && mini != null && mini.Length > 2) DrawMinimap(g);
            if (Hud && run != null && s != null) DrawHud(g, run, s);
        }

        // ------------------------------------------------------------------ body shape (OBJ)
        void AddBody(CarRig.Pose p, double alpha, Color? tint)
        {
            var col = Color.FromArgb(Body.Argb); var edge = Dk ? Color.FromArgb(30, 30, 30) : Color.FromArgb(70, 70, 70);
            foreach (var (a, b, c) in Body.Tris)
            {
                Vec3 wa = p.W(a), wb = p.W(b), wc = p.W(c); double da = Depth(wa), db = Depth(wb), dc = Depth(wc); if (da < Near && db < Near && dc < Near) continue;
                var n = Vec3.Cross(wb - wa, wc - wa); double nn = n.Norm; if (nn < 1e-12) continue; n = n * (1 / nn);
                var view = (E - (wa + wb + wc) * (1.0 / 3)); if (Vec3.Dot(n, view) < 0) n = n * -1;   // two-sided
                var shade = Fog(Shade(col, Lit(n)), 0.333 * (da + db + dc)); var fill = Alpha(shade, alpha);
                var poly = ClipPoly(new[] { wa, wb, wc }); if (poly == null) continue;
                prims.Add(((da + db + dc) / 3 + 0.02, gg => { using (var br = new SolidBrush(fill)) gg.FillPolygon(br, poly); if (alpha > 0.6) using (var pe = new Pen(Alpha(edge, 0.12 * alpha), 0.6f)) gg.DrawPolygon(pe, poly); }));
            }
        }

        // ------------------------------------------------------------------ skid marks
        sealed class Marks { public double LastRel = double.NegativeInfinity; public readonly List<(Vec3 p, double k)>[] W = { new List<(Vec3, double)>(), new List<(Vec3, double)>(), new List<(Vec3, double)>(), new List<(Vec3, double)>() }; public readonly List<double> T = new List<double>(); }
        readonly Dictionary<LiveRun, Marks> marks = new Dictionary<LiveRun, Marks>();
        /// <summary>How hard each tyre slides in a sample (0-1): slip angle past 6 deg, or wheel spin / lock past 12 % slip.</summary>
        static double Slide(double[] s, int i)
        {
            double sa = Math.Abs(s[LiveRun.Sa + i]), k1 = (sa - 6) / 5;
            double u = Math.Abs(s[LiveRun.U]), ws = s[LiveRun.Wsp + i], k2 = 0;
            if (u > 2 && Stats.Finite(ws)) { double r1 = Math.Abs(ws / (u * 3.6) - 1), r2 = Math.Abs(ws / u - 1); double kap = Math.Min(r1, r2); k2 = (kap - 0.12) / 0.12; }
            double k = Math.Max(k1, k2); return k < 0 ? 0 : k > 1 ? 1 : k;
        }
        void DrawSkids(Graphics g)
        {
            if (Rig == null) return;
            foreach (var run in Runs)
            {
                if (!marks.TryGetValue(run, out var mk) || Time < mk.LastRel - 0.5) { mk = new Marks(); marks[run] = mk; }   // new run, or played back from earlier
                // the samples up to now, every 20 ms (each computed once)
                if (Time > mk.LastRel)
                    foreach (var row in run.Between(Math.Max(mk.LastRel, Time - 30), Time, 1))
                    {
                        if (mk.T.Count > 0 && row[LiveRun.T] < mk.T[mk.T.Count - 1] + 0.02) continue;
                        CarRig.Pose ps; try { ps = Rig.Posed(row, 1); } catch { continue; }
                        mk.T.Add(row[LiveRun.T]); for (int i = 0; i < 4; i++) mk.W[i].Add((ps.W(ps.C[i].CP), Slide(row, i)));
                        if (mk.T.Count > 6000) { mk.T.RemoveRange(0, 1000); foreach (var l in mk.W) l.RemoveRange(0, 1000); }
                    }
                mk.LastRel = Math.Max(mk.LastRel, Time);
                var dark = Dk ? Color.FromArgb(14, 14, 16) : Color.FromArgb(34, 34, 36);
                // each sliding stretch as short polylines (a few samples each, so the width can follow the distance)
                for (int i = 0; i < 4; i++)
                {
                    var l = mk.W[i]; var pts = new List<PointF>(); double kSum = 0, wSum = 0; int nk = 0;
                    void Flush()
                    {
                        if (pts.Count >= 2) using (var pen = new Pen(Alpha(dark, 0.18 + 0.5 * kSum / nk), (float)Math.Max(1, wSum / nk)) { StartCap = LineCap.Flat, EndCap = LineCap.Flat, LineJoin = LineJoin.Round }) g.DrawLines(pen, pts.ToArray());
                        var last = pts.Count > 0 ? pts[pts.Count - 1] : PointF.Empty; bool keep = pts.Count > 0; pts.Clear(); kSum = wSum = 0; nk = 0; if (keep) pts.Add(last);
                    }
                    for (int k = 1; k < l.Count; k++)
                    {
                        double kk = Math.Min(l[k].k, l[k - 1].k);
                        Vec3 a = l[k - 1].p + new Vec3(0, 0, 0.002), b = l[k].p + new Vec3(0, 0, 0.002);
                        if (kk < 0.05 || (b - a).Norm > 3 || !ClipLine(ref a, ref b)) { Flush(); pts.Clear(); continue; }
                        if (pts.Count == 0) pts.Add(P(a)); pts.Add(P(b)); kSum += kk; wSum += Rig.TyreW * 0.7 * Px(a); nk++;
                        if (nk >= 6) Flush();
                    }
                    Flush();
                }
            }
        }
        /// <summary>Forgets the skid marks (a new set of runs, or a jump back in time).</summary>
        public void ClearMarks() => marks.Clear();

        // ------------------------------------------------------------------ driver HUD
        double hudSwSign = 1;
        void DrawHud(Graphics g, LiveRun run, double[] s)
        {
            float H = Math.Min(150, Height * 0.24f), x0 = 12, y0 = Height - H - Theme.Px(30), R = H * 0.42f; var sm = g.SmoothingMode; g.SmoothingMode = SmoothingMode.AntiAlias;
            using (var bg = new SolidBrush(Color.FromArgb(150, 0, 0, 0))) g.FillRectangle(bg, x0, y0, H * 3.25f, H);
            var white = Brushes.White; var font = Theme.Bold; var small = Theme.Small;
            // speedometer
            PointF c = new PointF(x0 + H * 0.5f, y0 + H * 0.55f); double v = s[LiveRun.U] * 3.6, vmax = 140;
            using (var p = new Pen(Color.FromArgb(110, 255, 255, 255), 3f)) g.DrawArc(p, c.X - R, c.Y - R, 2 * R, 2 * R, 135, 270);
            using (var p = new Pen(Theme.Contrast, 4f)) g.DrawArc(p, c.X - R, c.Y - R, 2 * R, 2 * R, 135, (float)(270 * Math.Max(0, Math.Min(1, v / vmax))));
            for (int k = 0; k <= 7; k++) { double a = (135 + 270 * k / 7.0) * Math.PI / 180; using (var p = new Pen(Color.White, 1.2f)) g.DrawLine(p, c.X + (float)(Math.Cos(a) * R * 0.82), c.Y + (float)(Math.Sin(a) * R * 0.82), c.X + (float)(Math.Cos(a) * R), c.Y + (float)(Math.Sin(a) * R)); }
            var vs = $"{v:F0}"; var sz = g.MeasureString(vs, SpeedFont); g.DrawString(vs, SpeedFont, white, c.X - sz.Width / 2, c.Y - sz.Height / 2);
            g.DrawString("km/h", small, white, c.X - g.MeasureString("km/h", small).Width / 2, c.Y + sz.Height / 2 - 2);
            // pedals
            float bx = x0 + H * 1.02f, bw = H * 0.13f, bh = H * 0.72f, by = y0 + H * 0.12f;
            void Bar(float x, double f, Color col, string l)
            {
                using (var p = new Pen(Color.FromArgb(120, 255, 255, 255))) g.DrawRectangle(p, x, by, bw, bh);
                float fh = (float)(bh * Math.Max(0, Math.Min(1, f))); using (var b = new SolidBrush(col)) g.FillRectangle(b, x + 1, by + bh - fh, bw - 1, fh);
                g.DrawString(l, small, white, x + bw / 2 - g.MeasureString(l, small).Width / 2, by + bh + 2);
            }
            Bar(bx, s[LiveRun.Thr], Color.FromArgb(60, 190, 90), "thr"); Bar(bx + bw * 1.5f, s[LiveRun.Brk], Color.FromArgb(220, 60, 50), "brk");
            // steering wheel
            PointF sc = new PointF(x0 + H * 1.72f, y0 + H * 0.5f); float sr = H * 0.3f; double sw = Stats.Finite(s[LiveRun.Sw]) ? s[LiveRun.Sw] : 0;
            // shown + = to the left, as the road wheels steer (the recorded angle follows the rack's sign)
            if (Stats.Finite(s[LiveRun.Steer]) && Math.Abs(s[LiveRun.Steer]) > 0.05 && Math.Sign(s[LiveRun.Steer]) != Math.Sign(sw) && sw != 0) hudSwSign = -1; else if (Stats.Finite(s[LiveRun.Steer]) && Math.Abs(s[LiveRun.Steer]) > 0.05 && sw != 0) hudSwSign = 1;
            sw *= hudSwSign;
            var st = g.Save(); g.TranslateTransform(sc.X, sc.Y); g.RotateTransform((float)-sw);
            using (var p = new Pen(Color.White, 4f)) { g.DrawEllipse(p, -sr, -sr, 2 * sr, 2 * sr); g.DrawLine(p, -sr, 0, sr, 0); g.DrawLine(p, 0, 0, 0, sr); }
            using (var b = new SolidBrush(Theme.Contrast)) g.FillRectangle(b, -3, -sr - 3, 6, 8);
            g.Restore(st);
            var sws = $"{sw:+0;-0;0}°"; g.DrawString(sws, small, white, sc.X - g.MeasureString(sws, small).Width / 2, y0 + H - 16);
            // g-g with the last 3 s
            PointF gc = new PointF(x0 + H * 2.6f, y0 + H * 0.5f); float gr = H * 0.4f, gs = gr / 2.0f;   // 2 g full scale
            using (var p = new Pen(Color.FromArgb(90, 255, 255, 255))) { g.DrawEllipse(p, gc.X - gr, gc.Y - gr, 2 * gr, 2 * gr); g.DrawEllipse(p, gc.X - gr / 2, gc.Y - gr / 2, gr, gr); g.DrawLine(p, gc.X - gr, gc.Y, gc.X + gr, gc.Y); g.DrawLine(p, gc.X, gc.Y - gr, gc.X, gc.Y + gr); }
            var tr = run.Between(Time - 3, Time, 2); PointF G(double[] r) => new PointF(gc.X - (float)(r[LiveRun.Ay] * gs), gc.Y - (float)(r[LiveRun.Ax] * gs));   // ax, ay in g
            if (tr.Count > 1) using (var p = new Pen(Color.FromArgb(150, Theme.Contrast), 1.5f)) g.DrawLines(p, tr.Select(G).ToArray());
            var gp = G(s); using (var b = new SolidBrush(Color.White)) g.FillEllipse(b, gp.X - 4, gp.Y - 4, 8, 8);
            g.DrawString($"{Math.Sqrt(s[LiveRun.Ax] * s[LiveRun.Ax] + s[LiveRun.Ay] * s[LiveRun.Ay]):F2} g", small, white, gc.X - gr, y0 + 2);
            g.SmoothingMode = sm;
        }

        void DrawMinimap(Graphics g)
        {
            float W = Math.Min(230, Width * 0.24f), H = Math.Min(170, Height * 0.26f), x0 = Width - W - 10, y0 = 10;
            float k = Math.Min((W - 16) / miniBounds.Width, (H - 16) / miniBounds.Height); float ox = x0 + W / 2 - (miniBounds.X + miniBounds.Width / 2) * k, oy = y0 + H / 2 + (miniBounds.Y + miniBounds.Height / 2) * k;
            Func<double, double, PointF> M = (x, y) => new PointF((float)(ox + x * k), (float)(oy - y * k));
            var pts = mini.Select(p => M(p.X, p.Y)).ToArray();
            using (var pen = new Pen(DimCol, 1.4f)) g.DrawLines(pen, pts);
            foreach (var r in Runs.Select((r, i) => (r, i)).OrderBy(q => q.i == Follow ? 1 : 0))
            {
                var s = r.r.At(Time); if (s == null) continue; var q = M(s[LiveRun.X], s[LiveRun.Y]); float rad = r.i == Follow ? 5 : 4;
                using (var b = new SolidBrush(r.r.Color)) g.FillEllipse(b, q.X - rad, q.Y - rad, 2 * rad, 2 * rad);
                using (var pen = new Pen(BgCol, 1.2f)) g.DrawEllipse(pen, q.X - rad, q.Y - rad, 2 * rad, 2 * rad);
            }
            if (Runs.Count == 0 && Preview != null) { var q = M(Preview[LiveRun.X], Preview[LiveRun.Y]); using (var b = new SolidBrush(Theme.Contrast)) g.FillEllipse(b, q.X - 4, q.Y - 4, 8, 8); }
        }
    }
}
