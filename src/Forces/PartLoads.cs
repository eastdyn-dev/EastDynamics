// EastDynamics - part loads (the DaveLap3D force capability): every part of the car as a rigid body with its nodes, and at
// every point of a 15-DOF run the reactions in every joint, so each part's nodal forces and moments (in its own frame), its
// body force (mass x acceleration, gravity included, at its reference point T), the spring end forces, the rod-spin
// stabiliser moments and the equilibrium residuals are known.
//
// Topology (the same bodies, nodes and constraints as DaveLap3D's vehicle definition, IO/DaveLap.cs WriteDefinition):
//   per corner: wheel and hub, brake rotor, calliper, motor (or reaction mount), upright, upper and lower wishbones,
//   toe link / tie rod, push / pull rod, rocker; plus the steering rack and the chassis.
//   hub-upright: self-aligning bearing pair (radial at both bearings, thrust at the outboard one); hub-rotor: fixed;
//   rotor-calliper: brake pad (tangential force at the pad); calliper-upright and motor-upright: fixed (bolted); ball joints,
//   rod ends and wishbone pickups: spherical; rods: a spin stabiliser about their own axis; rocker-chassis: bearing pair;
//   rack-chassis: fixed (its axial reaction is the steering force).
// Loads from the run: tyre forces and moments at the contact patch, drive torque through the motor (hub motors) or the half
// shaft, spring / damper element forces at their mounts, the anti-roll bar and stops as a moment on the rocker, aero on the
// chassis, and every part's d'Alembert load from the car's accelerations (translational, rotational, the wheel's vertical
// motion, wheel spin and gyroscopic moment).
// Solve: per axle (the rack couples the two sides) the 6 equilibrium equations of every part are solved for the joint
// reactions by minimum-norm least squares (moment rows scaled by 100 mm). Two redundancies are expected per corner (the
// share of a wishbone's force along its pickup axis between its two pickups, split evenly), and the residual of every part
// is reported (it is the run's own inconsistency, e.g. the 15-DOF model's virtual-work jacking against the true linkage).
// Units: mm, N, N mm internally and in the DaveLap3D files; channels in N and N m.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.Model;
using EastLap.Kinematics;

namespace EastLap.Forces
{
    public enum PlJointKind { Spherical, Fixed, RadialThrust, Radial, Pad, Stabiliser, SpringAxial }

    public sealed class PlBody
    {
        public string Name, Type, Role = ""; public int Corner = -1; public int Axle = -1; public bool Ground;
        public double Mass; public Vec3 Inertia; public Vec3 T0; public Mat3 B = Mat3.Identity;
        public double UnsprungShare; public List<string> Nodes = new List<string>(); public int Index;
        /// <summary>Wheel-group body (moves with the upright): hub, rotor, calliper, motor, upright.</summary>
        public bool Unsprung;
    }

    public sealed class PlJoint
    {
        public string Name; public PlJointKind Kind; public int A, B = -1; public string Node, AxisA, AxisB, Centre; public int Col, N; public int Axle;
        /// <summary>Node of body B when it differs from Node (a spring's other end).</summary>
        public string NodeB; public string NodeOnB => NodeB ?? Node; public int Spring = -1;
        /// <summary>The joint's reaction goes to the chassis (B is the chassis) rather than nowhere (a stabiliser).</summary>
        public bool ToChassis;
    }

    public sealed class PlSpring { public string Name, NodeA, NodeB, Channel; public int BodyA, BodyB, Axle; public double L0; }

    /// <summary>Everything the solve needs at one point of a run.</summary>
    public sealed class PlInput
    {
        public double Time, Distance, Speed, X, Y;
        public double[] Travel = new double[4], Fx = new double[4], Fy = new double[4], Fz = new double[4], Mz = new double[4], DriveT = new double[4], BrakeT = new double[4];
        public double[] Omega = new double[4], OmegaDot = new double[4], WheelZdd = new double[4], ElemF = new double[4];
        public double Rack, Ax, Ay, Zdd, P, Q, R, Pd, Qd, Rd, Drag, Down, AeroFront = 0.5, Jacking0, Jacking1, Jacking2, Jacking3;
    }

    /// <summary>The solution at one point: positions, every body's pose, body force and nodal loads (global frame), reactions, residuals.</summary>
    public sealed class PlPoint
    {
        public bool Ok; public Dictionary<string, Vec3> Pos = new Dictionary<string, Vec3>();
        public Mat3[] R; public Vec3[] T, BF, BM, ResF, ResM;
        /// <summary>Nodal force / moment on each body at each of its nodes (global frame, N and N mm): [body][node index].</summary>
        public Vec3[][] NF, NM;
        public double[] X; public Vec3 VehicleF, VehicleM; public double[] SpringF, SpringRun; public double MaxStab; public string MaxStabName = "";
    }

    public sealed class PartLoadModel
    {
        public readonly VehicleModel M; public readonly Vehicle V; public readonly VehicleDerived D;
        public readonly List<PlBody> Bodies = new List<PlBody>(); public readonly List<PlJoint> Joints = new List<PlJoint>(); public readonly List<PlSpring> Springs = new List<PlSpring>();
        public readonly Dictionary<string, Vec3> Design = new Dictionary<string, Vec3>();
        public int Chassis = -1, Rack = -1; public int SteeredAxle = -1;
        /// <summary>True (DaveLap3D): the spring / damper element forces come out of the equilibrium of each part (the springs carry
        /// what the linkage needs), and the run's element forces are reported beside them. False: the run's element forces are
        /// applied, and the corner's travel equation is left to the least-squares residual.</summary>
        public readonly bool SpringsFromEquilibrium;
        readonly int[] nUnknown = new int[2]; readonly List<int>[] axleBodies = { new List<int>(), new List<int>() };
        public static readonly string[] CornerNames = { "FL", "FR", "RL", "RR" };
        public static readonly string[] CornerLong = { "front_left", "front_right", "rear_left", "rear_right" };
        public readonly List<string> Problems = new List<string>();
        readonly int[] hub = new int[4], upright = new int[4], uwb = new int[4], lwb = new int[4], toe = new int[4], rod = new int[4], rocker = new int[4], motor = new int[4], cal = new int[4], rotor = new int[4];
        public int Hub(int i) => hub[i]; public int Upright(int i) => upright[i]; public int Uwb(int i) => uwb[i]; public int Lwb(int i) => lwb[i]; public int Toe(int i) => toe[i]; public int Rod(int i) => rod[i];
        public int RockerBody(int i) => rocker[i]; public int Motor(int i) => motor[i]; public int Calliper(int i) => cal[i]; public int Rotor(int i) => rotor[i];
        public const double MomentScale = 100; // mm
        /// <summary>Diagnostics: leave out the vertical accelerations (body heave and the wheels' vertical motion) and the rotary terms.</summary>
        public static bool DiagNoVertical;

        public int BodyIndex(string name) => Bodies.FindIndex(b => b.Name == name);

        public PartLoadModel(VehicleModel m, bool springsFromEquilibrium = true)
        {
            M = m; V = m.Veh; D = m.D; SpringsFromEquilibrium = springsFromEquilibrium;
            foreach (var kv in D.Nodes) Design[kv.Key] = kv.Value;
            var steerAx = V.Front.Layout.Toe == ToeLink.Steering ? V.Front : V.Rear.Layout.Toe == ToeLink.Steering ? V.Rear : null;
            SteeredAxle = steerAx == null ? -1 : steerAx == V.Front ? 0 : 1;
            // chassis (ground) with the enabled lumps
            var cc = V.CombinedChassis();
            var ch = AddBody("chassis", "CHASSIS", -1, -1, cc.mass, new Vec3(V.ChassisIxx, V.ChassisIyy, V.ChassisIzz) + new Vec3((V.Lumps ?? new List<LumpMass>()).Where(l => l.Enabled).Sum(l => l.Ixx), (V.Lumps ?? new List<LumpMass>()).Where(l => l.Enabled).Sum(l => l.Iyy), (V.Lumps ?? new List<LumpMass>()).Where(l => l.Enabled).Sum(l => l.Izz)), cc.cog, 0);
            ch.Ground = true; Chassis = ch.Index; ch.Nodes.Add("cog"); ch.Nodes.Add("cop");
            if (steerAx != null)
            {
                string a = steerAx.Axle; string tl = steerAx.NodeName("left", "toe_i"), tr = steerAx.NodeName("right", "toe_i");
                Design["steering_rack_center"] = 0.5 * (Design[tl] + Design[tr]);
                var rb = AddBody("steering_rack", "STEERINGRACK", -1, SteeredAxle, V.RackMass, Vec3.Zero, Design["steering_rack_center"], 0);
                rb.Nodes.AddRange(new[] { tr, "steering_rack_center", tl }); Rack = rb.Index; axleBodies[SteeredAxle].Add(Rack);
                AddJoint("steeringrack", PlJointKind.Fixed, Rack, Chassis, "steering_rack_center", toChassis: true, axle: SteeredAxle);
                ch.Nodes.Add("steering_rack_center");
            }
            for (int i = 0; i < 4; i++) BuildCorner(i);
            // spring elements between the rockers (heave / roll) or rocker - chassis (coil-overs)
            for (int a = 0; a < 2; a++)
            {
                var ax = a == 0 ? V.Front : V.Rear; string an = ax.Axle;
                if (ax.Layout.Springs == SpringLayout.Corner)
                    for (int s = 0; s < 2; s++)
                    {
                        string side = s == 0 ? "left" : "right"; int i = 2 * a + s;
                        if (!ax.Has("spr_r") || !ax.Has("spr_c") || rocker[i] < 0) continue;
                        var sp = new PlSpring { Name = $"{an}_{side}_spring", NodeA = ax.NodeName(side, "spr_r"), NodeB = ax.NodeName(side, "spr_c"), BodyA = rocker[i], BodyB = Chassis, Channel = $"{an}_{side}_spring_force", Axle = a };
                        sp.L0 = (Design[sp.NodeA] - Design[sp.NodeB]).Norm; Springs.Add(sp); Bodies[Chassis].Nodes.Add(sp.NodeB);
                    }
                else
                    foreach (var w in new[] { "heave", "roll" })
                    {
                        if (!ax.Has(w) || rocker[2 * a] < 0 || rocker[2 * a + 1] < 0) continue;
                        var sp = new PlSpring { Name = $"{an}_{w}", NodeA = ax.NodeName("left", w), NodeB = ax.NodeName("right", w), BodyA = rocker[2 * a], BodyB = rocker[2 * a + 1], Channel = $"{an}_{w}_force", Axle = a };
                        sp.L0 = (Design[sp.NodeA] - Design[sp.NodeB]).Norm; Springs.Add(sp);
                    }
            }
            if (SpringsFromEquilibrium)
                for (int k = 0; k < Springs.Count; k++)
                {
                    var sp = Springs[k]; var j = AddJoint(sp.Name, PlJointKind.SpringAxial, sp.BodyA, sp.BodyB, sp.NodeA, toChassis: sp.BodyB == Chassis, axle: sp.Axle);
                    j.NodeB = sp.NodeB; j.Spring = k;
                }
            // unknown columns per axle
            foreach (var j in Joints) { j.Col = nUnknown[j.Axle]; nUnknown[j.Axle] += j.N; }
            if (M.T.Rockers[0] == null || M.T.Rockers[1] == null) Problems.Add("an axle has no rocker data: its spring forces cannot be placed on the rocker, so that axle's loads are not solved");
        }

        PlBody AddBody(string name, string type, int corner, int axle, double mass, Vec3 inertia, Vec3 t0, double share)
        {
            var b = new PlBody { Name = name, Type = type, Corner = corner, Axle = axle, Mass = mass, Inertia = inertia, T0 = t0, UnsprungShare = share, Index = Bodies.Count };
            Bodies.Add(b); return b;
        }
        PlJoint AddJoint(string name, PlJointKind kind, int a, int b, string node, string axisA = null, string axisB = null, string centre = null, bool toChassis = false, int axle = 0)
        {
            int n = kind == PlJointKind.Spherical ? 3 : kind == PlJointKind.Fixed ? 6 : kind == PlJointKind.RadialThrust ? 3 : kind == PlJointKind.Radial ? 2 : 1;
            var j = new PlJoint { Name = name, Kind = kind, A = a, B = b, Node = node, AxisA = axisA, AxisB = axisB, Centre = centre, N = n, ToChassis = toChassis, Axle = axle };
            Joints.Add(j); return j;
        }

        void BuildCorner(int i)
        {
            int a = i / 2; bool left = i % 2 == 0; var ax = a == 0 ? V.Front : V.Rear; string side = left ? "left" : "right", c = $"{ax.Axle}_{side}";
            var L = ax.Layout; Func<string, string> n = r => ax.NodeName(side, r); Func<string, bool> has = r => ax.Has(r) && Design.ContainsKey(n(r));
            hub[i] = upright[i] = uwb[i] = lwb[i] = toe[i] = rod[i] = rocker[i] = motor[i] = cal[i] = rotor[i] = -1;
            foreach (var r in new[] { "contact", "wheelc", "brg_o", "brg_i", "uwb_f", "uwb_r", "uwb_o", "lwb_f", "lwb_r", "lwb_o", "toe_i", "toe_o", "rod_w", "rod_r", "rk_f", "rk_r" })
                if (!has(r)) { Problems.Add($"{c}: hardpoint {r} is missing; this corner's loads are not solved"); return; }
            Func<string, (double m, Vec3 at, double share, Vec3 I, string name)> mass = k =>
            {
                var mr = Template.MassRoles.First(q => q.Key == k); string nm = $"{c}_{mr.Body(L)}";
                var p = D.Parts.FirstOrDefault(q => q.name == nm);
                var I = D.PartInertia.TryGetValue(nm, out var ii) ? ii : Vec3.Zero;
                Vec3 at; try { at = D.PartOrigin(ax, side, k); } catch { at = p.name != null ? p.at : Vec3.Zero; }
                return (p.name != null ? p.mass : 0, at, p.name != null ? p.unsprungShare : mr.UnsprungShare, I, nm);
            };
            // wheel-group local axes as DaveLap3D's builder: x along rotor->pad (forwards), y along the bearing axis pointing left
            Mat3 Bw = Mat3.Identity;
            if (has("pad") && has("rotor"))
            {
                Vec3 xl = Design[n("pad")] - Design[n("rotor")]; if (xl.X < 0) xl = -xl; Vec3 yl = Design[n("brg_o")] - Design[n("brg_i")]; if (yl.Y < 0) yl = -yl;
                Bw = Basis(xl, yl);
            }
            PlBody B(string key, string type, bool unsprung, Mat3 frame)
            {
                var ms = mass(key); var b = AddBody(ms.name, type, i, a, ms.m, ms.I, ms.at, unsprung ? 1 : ms.share); b.B = frame; b.Unsprung = unsprung; b.Role = key; axleBodies[a].Add(b.Index); return b;
            }
            var hb = B("hub", "WHEELHUB", true, Bw); hub[i] = hb.Index; hb.Nodes.Add(n("contact")); if (has("rotor")) hb.Nodes.Add(n("rotor")); hb.Nodes.Add(n("brg_o")); hb.Nodes.Add(n("brg_i")); if (has("motor")) hb.Nodes.Add(n("motor"));
            var up = B("upright", "UPRIGHT", true, Bw); upright[i] = up.Index; up.Nodes.AddRange(new[] { n("brg_o"), n("brg_i") }); if (has("cal_b")) up.Nodes.Add(n("cal_b")); if (has("mot_b")) up.Nodes.Add(n("mot_b")); up.Nodes.AddRange(new[] { n("uwb_o"), n("lwb_o"), n("toe_o") });
            if (has("rotor") && has("pad") && has("cal_b"))
            {
                var ro = B("rotor", "ROTOR", true, Bw); rotor[i] = ro.Index; ro.Nodes.AddRange(new[] { n("rotor"), n("pad") });
                var ca = B("cal", "CALLIPER", true, Bw); cal[i] = ca.Index; ca.Nodes.AddRange(new[] { n("pad"), n("cal_b") });
                AddJoint($"{c}_hubrotor", PlJointKind.Fixed, hub[i], rotor[i], n("rotor"), axle: a);
                AddJoint($"{c}_rotorcalliper", PlJointKind.Pad, rotor[i], cal[i], n("pad"), n("brg_i"), n("brg_o"), n("rotor"), axle: a);
                AddJoint($"{c}_calliperupright", PlJointKind.Fixed, cal[i], upright[i], n("cal_b"), axle: a);
            }
            else Problems.Add($"{c}: no brake rotor / pad / calliper points: the brake torque is taken straight to the upright");
            if (has("motor") && has("mot_b"))
            {
                var mo = B("motor", "MOTOR", true, Bw); motor[i] = mo.Index; mo.Nodes.AddRange(new[] { n("motor"), n("mot_b") });
                AddJoint($"{c}_motorupright", PlJointKind.Fixed, motor[i], upright[i], n("mot_b"), axle: a);
            }
            AddJoint($"{c}_bearingoutboard", PlJointKind.RadialThrust, hub[i], upright[i], n("brg_o"), n("brg_i"), n("brg_o"), axle: a);
            AddJoint($"{c}_bearinginboard", PlJointKind.Radial, hub[i], upright[i], n("brg_i"), n("brg_i"), n("brg_o"), axle: a);
            string rodTarget = L.RodOn == RodMount.LowerWishbone ? "lwb" : L.RodOn == RodMount.Upright ? "upright" : "uwb";
            var ub = B("uwb", "WISHBONE", false, Mat3.Identity); uwb[i] = ub.Index; ub.Nodes.AddRange(new[] { n("uwb_f"), n("uwb_o"), n("uwb_r") }); if (rodTarget == "uwb") ub.Nodes.Add(n("rod_w"));
            var lb = B("lwb", "WISHBONE", false, Mat3.Identity); lwb[i] = lb.Index; lb.Nodes.AddRange(new[] { n("lwb_f"), n("lwb_o"), n("lwb_r") }); if (rodTarget == "lwb") lb.Nodes.Add(n("rod_w"));
            if (rodTarget == "upright") up.Nodes.Add(n("rod_w"));
            var tb = B("toe", "ROD", false, Mat3.Identity); toe[i] = tb.Index; tb.Nodes.AddRange(new[] { n("toe_i"), n("toe_o") });
            var rb = B("rod", "ROD", false, Mat3.Identity); rod[i] = rb.Index; rb.Nodes.AddRange(new[] { n("rod_r"), n("rod_w") });
            var rk = B("rocker", "ROCKER", false, Mat3.Identity); rocker[i] = rk.Index; rk.Nodes.AddRange(new[] { n("rk_f"), n("rk_r"), n("rod_r") });
            if (L.Springs == SpringLayout.Corner) { if (has("spr_r")) rk.Nodes.Add(n("spr_r")); } else { if (has("heave")) rk.Nodes.Add(n("heave")); if (has("roll")) rk.Nodes.Add(n("roll")); }
            AddJoint($"{c}_upperwishboneupright", PlJointKind.Spherical, uwb[i], upright[i], n("uwb_o"), axle: a);
            AddJoint($"{c}_lowerwishboneupright", PlJointKind.Spherical, lwb[i], upright[i], n("lwb_o"), axle: a);
            AddJoint($"{c}_{L.ToeWord}upright", PlJointKind.Spherical, toe[i], upright[i], n("toe_o"), axle: a);
            AddJoint($"{c}_upperwishbonechassisfront", PlJointKind.Spherical, uwb[i], Chassis, n("uwb_f"), toChassis: true, axle: a);
            AddJoint($"{c}_upperwishbonechassisrear", PlJointKind.Spherical, uwb[i], Chassis, n("uwb_r"), toChassis: true, axle: a);
            AddJoint($"{c}_lowerwishbonechassisfront", PlJointKind.Spherical, lwb[i], Chassis, n("lwb_f"), toChassis: true, axle: a);
            AddJoint($"{c}_lowerwishbonechassisrear", PlJointKind.Spherical, lwb[i], Chassis, n("lwb_r"), toChassis: true, axle: a);
            bool onRack = L.Toe == ToeLink.Steering && a == SteeredAxle && Rack >= 0;
            AddJoint(onRack ? $"{c}_steeringrack" : $"{c}_tierodchassis", PlJointKind.Spherical, toe[i], onRack ? Rack : Chassis, n("toe_i"), toChassis: !onRack, axle: a);
            AddJoint($"{c}_{L.ToeWord}stabilizer", PlJointKind.Stabiliser, toe[i], -1, n("toe_i"), n("toe_i"), n("toe_o"), axle: a);
            AddJoint($"{c}_{L.RodWord}rocker", PlJointKind.Spherical, rod[i], rocker[i], n("rod_r"), axle: a);
            int tgt = rodTarget == "uwb" ? uwb[i] : rodTarget == "lwb" ? lwb[i] : upright[i];
            AddJoint($"{c}_{L.RodWord}{(rodTarget == "uwb" ? "upperwishbone" : rodTarget == "lwb" ? "lowerwishbone" : "upright")}", PlJointKind.Spherical, rod[i], tgt, n("rod_w"), axle: a);
            AddJoint($"{c}_{L.RodWord}stabilizer", PlJointKind.Stabiliser, rod[i], -1, n("rod_r"), n("rod_r"), n("rod_w"), axle: a);
            AddJoint($"{c}_rockerbearingfront", PlJointKind.RadialThrust, rocker[i], Chassis, n("rk_f"), n("rk_r"), n("rk_f"), toChassis: true, axle: a);
            AddJoint($"{c}_rockerbearingrear", PlJointKind.Radial, rocker[i], Chassis, n("rk_r"), n("rk_r"), n("rk_f"), toChassis: true, axle: a);
            var chn = Bodies[Chassis].Nodes; foreach (var r in new[] { "uwb_f", "uwb_r", "lwb_f", "lwb_r", "rk_f", "rk_r" }) chn.Add(n(r)); if (!onRack) chn.Add(n("toe_i"));
        }

        public static Mat3 Basis(Vec3 x, Vec3 y)
        {
            var u = x.Normalized(); var v = (y - u * Vec3.Dot(u, y)).Normalized(); var w = Vec3.Cross(u, v);
            return new Mat3 { M00 = u.X, M10 = u.Y, M20 = u.Z, M01 = v.X, M11 = v.Y, M21 = v.Z, M02 = w.X, M12 = w.Y, M22 = w.Z };
        }
        static Mat3 Frame3(Vec3 p0, Vec3 p1, Vec3 p2) => Basis(p1 - p0, p2 - p0);
        /// <summary>Smallest rotation taking direction a onto direction b.</summary>
        static Mat3 Align(Vec3 a, Vec3 b)
        {
            a = a.Normalized(); b = b.Normalized(); var k = Vec3.Cross(a, b); double s = k.Norm, c = Vec3.Dot(a, b);
            if (s < 1e-12) return c > 0 ? Mat3.Identity : Mat3.AxisAngle(Math.Abs(a.X) < 0.9 ? Vec3.Cross(a, Vec3.UnitX) : Vec3.Cross(a, Vec3.UnitY), Math.PI);
            return Mat3.AxisAngle(k, Math.Atan2(s, c));
        }
        /// <summary>Rotation vector (axis x angle) of a rotation matrix (SO3 log).</summary>
        public static Vec3 RotVec(Mat3 R)
        {
            double tr = R.M00 + R.M11 + R.M22, c = Math.Max(-1, Math.Min(1, (tr - 1) / 2)), th = Math.Acos(c);
            var w = new Vec3(R.M21 - R.M12, R.M02 - R.M20, R.M10 - R.M01);
            if (th < 1e-9) return w * 0.5;
            if (Math.PI - th < 1e-6)
            {
                // near 180 deg: axis from the largest diagonal
                double xx = Math.Sqrt(Math.Max(0, (R.M00 + 1) / 2)), yy = Math.Sqrt(Math.Max(0, (R.M11 + 1) / 2)), zz = Math.Sqrt(Math.Max(0, (R.M22 + 1) / 2));
                var ax = new Vec3(xx, Math.Sign(R.M01 + R.M10) * yy, Math.Sign(R.M02 + R.M20) * zz).Normalized(); return ax * th;
            }
            return w * (th / (2 * Math.Sin(th)));
        }

        // ------------------------------------------------------------------ kinematics at a point
        /// <summary>Every node's position and every body's rotation (from the design position) at the wheel travels and rack.</summary>
        public void Pose(PlInput inp, PlPoint pt)
        {
            int nb = Bodies.Count; pt.R = new Mat3[nb]; pt.T = new Vec3[nb]; for (int b = 0; b < nb; b++) { pt.R[b] = Mat3.Identity; }
            var P = pt.Pos; P.Clear(); foreach (var kv in Design) P[kv.Key] = kv.Value;
            var tf = new (Mat3 R, Vec3 from, Vec3 to)[nb]; for (int b = 0; b < nb; b++) tf[b] = (Mat3.Identity, Vec3.Zero, Vec3.Zero);
            if (Rack >= 0)
            {
                var ct = M.T.C[2 * SteeredAxle]; var d = ct.RackAxis * inp.Rack;
                foreach (var nn in Bodies[Rack].Nodes) P[nn] = Design[nn] + d;
                tf[Rack] = (Mat3.Identity, Vec3.Zero, d);
            }
            for (int i = 0; i < 4; i++)
            {
                if (hub[i] < 0) continue;
                int a = i / 2; bool left = i % 2 == 0; var ax = a == 0 ? V.Front : V.Rear; string side = left ? "left" : "right"; Func<string, string> n = r => ax.NodeName(side, r);
                var ct = M.T.C[i]; double travel = inp.Travel[i], rack = ct.Steered ? inp.Rack : 0;
                var w = ct.Weights(travel, rack);
                Vec3 ubj = CornerTable.E(ct.UBJ, w), lbj = CornerTable.E(ct.LBJ, w), tieO = CornerTable.E(ct.TieO, w), rodW = CornerTable.E(ct.RodW, w);
                var cp = new Vec3(CornerTable.E(ct.CpX, w), CornerTable.E(ct.CpY, w), CornerTable.E(ct.CpZ, w));
                // upright: rigid transform taking the design (lbj, ubj, toe_o) onto the posed ones
                Vec3 l0 = Design[n("lwb_o")], u0 = Design[n("uwb_o")], t0 = Design[n("toe_o")];
                var Ru = Frame3(lbj, ubj, tieO) * Frame3(l0, u0, t0).Transpose();
                Func<Vec3, Vec3> onU = p => Ru * (p - l0) + lbj;
                foreach (var b in new[] { hub[i], upright[i], rotor[i], cal[i], motor[i] }) if (b >= 0) tf[b] = (Ru, l0, lbj);
                foreach (var r in new[] { "wheelc", "brg_o", "brg_i", "rotor", "pad", "cal_b", "motor", "mot_b" }) if (P.ContainsKey(n(r))) P[n(r)] = onU(Design[n(r)]);
                P[n("uwb_o")] = ubj; P[n("lwb_o")] = lbj; P[n("toe_o")] = tieO; P[n("contact")] = cp; P[n("rod_w")] = rodW;
                // wishbones: rotation about the pickup axis
                foreach (var (b, f, rr, o, bj) in new[] { (uwb[i], "uwb_f", "uwb_r", "uwb_o", ubj), (lwb[i], "lwb_f", "lwb_r", "lwb_o", lbj) })
                {
                    Vec3 pf = Design[n(f)], k = (Design[n(rr)] - pf).Normalized(), a0 = Design[n(o)] - pf, a1 = bj - pf;
                    a0 = a0 - k * Vec3.Dot(k, a0); a1 = a1 - k * Vec3.Dot(k, a1);
                    double ang = Math.Atan2(Vec3.Dot(k, Vec3.Cross(a0, a1)), Vec3.Dot(a0, a1));
                    tf[b] = (Mat3.AxisAngle(k, ang), pf, pf);
                }
                // toe link and rod: the smallest rotation of their axis, about their inboard end
                Vec3 ti0 = Design[n("toe_i")], ti = ct.TIE0 + (ct.Steered ? ct.RackAxis * inp.Rack : Vec3.Zero);
                if (!(ct.Steered && Rack >= 0)) P[n("toe_i")] = ti; else ti = P[n("toe_i")];
                tf[toe[i]] = (Align(t0 - ti0, tieO - ti), ti0, ti);
                // rocker
                var rs = M.T.Rockers[a];
                if (rs != null)
                {
                    int s = left ? 0 : 1; double th = rs.ThetaFast(s, travel); var piv = rs.Def(s).PivFor; var Rr = Mat3.AxisAngle(rs.Axis(s), th);
                    tf[rocker[i]] = (Rr, piv, piv);
                    foreach (var r in new[] { "rod_r", "heave", "roll", "spr_r" }) if (ax.Has(r) && P.ContainsKey(n(r))) P[n(r)] = Rr * (Design[n(r)] - piv) + piv;
                }
                Vec3 rr0 = Design[n("rod_r")], rw0 = Design[n("rod_w")];
                tf[rod[i]] = (Align(rw0 - rr0, P[n("rod_w")] - P[n("rod_r")]), rr0, P[n("rod_r")]);
            }
            for (int b = 0; b < nb; b++)
            {
                pt.R[b] = tf[b].R; var body = Bodies[b];
                pt.T[b] = body.Ground ? body.T0 : tf[b].R * (body.T0 - tf[b].from) + tf[b].to;
            }
        }

        // ------------------------------------------------------------------ inputs from a run
        static double[] Ch(SimResult r, string k) => r[k];
        /// <summary>Inputs for point j of a 15-DOF run (accelerations by central differences of the recorded channels).</summary>
        public PlInput InputFrom(SimResult r, int j, RunCache rc = null)
        {
            rc = rc ?? new RunCache(r, this); int n = r.Length; var x = new PlInput();
            double G(double[] a, double d = 0) => a != null && j < a.Length && !double.IsNaN(a[j]) ? a[j] : d;
            x.Time = G(rc.t); x.Distance = G(rc.s); x.Speed = G(rc.u); x.X = G(rc.x); x.Y = G(rc.y);
            x.Rack = G(rc.rack); x.Ax = G(rc.ax) * Geo.G; x.Ay = G(rc.ay) * Geo.G;
            x.P = G(rc.p) * Geo.Deg; x.Q = G(rc.q) * Geo.Deg; x.R = G(rc.r) * Geo.Deg; x.Rd = G(rc.rd) * Geo.Deg;
            x.Pd = rc.D(rc.p, j) * Geo.Deg; x.Qd = rc.D(rc.q, j) * Geo.Deg; x.Zdd = rc.D2(rc.heave, j) / 1000;
            x.Drag = G(rc.drag); x.Down = G(rc.down); x.AeroFront = rc.bal != null ? G(rc.bal) / 100 : 1 - D.AeroRearFraction;
            for (int i = 0; i < 4; i++)
            {
                x.Travel[i] = G(rc.tr[i]); x.Fx[i] = G(rc.fx[i]); x.Fy[i] = G(rc.fy[i]); x.Fz[i] = G(rc.fz[i]); x.Mz[i] = G(rc.mz[i]); x.DriveT[i] = G(rc.td[i]); x.BrakeT[i] = G(rc.tb[i]);
                x.Omega[i] = G(rc.ws[i]) / 3.6 / M.Rw[i]; x.OmegaDot[i] = rc.D(rc.ws[i], j) / 3.6 / M.Rw[i];
                x.WheelZdd[i] = rc.D2(rc.zw[i], j) / 1000; x.ElemF[i] = G(rc.el[i]);
            }
            return x;
        }

        /// <summary>The run's channels, looked up once.</summary>
        public sealed class RunCache
        {
            public double[] t, s, u, x, y, rack, ax, ay, p, q, r, rd, heave, drag, down, bal; public double[][] tr = new double[4][], fx = new double[4][], fy = new double[4][], fz = new double[4][], mz = new double[4][], td = new double[4][], tb = new double[4][], ws = new double[4][], zw = new double[4][], el = new double[4][];
            public RunCache(SimResult run, PartLoadModel m)
            {
                t = run["time"]; s = run["distance"]; u = run["speed"]; x = run["x"]; y = run["y"]; rack = run["rack"]; ax = run["ax"]; ay = run["ay"]; p = run["roll_rate"]; q = run["pitch_rate"]; r = run["yaw_rate"]; rd = run["yaw_accel"];
                heave = run["heave"]; drag = run["drag"]; down = run["downforce"]; bal = run["aero_balance_front"];
                var roll = run["roll"]; var pitch = run["pitch"]; int n = run.Length;
                for (int i = 0; i < 4; i++)
                {
                    string c = CornerNames[i]; tr[i] = run["travel_" + c]; fx[i] = run["FxBody_" + c]; fy[i] = run["FyBody_" + c]; fz[i] = run["Fz_" + c]; mz[i] = run["Mz_" + c]; td[i] = run["drive_torque_" + c]; tb[i] = run["brake_torque_" + c]; ws[i] = run["wheel_speed_" + c];
                    // wheel vertical position (mm): travel + the body at the corner
                    if (tr[i] != null && heave != null)
                    {
                        zw[i] = new double[n]; double xc = m.M.Xc[i] * 1000, yc = m.M.Yc[i] * 1000;
                        for (int k = 0; k < n; k++) zw[i][k] = tr[i][k] + heave[k] - xc * Math.Sin((pitch?[k] ?? 0) * Geo.Deg) + yc * Math.Sin((roll?[k] ?? 0) * Geo.Deg);
                    }
                }
                bool c0 = m.M.T.Rockers[0] != null && m.M.T.Rockers[0].Corner, c1 = m.M.T.Rockers[1] != null && m.M.T.Rockers[1].Corner;
                string[] els = { c0 ? "front_left_spring" : "front_heave", c0 ? "front_right_spring" : "front_roll", c1 ? "rear_left_spring" : "rear_heave", c1 ? "rear_right_spring" : "rear_roll" };
                for (int e = 0; e < 4; e++) el[e] = run[els[e] + "_force"];
            }
            /// <summary>Time derivative by a central difference over two samples each side.</summary>
            public double D(double[] a, int j)
            {
                if (a == null || t == null || a.Length < 3) return 0; int n = a.Length, h = n > 8 ? 2 : 1; int i0 = Math.Max(0, j - h), i1 = Math.Min(n - 1, j + h);
                double dt = t[i1] - t[i0]; return dt > 1e-9 ? (a[i1] - a[i0]) / dt : 0;
            }
            public double D2(double[] a, int j)
            {
                if (a == null || t == null || a.Length < 5) return 0; int n = a.Length, h = 2; int jj = Math.Max(h, Math.Min(n - 1 - h, j));
                double dt1 = t[jj] - t[jj - h], dt2 = t[jj + h] - t[jj]; if (dt1 < 1e-9 || dt2 < 1e-9) return 0;
                return 2 * ((a[jj + h] - a[jj]) / dt2 - (a[jj] - a[jj - h]) / dt1) / (dt1 + dt2);
            }
            public bool Usable => tr.All(a => a != null) && fx.All(a => a != null) && fz.All(a => a != null);
        }

        // ------------------------------------------------------------------ the solve at one point
        sealed class Load { public int Body; public string Node; public Vec3 At, F, M; }

        public PlPoint Solve(PlInput inp)
        {
            var pt = new PlPoint(); Pose(inp, pt); var P = pt.Pos; int nb = Bodies.Count;
            pt.BF = new Vec3[nb]; pt.BM = new Vec3[nb]; pt.ResF = new Vec3[nb]; pt.ResM = new Vec3[nb];
            pt.NF = new Vec3[nb][]; pt.NM = new Vec3[nb][]; for (int b = 0; b < nb; b++) { pt.NF[b] = new Vec3[Bodies[b].Nodes.Count]; pt.NM[b] = new Vec3[Bodies[b].Nodes.Count]; }
            var loads = new List<Load>(64);
            var g = new Vec3(0, 0, -Geo.G);
            if (DiagNoVertical) { inp.Zdd = 0; for (int i = 0; i < 4; i++) inp.WheelZdd[i] = 0; inp.Pd = inp.Qd = 0; }
            var omega = new Vec3(inp.P, inp.Q, inp.R); var omegaD = new Vec3(inp.Pd, inp.Qd, inp.Rd);
            var cgS = D.SprungCG;
            // body forces (at T) and d'Alembert moments
            for (int b = 0; b < nb; b++)
            {
                var body = Bodies[b]; if (body.Mass <= 0 && body.Inertia.Norm2 == 0) continue;
                var rr = (pt.T[b] - cgS) / 1000;
                var aS = new Vec3(inp.Ax, inp.Ay, inp.Zdd) + Vec3.Cross(omegaD, rr) + Vec3.Cross(omega, Vec3.Cross(omega, rr));
                Vec3 aU = aS;
                if (body.Corner >= 0) { var yawOnly = new Vec3(0, 0, inp.R); aU = new Vec3(inp.Ax, inp.Ay, inp.WheelZdd[body.Corner]) + Vec3.Cross(new Vec3(0, 0, inp.Rd), rr) + Vec3.Cross(yawOnly, Vec3.Cross(yawOnly, rr)); }
                double sh = body.Corner >= 0 ? body.UnsprungShare : 0; var a = aU * sh + aS * (1 - sh);
                pt.BF[b] = (g - a) * body.Mass;
                // rotary inertia (body axes = vehicle axes, rotated with the part) in N mm
                var Rb = pt.R[b]; var Iw = Rb * new Mat3 { M00 = body.Inertia.X, M11 = body.Inertia.Y, M22 = body.Inertia.Z } * Rb.Transpose();
                pt.BM[b] = -(Iw * omegaD + Vec3.Cross(omega, Iw * omega)) * 1000;
            }
            // the chassis body force includes the sprung mass's own rotary inertia about its CoG
            // tyres, drive, spin inertia
            for (int i = 0; i < 4; i++)
            {
                int h = hub[i]; if (h < 0) continue;
                int a = i / 2; bool left = i % 2 == 0; var ax = a == 0 ? V.Front : V.Rear; string side = left ? "left" : "right"; Func<string, string> n = r => ax.NodeName(side, r);
                Vec3 axis = (P[n("brg_o")] - P[n("brg_i")]).Normalized(); if (axis.Y < 0) axis = -axis; // spin axis pointing left: forward rolling is + about it
                loads.Add(new Load { Body = h, Node = n("contact"), At = P[n("contact")], F = new Vec3(inp.Fx[i], inp.Fy[i], inp.Fz[i]), M = new Vec3(0, 0, inp.Mz[i] * 1000) - axis * (V.Tyres.RollingResistance * inp.Fz[i] * M.Rw[i] * 1000 * Math.Sign(inp.Omega[i])) });
                // wheel spin: the hub's spin inertia; the motor rotor's reflected inertia and drag are taken off the drive torque at the mesh
                double iWheel = Math.Max(0, V.Tyres.WheelInertia), iRot = Math.Max(0, M.Iw[i] - iWheel);
                double tMesh = inp.DriveT[i] - iRot * inp.OmegaDot[i] - M.MotorDragHub(i, inp.Omega[i]);
                var Hs = axis * (iWheel * inp.Omega[i]);
                pt.BM[h] = pt.BM[h] + (-(axis * (iWheel * inp.OmegaDot[i])) - Vec3.Cross(omega, Hs)) * 1000;
                string driveNode = Bodies[h].Nodes.Contains(n("motor")) ? n("motor") : n("brg_o");
                if (M.Driven[i] || Math.Abs(tMesh) > 1e-9)
                {
                    loads.Add(new Load { Body = h, Node = driveNode, At = P[driveNode], M = axis * (tMesh * 1000) });
                    if (M.HubDrive && motor[i] >= 0) loads.Add(new Load { Body = motor[i], Node = n("motor"), At = P[n("motor")], M = axis * (-tMesh * 1000) });
                    else if (!M.HubDrive) loads.Add(new Load { Body = Chassis, Node = "cog", At = P["cog"], M = axis * (-tMesh * 1000) }); // inboard motor: the half shaft's reaction on the chassis
                }
                // without a calliper body the brake reacts on the upright straight from the hub
                if (cal[i] < 0) { loads.Add(new Load { Body = h, Node = n("brg_o"), At = P[n("brg_o")], M = axis * (-inp.BrakeT[i] * 1000) }); loads.Add(new Load { Body = upright[i], Node = n("brg_o"), At = P[n("brg_o")], M = axis * (inp.BrakeT[i] * 1000) }); }
                // anti-roll bar and stops: a moment on the rocker about its axis, equivalent by virtual work to their force at the wheel
                var rs = M.T.Rockers[a]; var spr = V.Springs(ax.Axle);
                if (rs != null && rocker[i] >= 0)
                {
                    int s = left ? 0 : 1; double sMm = inp.Travel[i], so = inp.Travel[i ^ 1];
                    double qAux = (spr.ArbWheelRate > 0 ? (left ? -1 : -1) * 0.5 * spr.ArbWheelRate * (sMm - so) : 0) + VehicleModel.Stops(spr, sMm);
                    double dth = rs.DThetaDzFast(s, sMm);
                    if (Math.Abs(dth) > 1e-9 && qAux != 0) loads.Add(new Load { Body = rocker[i], Node = n("rk_f"), At = P[n("rk_f")], M = rs.Axis(s) * (qAux / dth) });
                }
            }
            // springs: element force + = compression (pushes the ends apart)
            pt.SpringF = new double[Springs.Count]; pt.SpringRun = new double[Springs.Count];
            for (int k = 0; k < Springs.Count; k++) { int e0 = SpringElement(Springs[k]); pt.SpringRun[k] = e0 >= 0 ? inp.ElemF[e0] : 0; }
            for (int k = 0; k < Springs.Count && !SpringsFromEquilibrium; k++)
            {
                var sp = Springs[k]; int e = SpringElement(sp); double F = e >= 0 ? inp.ElemF[e] : 0; pt.SpringF[k] = F;
                var dir = (P[sp.NodeA] - P[sp.NodeB]).Normalized();
                loads.Add(new Load { Body = sp.BodyA, Node = sp.NodeA, At = P[sp.NodeA], F = dir * F });
                loads.Add(new Load { Body = sp.BodyB, Node = sp.NodeB, At = P[sp.NodeB], F = -dir * F });
            }
            // aero on the chassis at the centre of pressure
            if (P.ContainsKey("cop")) loads.Add(new Load { Body = Chassis, Node = "cop", At = P["cop"], F = new Vec3(-inp.Drag, 0, -inp.Down) });

            // ---------------------------------------------------------- per axle least squares
            pt.X = new double[nUnknown[0] + nUnknown[1]]; bool ok = true;
            for (int a = 0; a < 2; a++)
            {
                var bodies = axleBodies[a]; if (bodies.Count == 0 || nUnknown[a] == 0) continue;
                if (M.T.Rockers[a] == null) { ok = false; continue; }
                int nr = bodies.Count * 6, nc = nUnknown[a]; var row = new Dictionary<int, int>(); for (int k = 0; k < bodies.Count; k++) row[bodies[k]] = 6 * k;
                var A = new double[nr, nc]; var rhs = new double[nr];
                foreach (var j in Joints)
                {
                    if (j.Axle != a) continue;
                    var basis = Basis(j, P);
                    for (int k = 0; k < j.N; k++)
                    {
                        var (f, m) = basis[k]; int col = j.Col + k;
                        foreach (var (bi, sgn) in new[] { (j.A, 1.0), (j.B, -1.0) })
                        {
                            if (bi < 0 || !row.TryGetValue(bi, out int r0)) continue;
                            var at = P[bi == j.A ? j.Node : j.NodeOnB];
                            var mom = Vec3.Cross(at - pt.T[bi], f) + m;
                            A[r0, col] += sgn * f.X; A[r0 + 1, col] += sgn * f.Y; A[r0 + 2, col] += sgn * f.Z;
                            A[r0 + 3, col] += sgn * mom.X / MomentScale; A[r0 + 4, col] += sgn * mom.Y / MomentScale; A[r0 + 5, col] += sgn * mom.Z / MomentScale;
                        }
                    }
                }
                foreach (var bi in bodies)
                {
                    int r0 = row[bi]; var F = pt.BF[bi]; var Mm = pt.BM[bi];
                    foreach (var l in loads) if (l.Body == bi) { F += l.F; Mm += Vec3.Cross(l.At - pt.T[bi], l.F) + l.M; }
                    rhs[r0] = -F.X; rhs[r0 + 1] = -F.Y; rhs[r0 + 2] = -F.Z; rhs[r0 + 3] = -Mm.X / MomentScale; rhs[r0 + 4] = -Mm.Y / MomentScale; rhs[r0 + 5] = -Mm.Z / MomentScale;
                }
                var x = LeastSquares(A, rhs, nr, nc); if (x == null) { ok = false; continue; }
                for (int k = 0; k < nc; k++) pt.X[(a == 0 ? 0 : nUnknown[0]) + k] = x[k];
            }
            pt.Ok = ok;
            // ---------------------------------------------------------- nodal loads, residuals
            for (int b = 0; b < nb; b++) { pt.ResF[b] = pt.BF[b]; pt.ResM[b] = pt.BM[b]; }
            void AddNode(int b, string node, Vec3 at, Vec3 F, Vec3 Mm)
            {
                if (b < 0) return; int k = Bodies[b].Nodes.IndexOf(node);
                if (k >= 0) { pt.NF[b][k] += F; pt.NM[b][k] += Mm + Vec3.Cross(at - P[node], F); }
                pt.ResF[b] += F; pt.ResM[b] += Vec3.Cross(at - pt.T[b], F) + Mm;
            }
            pt.MaxStab = 0;
            foreach (var j in Joints)
            {
                if (M.T.Rockers[j.Axle] == null) continue;
                var basis = Basis(j, P); var at = P[j.Node]; Vec3 F = Vec3.Zero, Mm = Vec3.Zero; int off = j.Axle == 0 ? 0 : nUnknown[0];
                for (int k = 0; k < j.N; k++) { double v = pt.X[off + j.Col + k]; F += basis[k].f * v; Mm += basis[k].m * v; }
                AddNode(j.A, j.Node, at, F, Mm);
                if (j.B >= 0) AddNode(j.B, j.NodeOnB, P[j.NodeOnB], -F, -Mm);
                if (j.Kind == PlJointKind.SpringAxial) pt.SpringF[j.Spring] = pt.X[off + j.Col];
                if (j.Kind == PlJointKind.Stabiliser && Mm.Norm > pt.MaxStab) { pt.MaxStab = Mm.Norm; pt.MaxStabName = j.Name; }
            }
            foreach (var l in loads) AddNode(l.Body, l.Node, l.At, l.F, l.M);
            // whole car: the sum of every part's residual (joint reactions cancel), moments about the chassis CoG
            var o0 = Bodies[Chassis].T0; pt.VehicleF = Vec3.Zero; pt.VehicleM = Vec3.Zero;
            for (int b = 0; b < nb; b++) { if (Bodies[b].Axle >= 0 && M.T.Rockers[Bodies[b].Axle] == null) continue; pt.VehicleF += pt.ResF[b]; pt.VehicleM += pt.ResM[b] + Vec3.Cross(pt.T[b] - o0, pt.ResF[b]); }
            return pt;
        }

        int SpringElement(PlSpring sp)
        {
            // [front heave / left, front roll / right, rear heave / left, rear roll / right]
            bool front = sp.Name.StartsWith("front"); int a = front ? 0 : 1;
            if (sp.Name.EndsWith("_heave") || sp.Name.EndsWith("left_spring")) return 2 * a;
            if (sp.Name.EndsWith("_roll") || sp.Name.EndsWith("right_spring")) return 2 * a + 1;
            return -1;
        }

        /// <summary>Unit force / moment directions of a joint's reaction components (global frame). Moment unknowns are carried
        /// scaled by MomentScale (the solver's unknown is the moment / 100 mm).</summary>
        (Vec3 f, Vec3 m)[] Basis(PlJoint j, Dictionary<string, Vec3> P)
        {
            Vec3 axis = j.AxisA != null ? (P[j.AxisB] - P[j.AxisA]).Normalized() : Vec3.UnitX;
            Vec3 e1 = Vec3.Cross(axis, Math.Abs(axis.Z) < 0.9 ? Vec3.UnitZ : Vec3.UnitX).Normalized(), e2 = Vec3.Cross(axis, e1);
            switch (j.Kind)
            {
                case PlJointKind.Spherical: return new[] { (Vec3.UnitX, Vec3.Zero), (Vec3.UnitY, Vec3.Zero), (Vec3.UnitZ, Vec3.Zero) };
                case PlJointKind.Fixed: return new[] { (Vec3.UnitX, Vec3.Zero), (Vec3.UnitY, Vec3.Zero), (Vec3.UnitZ, Vec3.Zero), (Vec3.Zero, Vec3.UnitX * MomentScale), (Vec3.Zero, Vec3.UnitY * MomentScale), (Vec3.Zero, Vec3.UnitZ * MomentScale) };
                case PlJointKind.RadialThrust: return new[] { (e1, Vec3.Zero), (e2, Vec3.Zero), (axis, Vec3.Zero) };
                case PlJointKind.Radial: return new[] { (e1, Vec3.Zero), (e2, Vec3.Zero) };
                case PlJointKind.Pad: { var t = Vec3.Cross(axis, P[j.Node] - P[j.Centre]).Normalized(); return new[] { (t, Vec3.Zero) }; }
                case PlJointKind.SpringAxial: return new[] { ((P[j.Node] - P[j.NodeOnB]).Normalized(), Vec3.Zero) }; // + = compression
                default: return new[] { (Vec3.Zero, axis * MomentScale) };
            }
        }

        /// <summary>Minimum-norm least squares (A^T A + lambda I) x = A^T b with Cholesky; lambda is 1e-10 of the largest diagonal.</summary>
        static double[] LeastSquares(double[,] A, double[] b, int nr, int nc)
        {
            var N = new double[nc, nc]; var y = new double[nc];
            // A is sparse: collect each row's non-zeros once
            var nzc = new List<int>(32); var nzv = new List<double>(32);
            for (int r = 0; r < nr; r++)
            {
                nzc.Clear(); nzv.Clear(); for (int c = 0; c < nc; c++) { double v = A[r, c]; if (v != 0) { nzc.Add(c); nzv.Add(v); } }
                for (int p = 0; p < nzc.Count; p++) { int cp = nzc[p]; double vp = nzv[p]; y[cp] += vp * b[r]; for (int q = 0; q < nzc.Count; q++) N[cp, nzc[q]] += vp * nzv[q]; }
            }
            double dmax = 0; for (int c = 0; c < nc; c++) dmax = Math.Max(dmax, N[c, c]); double lam = Math.Max(1e-12, 1e-10 * dmax);
            for (int c = 0; c < nc; c++) N[c, c] += lam;
            // Cholesky in place (lower)
            for (int i = 0; i < nc; i++)
            {
                for (int k = 0; k < i; k++) { double s = N[i, k]; for (int m = 0; m < k; m++) s -= N[i, m] * N[k, m]; N[i, k] = s / N[k, k]; }
                double d = N[i, i]; for (int m = 0; m < i; m++) d -= N[i, m] * N[i, m]; if (d <= 0) return null; N[i, i] = Math.Sqrt(d);
            }
            var z = new double[nc]; for (int i = 0; i < nc; i++) { double s = y[i]; for (int m = 0; m < i; m++) s -= N[i, m] * z[m]; z[i] = s / N[i, i]; }
            var x = new double[nc]; for (int i = nc - 1; i >= 0; i--) { double s = z[i]; for (int m = i + 1; m < nc; m++) s -= N[m, i] * x[m]; x[i] = s / N[i, i]; }
            return x;
        }

        /// <summary>A joint's reaction on its body A (force N, moment N mm, global) at a solved point.</summary>
        public (Vec3 F, Vec3 M) Reaction(PlPoint pt, PlJoint j)
        {
            var basis = Basis(j, pt.Pos); Vec3 F = Vec3.Zero, Mm = Vec3.Zero; int off = j.Axle == 0 ? 0 : nUnknown[0];
            for (int k = 0; k < j.N; k++) { double x = pt.X[off + j.Col + k]; F += basis[k].f * x; Mm += basis[k].m * x; }
            return (F, Mm);
        }
        public PlJoint Joint(string name) => Joints.FirstOrDefault(q => q.Name == name);
        /// <summary>Force (N) and moment (N mm) on body b at its node k, in the body's local frame (R B)^T.</summary>
        public (Vec3 F, Vec3 M) Local(PlPoint pt, int b, int k)
        {
            var RB = (pt.R[b] * Bodies[b].B).Transpose(); return (RB * pt.NF[b][k], RB * pt.NM[b][k]);
        }
        public Vec3 ToLocal(PlPoint pt, int b, Vec3 v) => (pt.R[b] * Bodies[b].B).Transpose() * v;
    }
}
