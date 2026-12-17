// EastDynamics - SusProg3D suspension files (.spm): "Key: value" lines with the hardpoints of one corner (x forward from the
// axle line, y outward from the centre line, z up from the ground; chassis-side points end in c, wheel-side points in w).
// Groups of points can be taken into a vehicle's axle: the steering (tie rod), the wishbones, the wheel centre, the push / pull
// rod and rocker with the heave / roll element ends, the rack's travel per steering-wheel turn (C factor), and the steering
// column (steering wheel position, Joint2 and the pinion beside the rack) for the 3-D views.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using EastLap.Core;
using EastLap.Kinematics;
using EastLap.Model;

namespace EastLap.IO
{
    public sealed class SpmFile
    {
        public string Name = "";
        public readonly Dictionary<string, string> V = new Dictionary<string, string>(StringComparer.OrdinalIgnoreCase);
        public string Get(string k) => V.TryGetValue(k, out var s) ? s : null;
        public double D(string k) => Fmt.Parse(Get(k) ?? "");
        /// <summary>Front axle (Axle Position: Front) or rear.</summary>
        public bool Front => !(Get("Axle Position") ?? "Front").Trim().StartsWith("R", StringComparison.OrdinalIgnoreCase);
        /// <summary>A point from its X / Y / Z keys: P("TLF", "c") reads TLFXc, TLFYc, TLFZc; P("P1", "") reads P1X, P1Y, P1Z.</summary>
        public Vec3? P(string name, string suffix)
        {
            double x = D(name + "X" + suffix), y = D(name + "Y" + suffix), z = D(name + "Z" + suffix);
            return Stats.Finite(x) && Stats.Finite(y) && Stats.Finite(z) ? new Vec3(x, y, z) : (Vec3?)null;
        }
        public Vec3? WheelCentre { get { double x = D("WheelCenterX"), y = D("WheelCenterY"), z = D("WheelCenterZ"); return Stats.Finite(x) && Stats.Finite(y) && Stats.Finite(z) ? new Vec3(x, y, z) : (Vec3?)null; } }

        public static SpmFile Parse(string text, string name = "")
        {
            var f = new SpmFile { Name = name ?? "" };
            foreach (var raw in (text ?? "").Split('\n'))
            {
                var l = raw.Trim(); int c = l.IndexOf(':'); if (c <= 0) continue;
                var k = l.Substring(0, c).Trim(); var v = l.Substring(c + 1).Trim(); if (k.Length == 0) continue;
                if (!f.V.ContainsKey(k)) f.V[k] = v;
            }
            if (f.WheelCentre == null || f.P("TR", "c") == null) throw new FormatException("Not a SusProg3D suspension file: no wheel centre or tie-rod points.");
            return f;
        }
    }

    public static class SpmImport
    {
        public sealed class Group
        {
            public string Key, Title, Note = ""; public bool Default;
            public List<(string role, Vec3 p)> Points = new List<(string, Vec3)>();
            /// <summary>Rack travel per steering-wheel turn (mm/rev) for the ratio group; NaN otherwise.</summary>
            public double RackMmPerRev = double.NaN;
            public RodMount? RodOn;
            /// <summary>The steering column for the column group (null otherwise).</summary>
            public SteeringColumn Column;
        }

        /// <summary>
        /// The steering column of a SusProg3D file in the vehicle frame (x moved by dx, y by side sign sy): the steering wheel position,
        /// Joint2 (a bevel box when the drive turns through more than 45 deg there, as no universal joint runs that far, otherwise a
        /// universal joint) and the pinion Pinion Offset in front of or behind the rack. Null when the file has no steering wheel.
        /// </summary>
        public static SteeringColumn Column(SpmFile f, Vehicle v, double dx, double sy, out string note)
        {
            note = "";
            Vec3? Pt(string k) { double x = f.D(k + " X"), y = f.D(k + " Y"), z = f.D(k + " Z"); return Stats.Finite(x) && Stats.Finite(y) && Stats.Finite(z) && (Math.Abs(x) + Math.Abs(y) + Math.Abs(z)) > 1e-6 ? new Vec3(x + dx, sy * y, z) : (Vec3?)null; }
            var sw = Pt("Steering Wheel Position"); if (sw == null) return null;
            var j2 = Pt("Joint2");
            var old = v.Steering.Column ?? new SteeringColumn();
            var c = new SteeringColumn { Enabled = true, Wheel = sw.Value, WheelDiameter = old.WheelDiameter, BevelBoxSize = old.BevelBoxSize, BevelRatio = old.BevelRatio };
            double off = f.D("Pinion Offset"); if (!Stats.Finite(off)) off = 0;
            bool rear = (f.Get("Pinion Position") ?? "Front").Trim().StartsWith("R", StringComparison.OrdinalIgnoreCase);
            c.PinionOffset = rear ? -Math.Abs(off) : Math.Abs(off); double yp = f.D("Y Pinion"); c.PinionY = Stats.Finite(yp) ? sy * yp : 0;
            if (j2 != null && (j2.Value - sw.Value).Norm > 1)
            {
                c.Joint2 = j2.Value; c.Joint2Type = ColumnJoint.UniversalJoint;
                // the pinion with this column on the vehicle's rack: the bend at Joint2 decides universal joint or bevel box
                var probe = c.Clone(); var tmp = new Vehicle { Front = v.Front, Rear = v.Rear }; tmp.Steering.Column = probe;
                var n = SteeringColumnGeometry.Resolve(tmp);
                if (n != null)
                {
                    var a = (j2.Value - sw.Value).Normalized(); var b = (n.Pinion - j2.Value).Normalized(); double bend = Math.Acos(Stats.Clamp(Vec3.Dot(a, b), -1, 1)) * 180 / Math.PI;
                    if (bend > 45) c.Joint2Type = ColumnJoint.BevelBox;
                    note = $"The drive turns {bend:F0}° at Joint2: {(c.Joint2Type == ColumnJoint.BevelBox ? "a bevel box" : "a universal joint")} there.";
                }
            }
            return c;
        }

        /// <summary>
        /// The file's groups of points in the vehicle's frame on its left side: x from the file's wheel centre to the axle's wheel
        /// centre (the file's x is from its own axle line), y outward (the side the file models), z from the ground as in the file.
        /// </summary>
        public static List<Group> Groups(SpmFile f, Vehicle v, string axle)
        {
            var ax = v.Axle(axle); var wcF = f.WheelCentre.Value; double dx = ax.P("wheelc", true).X - wcF.X, sy = wcF.Y >= 0 ? 1 : -1;
            Func<Vec3, Vec3> T = p => new Vec3(p.X + dx, sy * p.Y, p.Z);
            var gs = new List<Group>();
            void Add(Group g, string role, Vec3? p) { if (p != null) g.Points.Add((role, T(p.Value))); }
            var steer = new Group { Key = "steer", Title = "Steering: tie rod inner and outer ends", Default = true, Note = "Sets the Ackermann, bump steer and lock with the axle's own wishbones." };
            Add(steer, "toe_i", f.P("TR", "c")); Add(steer, "toe_o", f.P("TR", "w")); gs.Add(steer);
            var wb = new Group { Key = "wishbones", Title = "Wishbones: chassis pickups and ball joints", Note = "The upper and lower wishbones (front-leg wheel points are the ball joints)." };
            Add(wb, "uwb_f", f.P("TLF", "c")); Add(wb, "uwb_r", f.P("TLR", "c")); Add(wb, "uwb_o", f.P("TLF", "w"));
            Add(wb, "lwb_f", f.P("BLF", "c")); Add(wb, "lwb_r", f.P("BLR", "c")); Add(wb, "lwb_o", f.P("BLF", "w")); gs.Add(wb);
            var wc = new Group { Key = "wheel", Title = "Wheel centre", Note = "Moves the wheel and everything on its hub (bearings, contact patch, brake, motor) by the same amount." };
            Add(wc, "wheelc", wcF); gs.Add(wc);
            var rod = new Group { Key = "rod", Title = "Push / pull rod, rocker and spring ends", Note = "" };
            Add(rod, "rod_w", f.P("PR", "w")); Add(rod, "rod_r", f.P("PR", "c"));
            Vec3? p1 = f.P("P1", ""), p2 = f.P("P2", "");
            if (p1 != null && p2 != null) { bool p1f = p1.Value.X >= p2.Value.X; Add(rod, "rk_f", p1f ? p1 : p2); Add(rod, "rk_r", p1f ? p2 : p1); }
            if (ax.Layout.Springs == SpringLayout.HeaveRoll) { Add(rod, "heave", f.P("HSleft", "")); Add(rod, "roll", f.P("RSleft", "")); }
            else { Add(rod, "spr_r", f.P("S", "w")); Add(rod, "spr_c", f.P("S", "c")); }
            var mount = (f.Get("Mounting Point") ?? "").ToLowerInvariant();
            rod.RodOn = mount.Contains("bottom") || mount.Contains("lower") ? RodMount.LowerWishbone : mount.Contains("top") || mount.Contains("upper") ? RodMount.UpperWishbone : mount.Contains("upright") ? RodMount.Upright : (RodMount?)null;
            rod.Note = $"{f.Get("Configuration") ?? "Rod"} on the {(f.Get("Mounting Point") ?? "?").ToLowerInvariant()}" + (ax.Layout.Springs == SpringLayout.HeaveRoll ? "; heave and roll element ends from the left-hand heave / roll spring points." : "; corner spring from the main spring points.");
            gs.Add(rod);
            var col = Column(f, v, dx, sy, out var colNote);
            if (col != null)
                gs.Add(new Group { Key = "column", Title = $"Steering column: steering wheel, {(col.Joint2Type == ColumnJoint.BevelBox ? "bevel box" : col.Joint2Type == ColumnJoint.UniversalJoint ? "joint" : "no joint")} and pinion (3-D views)",
                    Default = true, Column = col, Note = $"Steering wheel ({col.Wheel.X:F0}, {col.Wheel.Y:F0}, {col.Wheel.Z:F0}) mm" + (col.Joint2Type != ColumnJoint.None ? $", Joint2 ({col.Joint2.X:F0}, {col.Joint2.Y:F0}, {col.Joint2.Z:F0}) mm" : "") + $", pinion {Math.Abs(col.PinionOffset):F0} mm {(col.PinionOffset >= 0 ? "ahead of" : "behind")} the rack. " + colNote });
            double c = Math.Abs(f.D("C Factor"));
            if (Stats.Finite(c) && c > 1) gs.Add(new Group { Key = "ratio", Title = $"Rack travel per steering-wheel turn: {c.ToString("0.##", CultureInfo.InvariantCulture)} mm/rev (C factor)", RackMmPerRev = c, Note = $"Now {v.Steering.RackMmPerRev.ToString("0.##", CultureInfo.InvariantCulture)} mm/rev." });
            foreach (var g in gs.Where(q => q.Points.Count > 0)) g.Points.RemoveAll(q => !ax.Has(q.role) && q.role != "wheelc");
            return gs.Where(g => g.Points.Count > 0 || Stats.Finite(g.RackMmPerRev) || g.Column != null).ToList();
        }

        static readonly string[] Hub = { "contact", "brg_o", "brg_i", "rotor", "pad", "cal_b", "motor", "mot_b" };

        /// <summary>Applies a group to the axle (left side; a mirrored pair stays mirrored). Returns what changed, for the messages.</summary>
        public static List<string> Apply(Vehicle v, string axle, Group g)
        {
            var ax = v.Axle(axle); var notes = new List<string>(); var ci = CultureInfo.InvariantCulture;
            if (g.Column != null) { v.Steering.Column = g.Column.Clone(); notes.Add($"Steering column: steering wheel, {g.Column.Joint2Type} at Joint2, pinion {g.Column.PinionOffset:F0} mm from the rack"); }
            if (Stats.Finite(g.RackMmPerRev)) { notes.Add($"Rack travel per turn {v.Steering.RackMmPerRev.ToString("0.##", ci)} -> {g.RackMmPerRev.ToString("0.##", ci)} mm/rev"); v.Steering.RackMmPerRev = g.RackMmPerRev; }
            foreach (var (role, p) in g.Points)
            {
                if (!ax.Points.TryGetValue(role, out var pp)) { pp = new PointPair(p); ax.Points[role] = pp; continue; }
                var old = pp.L; var d = p - old;
                if (role == "wheelc")
                    foreach (var h in Hub) if (ax.Points.TryGetValue(h, out var hp)) { hp.L = hp.L + d; if (!hp.Mirror) hp.R = hp.R + new Vec3(d.X, -d.Y, d.Z); }
                pp.L = p; if (!pp.Mirror) pp.R = p.MirrorY();
                if (d.Norm > 1e-6) notes.Add($"{Template.Role(role).Group} {Template.Role(role).Label.ToLowerInvariant()}: ({old.X:F1}, {old.Y:F1}, {old.Z:F1}) -> ({p.X:F1}, {p.Y:F1}, {p.Z:F1}) mm");
            }
            if (g.RodOn != null && ax.Layout.RodOn != g.RodOn.Value) { notes.Add($"Rod mounted on the {g.RodOn.Value} (was {ax.Layout.RodOn})"); ax.Layout.RodOn = g.RodOn.Value; }
            return notes;
        }
    }
}
