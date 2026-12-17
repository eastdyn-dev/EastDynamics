// EastDynamics - the physical steering column as line geometry for the 3-D views: the steering wheel (a rim with two spokes and
// a top mark, turned by the steering wheel angle), the shafts between the wheel, its joints and the pinion (each with a tick that
// turns with it), universal joints, the bevel box (a block aligned with its input and output shafts) and the pinion gear on the
// rack. Everything is in the vehicle frame (mm; x forward, y left, z up); the views place it on the sprung body.
using System;
using System.Collections.Generic;
using System.Linq;
using EastLap.Core;

namespace EastLap.Model
{
    public static class SteeringColumnGeometry
    {
        public enum Kind { Wheel, Shaft, Joint, BevelBox, Pinion, Rack }

        /// <summary>The column's nodes from the steering wheel to the pinion, and where the pinion meets the rack.</summary>
        public sealed class Nodes
        {
            public SteeringColumn C;
            /// <summary>Steering wheel, then each joint in use (with its type), then the pinion.</summary>
            public readonly List<(Vec3 p, ColumnJoint type)> Path = new List<(Vec3, ColumnJoint)>();
            public Vec3 Wheel => Path[0].p; public Vec3 Pinion => Path[Path.Count - 1].p;
            /// <summary>Point on the rack axis beside the pinion, the rack's centre and its axis (unit, towards the left end).</summary>
            public Vec3 RackFoot, RackCentre, RackAxis;
            public bool HasBevel => Path.Any(q => q.type == ColumnJoint.BevelBox);
            /// <summary>Joints in use (between the wheel and the pinion).</summary>
            public IEnumerable<(Vec3 p, ColumnJoint type)> Joints => Path.Skip(1).Take(Math.Max(0, Path.Count - 2));
        }

        /// <summary>The column of a vehicle, or null when it is off, has no steered axle or no rack (inner tie-rod ends).</summary>
        public static Nodes Resolve(Vehicle v)
        {
            var c = v?.Steering?.Column; if (c == null || !c.Enabled) return null;
            var axle = SteeringGeometry.SteeredAxle(v); if (axle == null) return null;
            var ax = v.Axle(axle); if (!ax.Has("toe_i")) return null;
            Vec3 l = ax.P("toe_i", true), r = ax.P("toe_i", false);
            var centre = 0.5 * (l + r); var axis = l - r; axis = axis.Norm < 1 ? Vec3.UnitY : axis.Normalized();
            // ahead of the rack: the car's forward direction square to the rack axis
            var fwd = Vec3.UnitX - axis * axis.X; fwd = fwd.Norm < 1e-6 ? Vec3.UnitX : fwd.Normalized();
            var foot = centre + axis * c.PinionY; var pin = foot + fwd * c.PinionOffset;
            var n = new Nodes { C = c, RackFoot = foot, RackCentre = centre, RackAxis = axis };
            n.Path.Add((c.Wheel, ColumnJoint.None));
            if (c.Joint1Type != ColumnJoint.None) n.Path.Add((c.Joint1, c.Joint1Type));
            if (c.Joint2Type != ColumnJoint.None) n.Path.Add((c.Joint2, c.Joint2Type));
            n.Path.Add((pin, ColumnJoint.None));
            // drop zero-length shafts (two nodes on top of each other)
            for (int i = n.Path.Count - 1; i > 0; i--) if ((n.Path[i].p - n.Path[i - 1].p).Norm < 0.5) n.Path.RemoveAt(i == n.Path.Count - 1 ? i - 1 : i);
            return n.Path.Count >= 2 ? n : null;
        }

        /// <summary>A unit vector square to the axis: "up" (z) where it can be, else forward (x).</summary>
        static Vec3 Perp(Vec3 axis)
        {
            var e = Vec3.UnitZ - axis * axis.Z; if (e.Norm < 0.2) e = Vec3.UnitX - axis * axis.X; return e.Normalized();
        }
        /// <summary>Rotates v about the unit axis k by a (rad), right-handed.</summary>
        static Vec3 Rot(Vec3 v, Vec3 k, double a) { double c = Math.Cos(a), s = Math.Sin(a); return v * c + Vec3.Cross(k, v) * s + k * (Vec3.Dot(k, v) * (1 - c)); }

        /// <summary>
        /// The column as segments at a steering wheel angle (deg, + = to the left: the wheel turns anticlockwise as the driver sees
        /// it). Each shaft turns with the steering wheel; past a bevel box at BevelRatio times as fast.
        /// </summary>
        public static List<(Vec3 a, Vec3 b, Kind k)> Segments(Nodes n, double wheelDeg)
        {
            var segs = new List<(Vec3, Vec3, Kind)>(); if (n == null || n.Path.Count < 2) return segs;
            var c = n.C; double th = wheelDeg * Math.PI / 180;
            // ---- steering wheel: rim, two spokes (left and right of the hub), a mark at the top, hub
            {
                var W = n.Wheel; var u = (n.Path[1].p - W).Normalized();   // along the column, away from the driver
                var up = Perp(u); var left = Vec3.Cross(up, u);              // driver's up and left on the wheel's plane
                double R = Math.Max(50, c.WheelDiameter) / 2;
                Vec3 At(double phi, double rr) => W + (up * Math.Cos(phi + th) + left * Math.Sin(phi + th)) * rr;   // phi from the top towards the left
                const int N = 36;
                for (int k = 0; k < N; k++) segs.Add((At(2 * Math.PI * k / N, R), At(2 * Math.PI * (k + 1) / N, R), Kind.Wheel));
                for (int k = 0; k < 10; k++) segs.Add((At(2 * Math.PI * k / 10, 0.16 * R), At(2 * Math.PI * (k + 1) / 10, 0.16 * R), Kind.Wheel));
                segs.Add((At(Math.PI / 2, 0.16 * R), At(Math.PI / 2, R), Kind.Wheel)); segs.Add((At(-Math.PI / 2, 0.16 * R), At(-Math.PI / 2, R), Kind.Wheel));
                segs.Add((At(0, 0.82 * R), At(0, 1.14 * R), Kind.Wheel));   // top mark: shows the angle
            }
            // ---- shafts, each with a tick turning at its own speed; joints and the bevel box between them
            double ang = th;
            for (int i = 0; i + 1 < n.Path.Count; i++)
            {
                Vec3 a = n.Path[i].p, b = n.Path[i + 1].p; var d = b - a; double L = d.Norm; if (L < 1e-6) continue; var u = d / L;
                segs.Add((a, b, Kind.Shaft));
                var mid = a + d * 0.5; var e = Rot(Perp(u), u, -ang); double t = Math.Min(22, Math.Max(10, 0.08 * L));
                segs.Add((mid, mid + e * t, Kind.Shaft));
                if (i + 1 < n.Path.Count - 1)
                {
                    var (jp, type) = n.Path[i + 1]; var next = n.Path[i + 2].p; var u2 = (next - jp).Norm > 1e-6 ? (next - jp).Normalized() : u;
                    if (type == ColumnJoint.BevelBox) { Box(segs, jp, -u, u2, Math.Max(20, c.BevelBoxSize)); ang *= c.BevelRatio > 0 ? c.BevelRatio : 1; }
                    else Cross(segs, jp, u, u2, 12);
                }
            }
            // ---- pinion: a gear ring square to the last shaft, a tick that turns with it, and its mesh with the rack
            {
                var P = n.Pinion; var prev = n.Path[n.Path.Count - 2].p; var u = (P - prev).Normalized(); var e1 = Perp(u); var e2 = Vec3.Cross(u, e1);
                double rp = Math.Max(8, Math.Min(18, (n.RackFoot - P).Norm * 0.75)); if ((n.RackFoot - P).Norm < 1) rp = 12;
                for (int k = 0; k < 16; k++) { double p0 = 2 * Math.PI * k / 16, p1 = 2 * Math.PI * (k + 1) / 16; segs.Add((P + (e1 * Math.Cos(p0) + e2 * Math.Sin(p0)) * rp, P + (e1 * Math.Cos(p1) + e2 * Math.Sin(p1)) * rp, Kind.Pinion)); }
                var tk = Rot(e1, u, -ang); segs.Add((P, P + tk * rp, Kind.Pinion));
                if ((n.RackFoot - P).Norm > 1) segs.Add((P, n.RackFoot, Kind.Pinion));
            }
            return segs;
        }

        /// <summary>A block centred on c with edges along the input shaft (back towards the steering wheel, a), the output shaft (b) and their normal.</summary>
        static void Box(List<(Vec3, Vec3, Kind)> segs, Vec3 c, Vec3 a, Vec3 b, double size)
        {
            var e1 = a.Normalized(); var e2 = b - e1 * Vec3.Dot(b, e1); e2 = e2.Norm < 1e-6 ? Perp(e1) : e2.Normalized(); var e3 = Vec3.Cross(e1, e2);
            double h = size / 2; var v = new Vec3[8];
            for (int k = 0; k < 8; k++) v[k] = c + e1 * ((k & 1) == 0 ? -h : h) + e2 * ((k & 2) == 0 ? -h : h) + e3 * ((k & 4) == 0 ? -0.7 * h : 0.7 * h);
            foreach (var (i, j) in new[] { (0, 1), (2, 3), (4, 5), (6, 7), (0, 2), (1, 3), (4, 6), (5, 7), (0, 4), (1, 5), (2, 6), (3, 7) }) segs.Add((v[i], v[j], Kind.BevelBox));
            // the two bevel gears' faces where the shafts enter (a cross on each)
            foreach (var (ax, s1) in new[] { (e1, e2), (e2, e1) })
            {
                var f = c + ax * h; segs.Add((f - s1 * (0.5 * h), f + s1 * (0.5 * h), Kind.BevelBox)); segs.Add((f - e3 * (0.35 * h), f + e3 * (0.35 * h), Kind.BevelBox));
            }
        }

        /// <summary>A universal joint: a small cross square to the bisector of the shafts.</summary>
        static void Cross(List<(Vec3, Vec3, Kind)> segs, Vec3 c, Vec3 uIn, Vec3 uOut, double r)
        {
            var n = (uIn + uOut); n = n.Norm < 1e-6 ? uIn : n.Normalized(); var e1 = Perp(n); var e2 = Vec3.Cross(n, e1);
            segs.Add((c - e1 * r, c + e1 * r, Kind.Joint)); segs.Add((c - e2 * r, c + e2 * r, Kind.Joint));
        }

        /// <summary>Steering wheel angle (deg, + = left) for a rack travel (mm): the vehicle's rack travel per turn and which way the
        /// rack moves for a left turn (sign: +1 when + rack steers the car left).</summary>
        public static double WheelDegForRack(double rackMm, double mmPerRev, int leftSign) => mmPerRev > 1e-6 && Stats.Finite(rackMm) ? rackMm / mmPerRev * 360 * (leftSign == 0 ? 1 : leftSign) : 0;
    }
}
