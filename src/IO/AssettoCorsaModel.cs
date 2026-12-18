// EastDynamics: a placeholder 3D model for an exported Assetto Corsa car, so the physics can be driven before the team's own model
// exists. Writes .kn5 (Assetto Corsa's model container, version 5): a body block, four wheels under the WHEEL_xx nodes, the
// suspension / disc / steering nodes the game looks up by name, and a collider block (collider.kn5).
// Model axes are the car's: x to the left, y up, z forward; origin on the ground under the centre of gravity (car.ini
// GRAPHICS_OFFSET = 0, -cg height, 0).
using System;
using System.Collections.Generic;
using System.IO;
using System.Text;

namespace EastLap.IO
{
    public sealed class Kn5Writer
    {
        public sealed class Mesh
        {
            public readonly List<float> V = new List<float>(); // pos3 nrm3 uv2 tan3 per vertex
            public readonly List<ushort> I = new List<ushort>();
            public int Material;
            public int Count => V.Count / 11;
            void Vert(double x, double y, double z, double nx, double ny, double nz, double u, double v)
            {
                V.AddRange(new[] { (float)x, (float)y, (float)z, (float)nx, (float)ny, (float)nz, (float)u, (float)v, 1f, 0f, 0f });
            }
            /// <summary>A quad a-b-c-d with its normal, drawn from both sides (the placeholder does not care about winding).</summary>
            public void Quad(double[] a, double[] b, double[] c, double[] d)
            {
                var n = Normal(a, b, c);
                for (int side = 0; side < 2; side++)
                {
                    int s = Count; double k = side == 0 ? 1 : -1;
                    Vert(a[0], a[1], a[2], k * n[0], k * n[1], k * n[2], 0, 0); Vert(b[0], b[1], b[2], k * n[0], k * n[1], k * n[2], 1, 0);
                    Vert(c[0], c[1], c[2], k * n[0], k * n[1], k * n[2], 1, 1); Vert(d[0], d[1], d[2], k * n[0], k * n[1], k * n[2], 0, 1);
                    if (side == 0) { I.Add((ushort)s); I.Add((ushort)(s + 1)); I.Add((ushort)(s + 2)); I.Add((ushort)s); I.Add((ushort)(s + 2)); I.Add((ushort)(s + 3)); }
                    else { I.Add((ushort)s); I.Add((ushort)(s + 2)); I.Add((ushort)(s + 1)); I.Add((ushort)s); I.Add((ushort)(s + 3)); I.Add((ushort)(s + 2)); }
                }
            }
            static double[] Normal(double[] a, double[] b, double[] c)
            {
                double ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2], vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
                double nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx, l = Math.Sqrt(nx * nx + ny * ny + nz * nz);
                return l > 0 ? new[] { nx / l, ny / l, nz / l } : new[] { 0.0, 1, 0 };
            }
            /// <summary>A box tapered in width: half widths w0 at z0 and w1 at z1, from y0 to y1.</summary>
            public void Box(double z0, double z1, double w0, double w1, double y0, double y1, double cx = 0)
            {
                double[] P(double x, double y, double z) => new[] { cx + x, y, z };
                var c = new[] { P(-w0, y0, z0), P(w0, y0, z0), P(w0, y1, z0), P(-w0, y1, z0), P(-w1, y0, z1), P(w1, y0, z1), P(w1, y1, z1), P(-w1, y1, z1) };
                Quad(c[0], c[1], c[2], c[3]); Quad(c[5], c[4], c[7], c[6]); Quad(c[4], c[0], c[3], c[7]);
                Quad(c[1], c[5], c[6], c[2]); Quad(c[3], c[2], c[6], c[7]); Quad(c[4], c[5], c[1], c[0]);
            }
            /// <summary>A wheel: a cylinder along x, centred on the origin.</summary>
            public void Cylinder(double r, double width, int n = 24)
            {
                double h = width / 2;
                for (int k = 0; k < n; k++)
                {
                    double a0 = 2 * Math.PI * k / n, a1 = 2 * Math.PI * (k + 1) / n;
                    double y0 = r * Math.Cos(a0), z0 = r * Math.Sin(a0), y1 = r * Math.Cos(a1), z1 = r * Math.Sin(a1);
                    Quad(new[] { -h, y0, z0 }, new[] { h, y0, z0 }, new[] { h, y1, z1 }, new[] { -h, y1, z1 });
                    Quad(new[] { h, 0.0, 0 }, new[] { h, y0, z0 }, new[] { h, y1, z1 }, new[] { h, 0.0, 0 });
                    Quad(new[] { -h, 0.0, 0 }, new[] { -h, y1, z1 }, new[] { -h, y0, z0 }, new[] { -h, 0.0, 0 });
                }
            }
        }

        public sealed class Node
        {
            public string Name; public double X, Y, Z; public Mesh Mesh; public readonly List<Node> Children = new List<Node>();
            public Node(string name, double x = 0, double y = 0, double z = 0) { Name = name; X = x; Y = y; Z = z; }
            public Node Add(Node c) { Children.Add(c); return c; }
        }

        // two flat colours as 4 x 4 PNG images (grey body, near-black tyres)
        static readonly byte[] Grey = { 137, 80, 78, 71, 13, 10, 26, 10, 0, 0, 0, 13, 73, 72, 68, 82, 0, 0, 0, 4, 0, 0, 0, 4, 8, 2, 0, 0, 0, 38, 147, 9, 41, 0, 0, 0, 17, 73, 68, 65, 84, 120, 156, 99, 152, 54, 109, 54, 28, 49, 16, 199, 1, 0, 227, 98, 28, 113, 78, 228, 120, 230, 0, 0, 0, 0, 73, 69, 78, 68, 174, 66, 96, 130 };
        static readonly byte[] Black = { 137, 80, 78, 71, 13, 10, 26, 10, 0, 0, 0, 13, 73, 72, 68, 82, 0, 0, 0, 4, 0, 0, 0, 4, 8, 2, 0, 0, 0, 38, 147, 9, 41, 0, 0, 0, 14, 73, 68, 65, 84, 120, 156, 99, 144, 67, 2, 12, 196, 113, 0, 146, 116, 5, 161, 50, 253, 177, 38, 0, 0, 0, 0, 73, 69, 78, 68, 174, 66, 96, 130 };

        /// <summary>Writes a version 5 .kn5: textures, materials (ksPerPixel, one diffuse texture each), then the node tree.</summary>
        public static byte[] Write(Node root)
        {
            using (var ms = new MemoryStream())
            using (var w = new BinaryWriter(ms, Encoding.UTF8))
            {
                void S(string s) { var b = Encoding.UTF8.GetBytes(s); w.Write(b.Length); w.Write(b); }
                w.Write(Encoding.ASCII.GetBytes("sc6969")); w.Write(5);
                var tex = new[] { ("ed_grey.png", Grey), ("ed_black.png", Black) };
                w.Write(tex.Length);
                foreach (var t in tex) { w.Write(1); S(t.Item1); w.Write(t.Item2.Length); w.Write(t.Item2); }
                var mats = new[] { ("ed_body", "ed_grey.png"), ("ed_tyre", "ed_black.png") };
                w.Write(mats.Length);
                foreach (var m in mats)
                {
                    S(m.Item1); S("ksPerPixel"); w.Write((byte)0); w.Write((byte)0); w.Write(0);
                    var props = new[] { ("ksAmbient", 0.5f), ("ksDiffuse", 0.6f), ("ksSpecular", 0.1f), ("ksSpecularEXP", 20f), ("ksEmissive", 0f), ("ksAlphaRef", 0f) };
                    w.Write(props.Length);
                    foreach (var pr in props) { S(pr.Item1); w.Write(pr.Item2); for (int k = 0; k < 9; k++) w.Write(0f); }
                    w.Write(1); S("txDiffuse"); w.Write(0); S(m.Item2);
                }
                WriteNode(w, root, S);
                w.Flush(); return ms.ToArray();
            }
        }

        static void WriteNode(BinaryWriter w, Node n, Action<string> S)
        {
            if (n.Mesh == null)
            {
                w.Write(1); S(n.Name); w.Write(n.Children.Count); w.Write((byte)1);
                // row-major, translation in the last row
                float[] m = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, (float)n.X, (float)n.Y, (float)n.Z, 1 };
                foreach (var f in m) w.Write(f);
            }
            else
            {
                var me = n.Mesh;
                if (me.Count > ushort.MaxValue) throw new InvalidOperationException("kn5 mesh too large: " + n.Name);
                w.Write(2); S(n.Name); w.Write(n.Children.Count); w.Write((byte)1);
                w.Write((byte)1); w.Write((byte)1); w.Write((byte)0); // casts shadows, visible, not transparent
                w.Write(me.Count); foreach (var f in me.V) w.Write(f);
                w.Write(me.I.Count); foreach (var i in me.I) w.Write(i);
                w.Write(me.Material); w.Write(0); w.Write(0f); w.Write(1e6f); // material, layer, LOD in / out
                double cx = 0, cy = 0, cz = 0; for (int k = 0; k < me.Count; k++) { cx += me.V[11 * k]; cy += me.V[11 * k + 1]; cz += me.V[11 * k + 2]; }
                cx /= Math.Max(1, me.Count); cy /= Math.Max(1, me.Count); cz /= Math.Max(1, me.Count); double r = 0;
                for (int k = 0; k < me.Count; k++) { double dx = me.V[11 * k] - cx, dy = me.V[11 * k + 1] - cy, dz = me.V[11 * k + 2] - cz; r = Math.Max(r, Math.Sqrt(dx * dx + dy * dy + dz * dz)); }
                w.Write((float)cx); w.Write((float)cy); w.Write((float)cz); w.Write((float)r); w.Write((byte)1);
            }
            foreach (var c in n.Children) WriteNode(w, c, S);
        }
    }

    public static class AcPlaceholder
    {
        /// <summary>The car model and its collider. Wheel centres in model axes (x left, y up, z forward), m: [LF, RF, LR, RR].</summary>
        public static (byte[] car, byte[] collider) Build(double[][] wheels, double[] radius, double width, double cgHeight)
        {
            double zf = wheels[0][2], zr = wheels[2][2], tf = wheels[0][0], tr = wheels[2][0];
            var root = new Kn5Writer.Node("EastDynamics_placeholder");
            var body = root.Add(new Kn5Writer.Node("BODY_PLACEHOLDER")); body.Mesh = new Kn5Writer.Mesh { Material = 0 };
            // chassis: nose ahead of the front axle, side pods between the axles, a roll hoop behind the driver
            body.Mesh.Box(zf - 0.05, zf + 0.75, 0.22, 0.08, 0.09, 0.32);
            body.Mesh.Box(zr - 0.1, zf - 0.05, 0.36, 0.22, 0.06, 0.45);
            body.Mesh.Box(zr - 0.35, zr - 0.1, 0.3, 0.36, 0.08, 0.45);
            body.Mesh.Box(zr + 0.55, zr + 0.65, 0.22, 0.22, 0.45, 0.95);
            string[] names = { "LF", "RF", "LR", "RR" };
            for (int i = 0; i < 4; i++)
            {
                var p = wheels[i];
                root.Add(new Kn5Writer.Node("SUSP_" + names[i], p[0], p[1], p[2]));
                var wheel = root.Add(new Kn5Writer.Node("WHEEL_" + names[i], p[0], p[1], p[2]));
                var tyre = wheel.Add(new Kn5Writer.Node("TYRE_PLACEHOLDER_" + names[i])); tyre.Mesh = new Kn5Writer.Mesh { Material = 1 }; tyre.Mesh.Cylinder(radius[i / 2], width);
                root.Add(new Kn5Writer.Node("DISC_" + names[i], p[0], p[1], p[2]));
            }
            root.Add(new Kn5Writer.Node("STEER_HR", 0, 0.55, zf - 0.55)); root.Add(new Kn5Writer.Node("STEER_LR", 0, 0.55, zf - 0.55));
            root.Add(new Kn5Writer.Node("COCKPIT_HR")); root.Add(new Kn5Writer.Node("COCKPIT_LR"));
            var col = new Kn5Writer.Node("collider"); var cm = col.Add(new Kn5Writer.Node("COLLIDER")); cm.Mesh = new Kn5Writer.Mesh { Material = 0 };
            cm.Mesh.Box(zr - 0.4, zf + 0.75, Math.Max(tf, tr) + 0.1, Math.Max(tf, tr) + 0.1, 0.06, 0.95);
            return (Kn5Writer.Write(root), Kn5Writer.Write(col));
        }
    }
}
