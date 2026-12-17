// EastDynamics - body shapes for the 3-D animation: a Wavefront OBJ placed on the car.
// (Skid marks and the driver HUD are drawn by the 3-D view itself.)
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using EastLap.Core;

namespace EastLap.IO
{
    /// <summary>A triangle mesh in the car's design frame (mm: x rearward from the front axle line as the hardpoints are, y left, z up).</summary>
    public sealed class BodyMesh
    {
        public string File = "", Name = ""; public readonly List<(Vec3 a, Vec3 b, Vec3 c)> Tris = new List<(Vec3, Vec3, Vec3)>();
        /// <summary>Body colour (ARGB) and opacity.</summary>
        public int Argb = unchecked((int)0xFF2862AA); public double Opacity = 0.7;

        public sealed class Placement
        {
            /// <summary>Model units per metre (1 = the OBJ is in metres, 1000 = in mm); ignored with FitLength &gt; 0.</summary>
            public double UnitsPerMetre = 1; public bool YUp = true; public bool FlipForward; public double FitLength = 0, OffsetX, OffsetY, OffsetZ, YawDeg;
        }

        /// <summary>Reads an OBJ (v and f lines; polygons are fanned into triangles; other lines ignored) and places it on the car:
        /// scaled (or fitted to a length), turned Y-up to Z-up when asked, centred on the car's length and track, its lowest point at
        /// the ground clearance; offsets in mm. At most maxTris triangles are kept (evenly sampled).</summary>
        public static BodyMesh Load(string path, Placement pl, double carCentreX, double clearanceMm, int maxTris = 30000)
        {
            var v = new List<Vec3>(); var faces = new List<int[]>(); var C = CultureInfo.InvariantCulture;
            foreach (var raw in System.IO.File.ReadLines(path))
            {
                var line = raw.Trim(); if (line.Length < 2) continue;
                if (line[0] == 'v' && line[1] == ' ')
                {
                    var t = line.Substring(2).Split(new[] { ' ', '\t' }, StringSplitOptions.RemoveEmptyEntries);
                    if (t.Length >= 3) v.Add(new Vec3(double.Parse(t[0], C), double.Parse(t[1], C), double.Parse(t[2], C)));
                }
                else if (line[0] == 'f' && line[1] == ' ')
                {
                    var t = line.Substring(2).Split(new[] { ' ', '\t' }, StringSplitOptions.RemoveEmptyEntries);
                    var idx = t.Select(q => { int k = int.Parse(q.Split('/')[0], C); return k < 0 ? v.Count + k : k - 1; }).ToArray();
                    if (idx.Length >= 3) faces.Add(idx);
                }
            }
            if (v.Count < 3 || faces.Count == 0) throw new InvalidDataException("the file has no vertices or faces (v / f lines)");
            // to the car's axes: x forward in the model -> the design frame's x points rearward
            Func<Vec3, Vec3> axes = p => pl.YUp ? new Vec3(p.X, -p.Z, p.Y) : p;
            var w = v.Select(axes).ToList();
            double yaw = pl.YawDeg * Math.PI / 180; if (yaw != 0) w = w.Select(p => new Vec3(p.X * Math.Cos(yaw) - p.Y * Math.Sin(yaw), p.X * Math.Sin(yaw) + p.Y * Math.Cos(yaw), p.Z)).ToList();
            double minX = w.Min(p => p.X), maxX = w.Max(p => p.X), minY = w.Min(p => p.Y), maxY = w.Max(p => p.Y), minZ = w.Min(p => p.Z);
            double s = pl.FitLength > 0 && maxX > minX ? pl.FitLength / (maxX - minX) : 1000 / Math.Max(1e-9, pl.UnitsPerMetre);
            double cxm = 0.5 * (minX + maxX), cym = 0.5 * (minY + maxY); double fwd = pl.FlipForward ? 1 : -1;   // model +x forward -> design -x
            Func<Vec3, Vec3> place = p => new Vec3(carCentreX + fwd * (p.X - cxm) * s + pl.OffsetX, (p.Y - cym) * s * (pl.FlipForward ? -1 : 1) + pl.OffsetY, (p.Z - minZ) * s + clearanceMm + pl.OffsetZ);
            var m = new BodyMesh { File = path, Name = Path.GetFileNameWithoutExtension(path) }; var pts = w.Select(place).ToArray();
            int nTri = faces.Sum(f => f.Length - 2); double keep = Math.Min(1, (double)maxTris / Math.Max(1, nTri)), acc = 0;
            foreach (var f in faces)
                for (int k = 1; k + 1 < f.Length; k++)
                {
                    acc += keep; if (acc < 1) continue; acc -= 1;
                    if (f[0] < 0 || f[k] < 0 || f[k + 1] < 0 || f[0] >= pts.Length || f[k] >= pts.Length || f[k + 1] >= pts.Length) continue;
                    m.Tris.Add((pts[f[0]], pts[f[k]], pts[f[k + 1]]));
                }
            return m;
        }
    }

}
