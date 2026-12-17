// EastDynamics - reader for the suspension optimiser's "... Kinematics.xlsx" geometry sheets
// (port of src/io/geometry_sheet.py + AxleGeometry.from_xlsx). The canonical point table is located by CELL POSITION
// (leftmost 'Point Name' / 'Left' / 'Right' headers on the first header row), never by the first text match, because
// the sheet also carries a SolidWorks conversion block with cyclically permuted axes. Rocker points must carry real
// right-side data (anti-symmetric roll decoupling); other blank / zero right sides are mirrored.
using System;
using System.Collections.Generic;
using System.Linq;
using EastLap.Core;
using EastLap.Kinematics;
using EastLap.Model;

namespace EastLap.IO
{
    public static class GeometrySheet
    {
        public static readonly string[] PointNames = { "CHAS_LowFor", "CHAS_LowAft", "CHAS_UppFor", "CHAS_UppAft", "UPRI_LowPnt", "UPRI_UppPnt", "CHAS_TiePnt", "UPRI_TiePnt", "WIS_RodPnt", "ROCK_RodPnt", "ROCK_PivFor", "ROCK_PivAft", "ROCK_HevPnt", "ROCK_RolPnt" };
        public static readonly Dictionary<string, string> RoleOf = new Dictionary<string, string>
        {
            {"CHAS_LowFor","lwb_f"},{"CHAS_LowAft","lwb_r"},{"CHAS_UppFor","uwb_f"},{"CHAS_UppAft","uwb_r"},{"UPRI_LowPnt","lwb_o"},{"UPRI_UppPnt","uwb_o"},
            {"CHAS_TiePnt","toe_i"},{"UPRI_TiePnt","toe_o"},{"WIS_RodPnt","rod_w"},{"ROCK_RodPnt","rod_r"},{"ROCK_PivFor","rk_f"},{"ROCK_PivAft","rk_r"},{"ROCK_HevPnt","heave"},{"ROCK_RolPnt","roll"}
        };

        public sealed class Result
        {
            public Dictionary<string, (Vec3 L, Vec3 R, bool mirrored)> Points = new Dictionary<string, (Vec3, Vec3, bool)>();
            public Dictionary<string, object> Config = new Dictionary<string, object>(); public List<string> Notes = new List<string>();
            public double Num(string k, double fb = double.NaN) => Config.TryGetValue(k, out var v) && v is double d ? d : fb;
        }

        public static Result Read(string path, string sheetName = null)
        {
            var sheets = Xlsx.Read(path); var ws = sheetName == null ? sheets[0] : sheets.First(s => s.Name == sheetName);
            var res = new Result();
            var name = new List<(int r, int c)>(); var left = new List<(int, int)>(); var right = new List<(int, int)>();
            foreach (var kv in ws.Cells) { var s = kv.Value as string; if (s == "Point Name") name.Add(kv.Key); else if (s == "Left") left.Add(kv.Key); else if (s == "Right") right.Add(kv.Key); }
            if (name.Count == 0) throw new FormatException("No 'Point Name' header found anywhere in the sheet.");
            int hr = name.Min(k => k.r); int nc = name.Where(k => k.r == hr).Min(k => k.c);
            var lc = left.Where(k => k.Item1 == hr).Select(k => k.Item2).ToList(); var rc = right.Where(k => k.Item1 == hr).Select(k => k.Item2).ToList();
            if (lc.Count == 0 || rc.Count == 0) throw new FormatException($"'Point Name' at row {hr + 1} but no 'Left'/'Right' header on the same row.");
            int lcol = lc.Min(), rcol = rc.Min();
            foreach (var (col, lab) in new[] { (lcol, "Left"), (rcol, "Right") })
                for (int i = 0; i < 3; i++) if (ws.Str(hr + 1, col + i).Trim().ToUpperInvariant() != "XYZ"[i].ToString()) throw new FormatException($"Expected X/Y/Z sub-headers under '{lab}' (row {hr + 2}).");
            int r = hr + 2; var rows = new List<(int row, string n, double[] L, double[] R, bool rblank)>();
            while (true)
            {
                var n = ws.Str(r, nc).Trim(); if (n == "") break;
                var L = Enumerable.Range(0, 3).Select(i => ws.Num(r, lcol + i)).ToArray(); var Rr = Enumerable.Range(0, 3).Select(i => ws.Num(r, rcol + i)).ToArray();
                rows.Add((r, n, L, Rr, Rr.Any(double.IsNaN))); r++;
            }
            int lastRow = r - 1;
            if (rows.Count == 0) throw new FormatException("Point table located but zero data rows were parsed.");
            var missing = PointNames.Where(p => !rows.Any(q => q.n == p)).ToList(); if (missing.Count > 0) throw new FormatException("Point table is missing expected points: " + string.Join(", ", missing));
            var lf = rows.First(q => q.n == "CHAS_LowFor").L; var la = rows.First(q => q.n == "CHAS_LowAft").L;
            var sep = new[] { Math.Abs(lf[0] - la[0]), Math.Abs(lf[1] - la[1]), Math.Abs(lf[2] - la[2]) };
            if (sep[0] < sep[1] || sep[0] < sep[2]) throw new FormatException("CHAS_LowFor - CHAS_LowAft is not separated mainly along X: the reader found the permuted SolidWorks conversion block, not the canonical table.");
            foreach (var q in rows)
            {
                if (q.L.Any(double.IsNaN)) throw new FormatException($"{q.n} (row {q.row + 1}) has a blank left coordinate.");
                var L = new Vec3(q.L[0], q.L[1], q.L[2]); bool rocker = q.n.StartsWith("ROCK_");
                bool zero = !q.rblank && q.R.All(v => v == 0); bool same = !q.rblank && Math.Abs(q.R[0] - q.L[0]) < 1e-9 && Math.Abs(q.R[1] - q.L[1]) < 1e-9 && Math.Abs(q.R[2] - q.L[2]) < 1e-9;
                if (rocker)
                {
                    if (q.rblank || zero) throw new FormatException($"{q.n} is a rocker point and must have real right-side data (the rockers are not a mirror pair).");
                    if (same) throw new FormatException($"{q.n} right side is identical to the left - looks like an accidental copy.");
                    res.Points[q.n] = (L, new Vec3(q.R[0], q.R[1], q.R[2]), false);
                }
                else if (q.rblank || zero) { res.Points[q.n] = (L, L.MirrorY(), true); res.Notes.Add($"{q.n}: right side blank/zero - mirrored from left."); }
                else res.Points[q.n] = (L, new Vec3(q.R[0], q.R[1], q.R[2]), Math.Abs(q.R[1] + q.L[1]) < 1e-6 && Math.Abs(q.R[0] - q.L[0]) < 1e-6 && Math.Abs(q.R[2] - q.L[2]) < 1e-6);
            }
            string[] strKeys = { "Rod Type", "Rod Mounts to" };
            for (int rr = lastRow + 1; rr < ws.Rows; rr++)
            {
                var k = ws.Str(rr, nc).Trim(); if (k == "" || k == "Point Name") continue;
                if (k == "Heave Length Compressed" || k == "Roll Length Compressed") throw new FormatException($"Config row '{k}' belongs to the old element-config schema.");
                // value: first non-empty cell to the right of the key
                object val = null; for (int c = nc + 1; c < nc + 6; c++) { var v = ws.Get(rr, c); if (v != null && !(v is string s && s.Trim() == "")) { val = v; break; } }
                if (val is string sv && !strKeys.Contains(k)) { if (sv.Trim().ToUpperInvariant() == "N/A") val = null; else { double d = Fmt.Parse(sv); val = double.IsNaN(d) ? (object)sv : d; } }
                if (!res.Config.ContainsKey(k)) res.Config[k] = val;
            }
            foreach (var k in new[] { "Half Track", "Static Camber", "Static Toe" }) if (!(res.Config.TryGetValue(k, out var v) && v is double)) throw new FormatException($"Config value '{k}' missing or not numeric.");
            return res;
        }

        /// <summary>Writes a sheet into a vehicle axle. With keepWheelX the imported axle is shifted in X so its wheel centre
        /// stays where the vehicle's axle currently is (the sheets are axle-local).</summary>
        public static List<string> ApplyToAxle(Vehicle v, string axle, Result g, bool keepWheelX = true)
        {
            var notes = new List<string>(g.Notes); var ax = v.Axle(axle);
            double half = g.Num("Half Track"), cam = g.Num("Static Camber"), toe = g.Num("Static Toe"), dia = g.Num("Tire Diameter", 406.4), lo = g.Num("Longitudinal Offset", 0);
            if (double.IsNaN(lo)) lo = 0;
            double dx = 0;
            if (keepWheelX && ax.Has("wheelc")) dx = ax.P("wheelc", true).X - lo;
            var shift = new Vec3(dx, 0, 0);
            foreach (var kv in g.Points)
            {
                var role = RoleOf[kv.Key]; var pp = new PointPair { L = kv.Value.L + shift, Mirror = kv.Value.mirrored };
                pp.R = kv.Value.mirrored ? pp.L.MirrorY() : kv.Value.R + shift; ax.Points[role] = pp;
            }
            var wc = new Vec3(lo, half, dia / 2) + shift; var sp = CornerDef.SpindleFromCamberToe(cam, toe, 1);
            ax.Points["wheelc"] = new PointPair(wc); ax.Points["contact"] = new PointPair(new Vec3(wc.X, wc.Y, 0));
            ax.Points["brg_o"] = new PointPair(wc + sp * 20); ax.Points["brg_i"] = new PointPair(wc - sp * 20);
            string rt = g.Config.TryGetValue("Rod Type", out var a) ? a?.ToString() ?? "" : "", rm = g.Config.TryGetValue("Rod Mounts to", out var b) ? b?.ToString() ?? "" : "";
            if (rt.ToLowerInvariant().Contains("pull")) ax.Layout.Rod = RodType.Pullrod; else if (rt.ToLowerInvariant().Contains("push")) ax.Layout.Rod = RodType.Pushrod;
            var rml = rm.ToLowerInvariant(); if (rml.Contains("upright")) ax.Layout.RodOn = RodMount.Upright; else if (rml.Contains("low")) ax.Layout.RodOn = RodMount.LowerWishbone; else if (rml.Contains("upp")) ax.Layout.RodOn = RodMount.UpperWishbone;
            ax.Layout.Springs = SpringLayout.HeaveRoll; ax.Layout.Toe = axle == "front" ? ToeLink.Steering : ToeLink.TieRod;
            var steer = g.Num("Steering Ratio"); if (axle == "front" && Stats.Finite(steer)) v.Steering.RackMmPerRev = steer;
            notes.Add($"{axle}: imported {g.Points.Count} points; contact patch placed under the wheel centre (static camber {cam:F2} deg, toe {toe:F2} deg via the bearing axis); X shift {dx:F1} mm.");
            return notes;
        }
    }
}
