// EastDynamics - reader for AeroSim "Result Summary" PDFs (the team's CFD post-processing report).
// Layout-based: every label row (VELOCITY, FR-RH, RR-RH, YAW, ROLL, STEER, RADIUS, DRAG, DOWNFORCE, CL, CD, CZA, CXA, FR DF,
// RR DF, L/D, BAL) has its value directly below it; the part tables have a "Part" header row with the part names in
// columns and "Drag (N)" / "Downforce (N)" rows. Sign conventions are taken from the report itself: totals are checked
// against the part sums so drag and downforce come out positive.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text.RegularExpressions;
using EastLap.Model;

namespace EastLap.IO
{
    public static class AeroSimPdf
    {
        static string Key(string s) => new string((s ?? "").ToUpperInvariant().Where(char.IsLetterOrDigit).ToArray());
        static readonly HashSet<string> Labels = new HashSet<string> { "VELOCITY", "SPEED", "FRRH", "RRRH", "FRONTRH", "REARRH", "YAW", "ROLL", "STEER", "RADIUS", "DRAG", "DOWNFORCE", "LIFT", "CL", "CD", "CZA", "CXA", "FRDF", "RRDF", "FRONTDF", "REARDF", "LD", "BAL", "BALANCE" };

        /// <summary>Reads every case (one per page that carries a case setup) from an AeroSim PDF.</summary>
        public static List<AeroCase> Read(string path, double rho, List<string> notes)
        {
            var doc = PdfText.Extract(path); var res = new List<AeroCase>();
            for (int p = 0; p < doc.Pages; p++)
            {
                var c = ReadPage(doc.Page(p).ToList(), rho, notes);
                if (c == null) continue;
                c.Source = Path.GetFileName(path) + (doc.Pages > 1 ? $" p{p + 1}" : "");
                if (string.IsNullOrWhiteSpace(c.Designer) && doc.Info.TryGetValue("Author", out var au)) c.Designer = au;
                res.Add(c);
            }
            if (res.Count == 0) notes?.Add($"{Path.GetFileName(path)}: no AeroSim case values found (is it an AeroSim Result Summary with selectable text?).");
            return res;
        }

        public static AeroCase ReadPage(List<PdfTextItem> items, double rho, List<string> notes)
        {
            if (items.Count == 0) return null;
            var rows = PdfText.Rows(items);
            var vals = new Dictionary<string, double>();
            // label -> value directly below (nearest column centre in the next row that holds numbers)
            for (int r = 0; r < rows.Count; r++)
            {
                var labels = rows[r].Where(i => Labels.Contains(Key(i.Text))).ToList(); if (labels.Count == 0) continue;
                List<PdfTextItem> below = null;
                for (int q = r + 1; q < rows.Count && q <= r + 3; q++)
                {
                    if (rows[q][0].Y - rows[r][0].Y > 4 * Math.Max(6, rows[r][0].Size)) break;
                    var nums = rows[q].Where(i => PdfText.TryNumber(i.Text, out _)).ToList(); if (nums.Count > 0) { below = nums; break; }
                }
                if (below == null) continue;
                foreach (var l in labels)
                {
                    var best = below.OrderBy(i => Math.Abs(i.Cx - l.Cx)).First();
                    if (Math.Abs(best.Cx - l.Cx) > Math.Max(40, 2.5 * l.Width)) continue;
                    // the value must be closer to this label than to any other label on the row
                    var nearestLabel = labels.OrderBy(o => Math.Abs(o.Cx - best.Cx)).First(); if (nearestLabel != l) continue;
                    PdfText.TryNumber(best.Text, out var v); vals[Key(l.Text)] = v;
                }
            }
            if (!vals.ContainsKey("DRAG") && !vals.ContainsKey("CD") && !vals.ContainsKey("DOWNFORCE")) return null;
            double G(params string[] ks) { foreach (var k in ks) if (vals.TryGetValue(k, out var v)) return v; return double.NaN; }
            var c = new AeroCase();
            // header texts
            foreach (var rw in rows)
                for (int j = 0; j < rw.Count; j++)
                {
                    var t = rw[j].Text.Trim(); string After() { int ci = t.IndexOf(':'); var a = ci >= 0 ? t.Substring(ci + 1).Trim() : ""; if (a == "" && j + 1 < rw.Count) a = rw[j + 1].Text.Trim(); return Clean(a); }
                    if (t.StartsWith("Description of changes", StringComparison.OrdinalIgnoreCase)) c.Description = After();
                    else if (t.StartsWith("Part Changed", StringComparison.OrdinalIgnoreCase)) c.PartChanged = After();
                    else if (t.StartsWith("Generated", StringComparison.OrdinalIgnoreCase)) c.Date = t.Substring(9).Trim();
                    else if (Regex.IsMatch(t, @"^Case\s+\w+\s*[—–-]") && string.IsNullOrEmpty(c.Name) && rw[j].Size >= 12) c.Name = Clean(t);
                    else if (Regex.IsMatch(t, @"^V\d+(p\d+)?_", RegexOptions.IgnoreCase) && string.IsNullOrEmpty(c.CaseId)) c.CaseId = t.Split(' ')[0];
                }
            // "DESIGNED BY" value sits under the label
            for (int r = 0; r + 1 < rows.Count; r++)
            {
                var l = rows[r].FirstOrDefault(i => Key(i.Text) == "DESIGNEDBY"); if (l == null) continue;
                var v = rows[r + 1].OrderBy(i => Math.Abs(i.X - l.X)).FirstOrDefault(); if (v != null && Math.Abs(v.X - l.X) < 30) c.Designer = v.Text.Trim();
            }
            c.Speed = G("VELOCITY", "SPEED");
            if (double.IsNaN(c.Speed) && !string.IsNullOrEmpty(c.CaseId)) { var m = Regex.Match(c.CaseId, @"^V(\d+)(?:p(\d+))?", RegexOptions.IgnoreCase); if (m.Success) c.Speed = double.Parse(m.Groups[1].Value + (m.Groups[2].Success ? "." + m.Groups[2].Value : ""), CultureInfo.InvariantCulture); }
            c.FrontRH = G("FRRH", "FRONTRH"); c.RearRH = G("RRRH", "REARRH"); c.Yaw = G("YAW"); c.Roll = G("ROLL"); c.Steer = G("STEER"); c.Radius = G("RADIUS");
            if (double.IsNaN(c.Yaw)) c.Yaw = 0; if (double.IsNaN(c.Roll)) c.Roll = 0; if (double.IsNaN(c.Steer)) c.Steer = 0; if (double.IsNaN(c.Radius)) c.Radius = 0;
            c.ReportedCl = G("CL"); c.ReportedCd = G("CD"); c.ReportedCza = G("CZA"); c.ReportedCxa = G("CXA"); c.ReportedLd = G("LD"); c.ReportedBal = G("BAL", "BALANCE");
            double drag = G("DRAG"), fz = G("DOWNFORCE", "LIFT"), fzF = G("FRDF", "FRONTDF"), fzR = G("RRDF", "REARDF");
            // parts
            c.Parts = Parts(rows);
            double partDrag = c.Parts.Sum(pp => pp.DragN), partDown = c.Parts.Sum(pp => pp.DownforceN);
            // totals: AeroSim prints DOWNFORCE as the vertical force with the same sign as CL (negative = down)
            if (double.IsNaN(fz) && !double.IsNaN(c.ReportedCl) && Stats2.Finite(c.Speed)) fz = c.ReportedCl * 0.5 * rho * c.Speed * c.Speed;
            if (double.IsNaN(drag) && !double.IsNaN(c.ReportedCd) && Stats2.Finite(c.Speed)) drag = c.ReportedCd * 0.5 * rho * c.Speed * c.Speed;
            bool flip;
            if (double.IsNaN(fz)) flip = false;
            else if (Stats2.Finite(c.ReportedCl) && Math.Abs(c.ReportedCl) > 1e-9) flip = Math.Sign(c.ReportedCl) == Math.Sign(fz);
            else if (c.Parts.Count > 0) flip = Math.Abs(partDown + fz) < Math.Abs(partDown - fz);
            else flip = fz < 0;
            c.DownforceN = double.IsNaN(fz) ? partDown : flip ? -fz : fz;
            c.DragN = double.IsNaN(drag) ? Math.Abs(partDrag) : Math.Abs(drag);
            double sgnAxle = flip ? -1 : 1;
            c.FrontDownforceN = Stats2.Finite(fzF) ? sgnAxle * fzF : double.NaN; c.RearDownforceN = Stats2.Finite(fzR) ? sgnAxle * fzR : double.NaN;
            if (!Stats2.Finite(c.FrontDownforceN) && Stats2.Finite(c.ReportedBal)) { c.FrontDownforceN = c.DownforceN * c.ReportedBal / 100; c.RearDownforceN = c.DownforceN - c.FrontDownforceN; }
            if (!Stats2.Finite(c.FrontDownforceN)) { c.FrontDownforceN = 0.45 * c.DownforceN; c.RearDownforceN = 0.55 * c.DownforceN; notes?.Add($"{c.Label}: no front/rear split in the report; 45 % front assumed."); }
            // part sign conventions -> drag and downforce positive, consistent with the totals
            if (c.Parts.Count > 0)
            {
                if (Math.Abs(partDrag + c.DragN) < Math.Abs(partDrag - c.DragN)) foreach (var pp in c.Parts) pp.DragN = -pp.DragN;
                if (Math.Abs(partDown + c.DownforceN) < Math.Abs(partDown - c.DownforceN)) foreach (var pp in c.Parts) pp.DownforceN = -pp.DownforceN;
                double sd = c.Parts.Sum(pp => pp.DragN), sl = c.Parts.Sum(pp => pp.DownforceN);
                if (Math.Abs(sd - c.DragN) > 0.02 * Math.Max(1, c.DragN) || Math.Abs(sl - c.DownforceN) > 0.02 * Math.Max(1, Math.Abs(c.DownforceN)))
                    notes?.Add($"{c.Label}: the part table sums ({sd:F1} N drag, {sl:F1} N downforce) differ from the totals ({c.DragN:F1} / {c.DownforceN:F1} N).");
            }
            if (!Stats2.Finite(c.Speed) || c.Speed <= 0) { c.Speed = 15; notes?.Add($"{c.Label}: no velocity found, 15 m/s assumed."); }
            if (!Stats2.Finite(c.FrontRH) || !Stats2.Finite(c.RearRH)) notes?.Add($"{c.Label}: ride heights not found - enter them in the case table so the map can use this case.");
            if (!Stats2.Finite(c.FrontRH)) c.FrontRH = 0; if (!Stats2.Finite(c.RearRH)) c.RearRH = 0;
            if (string.IsNullOrEmpty(c.Name)) c.Name = string.IsNullOrEmpty(c.CaseId) ? "AeroSim case" : c.CaseId;
            c.Derive(rho);
            // cross-check with the printed coefficients (CL = Fz / q with unit area)
            if (Stats2.Finite(c.ReportedCl) && Math.Abs(Math.Abs(c.ReportedCl) - Math.Abs(c.ClA)) > 0.02 * Math.Max(0.05, Math.Abs(c.ClA)))
                notes?.Add($"{c.Label}: ClA from forces {c.ClA:F3} m² vs printed CL {c.ReportedCl:F3} - the report may use a different density (forces kept).");
            return c;
        }

        static string Clean(string s) => Regex.Replace((s ?? "").Trim(), @"\s+", " ");

        static List<AeroPart> Parts(List<List<PdfTextItem>> rows)
        {
            var parts = new List<AeroPart>();
            for (int r = 0; r < rows.Count; r++)
            {
                var head = rows[r].FirstOrDefault(i => Key(i.Text) == "PART"); if (head == null) continue;
                // find the drag and downforce rows below with the same row label column
                int rd = -1, rl = -1;
                for (int q = r + 1; q < rows.Count && q <= r + 6; q++)
                {
                    var first = rows[q].FirstOrDefault(i => Math.Abs(i.X - head.X) < 8); if (first == null) continue; var k = Key(first.Text);
                    if (k.StartsWith("DRAG") && rd < 0) rd = q; else if ((k.StartsWith("DOWNFORCE") || k.StartsWith("LIFT")) && rl < 0) rl = q;
                    if (k == "PART") break;
                }
                if (rd < 0) continue;
                var dragCells = rows[rd].Where(i => i.X > head.Right + 2 && PdfText.TryNumber(i.Text, out _)).ToList();
                var downCells = rl >= 0 ? rows[rl].Where(i => i.X > head.Right + 2 && PdfText.TryNumber(i.Text, out _)).ToList() : new List<PdfTextItem>();
                // names: header row plus wrapped lines between the header and the drag row
                var nameItems = new List<PdfTextItem>(); for (int q = r; q < rd; q++) nameItems.AddRange(rows[q].Where(i => i != head && i.X > head.Right + 2));
                foreach (var dc in dragCells)
                {
                    var p = new AeroPart(); PdfText.TryNumber(dc.Text, out p.DragN);
                    var nm = nameItems.Where(n => dragCells.OrderBy(d => Math.Abs(d.Cx - n.Cx)).First() == dc).OrderBy(n => n.Y).Select(n => n.Text.Trim());
                    p.Name = Clean(string.Join(" ", nm)); if (p.Name == "") p.Name = $"part {parts.Count + 1}";
                    var lc = downCells.OrderBy(d => Math.Abs(d.Cx - dc.Cx)).FirstOrDefault(); if (lc != null && Math.Abs(lc.Cx - dc.Cx) < 30) PdfText.TryNumber(lc.Text, out p.DownforceN);
                    parts.Add(p);
                }
                r = Math.Max(r, rl >= 0 ? rl : rd);
            }
            return parts;
        }

        static class Stats2 { public static bool Finite(double v) => !double.IsNaN(v) && !double.IsInfinity(v); }
    }
}
