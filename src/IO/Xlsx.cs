// EastDynamics - small dependency-free .xlsx reader and writer (Office Open XML SpreadsheetML).
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Text;
using System.Xml.Linq;
using EastLap.Core;

namespace EastLap.IO
{
    public sealed class Sheet
    {
        public string Name;
        /// <summary>Cells by (row, col), zero-based. Values are double or string.</summary>
        public Dictionary<(int r, int c), object> Cells = new Dictionary<(int, int), object>();
        public Sheet(string name) { Name = name; }
        /// <summary>Row drawn as a header (bold; navy fill with white text when NavyHeader), -1 for none.</summary>
        public int HeaderRow = 0; public bool NavyHeader;
        /// <summary>Frozen rows / columns (0 = none).</summary>
        public int FreezeRows, FreezeCols;
        /// <summary>Column widths in characters (zero-based column -> width); unset columns use the defaults.</summary>
        public Dictionary<int, double> ColWidths = new Dictionary<int, double>();
        /// <summary>Large numeric columns written directly (col, first row, values); NaN cells are left empty.</summary>
        public List<(int col, int row0, double[] values)> Blocks = new List<(int, int, double[])>();
        /// <summary>Native Excel charts placed on the sheet.</summary>
        public List<XlChart> Charts = new List<XlChart>();
        public int LastRow => Math.Max(Rows - 1, Blocks.Count == 0 ? -1 : Blocks.Max(b => b.row0 + b.values.Length - 1));
        public int Rows => Cells.Count == 0 ? 0 : Cells.Keys.Max(k => k.r) + 1;
        public int Cols => Cells.Count == 0 ? 0 : Cells.Keys.Max(k => k.c) + 1;
        public object Get(int r, int c) => Cells.TryGetValue((r, c), out var v) ? v : null;
        public string Str(int r, int c) { var v = Get(r, c); return v == null ? "" : v is double d ? d.ToString("G15", CultureInfo.InvariantCulture) : v.ToString(); }
        public double Num(int r, int c, double fallback = double.NaN)
        {
            var v = Get(r, c); if (v is double d) return d;
            return v == null ? fallback : EastLap.Core.Fmt.Parse(v.ToString(), fallback);
        }
        public void Set(int r, int c, object v) { if (v == null) Cells.Remove((r, c)); else Cells[(r, c)] = v; }
        public void SetRow(int r, params object[] values) { for (int c = 0; c < values.Length; c++) Set(r, c, values[c]); }
        public List<string[]> ToRows()
        {
            int R = Rows, C = Cols; var l = new List<string[]>();
            for (int r = 0; r < R; r++) { var a = new string[C]; for (int c = 0; c < C; c++) a[c] = Str(r, c); l.Add(a); }
            return l;
        }
    }

    public sealed class XlSeries { public string Name = ""; public int XCol = -1, YCol, Row0, Row1; public int? Rgb; public bool Dashed, Markers; } // Rgb: 0xRRGGBB line / bar colour (null = palette)
    /// <summary>Native Excel chart: scatter with straight lines (x-y), or clustered bars with categories (Bar = true, XCol = category column).</summary>
    public sealed class XlChart
    {
        public string Title = "", XTitle = "", YTitle = ""; public bool Bar, Horizontal = true;
        public List<XlSeries> Series = new List<XlSeries>();
        public int AnchorCol, AnchorRow = 1, WidthCols = 12, HeightRows = 24;
    }

    public static class Xlsx
    {
        static readonly XNamespace S = "http://schemas.openxmlformats.org/spreadsheetml/2006/main";
        static readonly XNamespace R = "http://schemas.openxmlformats.org/officeDocument/2006/relationships";
        static readonly XNamespace PR = "http://schemas.openxmlformats.org/package/2006/relationships";

        public static List<Sheet> Read(string path)
        {
            using (var fs = File.OpenRead(path)) return Read(fs);
        }

        public static List<Sheet> Read(Stream stream)
        {
            var result = new List<Sheet>();
            using (var zip = new ZipArchive(stream, ZipArchiveMode.Read))
            {
                Func<string, XDocument> load = name =>
                {
                    var e = zip.GetEntry(name) ?? zip.Entries.FirstOrDefault(x => string.Equals(x.FullName, name, StringComparison.OrdinalIgnoreCase));
                    if (e == null) return null; using (var s = e.Open()) return XDocument.Load(s);
                };
                var shared = new List<string>();
                var ss = load("xl/sharedStrings.xml");
                if (ss != null)
                    foreach (var si in ss.Root.Elements(S + "si"))
                        shared.Add(string.Concat(si.Descendants(S + "t").Select(t => t.Value)));
                var wb = load("xl/workbook.xml");
                var rels = load("xl/_rels/workbook.xml.rels");
                var relMap = rels?.Root.Elements(PR + "Relationship").ToDictionary(x => (string)x.Attribute("Id"), x => (string)x.Attribute("Target")) ?? new Dictionary<string, string>();
                foreach (var sh in wb.Root.Element(S + "sheets").Elements(S + "sheet"))
                {
                    var sheet = new Sheet((string)sh.Attribute("name"));
                    string rid = (string)sh.Attribute(R + "id"); string target;
                    if (rid == null || !relMap.TryGetValue(rid, out target)) continue;
                    target = target.TrimStart('/'); if (!target.StartsWith("xl/")) target = "xl/" + target;
                    var doc = load(target); if (doc == null) continue;
                    var data = doc.Root.Element(S + "sheetData"); if (data == null) { result.Add(sheet); continue; }
                    int rowIdx = 0;
                    foreach (var row in data.Elements(S + "row"))
                    {
                        var rAttr = (string)row.Attribute("r"); int rr = rAttr != null ? int.Parse(rAttr) - 1 : rowIdx; rowIdx = rr + 1;
                        int colIdx = 0;
                        foreach (var c in row.Elements(S + "c"))
                        {
                            var refA = (string)c.Attribute("r"); int cc = refA != null ? ColOf(refA) : colIdx; colIdx = cc + 1;
                            string t = (string)c.Attribute("t"); var v = c.Element(S + "v");
                            object val = null;
                            if (t == "s") { int k; if (v != null && int.TryParse(v.Value, out k) && k < shared.Count) val = shared[k]; }
                            else if (t == "inlineStr") val = string.Concat(c.Descendants(S + "t").Select(x => x.Value));
                            else if (t == "str" || t == "e") val = v?.Value;
                            else if (t == "b") val = v != null && v.Value == "1" ? 1.0 : 0.0;
                            else if (v != null) { double d; if (double.TryParse(v.Value, NumberStyles.Float, CultureInfo.InvariantCulture, out d)) val = d; else val = v.Value; }
                            if (val != null && !(val is string s0 && s0.Length == 0)) sheet.Cells[(rr, cc)] = val;
                        }
                    }
                    result.Add(sheet);
                }
            }
            return result;
        }

        static int ColOf(string cellRef)
        {
            int c = 0; foreach (char ch in cellRef) { if (ch >= 'A' && ch <= 'Z') c = c * 26 + (ch - 'A' + 1); else if (ch >= 'a' && ch <= 'z') c = c * 26 + (ch - 'a' + 1); else break; }
            return c - 1;
        }
        public static string ColName(int c) { var sb = new StringBuilder(); c++; while (c > 0) { int m = (c - 1) % 26; sb.Insert(0, (char)('A' + m)); c = (c - 1) / 26; } return sb.ToString(); }

        public static void Write(string path, IList<Sheet> sheets)
        {
            using (var fs = File.Create(path)) Write(fs, sheets);
        }

        public static void Write(Stream stream, IList<Sheet> sheets)
        {
            // unique, valid sheet names
            var names = new List<string>();
            for (int i = 0; i < sheets.Count; i++) { var n = SafeName(sheets[i].Name, i); var b = n; int k = 2; while (names.Any(x => string.Equals(x, n, StringComparison.OrdinalIgnoreCase))) { var suf = $" ({k++})"; n = (b.Length + suf.Length > 31 ? b.Substring(0, 31 - suf.Length) : b) + suf; } names.Add(n); }
            using (var zip = new ZipArchive(stream, ZipArchiveMode.Create, true))
            {
                Action<string, string> add = (name, content) =>
                {
                    var e = zip.CreateEntry(name, CompressionLevel.Optimal);
                    using (var w = new StreamWriter(e.Open(), new UTF8Encoding(false))) w.Write(content);
                };
                int chartNo = 0, drawingNo = 0; var chartParts = new List<string>(); var drawingParts = new List<string>();
                var ct = new StringBuilder();
                ct.Append("<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?><Types xmlns=\"http://schemas.openxmlformats.org/package/2006/content-types\">");
                ct.Append("<Default Extension=\"rels\" ContentType=\"application/vnd.openxmlformats-package.relationships+xml\"/><Default Extension=\"xml\" ContentType=\"application/xml\"/>");
                ct.Append("<Override PartName=\"/xl/workbook.xml\" ContentType=\"application/vnd.openxmlformats-officedocument.spreadsheetml.sheet.main+xml\"/>");
                ct.Append("<Override PartName=\"/xl/styles.xml\" ContentType=\"application/vnd.openxmlformats-officedocument.spreadsheetml.styles+xml\"/>");
                for (int i = 0; i < sheets.Count; i++) ct.Append($"<Override PartName=\"/xl/worksheets/sheet{i + 1}.xml\" ContentType=\"application/vnd.openxmlformats-officedocument.spreadsheetml.worksheet+xml\"/>");
                add("_rels/.rels", "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?><Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\"><Relationship Id=\"rId1\" Type=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships/officeDocument\" Target=\"xl/workbook.xml\"/></Relationships>");
                var wb = new StringBuilder("<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?><workbook xmlns=\"http://schemas.openxmlformats.org/spreadsheetml/2006/main\" xmlns:r=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships\"><sheets>");
                var rel = new StringBuilder("<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?><Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">");
                for (int i = 0; i < sheets.Count; i++)
                {
                    wb.Append($"<sheet name=\"{Esc(names[i])}\" sheetId=\"{i + 1}\" r:id=\"rId{i + 1}\"/>");
                    rel.Append($"<Relationship Id=\"rId{i + 1}\" Type=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships/worksheet\" Target=\"worksheets/sheet{i + 1}.xml\"/>");
                }
                rel.Append($"<Relationship Id=\"rId{sheets.Count + 1}\" Type=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships/styles\" Target=\"styles.xml\"/>");
                wb.Append("</sheets></workbook>"); rel.Append("</Relationships>");
                add("xl/workbook.xml", wb.ToString()); add("xl/_rels/workbook.xml.rels", rel.ToString());
                add("xl/styles.xml", "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?><styleSheet xmlns=\"http://schemas.openxmlformats.org/spreadsheetml/2006/main\">" +
                    "<fonts count=\"3\"><font><sz val=\"11\"/><name val=\"Calibri\"/></font><font><b/><sz val=\"11\"/><name val=\"Calibri\"/></font><font><b/><sz val=\"11\"/><color rgb=\"FFFFFFFF\"/><name val=\"Calibri\"/></font></fonts>" +
                    "<fills count=\"3\"><fill><patternFill patternType=\"none\"/></fill><fill><patternFill patternType=\"gray125\"/></fill><fill><patternFill patternType=\"solid\"><fgColor rgb=\"FF282932\"/><bgColor indexed=\"64\"/></patternFill></fill></fills>" +
                    "<borders count=\"1\"><border/></borders><cellStyleXfs count=\"1\"><xf numFmtId=\"0\" fontId=\"0\" fillId=\"0\" borderId=\"0\"/></cellStyleXfs>" +
                    "<cellXfs count=\"3\"><xf numFmtId=\"0\" fontId=\"0\" fillId=\"0\" borderId=\"0\" xfId=\"0\"/><xf numFmtId=\"0\" fontId=\"1\" fillId=\"0\" borderId=\"0\" xfId=\"0\" applyFont=\"1\"/><xf numFmtId=\"0\" fontId=\"2\" fillId=\"2\" borderId=\"0\" xfId=\"0\" applyFont=\"1\" applyFill=\"1\"/></cellXfs>" +
                    "<cellStyles count=\"1\"><cellStyle name=\"Normal\" xfId=\"0\" builtinId=\"0\"/></cellStyles></styleSheet>");
                for (int i = 0; i < sheets.Count; i++)
                {
                    var sh = sheets[i]; string drawRel = null;
                    if (sh.Charts.Count > 0)
                    {
                        drawingNo++; drawRel = "rId1"; drawingParts.Add($"/xl/drawings/drawing{drawingNo}.xml");
                        add($"xl/worksheets/_rels/sheet{i + 1}.xml.rels", $"<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?><Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\"><Relationship Id=\"rId1\" Type=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships/drawing\" Target=\"../drawings/drawing{drawingNo}.xml\"/></Relationships>");
                        var dr = new StringBuilder("<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?><xdr:wsDr xmlns:xdr=\"http://schemas.openxmlformats.org/drawingml/2006/spreadsheetDrawing\" xmlns:a=\"http://schemas.openxmlformats.org/drawingml/2006/main\">");
                        var drr = new StringBuilder("<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?><Relationships xmlns=\"http://schemas.openxmlformats.org/package/2006/relationships\">");
                        for (int k = 0; k < sh.Charts.Count; k++)
                        {
                            var ch = sh.Charts[k]; chartNo++; chartParts.Add($"/xl/charts/chart{chartNo}.xml");
                            dr.Append($"<xdr:twoCellAnchor editAs=\"oneCell\"><xdr:from><xdr:col>{ch.AnchorCol}</xdr:col><xdr:colOff>0</xdr:colOff><xdr:row>{ch.AnchorRow}</xdr:row><xdr:rowOff>0</xdr:rowOff></xdr:from><xdr:to><xdr:col>{ch.AnchorCol + ch.WidthCols}</xdr:col><xdr:colOff>0</xdr:colOff><xdr:row>{ch.AnchorRow + ch.HeightRows}</xdr:row><xdr:rowOff>0</xdr:rowOff></xdr:to>");
                            dr.Append($"<xdr:graphicFrame macro=\"\"><xdr:nvGraphicFramePr><xdr:cNvPr id=\"{k + 2}\" name=\"Chart {k + 1}\"/><xdr:cNvGraphicFramePr/></xdr:nvGraphicFramePr><xdr:xfrm><a:off x=\"0\" y=\"0\"/><a:ext cx=\"0\" cy=\"0\"/></xdr:xfrm><a:graphic><a:graphicData uri=\"http://schemas.openxmlformats.org/drawingml/2006/chart\"><c:chart xmlns:c=\"http://schemas.openxmlformats.org/drawingml/2006/chart\" xmlns:r=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships\" r:id=\"rId{k + 1}\"/></a:graphicData></a:graphic></xdr:graphicFrame><xdr:clientData/></xdr:twoCellAnchor>");
                            drr.Append($"<Relationship Id=\"rId{k + 1}\" Type=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships/chart\" Target=\"../charts/chart{chartNo}.xml\"/>");
                            add($"xl/charts/chart{chartNo}.xml", ChartXml(ch, names[i], sh));
                        }
                        dr.Append("</xdr:wsDr>"); drr.Append("</Relationships>");
                        add($"xl/drawings/drawing{drawingNo}.xml", dr.ToString()); add($"xl/drawings/_rels/drawing{drawingNo}.xml.rels", drr.ToString());
                    }
                    var entry = zip.CreateEntry($"xl/worksheets/sheet{i + 1}.xml", CompressionLevel.Optimal);
                    using (var w = new StreamWriter(entry.Open(), new UTF8Encoding(false), 1 << 16)) WriteSheet(w, sh, drawRel);
                }
                foreach (var d in drawingParts) ct.Append($"<Override PartName=\"{d}\" ContentType=\"application/vnd.openxmlformats-officedocument.drawing+xml\"/>");
                foreach (var c in chartParts) ct.Append($"<Override PartName=\"{c}\" ContentType=\"application/vnd.openxmlformats-officedocument.drawingml.chart+xml\"/>");
                ct.Append("</Types>");
                add("[Content_Types].xml", ct.ToString());
            }
        }

        static void WriteSheet(StreamWriter w, Sheet sh, string drawRel)
        {
            w.Write("<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?><worksheet xmlns=\"http://schemas.openxmlformats.org/spreadsheetml/2006/main\" xmlns:r=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships\">");
            { int lc = Math.Max(0, Math.Max(sh.Cols - 1, sh.Blocks.Count == 0 ? 0 : sh.Blocks.Max(b => b.col))); w.Write($"<dimension ref=\"A1:{ColName(lc)}{Math.Max(1, sh.LastRow + 1)}\"/>"); }
            if (sh.FreezeRows > 0 || sh.FreezeCols > 0)
            {
                string tl = ColName(sh.FreezeCols) + (sh.FreezeRows + 1), pane = sh.FreezeRows > 0 && sh.FreezeCols > 0 ? "bottomRight" : sh.FreezeRows > 0 ? "bottomLeft" : "topRight";
                w.Write($"<sheetViews><sheetView workbookViewId=\"0\"><pane{(sh.FreezeCols > 0 ? $" xSplit=\"{sh.FreezeCols}\"" : "")}{(sh.FreezeRows > 0 ? $" ySplit=\"{sh.FreezeRows}\"" : "")} topLeftCell=\"{tl}\" activePane=\"{pane}\" state=\"frozen\"/></sheetView></sheetViews>");
            }
            int lastCol = Math.Max(sh.Cols - 1, sh.Blocks.Count == 0 ? -1 : sh.Blocks.Max(b => b.col));
            if (lastCol >= 0)
            {
                w.Write("<cols>");
                for (int c = 0; c <= lastCol; c++) { double wd = sh.ColWidths.TryGetValue(c, out var x) ? x : c == 0 && sh.Blocks.Count == 0 ? 28 : 13; w.Write($"<col min=\"{c + 1}\" max=\"{c + 1}\" width=\"{wd.ToString("0.##", CultureInfo.InvariantCulture)}\" customWidth=\"1\"/>"); }
                w.Write("</cols>");
            }
            w.Write("<sheetData>");
            var byRow = sh.Cells.GroupBy(k => k.Key.r).ToDictionary(g => g.Key, g => g.OrderBy(k => k.Key.c).Select(k => (k.Key.c, k.Value)).ToList());
            int last = sh.LastRow; var cells = new List<(int c, object v, bool block)>();
            for (int r = 0; r <= last; r++)
            {
                cells.Clear();
                if (byRow.TryGetValue(r, out var l)) foreach (var (c, v) in l) cells.Add((c, v, false));
                foreach (var b in sh.Blocks) { int k = r - b.row0; if (k >= 0 && k < b.values.Length && Stats.Finite(b.values[k])) cells.Add((b.col, b.values[k], true)); }
                if (cells.Count == 0) continue;
                if (cells.Count > 1) cells.Sort((a, b2) => a.c.CompareTo(b2.c));
                w.Write("<row r=\""); w.Write(r + 1); w.Write("\">");
                string style = r == sh.HeaderRow ? (sh.NavyHeader ? " s=\"2\"" : " s=\"1\"") : "";
                int prev = -1;
                foreach (var (c, v, block) in cells)
                {
                    if (c == prev) continue; prev = c; string refA = ColName(c) + (r + 1);
                    if (v is double d)
                    {
                        if (Stats.Finite(d)) { w.Write("<c r=\""); w.Write(refA); w.Write('"'); w.Write(style); w.Write("><v>"); w.Write(d.ToString("R", CultureInfo.InvariantCulture)); w.Write("</v></c>"); }
                        else if (!block) w.Write($"<c r=\"{refA}\" t=\"inlineStr\"{style}><is><t>NaN</t></is></c>");
                    }
                    else w.Write($"<c r=\"{refA}\" t=\"inlineStr\"{style}><is><t xml:space=\"preserve\">{Esc(v.ToString())}</t></is></c>");
                }
                w.Write("</row>");
            }
            w.Write("</sheetData>");
            if (drawRel != null) w.Write($"<drawing r:id=\"{drawRel}\"/>");
            w.Write("</worksheet>");
        }

        static string Rich(string t, int size = 1200, bool bold = true) => $"<c:tx><c:rich><a:bodyPr/><a:lstStyle/><a:p><a:pPr><a:defRPr sz=\"{size}\" b=\"{(bold ? 1 : 0)}\"/></a:pPr><a:r><a:rPr lang=\"en-AU\" sz=\"{size}\" b=\"{(bold ? 1 : 0)}\"/><a:t>{Esc(t)}</a:t></a:r></a:p></c:rich></c:tx>";
        static string Hex(int rgb) => (rgb & 0xFFFFFF).ToString("X6");
        static readonly string[] Palette = { "1A5D4D", "D07A12", "2E78B5", "C83E4D", "8E5EC2", "3FA57E", "7A5C3E", "D36FB0", "5F6B7A", "282932" };
        static string ChartXml(XlChart ch, string sheet, Sheet data)
        {
            string q = "'" + sheet.Replace("'", "''") + "'!";
            string Rng(int col, int r0, int r1) => $"{q}${ColName(col)}${r0 + 1}:${ColName(col)}${r1 + 1}";
            var sb = new StringBuilder("<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"yes\"?><c:chartSpace xmlns:c=\"http://schemas.openxmlformats.org/drawingml/2006/chart\" xmlns:a=\"http://schemas.openxmlformats.org/drawingml/2006/main\" xmlns:r=\"http://schemas.openxmlformats.org/officeDocument/2006/relationships\"><c:roundedCorners val=\"0\"/><c:chart>");
            if (ch.Title != "") sb.Append($"<c:title>{Rich(ch.Title, 1300)}<c:overlay val=\"0\"/></c:title><c:autoTitleDeleted val=\"0\"/>"); else sb.Append("<c:autoTitleDeleted val=\"1\"/>");
            sb.Append("<c:plotArea><c:layout/>");
            string axTitle(string t) => t == "" ? "" : $"<c:title>{Rich(t, 1000, false)}<c:overlay val=\"0\"/></c:title>";
            if (ch.Bar)
            {
                sb.Append($"<c:barChart><c:barDir val=\"{(ch.Horizontal ? "bar" : "col")}\"/><c:grouping val=\"clustered\"/><c:varyColors val=\"0\"/>");
                for (int k = 0; k < ch.Series.Count; k++)
                {
                    var s = ch.Series[k]; string col = s.Rgb.HasValue ? Hex(s.Rgb.Value) : Palette[k % Palette.Length];
                    sb.Append($"<c:ser><c:idx val=\"{k}\"/><c:order val=\"{k}\"/><c:tx><c:v>{Esc(s.Name)}</c:v></c:tx><c:spPr><a:solidFill><a:srgbClr val=\"{col}\"/></a:solidFill></c:spPr><c:invertIfNegative val=\"0\"/>");
                    if (s.XCol >= 0)
                    {
                        sb.Append($"<c:cat><c:strRef><c:f>{Rng(s.XCol, s.Row0, s.Row1)}</c:f><c:strCache><c:ptCount val=\"{s.Row1 - s.Row0 + 1}\"/>");
                        for (int r = s.Row0; r <= s.Row1; r++) sb.Append($"<c:pt idx=\"{r - s.Row0}\"><c:v>{Esc(data.Str(r, s.XCol))}</c:v></c:pt>");
                        sb.Append("</c:strCache></c:strRef></c:cat>");
                    }
                    sb.Append($"<c:val><c:numRef><c:f>{Rng(s.YCol, s.Row0, s.Row1)}</c:f></c:numRef></c:val></c:ser>");
                }
                sb.Append("<c:gapWidth val=\"60\"/><c:axId val=\"5001\"/><c:axId val=\"5002\"/></c:barChart>");
                sb.Append($"<c:catAx><c:axId val=\"5001\"/><c:scaling><c:orientation val=\"{(ch.Horizontal ? "maxMin" : "minMax")}\"/></c:scaling><c:delete val=\"0\"/><c:axPos val=\"{(ch.Horizontal ? "l" : "b")}\"/>{axTitle(ch.XTitle)}<c:numFmt formatCode=\"General\" sourceLinked=\"0\"/><c:majorTickMark val=\"none\"/><c:minorTickMark val=\"none\"/><c:tickLblPos val=\"low\"/><c:spPr><a:ln><a:solidFill><a:srgbClr val=\"808080\"/></a:solidFill></a:ln></c:spPr><c:txPr><a:bodyPr/><a:lstStyle/><a:p><a:pPr><a:defRPr sz=\"900\"/></a:pPr><a:endParaRPr lang=\"en-AU\"/></a:p></c:txPr><c:crossAx val=\"5002\"/><c:crosses val=\"autoZero\"/><c:auto val=\"1\"/><c:lblAlgn val=\"ctr\"/><c:lblOffset val=\"100\"/><c:noMultiLvlLbl val=\"0\"/></c:catAx>");
                sb.Append($"<c:valAx><c:axId val=\"5002\"/><c:scaling><c:orientation val=\"minMax\"/></c:scaling><c:delete val=\"0\"/><c:axPos val=\"{(ch.Horizontal ? "b" : "l")}\"/><c:majorGridlines><c:spPr><a:ln w=\"6350\"><a:solidFill><a:srgbClr val=\"D9D9D9\"/></a:solidFill></a:ln></c:spPr></c:majorGridlines>{axTitle(ch.YTitle)}<c:numFmt formatCode=\"General\" sourceLinked=\"0\"/><c:majorTickMark val=\"out\"/><c:minorTickMark val=\"none\"/><c:tickLblPos val=\"nextTo\"/><c:crossAx val=\"5001\"/><c:crosses val=\"autoZero\"/><c:crossBetween val=\"between\"/></c:valAx>");
            }
            else
            {
                sb.Append("<c:scatterChart><c:scatterStyle val=\"lineMarker\"/><c:varyColors val=\"0\"/>");
                for (int k = 0; k < ch.Series.Count; k++)
                {
                    var s = ch.Series[k]; string col = s.Rgb.HasValue ? Hex(s.Rgb.Value) : Palette[k % Palette.Length];
                    sb.Append($"<c:ser><c:idx val=\"{k}\"/><c:order val=\"{k}\"/><c:tx><c:v>{Esc(s.Name)}</c:v></c:tx>");
                    if (s.Markers) sb.Append($"<c:spPr><a:ln w=\"19050\"><a:noFill/></a:ln></c:spPr><c:marker><c:symbol val=\"circle\"/><c:size val=\"4\"/><c:spPr><a:solidFill><a:srgbClr val=\"{col}\"/></a:solidFill><a:ln><a:noFill/></a:ln></c:spPr></c:marker>");
                    else sb.Append($"<c:spPr><a:ln w=\"19050\" cap=\"rnd\"><a:solidFill><a:srgbClr val=\"{col}\"/></a:solidFill>{(s.Dashed ? "<a:prstDash val=\"dash\"/>" : "")}<a:round/></a:ln></c:spPr><c:marker><c:symbol val=\"none\"/></c:marker>");
                    sb.Append($"<c:xVal><c:numRef><c:f>{Rng(s.XCol, s.Row0, s.Row1)}</c:f></c:numRef></c:xVal><c:yVal><c:numRef><c:f>{Rng(s.YCol, s.Row0, s.Row1)}</c:f></c:numRef></c:yVal><c:smooth val=\"0\"/></c:ser>");
                }
                sb.Append("<c:axId val=\"5001\"/><c:axId val=\"5002\"/></c:scatterChart>");
                sb.Append($"<c:valAx><c:axId val=\"5001\"/><c:scaling><c:orientation val=\"minMax\"/></c:scaling><c:delete val=\"0\"/><c:axPos val=\"b\"/>{axTitle(ch.XTitle)}<c:numFmt formatCode=\"General\" sourceLinked=\"0\"/><c:majorTickMark val=\"out\"/><c:minorTickMark val=\"none\"/><c:tickLblPos val=\"low\"/><c:crossAx val=\"5002\"/><c:crosses val=\"autoZero\"/><c:crossBetween val=\"midCat\"/></c:valAx>");
                sb.Append($"<c:valAx><c:axId val=\"5002\"/><c:scaling><c:orientation val=\"minMax\"/></c:scaling><c:delete val=\"0\"/><c:axPos val=\"l\"/><c:majorGridlines><c:spPr><a:ln w=\"6350\"><a:solidFill><a:srgbClr val=\"D9D9D9\"/></a:solidFill></a:ln></c:spPr></c:majorGridlines>{axTitle(ch.YTitle)}<c:numFmt formatCode=\"General\" sourceLinked=\"0\"/><c:majorTickMark val=\"out\"/><c:minorTickMark val=\"none\"/><c:tickLblPos val=\"low\"/><c:crossAx val=\"5001\"/><c:crosses val=\"autoZero\"/><c:crossBetween val=\"midCat\"/></c:valAx>");
            }
            sb.Append("</c:plotArea>");
            if (ch.Series.Count > 1 || ch.Bar) sb.Append("<c:legend><c:legendPos val=\"b\"/><c:overlay val=\"0\"/></c:legend>");
            sb.Append("<c:plotVisOnly val=\"1\"/><c:dispBlanksAs val=\"gap\"/></c:chart><c:spPr><a:solidFill><a:srgbClr val=\"FFFFFF\"/></a:solidFill><a:ln><a:noFill/></a:ln></c:spPr></c:chartSpace>");
            return sb.ToString();
        }
        static string SafeName(string n, int i) { if (string.IsNullOrWhiteSpace(n)) n = "Sheet" + (i + 1); n = n.Replace("[", "(").Replace("]", ")"); foreach (var ch in ":*?/\\") n = n.Replace(ch, '-'); return n.Length > 31 ? n.Substring(0, 31) : n; }
        static string Esc(string s) => new string((s ?? "").Where(ch => ch == '\t' || ch == '\n' || ch == '\r' || ch >= ' ').ToArray()).Replace("&", "&amp;").Replace("<", "&lt;").Replace(">", "&gt;").Replace("\"", "&quot;");
    }
}
