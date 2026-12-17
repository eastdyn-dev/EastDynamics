// EastDynamics - dependency-free PDF text extraction with positions.
// Handles classic and compressed object streams, FlateDecode, Type0 (Identity-H) and simple fonts with ToUnicode CMaps,
// glyph widths for text advance, the text-positioning operators and form XObjects. Output is a list of positioned text
// runs per page (top-left origin, points) that report parsers match by layout (labels above values, table columns).
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.IO.Compression;
using System.Linq;
using System.Text;

namespace EastLap.IO
{
    public sealed class PdfTextItem
    {
        public int Page; public double X, Y, Size, Width; public string Text;
        public double Cx => X + 0.5 * Width; public double Right => X + Width;
        public override string ToString() => $"p{Page} ({X:F1},{Y:F1}) {Size:F1}: {Text}";
    }

    public sealed class PdfDocumentText
    {
        public List<PdfTextItem> Items = new List<PdfTextItem>(); public int Pages; public Dictionary<string, string> Info = new Dictionary<string, string>();
        public IEnumerable<PdfTextItem> Page(int p) => Items.Where(i => i.Page == p);
        public string PlainText()
        {
            var sb = new StringBuilder();
            for (int p = 0; p < Pages; p++)
            {
                foreach (var row in PdfText.Rows(Page(p).ToList())) sb.AppendLine(string.Join("  ", row.Select(i => i.Text.Trim())));
                sb.AppendLine();
            }
            return sb.ToString();
        }
    }

    public static class PdfText
    {
        // ------------------------------------------------------------------ object model
        sealed class PRef { public int N, G; public override string ToString() => $"{N} {G} R"; }
        sealed class PName { public string V; public PName(string v) { V = v; } public override string ToString() => "/" + V; }
        sealed class POp { public string V; public POp(string v) { V = v; } public override string ToString() => V; }
        sealed class PStream { public Dictionary<string, object> Dict; public byte[] Raw; }
        sealed class PStr { public byte[] B; public PStr(byte[] b) { B = b; } }

        sealed class Lexer
        {
            readonly byte[] d; public int P;
            public Lexer(byte[] data, int pos = 0) { d = data; P = pos; }
            public bool End => P >= d.Length;
            static bool Ws(byte c) => c == 0 || c == 9 || c == 10 || c == 12 || c == 13 || c == 32;
            static bool Delim(byte c) => c == '(' || c == ')' || c == '<' || c == '>' || c == '[' || c == ']' || c == '{' || c == '}' || c == '/' || c == '%';
            void Skip()
            {
                while (P < d.Length)
                {
                    if (Ws(d[P])) { P++; continue; }
                    if (d[P] == '%') { while (P < d.Length && d[P] != 10 && d[P] != 13) P++; continue; }
                    break;
                }
            }
            /// <summary>Next object; integers followed by "g R" become references. Operators are returned as POp.</summary>
            public object Next()
            {
                Skip(); if (P >= d.Length) return null;
                byte c = d[P];
                if (c == '/') { P++; int s = P; while (P < d.Length && !Ws(d[P]) && !Delim(d[P])) P++; return new PName(Unescape(Encoding.ASCII.GetString(d, s, P - s))); }
                if (c == '(') return new PStr(LitString());
                if (c == '<')
                {
                    if (P + 1 < d.Length && d[P + 1] == '<') { P += 2; return Dict(); }
                    P++; var hex = new StringBuilder(); while (P < d.Length && d[P] != '>') { if (!Ws(d[P])) hex.Append((char)d[P]); P++; }
                    P++; if (hex.Length % 2 == 1) hex.Append('0');
                    var b = new byte[hex.Length / 2]; for (int i = 0; i < b.Length; i++) b[i] = byte.Parse(hex.ToString(2 * i, 2), NumberStyles.HexNumber); return new PStr(b);
                }
                if (c == '[') { P++; var list = new List<object>(); while (true) { Skip(); if (P >= d.Length) break; if (d[P] == ']') { P++; break; } var o = Next(); if (o == null) break; list.Add(o); } return Refs(list); }
                if (c == ']' || c == '>' || c == ')' || c == '{' || c == '}') { P++; return new POp(((char)c).ToString()); }
                int st = P; while (P < d.Length && !Ws(d[P]) && !Delim(d[P])) P++;
                if (P == st) { P++; return new POp(((char)c).ToString()); }
                var tok = Encoding.ASCII.GetString(d, st, P - st);
                if (double.TryParse(tok, NumberStyles.Float, CultureInfo.InvariantCulture, out var num)) return num;
                if (tok == "true") return true; if (tok == "false") return false; if (tok == "null") return null;
                return new POp(tok);
            }
            static string Unescape(string n)
            {
                if (n.IndexOf('#') < 0) return n; var sb = new StringBuilder();
                for (int i = 0; i < n.Length; i++) { if (n[i] == '#' && i + 2 < n.Length && int.TryParse(n.Substring(i + 1, 2), NumberStyles.HexNumber, null, out int v)) { sb.Append((char)v); i += 2; } else sb.Append(n[i]); }
                return sb.ToString();
            }
            byte[] LitString()
            {
                P++; int depth = 1; var ms = new List<byte>();
                while (P < d.Length)
                {
                    byte c = d[P++];
                    if (c == '\\' && P < d.Length)
                    {
                        byte e = d[P++];
                        switch (e)
                        {
                            case (byte)'n': ms.Add(10); break; case (byte)'r': ms.Add(13); break; case (byte)'t': ms.Add(9); break; case (byte)'b': ms.Add(8); break; case (byte)'f': ms.Add(12); break;
                            case 13: if (P < d.Length && d[P] == 10) P++; break; case 10: break;
                            default:
                                if (e >= '0' && e <= '7') { int v = e - '0'; for (int k = 0; k < 2 && P < d.Length && d[P] >= '0' && d[P] <= '7'; k++) v = v * 8 + (d[P++] - '0'); ms.Add((byte)v); }
                                else ms.Add(e); break;
                        }
                        continue;
                    }
                    if (c == '(') depth++; else if (c == ')') { depth--; if (depth == 0) break; }
                    ms.Add(c);
                }
                return ms.ToArray();
            }
            Dictionary<string, object> Dict()
            {
                var dict = new Dictionary<string, object>(); var items = new List<object>();
                while (true) { Skip(); if (P >= d.Length) break; if (d[P] == '>' && P + 1 < d.Length && d[P + 1] == '>') { P += 2; break; } var o = Next(); if (o is POp op && op.V == ">") continue; items.Add(o); }
                items = Refs(items);
                for (int i = 0; i + 1 < items.Count; i += 2) if (items[i] is PName k) dict[k.V] = items[i + 1];
                return dict;
            }
            static List<object> Refs(List<object> l)
            {
                var r = new List<object>();
                for (int i = 0; i < l.Count; i++)
                {
                    if (i + 2 < l.Count && l[i] is double a && l[i + 1] is double b && l[i + 2] is POp op && op.V == "R") { r.Add(new PRef { N = (int)a, G = (int)b }); i += 2; }
                    else r.Add(l[i]);
                }
                return r;
            }
        }

        sealed class Doc
        {
            public byte[] D; public Dictionary<int, object> Objs = new Dictionary<int, object>();
            public object Get(object o, int depth = 0) { while (o is PRef r && depth++ < 32) o = Objs.TryGetValue(r.N, out var v) ? v : null; return o; }
            public Dictionary<string, object> Dict(object o) { o = Get(o); return o is Dictionary<string, object> d ? d : o is PStream s ? s.Dict : null; }
            public object Key(Dictionary<string, object> d, string k) => d != null && d.TryGetValue(k, out var v) ? Get(v) : null;
            public double Num(object o, double def = 0) => Get(o) is double v ? v : def;
            public List<object> Arr(object o) => Get(o) as List<object>;
        }

        // ------------------------------------------------------------------ file structure
        static Doc Load(byte[] data)
        {
            var doc = new Doc { D = data }; pendingStreams.Clear();
            var head = Encoding.ASCII.GetString(data, 0, Math.Min(1024, data.Length));
            if (!head.Contains("%PDF")) throw new FormatException("Not a PDF file.");
            // scan every "N G obj" (robust to broken xref tables and incremental updates: later definitions win)
            for (int i = 0; i + 4 < data.Length; i++)
            {
                if (data[i] != 'o' || data[i + 1] != 'b' || data[i + 2] != 'j') continue;
                if (i + 3 < data.Length && !(data[i + 3] <= 32 || data[i + 3] == '<' || data[i + 3] == '[' || data[i + 3] == '/' || data[i + 3] == '(')) continue;
                int k = i - 1; while (k > 0 && data[k] <= 32) k--; int e2 = k; while (k > 0 && char.IsDigit((char)data[k])) k--;
                if (e2 == k) continue; int g = int.Parse(Encoding.ASCII.GetString(data, k + 1, e2 - k));
                while (k > 0 && data[k] <= 32) k--; int e1 = k; while (k >= 0 && char.IsDigit((char)data[k])) k--;
                if (e1 == k) continue; int n = int.Parse(Encoding.ASCII.GetString(data, k + 1, e1 - k));
                try
                {
                    var lx = new Lexer(data, i + 3); var o = lx.Next();
                    int save = lx.P; var nx = lx.Next();
                    if (nx is POp op && op.V == "stream" && o is Dictionary<string, object> sd)
                    {
                        int s = lx.P; if (s < data.Length && data[s] == 13) s++; if (s < data.Length && data[s] == 10) s++;
                        doc.Objs[n] = new PStream { Dict = sd, Raw = null }; // length may be an indirect reference: resolve after the scan
                        pendingStreams.Add((n, s));
                        i = Math.Max(i, FindEndstream(data, s));
                    }
                    else { doc.Objs[n] = o; i = Math.Max(i, save - 1); }
                }
                catch { }
            }
            foreach (var (n, s) in pendingStreams)
            {
                var ps = (PStream)doc.Objs[n]; int len = (int)doc.Num(ps.Dict.TryGetValue("Length", out var lv) ? lv : null, -1);
                if (len < 0 || s + len > data.Length || !LooksLikeEnd(data, s + len)) len = FindEndstream(data, s) - s;
                ps.Raw = new byte[Math.Max(0, len)]; Array.Copy(data, s, ps.Raw, 0, ps.Raw.Length);
            }
            pendingStreams.Clear();
            // compressed object streams
            foreach (var kv in doc.Objs.ToList())
            {
                if (!(kv.Value is PStream st) || !(doc.Key(st.Dict, "Type") is PName t) || t.V != "ObjStm") continue;
                try
                {
                    var b = Decode(doc, st); int nObj = (int)doc.Num(doc.Key(st.Dict, "N")), first = (int)doc.Num(doc.Key(st.Dict, "First"));
                    var lx = new Lexer(b); var hdr = new List<(int num, int off)>();
                    for (int i = 0; i < nObj; i++) { var a = lx.Next(); var c = lx.Next(); if (a is double na && c is double oc) hdr.Add(((int)na, (int)oc)); }
                    foreach (var (num, off) in hdr) if (!doc.Objs.ContainsKey(num) || doc.Objs[num] == null) { var l2 = new Lexer(b, first + off); doc.Objs[num] = l2.Next(); }
                }
                catch { }
            }
            return doc;
        }
        [ThreadStatic] static List<(int, int)> pending;
        static List<(int, int)> pendingStreams => pending ?? (pending = new List<(int, int)>());
        static bool LooksLikeEnd(byte[] d, int p) { int k = p; while (k < d.Length && d[k] <= 32) k++; return k + 9 <= d.Length && Encoding.ASCII.GetString(d, k, 9) == "endstream"; }
        static int FindEndstream(byte[] d, int s)
        {
            var pat = Encoding.ASCII.GetBytes("endstream");
            for (int i = s; i + pat.Length <= d.Length; i++) { bool ok = true; for (int j = 0; j < pat.Length && ok; j++) ok = d[i + j] == pat[j]; if (ok) { int e = i; while (e > s && (d[e - 1] == 10 || d[e - 1] == 13)) e--; return e; } }
            return d.Length;
        }

        static byte[] Decode(Doc doc, PStream s)
        {
            var b = s.Raw ?? new byte[0]; var f = doc.Get(s.Dict.TryGetValue("Filter", out var fv) ? fv : null);
            var filters = f is PName pn ? new List<string> { pn.V } : f is List<object> l ? l.Select(x => (doc.Get(x) as PName)?.V).Where(x => x != null).ToList() : new List<string>();
            var parms = doc.Get(s.Dict.TryGetValue("DecodeParms", out var dp) ? dp : null);
            for (int i = 0; i < filters.Count; i++)
            {
                switch (filters[i])
                {
                    case "FlateDecode": case "Fl":
                        b = Inflate(b);
                        var pd = parms is List<object> pl ? doc.Dict(i < pl.Count ? pl[i] : null) : doc.Dict(parms);
                        if (pd != null && doc.Num(doc.Key(pd, "Predictor"), 1) >= 10) b = PngUnpredict(b, (int)doc.Num(doc.Key(pd, "Columns"), 1) * (int)doc.Num(doc.Key(pd, "Colors"), 1));
                        break;
                    case "ASCIIHexDecode": case "AHx":
                        { var hx = new StringBuilder(); foreach (var c in b) { if (c == '>') break; if (Uri.IsHexDigit((char)c)) hx.Append((char)c); } if (hx.Length % 2 == 1) hx.Append('0'); var o = new byte[hx.Length / 2]; for (int k = 0; k < o.Length; k++) o[k] = byte.Parse(hx.ToString(2 * k, 2), NumberStyles.HexNumber); b = o; break; }
                    default: return null; // images (DCT, CCITT ...) are not text
                }
            }
            return b;
        }
        static byte[] Inflate(byte[] b)
        {
            int start = b.Length > 2 && (b[0] & 0x0F) == 8 && ((b[0] << 8) | b[1]) % 31 == 0 ? 2 : 0;
            using (var ms = new MemoryStream(b, start, b.Length - start)) using (var z = new DeflateStream(ms, CompressionMode.Decompress)) using (var o = new MemoryStream())
            {
                try { z.CopyTo(o); } catch (InvalidDataException) { } // tolerate truncated streams / trailing checksum
                return o.ToArray();
            }
        }
        static byte[] PngUnpredict(byte[] b, int cols)
        {
            int row = cols + 1; var o = new List<byte>(); var prev = new byte[cols];
            for (int r = 0; r + row <= b.Length; r += row)
            {
                int t = b[r]; var cur = new byte[cols];
                for (int i = 0; i < cols; i++)
                {
                    byte x = b[r + 1 + i], a = i > 0 ? cur[i - 1] : (byte)0, up = prev[i], c = i > 0 ? prev[i - 1] : (byte)0;
                    cur[i] = t == 1 ? (byte)(x + a) : t == 2 ? (byte)(x + up) : t == 3 ? (byte)(x + (a + up) / 2) : t == 4 ? (byte)(x + Paeth(a, up, c)) : x;
                }
                o.AddRange(cur); prev = cur;
            }
            return o.ToArray();
        }
        static byte Paeth(byte a, byte b, byte c) { int p = a + b - c, pa = Math.Abs(p - a), pb = Math.Abs(p - b), pc = Math.Abs(p - c); return pa <= pb && pa <= pc ? a : pb <= pc ? b : c; }

        // ------------------------------------------------------------------ fonts
        sealed class Font
        {
            public bool TwoByte; public Dictionary<int, string> Uni = new Dictionary<int, string>(); public Dictionary<int, double> W = new Dictionary<int, double>(); public double DW = 1000, Missing = 500;
            public int First; public double[] Widths;
            public double Width(int code) { if (W.TryGetValue(code, out var w)) return w; if (Widths != null && code - First >= 0 && code - First < Widths.Length) return Widths[code - First]; return TwoByte ? DW : Missing; }
            public string Text(int code) => Uni.TryGetValue(code, out var s) ? s : TwoByte ? "" : (code >= 32 && code < 256 ? WinAnsi(code) : "");
            static string WinAnsi(int c)
            {
                switch (c) { case 0x91: return "'"; case 0x92: return "'"; case 0x93: return "\""; case 0x94: return "\""; case 0x96: return "-"; case 0x97: return "—"; case 0xB0: return "°"; case 0xB2: return "²"; case 0xB3: return "³"; }
                return ((char)c).ToString();
            }
        }

        static Font LoadFont(Doc doc, object fo)
        {
            var fd = doc.Dict(fo); var f = new Font(); if (fd == null) return f;
            var sub = (doc.Key(fd, "Subtype") as PName)?.V;
            if (sub == "Type0")
            {
                f.TwoByte = true;
                var desc = doc.Arr(doc.Key(fd, "DescendantFonts")); var dfd = desc != null && desc.Count > 0 ? doc.Dict(desc[0]) : null;
                if (dfd != null)
                {
                    f.DW = doc.Num(doc.Key(dfd, "DW"), 1000);
                    var w = doc.Arr(doc.Key(dfd, "W"));
                    if (w != null)
                        for (int i = 0; i < w.Count;)
                        {
                            int c1 = (int)doc.Num(w[i]); var nx = i + 1 < w.Count ? doc.Get(w[i + 1]) : null;
                            if (nx is List<object> arr) { for (int k = 0; k < arr.Count; k++) f.W[c1 + k] = doc.Num(arr[k]); i += 2; }
                            else if (i + 2 < w.Count) { int c2 = (int)doc.Num(nx); double wv = doc.Num(w[i + 2]); for (int c = c1; c <= c2 && c - c1 < 65536; c++) f.W[c] = wv; i += 3; }
                            else break;
                        }
                }
            }
            else
            {
                f.First = (int)doc.Num(doc.Key(fd, "FirstChar"), 0);
                var ws = doc.Arr(doc.Key(fd, "Widths")); if (ws != null) f.Widths = ws.Select(x => doc.Num(x)).ToArray();
                var dsc = doc.Dict(doc.Key(fd, "FontDescriptor")); if (dsc != null) f.Missing = doc.Num(doc.Key(dsc, "MissingWidth"), 500);
                var enc = doc.Dict(doc.Key(fd, "Encoding"));
                var diffs = enc != null ? doc.Arr(doc.Key(enc, "Differences")) : null;
                if (diffs != null) { int code = 0; foreach (var x in diffs) { var g = doc.Get(x); if (g is double dv) code = (int)dv; else if (g is PName gn) { var u = GlyphName(gn.V); if (u != null) f.Uni[code] = u; code++; } } }
            }
            if (doc.Get(fd.TryGetValue("ToUnicode", out var tu) ? tu : null) is PStream ts)
            {
                var b = Decode(doc, ts); if (b != null) ParseCMap(Encoding.ASCII.GetString(b.Select(x => x < 128 ? x : (byte)'?').ToArray()), b, f);
            }
            return f;
        }
        static string GlyphName(string n)
        {
            if (n.Length == 1) return n;
            if (n.StartsWith("uni") && n.Length == 7 && int.TryParse(n.Substring(3), NumberStyles.HexNumber, null, out int u)) return ((char)u).ToString();
            switch (n)
            {
                case "space": return " "; case "period": return "."; case "comma": return ","; case "hyphen": case "minus": return "-"; case "colon": return ":"; case "slash": return "/"; case "parenleft": return "("; case "parenright": return ")";
                case "zero": return "0"; case "one": return "1"; case "two": return "2"; case "three": return "3"; case "four": return "4"; case "five": return "5"; case "six": return "6"; case "seven": return "7"; case "eight": return "8"; case "nine": return "9";
                case "underscore": return "_"; case "percent": return "%"; case "plus": return "+"; case "equal": return "="; case "emdash": return "—"; case "endash": return "-"; case "degree": return "°";
            }
            return null;
        }
        static void ParseCMap(string t, byte[] raw, Font f)
        {
            var lx = new Lexer(raw); var toks = new List<object>();
            while (!lx.End) { object o; try { o = lx.Next(); } catch { break; } if (o == null && lx.End) break; toks.Add(o); }
            string U(PStr s) { var sb = new StringBuilder(); for (int i = 0; i + 1 < s.B.Length; i += 2) sb.Append((char)((s.B[i] << 8) | s.B[i + 1])); if (s.B.Length == 1) sb.Append((char)s.B[0]); return sb.ToString(); }
            int Code(PStr s) { int v = 0; foreach (var b in s.B) v = (v << 8) | b; return v; }
            for (int i = 0; i < toks.Count; i++)
            {
                if (toks[i] is POp op && op.V == "begincodespacerange" && i + 1 < toks.Count && toks[i + 1] is PStr cs) f.TwoByte = cs.B.Length >= 2;
                if (toks[i] is POp b1 && b1.V == "beginbfchar")
                    for (int k = i + 1; k + 1 < toks.Count && !(toks[k] is POp); k += 2) if (toks[k] is PStr a && toks[k + 1] is PStr b) f.Uni[Code(a)] = U(b);
                if (toks[i] is POp b2 && b2.V == "beginbfrange")
                    for (int k = i + 1; k + 2 < toks.Count && !(toks[k] is POp); k += 3)
                    {
                        if (!(toks[k] is PStr lo) || !(toks[k + 1] is PStr hi)) break; int c1 = Code(lo), c2 = Code(hi);
                        if (toks[k + 2] is PStr dst) { var s = U(dst); if (s.Length == 0) continue; for (int c = c1; c <= c2 && c - c1 < 65536; c++) f.Uni[c] = s.Substring(0, s.Length - 1) + (char)(s[s.Length - 1] + (c - c1)); }
                        else if (toks[k + 2] is List<object> arr) for (int c = c1; c <= c2 && c - c1 < arr.Count; c++) if (arr[c - c1] is PStr ds) f.Uni[c] = U(ds);
                    }
            }
        }

        // ------------------------------------------------------------------ content streams
        struct M { public double a, b, c, d, e, f; public M(double a, double b, double c, double d, double e, double f) { this.a = a; this.b = b; this.c = c; this.d = d; this.e = e; this.f = f; }
            public static M I => new M(1, 0, 0, 1, 0, 0);
            public static M operator *(M x, M y) => new M(x.a * y.a + x.b * y.c, x.a * y.b + x.b * y.d, x.c * y.a + x.d * y.c, x.c * y.b + x.d * y.d, x.e * y.a + x.f * y.c + y.e, x.e * y.b + x.f * y.d + y.f); }

        sealed class TState { public Font Font; public double Size = 1, Tc, Tw, Th = 1, TL, Rise; }

        static void RunContent(Doc doc, byte[] content, Dictionary<string, object> res, M ctm0, int page, double pageTop, List<PdfTextItem> outp, int depth)
        {
            if (content == null || depth > 6) return;
            var fonts = new Dictionary<string, Font>(); var fontDict = doc.Dict(doc.Key(res, "Font")); var xobj = doc.Dict(doc.Key(res, "XObject"));
            var lx = new Lexer(content); var ops = new List<object>();
            var gs = new Stack<(M, TState)>(); var ctm = ctm0; var ts = new TState(); M tm = M.I, tlm = M.I;
            PdfTextItem curItem = null; double expectX = double.NaN;
            void Show(PStr s, List<object> tj)
            {
                var f = ts.Font ?? new Font();
                IEnumerable<object> parts = tj ?? new List<object> { s };
                foreach (var part in parts)
                {
                    if (part is double adj) { double tx = -adj / 1000 * ts.Size * ts.Th; if (-adj / 1000 > 1.5) curItem = null; tm = new M(1, 0, 0, 1, tx, 0) * tm; continue; }
                    if (!(part is PStr str)) continue; var b = str.B; int step = f.TwoByte ? 2 : 1;
                    for (int i = 0; i + step - 1 < b.Length; i += step)
                    {
                        int code = step == 2 ? (b[i] << 8) | b[i + 1] : b[i];
                        var trm = new M(ts.Size * ts.Th, 0, 0, ts.Size, 0, ts.Rise) * tm * ctm;
                        double x = trm.e, y = pageTop - trm.f, size = Math.Sqrt(trm.c * trm.c + trm.d * trm.d);
                        string txt = f.Text(code);
                        double w0 = f.Width(code) / 1000; double adv = (w0 * ts.Size + ts.Tc + (step == 1 && code == 32 ? ts.Tw : 0)) * ts.Th;
                        var p2 = new M(1, 0, 0, 1, adv, 0) * tm * ctm; double wDev = Math.Sqrt(Math.Pow(p2.e - (tm * ctm).e, 2) + Math.Pow(p2.f - (tm * ctm).f, 2));
                        bool sameLine = curItem != null && Math.Abs(curItem.Y - y) < 0.3 * Math.Max(1, size) && Math.Abs(x - expectX) < 0.6 * Math.Max(1, size);
                        if (!sameLine) { curItem = new PdfTextItem { Page = page, X = x, Y = y, Size = size, Text = "" }; outp.Add(curItem); }
                        curItem.Text += txt; curItem.Width = x + wDev - curItem.X; expectX = x + wDev;
                        tm = new M(1, 0, 0, 1, adv, 0) * tm;
                    }
                }
            }
            while (!lx.End)
            {
                object o; try { o = lx.Next(); } catch { break; }
                if (o == null) { if (lx.End) break; ops.Add(null); continue; }
                if (!(o is POp op)) { ops.Add(o); continue; }
                double N(int k) => ops.Count >= k && ops[ops.Count - k] is double v ? v : 0;
                switch (op.V)
                {
                    case "q": gs.Push((ctm, new TState { Font = ts.Font, Size = ts.Size, Tc = ts.Tc, Tw = ts.Tw, Th = ts.Th, TL = ts.TL, Rise = ts.Rise })); break;
                    case "Q": if (gs.Count > 0) { var g = gs.Pop(); ctm = g.Item1; ts = g.Item2; } break;
                    case "cm": ctm = new M(N(6), N(5), N(4), N(3), N(2), N(1)) * ctm; break;
                    case "BT": tm = M.I; tlm = M.I; curItem = null; break;
                    case "ET": curItem = null; break;
                    case "Tf":
                        {
                            ts.Size = N(1); var nm = ops.Count >= 2 ? (ops[ops.Count - 2] as PName)?.V : null;
                            if (nm != null) { if (!fonts.TryGetValue(nm, out var ft)) { ft = LoadFont(doc, fontDict != null && fontDict.TryGetValue(nm, out var fo) ? fo : null); fonts[nm] = ft; } ts.Font = ft; }
                            break;
                        }
                    case "Tc": ts.Tc = N(1); break; case "Tw": ts.Tw = N(1); break; case "Tz": ts.Th = N(1) / 100; break; case "TL": ts.TL = N(1); break; case "Ts": ts.Rise = N(1); break;
                    case "Tm": tm = tlm = new M(N(6), N(5), N(4), N(3), N(2), N(1)); curItem = null; break;
                    case "Td": tm = tlm = new M(1, 0, 0, 1, N(2), N(1)) * tlm; break;
                    case "TD": ts.TL = -N(1); tm = tlm = new M(1, 0, 0, 1, N(2), N(1)) * tlm; break;
                    case "T*": tm = tlm = new M(1, 0, 0, 1, 0, -ts.TL) * tlm; break;
                    case "Tj": if (ops.Count > 0 && ops[ops.Count - 1] is PStr s1) Show(s1, null); break;
                    case "'": tm = tlm = new M(1, 0, 0, 1, 0, -ts.TL) * tlm; if (ops.Count > 0 && ops[ops.Count - 1] is PStr s2) Show(s2, null); break;
                    case "\"": ts.Tw = N(3); ts.Tc = N(2); tm = tlm = new M(1, 0, 0, 1, 0, -ts.TL) * tlm; if (ops.Count > 0 && ops[ops.Count - 1] is PStr s3) Show(s3, null); break;
                    case "TJ": if (ops.Count > 0 && ops[ops.Count - 1] is List<object> arr) Show(null, arr); break;
                    case "Do":
                        {
                            var nm = ops.Count >= 1 ? (ops[ops.Count - 1] as PName)?.V : null;
                            if (nm != null && xobj != null && xobj.TryGetValue(nm, out var xr) && doc.Get(xr) is PStream xs && (doc.Key(xs.Dict, "Subtype") as PName)?.V == "Form")
                            {
                                var mtx = doc.Arr(doc.Key(xs.Dict, "Matrix")); var fm = mtx != null && mtx.Count == 6 ? new M(doc.Num(mtx[0]), doc.Num(mtx[1]), doc.Num(mtx[2]), doc.Num(mtx[3]), doc.Num(mtx[4]), doc.Num(mtx[5])) : M.I;
                                var r2 = doc.Dict(doc.Key(xs.Dict, "Resources")) ?? res;
                                RunContent(doc, Decode(doc, xs), r2, fm * ctm, page, pageTop, outp, depth + 1);
                            }
                            break;
                        }
                    case "BI": // inline image: skip to EI
                        { var d = content; int p = lx.P; while (p + 2 < d.Length && !(d[p] == 'E' && d[p + 1] == 'I' && (d[p + 2] <= 32))) p++; lx.P = p + 2; break; }
                }
                ops.Clear();
            }
        }

        // ------------------------------------------------------------------ public API
        public static PdfDocumentText Extract(string path) => Extract(File.ReadAllBytes(path));
        public static PdfDocumentText Extract(byte[] data)
        {
            var doc = Load(data); var res = new PdfDocumentText();
            // info dictionary
            foreach (var o in doc.Objs.Values.OfType<Dictionary<string, object>>())
                if (o.ContainsKey("Producer") || o.ContainsKey("Author") && !o.ContainsKey("Type"))
                    foreach (var k in new[] { "Title", "Author", "Producer", "CreationDate" }) if (doc.Key(o, k) is PStr ps) res.Info[k] = DecodePdfString(ps.B);
            // pages in tree order
            var pages = new List<Dictionary<string, object>>();
            var catalog = doc.Objs.Values.Select(v => doc.Dict(v)).FirstOrDefault(d => d != null && (doc.Key(d, "Type") as PName)?.V == "Catalog");
            void Walk(object node, Dictionary<string, object> inheritedRes, int guard)
            {
                var d = doc.Dict(node); if (d == null || guard > 50) return; var type = (doc.Key(d, "Type") as PName)?.V;
                var r = doc.Dict(doc.Key(d, "Resources")) ?? inheritedRes;
                if (type == "Pages" || d.ContainsKey("Kids")) { foreach (var k in doc.Arr(doc.Key(d, "Kids")) ?? new List<object>()) Walk(k, r, guard + 1); }
                else { if (r != null && !d.ContainsKey("Resources")) d["Resources"] = r; pages.Add(d); }
            }
            if (catalog != null) Walk(doc.Key(catalog, "Pages"), null, 0);
            if (pages.Count == 0) pages = doc.Objs.Values.Select(v => doc.Dict(v)).Where(d => d != null && (doc.Key(d, "Type") as PName)?.V == "Page").ToList();
            for (int p = 0; p < pages.Count; p++)
            {
                var pd = pages[p]; var mb = doc.Arr(doc.Key(pd, "MediaBox")); double top = mb != null && mb.Count == 4 ? doc.Num(mb[3]) : 842;
                var contents = doc.Get(pd.TryGetValue("Contents", out var cv) ? cv : null);
                var streams = contents is PStream one ? new List<PStream> { one } : (contents as List<object> ?? new List<object>()).Select(x => doc.Get(x) as PStream).Where(x => x != null).ToList();
                var bytes = new List<byte>(); foreach (var s in streams) { var b = Decode(doc, s); if (b != null) { bytes.AddRange(b); bytes.Add(10); } }
                RunContent(doc, bytes.ToArray(), doc.Dict(doc.Key(pd, "Resources")), M.I, p, top, res.Items, 0);
            }
            res.Pages = pages.Count;
            foreach (var it in res.Items) it.Text = it.Text.Replace(' ', ' ');
            res.Items.RemoveAll(i => string.IsNullOrWhiteSpace(i.Text));
            return res;
        }
        static string DecodePdfString(byte[] b)
        {
            if (b.Length >= 2 && b[0] == 0xFE && b[1] == 0xFF) return Encoding.BigEndianUnicode.GetString(b, 2, b.Length - 2);
            return Encoding.GetEncoding(28591).GetString(b);
        }

        /// <summary>Groups items into rows (top to bottom), each sorted left to right.</summary>
        public static List<List<PdfTextItem>> Rows(List<PdfTextItem> items)
        {
            var rows = new List<List<PdfTextItem>>();
            foreach (var it in items.OrderBy(i => i.Y).ThenBy(i => i.X))
            {
                var row = rows.LastOrDefault();
                if (row != null && Math.Abs(row[0].Y - it.Y) <= 0.35 * Math.Max(4, Math.Min(row[0].Size, it.Size))) row.Add(it); else rows.Add(new List<PdfTextItem> { it });
            }
            foreach (var r in rows) r.Sort((a, b) => a.X.CompareTo(b.X));
            return rows;
        }
        public static bool TryNumber(string s, out double v)
        {
            s = (s ?? "").Trim().Replace("−", "-").Replace("–", "-");
            return double.TryParse(s, NumberStyles.Float, CultureInfo.InvariantCulture, out v);
        }
    }
}
