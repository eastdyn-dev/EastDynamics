// EastDynamics - minimal JSON parser/writer with a reflection mapper for project files.
using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Reflection;
using System.Text;
using EastLap.Core;

namespace EastLap.IO
{
    [AttributeUsage(AttributeTargets.Field | AttributeTargets.Property)]
    public sealed class JsonIgnoreAttribute : Attribute { }

    public static class Json
    {
        // ---------------- parse to object model: Dictionary<string,object>, List<object>, double, string, bool, null
        public static object Parse(string s)
        {
            int i = 0; var v = ParseValue(s, ref i); Ws(s, ref i);
            return v;
        }
        static void Ws(string s, ref int i) { while (i < s.Length && char.IsWhiteSpace(s[i])) i++; }
        static object ParseValue(string s, ref int i)
        {
            Ws(s, ref i); if (i >= s.Length) throw new FormatException("Unexpected end of JSON");
            char c = s[i];
            if (c == '{')
            {
                var d = new Dictionary<string, object>(); i++; Ws(s, ref i);
                if (s[i] == '}') { i++; return d; }
                while (true)
                {
                    Ws(s, ref i); var k = ParseString(s, ref i); Ws(s, ref i);
                    if (s[i] != ':') throw new FormatException("Expected ':' at " + i); i++;
                    d[k] = ParseValue(s, ref i); Ws(s, ref i);
                    if (s[i] == ',') { i++; continue; }
                    if (s[i] == '}') { i++; return d; }
                    throw new FormatException("Expected ',' or '}' at " + i);
                }
            }
            if (c == '[')
            {
                var l = new List<object>(); i++; Ws(s, ref i);
                if (s[i] == ']') { i++; return l; }
                while (true)
                {
                    l.Add(ParseValue(s, ref i)); Ws(s, ref i);
                    if (s[i] == ',') { i++; continue; }
                    if (s[i] == ']') { i++; return l; }
                    throw new FormatException("Expected ',' or ']' at " + i);
                }
            }
            if (c == '"') return ParseString(s, ref i);
            if (s.Length - i >= 4 && string.CompareOrdinal(s, i, "true", 0, 4) == 0) { i += 4; return true; }
            if (s.Length - i >= 5 && string.CompareOrdinal(s, i, "false", 0, 5) == 0) { i += 5; return false; }
            if (s.Length - i >= 4 && string.CompareOrdinal(s, i, "null", 0, 4) == 0) { i += 4; return null; }
            if (s.Length - i >= 3 && string.CompareOrdinal(s, i, "NaN", 0, 3) == 0) { i += 3; return double.NaN; }
            int st = i;
            while (i < s.Length && "+-0123456789.eE".IndexOf(s[i]) >= 0) i++;
            return double.Parse(s.Substring(st, i - st), NumberStyles.Float, CultureInfo.InvariantCulture);
        }
        static string ParseString(string s, ref int i)
        {
            if (s[i] != '"') throw new FormatException("Expected string at " + i);
            i++; var sb = new StringBuilder();
            while (s[i] != '"')
            {
                char c = s[i++];
                if (c == '\\')
                {
                    char e = s[i++];
                    switch (e)
                    {
                        case 'n': sb.Append('\n'); break; case 't': sb.Append('\t'); break; case 'r': sb.Append('\r'); break;
                        case 'b': sb.Append('\b'); break; case 'f': sb.Append('\f'); break;
                        case 'u': sb.Append((char)Convert.ToInt32(s.Substring(i, 4), 16)); i += 4; break;
                        default: sb.Append(e); break;
                    }
                }
                else sb.Append(c);
            }
            i++; return sb.ToString();
        }

        // ---------------- write
        public static string Write(object v, bool indent = true)
        {
            var sb = new StringBuilder(); WriteValue(sb, v, indent, 0); return sb.ToString();
        }
        static void Nl(StringBuilder sb, bool indent, int lvl) { if (indent) { sb.Append('\n'); sb.Append(' ', lvl * 1); } }
        static void WriteValue(StringBuilder sb, object v, bool indent, int lvl)
        {
            if (v == null) { sb.Append("null"); return; }
            if (v is string str) { WriteString(sb, str); return; }
            if (v is bool b) { sb.Append(b ? "true" : "false"); return; }
            if (v is double d) { sb.Append(Stats.Finite(d) ? d.ToString("R", CultureInfo.InvariantCulture) : "null"); return; }
            if (v is int || v is long || v is float || v is decimal) { sb.Append(Convert.ToDouble(v).ToString("R", CultureInfo.InvariantCulture)); return; }
            if (v is IDictionary<string, object> dict)
            {
                sb.Append('{'); bool first = true;
                foreach (var kv in dict)
                {
                    if (!first) sb.Append(','); first = false; Nl(sb, indent, lvl + 1);
                    WriteString(sb, kv.Key); sb.Append(indent ? ": " : ":"); WriteValue(sb, kv.Value, indent, lvl + 1);
                }
                if (!first) Nl(sb, indent, lvl); sb.Append('}'); return;
            }
            if (v is IList list)
            {
                bool numeric = list.Count > 0 && list.Cast<object>().All(o => o is double || o is int);
                sb.Append('['); bool first = true;
                foreach (var o in list)
                {
                    if (!first) sb.Append(numeric ? ", " : ","); first = false;
                    if (!numeric) Nl(sb, indent, lvl + 1);
                    WriteValue(sb, o, indent, lvl + 1);
                }
                if (!first && !numeric) Nl(sb, indent, lvl); sb.Append(']'); return;
            }
            WriteString(sb, v.ToString());
        }
        static void WriteString(StringBuilder sb, string s)
        {
            sb.Append('"');
            foreach (char c in s)
            {
                switch (c)
                {
                    case '"': sb.Append("\\\""); break; case '\\': sb.Append("\\\\"); break; case '\n': sb.Append("\\n"); break;
                    case '\r': sb.Append("\\r"); break; case '\t': sb.Append("\\t"); break;
                    default: if (c < 32) sb.Append("\\u").Append(((int)c).ToString("x4")); else sb.Append(c); break;
                }
            }
            sb.Append('"');
        }

        // ---------------- reflection mapping
        public static object ToTree(object o)
        {
            if (o == null) return null;
            var t = o.GetType();
            if (o is string || o is bool) return o;
            if (o is double || o is int || o is float || o is long) return Convert.ToDouble(o);
            if (t.IsEnum) return o.ToString();
            if (o is Vec3 v) return new List<object> { v.X, v.Y, v.Z };
            if (o is IDictionary id)
            {
                var d = new Dictionary<string, object>();
                foreach (DictionaryEntry e in id) d[e.Key.ToString()] = ToTree(e.Value);
                return d;
            }
            if (o is IEnumerable en && !(o is string))
            {
                var l = new List<object>(); foreach (var x in en) l.Add(ToTree(x)); return l;
            }
            var res = new Dictionary<string, object>();
            foreach (var m in Members(t))
            {
                object val = m is FieldInfo fi ? fi.GetValue(o) : ((PropertyInfo)m).GetValue(o, null);
                res[m.Name] = ToTree(val);
            }
            return res;
        }

        static IEnumerable<MemberInfo> Members(Type t)
        {
            foreach (var f in t.GetFields(BindingFlags.Public | BindingFlags.Instance))
                if (!f.IsDefined(typeof(JsonIgnoreAttribute), true) && !f.IsInitOnly) yield return f;
            foreach (var p in t.GetProperties(BindingFlags.Public | BindingFlags.Instance))
                if (p.CanRead && p.CanWrite && p.GetIndexParameters().Length == 0 && !p.IsDefined(typeof(JsonIgnoreAttribute), true)) yield return p;
        }

        public static T FromTree<T>(object tree) => (T)FromTree(typeof(T), tree, null);

        public static object FromTree(Type t, object tree, object existing)
        {
            if (tree == null) return t.IsValueType && Nullable.GetUnderlyingType(t) == null ? Activator.CreateInstance(t) : null;
            var u = Nullable.GetUnderlyingType(t); if (u != null) t = u;
            if (t == typeof(string)) return tree is string s ? s : Convert.ToString(tree, CultureInfo.InvariantCulture);
            if (t == typeof(double)) return tree is double d ? d : tree is bool bb ? (bb ? 1.0 : 0.0) : Fmt.Parse(tree.ToString());
            if (t == typeof(int)) return Convert.ToInt32(tree is double dd ? Math.Round(dd) : Fmt.Parse(tree.ToString(), 0));
            if (t == typeof(bool)) return tree is bool b2 ? b2 : (tree is double d3 ? d3 != 0 : string.Equals(tree.ToString(), "true", StringComparison.OrdinalIgnoreCase));
            if (t.IsEnum) { try { return Enum.Parse(t, tree.ToString(), true); } catch { return Activator.CreateInstance(t); } }
            if (t == typeof(Vec3)) { var l = tree as List<object>; return l != null && l.Count >= 3 ? new Vec3(Convert.ToDouble(l[0]), Convert.ToDouble(l[1]), Convert.ToDouble(l[2])) : Vec3.Zero; }
            if (t.IsArray)
            {
                var et = t.GetElementType(); var l = tree as List<object> ?? new List<object>();
                var arr = Array.CreateInstance(et, l.Count);
                for (int i = 0; i < l.Count; i++) arr.SetValue(FromTree(et, l[i], null), i);
                return arr;
            }
            if (t.IsGenericType && t.GetGenericTypeDefinition() == typeof(List<>))
            {
                var et = t.GetGenericArguments()[0]; var list = (IList)Activator.CreateInstance(t);
                if (tree is List<object> l) foreach (var x in l) list.Add(FromTree(et, x, null));
                return list;
            }
            if (t.IsGenericType && t.GetGenericTypeDefinition() == typeof(Dictionary<,>))
            {
                var vt = t.GetGenericArguments()[1]; var dict = (IDictionary)Activator.CreateInstance(t);
                if (tree is Dictionary<string, object> dd2) foreach (var kv in dd2) dict[kv.Key] = FromTree(vt, kv.Value, null);
                return dict;
            }
            var obj = existing ?? Activator.CreateInstance(t);
            if (tree is Dictionary<string, object> map)
            {
                foreach (var m in Members(t))
                {
                    if (!map.TryGetValue(m.Name, out var val)) continue;
                    try
                    {
                        if (m is FieldInfo fi) fi.SetValue(obj, FromTree(fi.FieldType, val, null));
                        else { var pi = (PropertyInfo)m; pi.SetValue(obj, FromTree(pi.PropertyType, val, null), null); }
                    }
                    catch { /* keep default on malformed field */ }
                }
            }
            return obj;
        }

        public static string Serialize(object o) => Write(ToTree(o));
        public static T Deserialize<T>(string s) => FromTree<T>(Parse(s));
        public static T Clone<T>(T o) => FromTree<T>(ToTree(o));
    }

    public static class Csv
    {
        public static List<string[]> Read(string text)
        {
            var rows = new List<string[]>();
            foreach (var raw in text.Replace("\r\n", "\n").Replace('\r', '\n').Split('\n'))
            {
                if (raw.Length == 0) continue;
                char sep = raw.IndexOf('\t') >= 0 ? '\t' : raw.IndexOf(';') >= 0 && raw.IndexOf(',') < 0 ? ';' : ',';
                rows.Add(SplitLine(raw, sep));
            }
            return rows;
        }
        static string[] SplitLine(string line, char sep)
        {
            var res = new List<string>(); var sb = new StringBuilder(); bool q = false;
            for (int i = 0; i < line.Length; i++)
            {
                char c = line[i];
                if (q) { if (c == '"') { if (i + 1 < line.Length && line[i + 1] == '"') { sb.Append('"'); i++; } else q = false; } else sb.Append(c); }
                else if (c == '"') q = true;
                else if (c == sep) { res.Add(sb.ToString().Trim()); sb.Clear(); }
                else sb.Append(c);
            }
            res.Add(sb.ToString().Trim()); return res.ToArray();
        }
        public static string Escape(string s) => s.IndexOfAny(new[] { ',', '"', '\n' }) >= 0 ? "\"" + s.Replace("\"", "\"\"") + "\"" : s;
        public static string Write(IEnumerable<IEnumerable<object>> rows)
        {
            var sb = new StringBuilder();
            foreach (var r in rows) sb.AppendLine(string.Join(",", r.Select(c => c is double d ? d.ToString("G9", CultureInfo.InvariantCulture) : Escape(Convert.ToString(c, CultureInfo.InvariantCulture) ?? ""))));
            return sb.ToString();
        }
    }
}
