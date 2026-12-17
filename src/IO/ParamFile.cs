// EastDynamics - keyword parameter files (.edpar) and echo files.
//
// A parameter file is plain text, one setting per line, readable and editable outside the application and by scripts:
//
//   # comment (also ! ...)
//   VEHICLE                                  section: the vehicle (Vehicle.*) or SIM (simulation settings, Sim.*)
//   FrontSprings.HeaveK 105.08 ! N/mm        keyword (the field path) and its value; the comment gives the model unit
//   FrontSprings.HeaveK 600 lb/in            a value in other units of the same quantity is converted
//   Brakes.BiasFront = 0.55 + 0.01           "=" evaluates an expression; other numeric keywords may be used by name
//   Powertrain.TorqueRpm [0, 12746, 13734]   arrays in brackets; vectors as (x, y, z); enums by name; true / false
//   Front.Points[uwb_o].L (520, 270, 295)    dictionary entries in brackets
//   INCLUDE other.edpar                      reads another file (path relative to this one) at that point
//
// An echo file is a parameter file of everything a run used (the vehicle and the simulation settings), with the run's inputs
// and its final state appended as comments, so a run can be reproduced or continued.
using System;
using System.Collections;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Reflection;
using System.Text;
using EastLap.Core;
using EastLap.Model;

namespace EastLap.IO
{
    public static class ParamFile
    {
        static readonly CultureInfo C = CultureInfo.InvariantCulture;
        public const string Extension = ".edpar";

        // ------------------------------------------------------------------ write
        public static string Write(Vehicle v, SimSettings s, string title = null, IEnumerable<string> extraComments = null)
        {
            var sb = new StringBuilder();
            sb.Append("# EastDynamics parameter file").Append(title != null ? ": " + title : "").Append("\r\n");
            sb.Append($"# written by {AppInfo.Name} {AppInfo.Version} on {DateTime.Now:yyyy-MM-dd HH:mm}. Values are in the model units given after '!'.\r\n");
            sb.Append("# Edit a value, give it in other units (e.g. 600 lb/in), or use = expression; INCLUDE file reads another file.\r\n");
            if (extraComments != null) foreach (var c in extraComments) sb.Append("# ").Append(c).Append("\r\n");
            if (v != null) { sb.Append("\r\nVEHICLE\r\n"); WriteObject(sb, v, "", 0); }
            if (s != null) { sb.Append("\r\nSIM\r\n"); WriteObject(sb, s, "", 0); }
            return sb.ToString();
        }

        static bool Leaf(Type t) => t.IsPrimitive || t == typeof(string) || t.IsEnum || t == typeof(double[]) || t == typeof(int[]) || t == typeof(Vec3) || t == typeof(string[]);
        static void WriteObject(StringBuilder sb, object o, string prefix, int depth)
        {
            if (o == null || depth > 8) return;
            foreach (var f in o.GetType().GetFields(BindingFlags.Public | BindingFlags.Instance))
            {
                if (f.IsInitOnly || f.IsDefined(typeof(JsonIgnoreAttribute), true)) continue;
                var val = f.GetValue(o); string key = prefix + f.Name; var t = f.FieldType;
                if (Leaf(t)) { Line(sb, key, val, f.Name); continue; }
                if (val is IDictionary d)
                {
                    foreach (var k in d.Keys.Cast<object>().OrderBy(q => q.ToString(), StringComparer.Ordinal))
                    {
                        var item = d[k]; var it = item?.GetType();
                        if (it != null && Leaf(it)) Line(sb, $"{key}[{k}]", item, f.Name); else WriteObject(sb, item, $"{key}[{k}].", depth + 1);
                    }
                    continue;
                }
                if (val is IList l && !(val is Array))
                {
                    sb.Append("# ").Append(key).Append(".Count ").Append(l.Count.ToString(C)).Append("\r\n");
                    for (int i = 0; i < l.Count; i++) { var item = l[i]; if (item != null && Leaf(item.GetType())) Line(sb, $"{key}[{i}]", item, f.Name); else WriteObject(sb, item, $"{key}[{i}].", depth + 1); }
                    continue;
                }
                if (t.IsClass && t.Namespace != null && t.Namespace.StartsWith("EastLap")) WriteObject(sb, val, key + ".", depth + 1);
            }
        }
        static void Line(StringBuilder sb, string key, object val, string field)
        {
            sb.Append(key).Append(' ').Append(Format(val));
            var unit = FieldMeta.UnitOf(field); FieldMeta.Help.TryGetValue(field, out var help);
            if (!string.IsNullOrEmpty(unit) || !string.IsNullOrEmpty(help))
            {
                sb.Append("  ! ").Append(unit ?? "");
                if (!string.IsNullOrEmpty(help)) { var h = help.Replace("\r", " ").Replace("\n", " "); if (h.Length > 110) h = h.Substring(0, 107) + "..."; sb.Append(string.IsNullOrEmpty(unit) ? "" : " - ").Append(h); }
            }
            sb.Append("\r\n");
        }
        public static string Format(object v)
        {
            switch (v)
            {
                case null: return "\"\"";
                case double d: return d.ToString("R", C);
                case float fl: return fl.ToString("R", C);
                case int i: return i.ToString(C);
                case bool b: return b ? "true" : "false";
                case string s: return "\"" + s.Replace("\\", "\\\\").Replace("\"", "\\\"").Replace("\r", "\\r").Replace("\n", "\\n") + "\"";
                case Vec3 p: return $"({p.X.ToString("R", C)}, {p.Y.ToString("R", C)}, {p.Z.ToString("R", C)})";
                case double[] a: return "[" + string.Join(", ", a.Select(x => x.ToString("R", C))) + "]";
                case int[] ia: return "[" + string.Join(", ", ia.Select(x => x.ToString(C))) + "]";
                case string[] sa: return "[" + string.Join(", ", sa.Select(x => Format(x))) + "]";
                default: return v.GetType().IsEnum ? v.ToString() : Convert.ToString(v, C);
            }
        }

        // ------------------------------------------------------------------ read
        public sealed class ReadResult { public int Set; public List<string> Messages = new List<string>(); public List<string> Files = new List<string>(); }

        /// <summary>Reads a parameter file onto the vehicle and settings (either may be null to skip its section).</summary>
        public static ReadResult Read(string path, Vehicle v, SimSettings s) { var r = new ReadResult(); ReadInto(File.ReadAllText(path), Path.GetDirectoryName(Path.GetFullPath(path)), v, s, r, 0, path); return r; }
        public static ReadResult ReadText(string text, Vehicle v, SimSettings s, string baseDir = null) { var r = new ReadResult(); ReadInto(text, baseDir ?? Environment.CurrentDirectory, v, s, r, 0, "(text)"); return r; }

        static void ReadInto(string text, string baseDir, Vehicle v, SimSettings s, ReadResult r, int depth, string file)
        {
            if (depth > 10) { r.Messages.Add($"{file}: INCLUDE nested too deep"); return; }
            r.Files.Add(file); object root = v; string section = "VEHICLE"; int ln = 0;
            foreach (var raw in text.Replace("\r", "").Split('\n'))
            {
                ln++; var line = StripComment(raw).Trim(); if (line.Length == 0) continue;
                string where = $"{Path.GetFileName(file)} line {ln}";
                var up = line.ToUpperInvariant();
                if (up == "VEHICLE") { root = v; section = up; continue; }
                if (up == "SIM" || up == "SIMULATION") { root = s; section = "SIM"; continue; }
                if (up.StartsWith("INCLUDE ")) { var inc = line.Substring(8).Trim().Trim('"'); var full = Path.IsPathRooted(inc) ? inc : Path.Combine(baseDir, inc); if (!File.Exists(full)) { r.Messages.Add($"{where}: INCLUDE {inc}: file not found"); continue; } ReadInto(File.ReadAllText(full), Path.GetDirectoryName(full), v, s, r, depth + 1, full); continue; }
                if (up == "END") break;
                if (root == null) continue;
                // keyword and value; "Vehicle." / "Sim." prefixes choose the root explicitly
                int sp = IndexOfSep(line); if (sp < 0) { r.Messages.Add($"{where}: no value for '{line}'"); continue; }
                string key = line.Substring(0, sp).Trim(), value = line.Substring(sp).Trim(); if (value.StartsWith("=") && !value.StartsWith("==")) value = value.Substring(1).Trim();
                object target = root;
                if (key.StartsWith("Vehicle.", StringComparison.OrdinalIgnoreCase)) { target = v; key = key.Substring(8); }
                else if (key.StartsWith("Sim.", StringComparison.OrdinalIgnoreCase)) { target = s; key = key.Substring(4); }
                if (target == null) continue;
                try { SetPath(target, key, value, v, s); r.Set++; }
                catch (Exception ex) { r.Messages.Add($"{where}: {key}: {ex.Message}"); }
            }
        }
        static string StripComment(string l)
        {
            bool q = false; for (int i = 0; i < l.Length; i++) { char ch = l[i]; if (ch == '"' && (i == 0 || l[i - 1] != '\\')) q = !q; if (!q && (ch == '#' || ch == '!')) return l.Substring(0, i); }
            return l;
        }
        static int IndexOfSep(string l)
        {
            int depth = 0; for (int i = 0; i < l.Length; i++) { char ch = l[i]; if (ch == '[') depth++; else if (ch == ']') depth--; else if (depth == 0 && (ch == ' ' || ch == '\t' || ch == '=')) return i; }
            return -1;
        }
        static List<string> Tokens(string path)
        {
            var l = new List<string>();
            foreach (var seg in path.Split('.'))
            {
                int b = seg.IndexOf('['); if (b < 0) { l.Add(seg); continue; }
                if (b > 0) l.Add(seg.Substring(0, b));
                foreach (var k in seg.Substring(b).Split(new[] { '[', ']' }, StringSplitOptions.RemoveEmptyEntries)) l.Add("[" + k + "]");
            }
            return l;
        }
        static MemberInfo Member(Type t, string name) => (MemberInfo)t.GetField(name, BindingFlags.Public | BindingFlags.Instance | BindingFlags.IgnoreCase) ?? t.GetProperty(name, BindingFlags.Public | BindingFlags.Instance | BindingFlags.IgnoreCase);
        static object Get(object o, string name)
        {
            if (name.StartsWith("["))
            {
                var key = name.Trim('[', ']');
                if (o is IDictionary d) { foreach (var k in d.Keys) if (k.ToString() == key) return d[k]; var vt = d.GetType().GetGenericArguments().Last(); var nv = vt == typeof(string) ? "" : Activator.CreateInstance(vt); d[key] = nv; return nv; }
                if (o is IList l) { int i = int.Parse(key, C); var et = l.GetType().IsArray ? l.GetType().GetElementType() : l.GetType().GetGenericArguments()[0]; while (!l.IsFixedSize && l.Count <= i) l.Add(et == typeof(string) ? "" : Activator.CreateInstance(et)); return l[i]; }
                throw new ArgumentException("not indexable");
            }
            var m = Member(o.GetType(), name) ?? throw new ArgumentException($"{o.GetType().Name} has no setting '{name}'");
            return m is FieldInfo f ? f.GetValue(o) : ((PropertyInfo)m).GetValue(o);
        }
        static void SetPath(object root, string path, string value, Vehicle v, SimSettings s)
        {
            var parts = Tokens(path); object cur = root;
            for (int i = 0; i < parts.Count - 1; i++) { cur = Get(cur, parts[i]); if (cur == null) throw new ArgumentException($"'{parts[i]}' is empty"); }
            string last = parts[parts.Count - 1];
            if (last.StartsWith("["))
            {
                var key = last.Trim('[', ']');
                if (cur is IDictionary d) { var vt = d.GetType().GetGenericArguments().Last(); d[key] = Parse(value, vt, null, v, s); return; }
                if (cur is IList l) { var et = l.GetType().IsArray ? l.GetType().GetElementType() : l.GetType().GetGenericArguments()[0]; int i = int.Parse(key, C); while (!l.IsFixedSize && l.Count <= i) l.Add(et == typeof(string) ? "" : Activator.CreateInstance(et)); l[i] = Parse(value, et, null, v, s); return; }
                throw new ArgumentException("not indexable");
            }
            var m = Member(cur.GetType(), last) ?? throw new ArgumentException($"{cur.GetType().Name} has no setting '{last}'");
            var t = m is FieldInfo fi ? fi.FieldType : ((PropertyInfo)m).PropertyType;
            if (m is FieldInfo f2 && f2.IsInitOnly) throw new ArgumentException("read-only");
            var val = Parse(value, t, m.Name, v, s);
            if (m is FieldInfo f) f.SetValue(cur, val); else ((PropertyInfo)m).SetValue(cur, val);
        }

        /// <summary>A value of type t from text; field names the setting (for its model unit) when converting units.</summary>
        public static object Parse(string value, Type t, string field, Vehicle v = null, SimSettings s = null)
        {
            value = value.Trim();
            if (t == typeof(string)) return Unquote(value);
            if (t == typeof(bool)) { var b = value.ToLowerInvariant(); if (b == "true" || b == "1" || b == "yes" || b == "on") return true; if (b == "false" || b == "0" || b == "no" || b == "off") return false; throw new FormatException("expected true or false"); }
            if (t.IsEnum) return Enum.Parse(t, value.Trim('"'), true);
            if (t == typeof(double)) return Number(value, field, v, s);
            if (t == typeof(int)) return (int)Math.Round(Number(value, field, v, s));
            if (t == typeof(double[])) return List(value).Select(x => Number(x, field, v, s)).ToArray();
            if (t == typeof(int[])) return List(value).Select(x => (int)Math.Round(Number(x, null, v, s))).ToArray();
            if (t == typeof(string[])) return List(value).Select(Unquote).ToArray();
            if (t == typeof(Vec3)) { var a = List(value.Replace('(', '[').Replace(')', ']')).Select(x => Number(x, field, v, s)).ToArray(); if (a.Length != 3) throw new FormatException("expected (x, y, z)"); return new Vec3(a[0], a[1], a[2]); }
            return Json.FromTree(t, Json.Parse(value), null);
        }
        static string Unquote(string v)
        {
            v = v.Trim(); if (v.Length >= 2 && v[0] == '"' && v[v.Length - 1] == '"') v = v.Substring(1, v.Length - 2).Replace("\\n", "\n").Replace("\\r", "\r").Replace("\\\"", "\"").Replace("\\\\", "\\");
            return v;
        }
        static IEnumerable<string> List(string v)
        {
            v = v.Trim(); if (v.StartsWith("[") && v.EndsWith("]")) v = v.Substring(1, v.Length - 2);
            if (v.Trim().Length == 0) yield break;
            int depth = 0, start = 0; bool q = false;
            for (int i = 0; i < v.Length; i++) { char ch = v[i]; if (ch == '"') q = !q; else if (!q && (ch == '(' || ch == '[')) depth++; else if (!q && (ch == ')' || ch == ']')) depth--; else if (!q && depth == 0 && ch == ',') { yield return v.Substring(start, i - start).Trim(); start = i + 1; } }
            yield return v.Substring(start).Trim();
        }
        /// <summary>A number: plain, "value unit" in any unit of the field's quantity (converted to the field's model unit), or an
        /// expression (other numeric settings may be named by their path). A leading "=" is optional.</summary>
        public static double Number(string text, string field, Vehicle v = null, SimSettings s = null)
        {
            text = text.Trim();
            if (text.StartsWith("=")) text = text.Substring(1).Trim();
            if (double.TryParse(text, NumberStyles.Float, C, out var d)) return d;
            // value and unit ("280 kg", "2 ms", "35 N/mm")
            int i = 0; while (i < text.Length && (char.IsDigit(text[i]) || text[i] == '.' || text[i] == '-' || text[i] == '+' || ((text[i] == 'e' || text[i] == 'E') && i > 0 && i + 1 < text.Length && (char.IsDigit(text[i + 1]) || text[i + 1] == '-' || text[i + 1] == '+')))) i++;
            string unit = i > 0 ? text.Substring(i).Trim() : "";
            if (i > 0 && unit.Length > 0 && double.TryParse(text.Substring(0, i), NumberStyles.Float, C, out d) && Units.Find(unit) is var from && from != null)
            {
                var mu = FieldMeta.UnitOf(field); string model = mu != null ? Units.Parse(mu).unit?.Name : null;
                if (model == null) throw new FormatException($"'{field}' has no unit to convert {unit} to");
                var to = Units.Find(model); if (to == null || to.Quantity != from.Quantity) throw new FormatException($"{unit} is not a unit of {to?.Quantity ?? model}");
                return Units.Convert(d, unit, model);
            }
            // an expression, which may name other numeric settings by their path
            {
                var expr = text;
                var exprU = System.Text.RegularExpressions.Regex.Replace(expr, @"(?<=[A-Za-z_\]])\.(?=[A-Za-z_])", "_");
                if (!Expr.TryParse(exprU, out var e, out var err)) throw new FormatException("expression: " + err);
                double r = e.Eval(name => Lookup(name, v, s)); if (double.IsNaN(r) || double.IsInfinity(r)) throw new FormatException("the expression has no finite value (unknown name?)");
                return r;
            }
        }
        static double Lookup(string name, Vehicle v, SimSettings s)
        {
            if (name == "pi") return Math.PI;
            object root = name.StartsWith("Sim_") ? (object)s : v; string path = name.StartsWith("Vehicle_") ? name.Substring(8) : name.StartsWith("Sim_") ? name.Substring(4) : name;
            if (root == null) return double.NaN;
            try { object cur = root; foreach (var seg in path.Split('_').Where(q => q != "")) { var m = Member(cur.GetType(), seg); if (m == null) return double.NaN; cur = m is FieldInfo f ? f.GetValue(cur) : ((PropertyInfo)m).GetValue(cur); } return Convert.ToDouble(cur, C); }
            catch { return double.NaN; }
        }

        // ------------------------------------------------------------------ echo
        /// <summary>The echo of a run: every parameter used, the run's inputs, its final state.</summary>
        public static string Echo(Vehicle v, SimSettings s, string runName, string analysis, IEnumerable<string> inputs, Dynamics.SimResult result)
        {
            var extra = new List<string> { $"Echo of run \"{runName}\" ({analysis}), {DateTime.Now:yyyy-MM-dd HH:mm:ss}." };
            if (inputs != null) extra.AddRange(inputs.Select(i => "input: " + i));
            var sb = new StringBuilder(Write(v, s, "echo of " + runName, extra));
            if (result != null && result.Scalars.Keys.Any(k => k.StartsWith("state:")))
            {
                sb.Append("\r\n# Final state of the run (15-DOF model states, SI units): use it as the start of another run (Simulate dialogs: Start from).\r\n");
                foreach (var kv in result.Scalars.Where(k => k.Key.StartsWith("state:"))) sb.Append("# ").Append(kv.Key).Append(' ').Append(kv.Value.ToString("R", C)).Append("\r\n");
            }
            return sb.ToString();
        }
    }
}
