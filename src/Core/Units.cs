// EastDynamics - display units: every quantity is stored in the model in one unit (mm, N/mm, bar, ...) and can be shown
// and typed in any compatible unit. Field units come from the model's unit labels ("N/mm", "mm", "m/s", ...).
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;

namespace EastLap.Core
{
    public sealed class UnitDef
    {
        public string Name, Quantity; public double ToSi; public double Offset; // si = value * ToSi + Offset
        public double ToSiValue(double v) => v * ToSi + Offset;
        public double FromSi(double si) => (si - Offset) / ToSi;
    }

    public static class Units
    {
        static readonly List<UnitDef> all = new List<UnitDef>();
        static void U(string q, string name, double toSi, double offset = 0) => all.Add(new UnitDef { Quantity = q, Name = name, ToSi = toSi, Offset = offset });
        static Units()
        {
            U("Length", "mm", 1e-3); U("Length", "m", 1); U("Length", "cm", 1e-2); U("Length", "in", 0.0254); U("Length", "ft", 0.3048); U("Length", "km", 1000);
            U("Mass", "kg", 1); U("Mass", "g", 1e-3); U("Mass", "lb", 0.45359237);
            U("Force", "N", 1); U("Force", "kN", 1000); U("Force", "lbf", 4.4482216);
            U("Stiffness", "N/mm", 1000); U("Stiffness", "N/m", 1); U("Stiffness", "kN/m", 1000); U("Stiffness", "lb/in", 175.12677);
            U("Damping", "N/(m/s)", 1); U("Damping", "N/(mm/s)", 1000); U("Damping", "Ns/m", 1); U("Damping", "lbf/(in/s)", 175.12677);
            U("Speed", "m/s", 1); U("Speed", "km/h", 1 / 3.6); U("Speed", "mph", 0.44704); U("Speed", "mm/s", 1e-3);
            U("Pressure", "bar", 1e5); U("Pressure", "kPa", 1e3); U("Pressure", "psi", 6894.7573); U("Pressure", "Pa", 1); U("Pressure", "MPa", 1e6); U("Pressure", "mbar", 100);
            U("Power", "kW", 1000); U("Power", "W", 1); U("Power", "hp", 745.69987);
            U("Angle", "deg", Math.PI / 180); U("Angle", "rad", 1);
            U("Torque", "N m", 1); U("Torque", "Nm", 1); U("Torque", "lbf ft", 1.3558179);
            U("Inertia", "kg m2", 1); U("Inertia", "kgm2", 1); U("Inertia", "lb ft2", 0.04214011);
            U("Area", "m2", 1); U("Area", "cm2", 1e-4); U("Area", "ft2", 0.09290304);
            U("Density", "kg/m3", 1); U("Density", "g/cm3", 1000); U("Density", "lb/ft3", 16.018463);
            U("Energy", "kWh", 3.6e6); U("Energy", "MJ", 1e6); U("Energy", "kJ", 1e3); U("Energy", "J", 1); U("Energy", "Wh", 3600);
            U("Temperature", "deg C", 1, 273.15); U("Temperature", "deg F", 5.0 / 9.0, 273.15 - 32 * 5.0 / 9.0); U("Temperature", "K", 1);
            U("Rotation", "rpm", 2 * Math.PI / 60); U("Rotation", "rad/s", 1); U("Rotation", "deg/s", Math.PI / 180);
            U("Acceleration", "m/s2", 1); U("Acceleration", "g", 9.80665); U("Acceleration", "ft/s2", 0.3048);
            U("Time", "s", 1); U("Time", "ms", 1e-3); U("Time", "min", 60); U("Time", "h", 3600);
            U("Frequency", "Hz", 1); U("Frequency", "kHz", 1000);
            U("Fraction", "fraction", 1); U("Fraction", "%", 0.01);
            U("Charge", "Ah", 1); U("Charge", "mAh", 1e-3);
        }

        public static UnitDef Find(string name) => name == null ? null : all.FirstOrDefault(u => u.Name == name);
        public static IEnumerable<UnitDef> Of(string quantity) => all.Where(u => u.Quantity == quantity && u.Name != "Nm" && u.Name != "kgm2" && u.Name != "Ns/m");
        public static string QuantityOf(string unit) => Find(unit)?.Quantity;

        /// <summary>Splits a model unit label like "N/mm at the wheel" or "m (0 = off)" into its unit ("N/mm") and the remark.</summary>
        public static (UnitDef unit, string remark) Parse(string label)
        {
            if (string.IsNullOrWhiteSpace(label)) return (null, "");
            label = label.Trim();
            foreach (var u in all.OrderByDescending(q => q.Name.Length))
                if (label == u.Name || label.StartsWith(u.Name + " ", StringComparison.Ordinal) || label.StartsWith(u.Name + ",", StringComparison.Ordinal))
                    return (u, label.Substring(u.Name.Length));
            return (null, label);
        }

        public static double Convert(double v, string from, string to)
        {
            if (from == to || double.IsNaN(v)) return v;
            var a = Find(from); var b = Find(to);
            if (a == null || b == null || a.Quantity != b.Quantity) return v;
            return b.FromSi(a.ToSiValue(v));
        }

        // -------------------------------------------------------------- preferences
        /// <summary>Preferred display unit per quantity (absent = the model's unit) and per field (key = field name).</summary>
        public static Dictionary<string, string> QuantityPref = new Dictionary<string, string>();
        public static Dictionary<string, string> FieldPref = new Dictionary<string, string>();
        public static event Action Changed;
        public static void RaiseChanged() => Changed?.Invoke();

        /// <summary>Display unit for a field whose model unit is baseUnit.</summary>
        public static string DisplayFor(string field, string baseUnit)
        {
            var b = Find(baseUnit); if (b == null) return baseUnit;
            if (field != null && FieldPref.TryGetValue(field, out var f) && Find(f)?.Quantity == b.Quantity) return f;
            if (QuantityPref.TryGetValue(b.Quantity, out var q) && Find(q)?.Quantity == b.Quantity) return q;
            return baseUnit;
        }

        /// <summary>Preset unit systems.</summary>
        public static void Preset(string name)
        {
            QuantityPref.Clear(); FieldPref.Clear();
            if (name == "SI") foreach (var (q, u) in new[] { ("Length", "m"), ("Stiffness", "N/m"), ("Pressure", "Pa"), ("Power", "W"), ("Angle", "rad"), ("Speed", "m/s"), ("Energy", "J"), ("Temperature", "K") }) QuantityPref[q] = u;
            else if (name == "Imperial") foreach (var (q, u) in new[] { ("Length", "in"), ("Mass", "lb"), ("Force", "lbf"), ("Stiffness", "lb/in"), ("Damping", "lbf/(in/s)"), ("Speed", "mph"), ("Pressure", "psi"), ("Power", "hp"), ("Torque", "lbf ft"), ("Inertia", "lb ft2"), ("Area", "ft2"), ("Density", "lb/ft3"), ("Temperature", "deg F") }) QuantityPref[q] = u;
            else if (name == "Motorsport") foreach (var (q, u) in new[] { ("Speed", "km/h"), ("Pressure", "bar"), ("Power", "kW") }) QuantityPref[q] = u;
            RaiseChanged();
        }

        public static string Save() => string.Join(";", QuantityPref.Select(k => "q:" + k.Key + "=" + k.Value).Concat(FieldPref.Select(k => "f:" + k.Key + "=" + k.Value)));
        public static void Load(string s)
        {
            QuantityPref.Clear(); FieldPref.Clear(); if (string.IsNullOrEmpty(s)) return;
            foreach (var part in s.Split(';'))
            {
                int eq = part.IndexOf('='); if (part.Length < 3 || eq < 0) continue;
                var key = part.Substring(2, eq - 2); var val = part.Substring(eq + 1); if (Find(val) == null) continue;
                if (part.StartsWith("q:")) QuantityPref[key] = val; else if (part.StartsWith("f:")) FieldPref[key] = val;
            }
        }
        public static string Fmt(double v) => v.ToString("G6", CultureInfo.InvariantCulture);
    }
}
