// EastDynamics - bridge to the multibody engine (EastDynamicsChrono.dll, Project Chrono).
//
// The multibody car is built from the same packed model the 15-DOF C++ core reads (tyres, spring curves and preloads,
// dampers, stops, ARB, aero map, powertrain, brakes, TC / ABS, LSD, driver) plus the geometry the 15-DOF model folds into
// its kinematic tables: every hardpoint, every part mass at its reference point, the layout (push / pull rod and what
// it is mounted on, tie rod / steering, heave-roll / coil-overs) and the joint compliance. So a difference between the
// two engines is the mechanics alone: real wishbones, links and rockers instead of tables and virtual-work jacking.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Runtime.InteropServices;
using System.Text;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.IO;
using EastLap.Kinematics;
using EastLap.Model;

namespace EastLap.Chrono
{
    public static class ChronoEngine
    {
        const string Dll = "EastDynamicsChrono";
        public const int AbiVersion = 2;

        [UnmanagedFunctionPointer(CallingConvention.Cdecl)] public delegate int ProgressFn(double fraction, IntPtr user);
        [UnmanagedFunctionPointer(CallingConvention.Cdecl)] public delegate int SampleFn(IntPtr row, int n, IntPtr names, IntPtr user);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] static extern int edc_abi_version();
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] static extern int edc_model_abi_version();
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] static extern IntPtr edc_build_info();
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern IntPtr edc_car_create(double[] blob, int n, byte[] geometryJson, StringBuilder err, int errlen);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern void edc_car_free(IntPtr car);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern int edc_car_describe(IntPtr car, byte[] outBuf, int len);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int edc_run(IntPtr car, byte[] specJson, byte[] csvPath, byte[] summary, int len, out int needed, StringBuilder err, int errlen, ProgressFn progress, IntPtr user);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)]
        internal static extern int edc_run_live(IntPtr car, byte[] specJson, byte[] csvPath, byte[] summary, int len, out int needed, StringBuilder err, int errlen, ProgressFn progress, SampleFn sample, IntPtr user);

        static bool? avail; static string info = "";
        public static string LastError = "";
        /// <summary>True when EastDynamicsChrono is present and matches this build (interface and packed-model versions).</summary>
        public static bool Available
        {
            get
            {
                if (avail.HasValue) return avail.Value;
                try
                {
                    int a = edc_abi_version(), m = edc_model_abi_version();
                    if (a != AbiVersion) { LastError = $"EastDynamicsChrono interface {a}, this build needs {AbiVersion}."; avail = false; }
                    else if (m != Native.NativeCore.AbiVersion) { LastError = $"EastDynamicsChrono reads model ABI {m}, this build writes {Native.NativeCore.AbiVersion}."; avail = false; }
                    else { info = Marshal.PtrToStringAnsi(edc_build_info()); avail = true; }
                }
                catch (Exception ex) { LastError = "EastDynamicsChrono not found (" + ex.GetType().Name + "): it is installed with EastDynamics (reinstall), or build it from native/chrono."; avail = false; }
                return avail.Value;
            }
        }
        public static string BuildInfo => Available ? info : "";
        internal static byte[] Utf8Z(string s) { var b = Encoding.UTF8.GetBytes(s ?? ""); Array.Resize(ref b, b.Length + 1); return b; }

        // ------------------------------------------------------------------ geometry JSON
        static string F(double v) => double.IsNaN(v) || double.IsInfinity(v) ? "0" : v.ToString("R", CultureInfo.InvariantCulture);
        static string V(Vec3 p) => "[" + F(p.X) + "," + F(p.Y) + "," + F(p.Z) + "]";

        /// <summary>The multibody geometry of the car (mm, kg): hardpoints, part masses at their reference points, layout,
        /// the chassis (chassis + lumps, with its inertia about its own centre of mass), the rack and the compliance.</summary>
        public static string GeometryJson(VehicleModel vm)
        {
            var v = vm.Veh; var d = vm.D; var sim = vm.Sim; var mb = sim.Multibody ?? new MultibodySettings();
            var sb = new StringBuilder(16384); var ci = CultureInfo.InvariantCulture;
            sb.Append("{\"version\":1,\"axles\":[");
            var axes = new[] { v.Front, v.Rear };
            for (int a = 0; a < 2; a++)
            {
                var ax = axes[a]; var L = ax.Layout; if (a > 0) sb.Append(',');
                sb.Append("{\"name\":\"").Append(a == 0 ? "front" : "rear").Append("\",");
                sb.Append("\"steered\":").Append(L.Toe == ToeLink.Steering ? "true" : "false").Append(',');
                sb.Append("\"rodOn\":\"").Append(L.RodOn == RodMount.LowerWishbone ? "lower" : L.RodOn == RodMount.Upright ? "upright" : "upper").Append("\",");
                sb.Append("\"rod\":\"").Append(L.Rod == RodType.Pullrod ? "pull" : "push").Append("\",");
                sb.Append("\"springs\":\"").Append(L.Springs == SpringLayout.Corner ? "corner" : "heaveroll").Append("\"");
                foreach (var side in new[] { "left", "right" })
                {
                    bool left = side == "left";
                    sb.Append(",\"").Append(side).Append("\":{\"points\":{");
                    bool first = true;
                    foreach (var role in Template.Roles)
                    {
                        if (!role.Active(L) || !ax.Has(role.Key)) continue;
                        if (!first) sb.Append(','); first = false;
                        sb.Append('"').Append(role.Key).Append("\":").Append(V(ax.P(role.Key, left)));
                    }
                    sb.Append("},\"parts\":{"); first = true;
                    foreach (var mr in Template.MassRoles)
                    {
                        if (!ax.Masses.TryGetValue(mr.Key, out var mp)) continue;
                        double m = left ? mp.L : mp.Right; if (m <= 0) continue;
                        if (!first) sb.Append(','); first = false;
                        sb.Append('"').Append(mr.Key).Append("\":{\"mass\":").Append(F(m)).Append(",\"at\":").Append(V(d.PartOrigin(ax, side, mr.Key)));
                        var own = mp.Inertia(left); // the part's own inertia about its centre of mass (kg m^2), when given
                        if (own.X > 0 || own.Y > 0 || own.Z > 0) sb.Append(",\"inertia\":[").Append(F(Math.Max(0, own.X))).Append(',').Append(F(Math.Max(0, own.Y))).Append(',').Append(F(Math.Max(0, own.Z))).Append(']');
                        sb.Append('}');
                    }
                    sb.Append("}}");
                }
                sb.Append('}');
            }
            sb.Append("],");
            // chassis: the chassis part and the lumps as one body, inertia about its own centre of mass (kg m^2)
            double cm = v.ChassisMass; var mom = v.ChassisCoG * v.ChassisMass;
            var lumps = (v.Lumps ?? new List<LumpMass>()).Where(l => l.Enabled && l.Mass > 0).ToList();
            foreach (var l in lumps) { cm += l.Mass; mom += l.Position * l.Mass; }
            var com = cm > 0 ? mom / cm : v.ChassisCoG;
            double ixx = v.ChassisIxx, iyy = v.ChassisIyy, izz = v.ChassisIzz;
            void Add(double m, Vec3 p) { var r = (p - com) / 1000.0; ixx += m * (r.Y * r.Y + r.Z * r.Z); iyy += m * (r.X * r.X + r.Z * r.Z); izz += m * (r.X * r.X + r.Y * r.Y); }
            Add(v.ChassisMass, v.ChassisCoG);
            foreach (var l in lumps) { ixx += l.Ixx; iyy += l.Iyy; izz += l.Izz; Add(l.Mass, l.Position); }
            sb.Append("\"chassis\":{\"mass\":").Append(F(cm)).Append(",\"com\":").Append(V(com)).Append(",\"inertia\":[").Append(F(ixx)).Append(',').Append(F(iyy)).Append(',').Append(F(izz)).Append("]},");
            var st = v.Steering; double rp = st.RackMmPerRev > 0 ? st.RackMmPerRev / 1000 / (2 * Math.PI) : 0.014;
            sb.Append("\"rackMass\":").Append(F(Math.Max(0.2, v.RackMass))).Append(",\"pinionMass\":").Append(F(Math.Max(0, st.PinionInertia) / (rp * rp))).Append(',');
            sb.Append("\"tyreWidth\":").Append(F(TyreWidthMm(v))).Append(',');
            sb.Append("\"wheelInertia\":").Append(F(v.Tyres.WheelInertia)).Append(',');
            var c = v.Compliance ?? new ComplianceSetup();
            sb.Append("\"compliance\":{\"pickupRadial\":").Append(F(c.PickupRadial)).Append(",\"pickupAxial\":").Append(F(c.PickupAxial)).Append(",\"ballJoint\":").Append(F(c.BallJoint))
              .Append(",\"rockerPivot\":").Append(F(c.RockerPivot)).Append(",\"toeLink\":").Append(F(c.ToeLink)).Append(",\"rod\":").Append(F(c.RodAxial)).Append(",\"rackMount\":").Append(F(c.RackMount)).Append(",\"damping\":").Append(F(c.BushingDamping)).Append("},");
            sb.Append("\"sim\":{\"dt\":").Append(F(mb.Dt)).Append(",\"collision\":\"").Append(mb.Collision ?? "envelope").Append("\",\"kappaRelax\":").Append(F(mb.KappaRelaxation)).Append("}}");
            return sb.ToString();
        }

        /// <summary>Section width (mm) from the lateral .tir file (WIDTH, m), else 190 mm.</summary>
        public static double TyreWidthMm(Vehicle v)
        {
            var t = v.Tyres?.FrontTirText ?? "";
            foreach (var line in t.Split('\n'))
            {
                var l = line.Trim(); if (!l.StartsWith("WIDTH", StringComparison.OrdinalIgnoreCase)) continue;
                var parts = l.Split('='); if (parts.Length < 2) continue;
                var num = parts[1].Split('$')[0].Trim();
                if (double.TryParse(num, NumberStyles.Float, CultureInfo.InvariantCulture, out var w) && w > 0.05 && w < 0.6) return w * 1000;
            }
            return 190;
        }
    }

    /// <summary>One run of the multibody engine: the summary (numbers and arrays) and the recorded channels.</summary>
    public sealed class ChronoResult
    {
        public string Type = "";
        public Dictionary<string, double> Numbers = new Dictionary<string, double>();
        public Dictionary<string, double[]> Arrays = new Dictionary<string, double[]>();
        public SimResult Channels = new SimResult();
        public bool Cancelled;
        public double WallSeconds;
        public double Num(string k) => Numbers.TryGetValue(k, out var v) ? v : double.NaN;
    }

    /// <summary>A multibody car (owns the native object). Not thread safe: one per thread.</summary>
    public sealed class ChronoCar : IDisposable
    {
        IntPtr ptr; public readonly VehicleModel Model; public readonly string Geometry;
        public ChronoCar(VehicleModel vm) : this(vm, vm) { }
        /// <summary>Geometry from one model and the packed force laws from another (diagnostics: e.g. a different wheel inertia split).</summary>
        public ChronoCar(VehicleModel geometryFrom, VehicleModel forceLawsFrom)
        {
            if (!ChronoEngine.Available) throw new InvalidOperationException(ChronoEngine.LastError);
            var vm = forceLawsFrom; Model = vm; Geometry = ChronoEngine.GeometryJson(geometryFrom);
            var blob = vm.PackNative();
            var err = new StringBuilder(2048);
            ptr = ChronoEngine.edc_car_create(blob, blob.Length, ChronoEngine.Utf8Z(Geometry), err, err.Capacity);
            if (ptr == IntPtr.Zero) throw new InvalidOperationException("Multibody car: " + err);
        }

        /// <summary>Bodies, joints, masses and degrees of freedom of the multibody model (JSON).</summary>
        public string Describe()
        {
            var buf = new byte[1 << 20]; int n = ChronoEngine.edc_car_describe(ptr, buf, buf.Length);
            return Encoding.UTF8.GetString(buf, 0, Math.Max(0, Math.Min(n - 1, buf.Length)));
        }

        /// <summary>Runs a manoeuvre (see native/chrono/README.md for the spec). progress: fraction, return false to cancel.
        /// live: called with the channel names and each recorded row while the run computes (on the engine's thread; it may block,
        /// e.g. to pace the run to the display); return false to cancel.</summary>
        public ChronoResult Run(string specJson, Func<double, bool> progress = null, string name = null, Func<string[], double[], bool> live = null)
        {
            var csv = Path.Combine(Path.GetTempPath(), "edc_" + Guid.NewGuid().ToString("N") + ".csv");
            var buf = new byte[8 << 20]; var err = new StringBuilder(4096);
            ChronoEngine.ProgressFn cb = progress == null ? null : (ChronoEngine.ProgressFn)((f, u) => progress(f) ? 0 : 1);
            string[] names = new string[0]; double[] row = new double[0];
            ChronoEngine.SampleFn scb = live == null ? null : (ChronoEngine.SampleFn)((p, n, nm, u) =>
            {
                try
                {
                    if (n != names.Length) { names = (Marshal.PtrToStringAnsi(nm) ?? "").Split('\n'); row = new double[n]; }
                    Marshal.Copy(p, row, 0, n);
                    return live(names, row) ? 0 : 1;
                }
                catch { return 1; }
            });
            var sw = System.Diagnostics.Stopwatch.StartNew();
            int rc = ChronoEngine.edc_run_live(ptr, ChronoEngine.Utf8Z(specJson), ChronoEngine.Utf8Z(csv), buf, buf.Length, out int need, err, err.Capacity, cb, scb, IntPtr.Zero);
            GC.KeepAlive(cb); GC.KeepAlive(scb);
            if (rc == 1) { try { File.Delete(csv); } catch { } throw new InvalidOperationException("Multibody run: " + err); }
            var res = new ChronoResult { Cancelled = rc == 2, WallSeconds = sw.Elapsed.TotalSeconds };
            int len = Array.IndexOf(buf, (byte)0); var js = Encoding.UTF8.GetString(buf, 0, len < 0 ? buf.Length : len);
            if (Json.Parse(js) is Dictionary<string, object> dict)
                foreach (var kv in dict)
                {
                    if (kv.Value is double dv) res.Numbers[kv.Key] = dv;
                    else if (kv.Value == null) res.Numbers[kv.Key] = double.NaN;
                    else if (kv.Value is string sv && kv.Key == "type") res.Type = sv;
                    else if (kv.Value is List<object> lst) res.Arrays[kv.Key] = lst.Select(o => o is double x ? x : double.NaN).ToArray();
                }
            if (File.Exists(csv)) { res.Channels = ReadCsv(csv); try { File.Delete(csv); } catch { } }
            res.Channels.Name = name ?? ("Multibody " + res.Type);
            foreach (var kv in res.Numbers) res.Channels.Scalars["mb_" + kv.Key] = kv.Value;
            res.Channels.Notes.Add("Engine: multibody (Project Chrono) - " + ChronoEngine.BuildInfo);
            return res;
        }

        /// <summary>Reads a CSV with a "name [unit]" header into channels.</summary>
        public static SimResult ReadCsv(string path)
        {
            var r = new SimResult(); var lines = File.ReadAllLines(path); if (lines.Length < 1) return r;
            var head = lines[0].Split(','); int n = lines.Length - 1;
            var names = new string[head.Length]; var cols = new double[head.Length][];
            for (int j = 0; j < head.Length; j++)
            {
                var h = head[j]; int b = h.LastIndexOf('['); string nm = b > 0 ? h.Substring(0, b).Trim() : h.Trim(); string un = b > 0 ? h.Substring(b + 1).TrimEnd(']', ' ') : "";
                names[j] = nm; cols[j] = new double[n]; r.Units[nm] = un;
            }
            for (int i = 0; i < n; i++)
            {
                var p = lines[i + 1].Split(',');
                for (int j = 0; j < head.Length && j < p.Length; j++)
                    cols[j][i] = p[j] == "nan" ? double.NaN : double.Parse(p[j], NumberStyles.Float, CultureInfo.InvariantCulture);
            }
            for (int j = 0; j < head.Length; j++) if (!r.Ch.ContainsKey(names[j])) r.Ch[names[j]] = cols[j];
            return r;
        }

        public void Dispose() { if (ptr != IntPtr.Zero) { ChronoEngine.edc_car_free(ptr); ptr = IntPtr.Zero; } GC.SuppressFinalize(this); }
        ~ChronoCar() { if (ptr != IntPtr.Zero) ChronoEngine.edc_car_free(ptr); }
    }
}
