// EastDynamics - bridge to the C++ simulation core (EastDynamicsCore.dll).
//
// The C# side still builds the vehicle (parts, kinematics tables, tyres, aero map, powertrain); the packed model is
// handed to the native core once, and from then on every time-domain inner loop runs in C++: the 15-DOF derivative,
// the RK4 step with road input, the model outputs, the path-following driver and the NMPC cost roll-outs (the NMPC's
// thousands of predictions per lap). The managed code remains as the reference implementation and the fallback when
// the library is missing or turned off (EASTDYNAMICS_ENGINE=managed, or Simulation > Engine in the app).
using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using System.Text;
using EastLap.Core;
using EastLap.Model;

namespace EastLap.Native
{
    public static class NativeCore
    {
        const string Dll = "EastDynamicsCore";
        public const int AbiVersion = 5, OutN = 129, DriverStateN = 7, NmpcParamsN = 20;

        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] static extern int ed_abi_version();
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] static extern IntPtr ed_build_info();
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern IntPtr ed_model_create(double[] blob, int n, StringBuilder err, int errlen);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern void ed_model_free(IntPtr m);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern void ed_model_set_wind(IntPtr m, double wx, double wy);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern void ed_derivative(IntPtr m, double[] x, ref Dynamics.Controls c, double[] dx, double[] o, double[] road4);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern void ed_derivative_env(IntPtr m, double[] x, ref Dynamics.Controls c, double[] dx, double[] o, double[] road4, double[] env);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern void ed_step_env(IntPtr m, IntPtr road, double[] env, int method, double[] hist, double dt, double[] x, ref Dynamics.Controls c, ref double distance);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern void ed_steps_env(IntPtr m, IntPtr road, double[] env, int method, double[] hist, double dt, int n, double[] x, ref Dynamics.Controls c, ref double distance);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern void ed_outputs_env(IntPtr m, IntPtr road, double[] env, double distance, double[] x, ref Dynamics.Controls c, double[] o);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern IntPtr ed_road_create(double[] zl, double[] zr, int n, double dx, double len);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern void ed_road_free(IntPtr r);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern void ed_step(IntPtr m, IntPtr road, double dt, double[] x, ref Dynamics.Controls c, ref double distance);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern void ed_steps(IntPtr m, IntPtr road, double dt, int n, double[] x, ref Dynamics.Controls c, ref double distance);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern void ed_outputs(IntPtr m, IntPtr road, double distance, double[] x, ref Dynamics.Controls c, double[] o);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern IntPtr ed_track_create(double[] s, double[] x, double[] y, double[] psi, double[] k, int n, double length, int closed);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern void ed_track_free(IntPtr t);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern IntPtr ed_driver_create(IntPtr m, IntPtr track, double[] vRef, double[] aRef, int n, double[] settings5);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern void ed_driver_free(IntPtr d);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern void ed_driver_set_scale(IntPtr d, double[] localScale, int n, double speedScale);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern void ed_driver_update(IntPtr d, double[] state, double[] x, double dt, out Dynamics.Controls c);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern double ed_driver_vref(IntPtr d, double s);
        [DllImport(Dll, CallingConvention = CallingConvention.Cdecl)] internal static extern double ed_nmpc_cost(IntPtr d, double[] p, double[] bandLo, double[] bandHi, int nBand, double[] x0, double[] drvState, double[] zz, int nz);

        static int probed; static bool loaded; static string info = "";
        /// <summary>The C++ core was found and has the expected interface.</summary>
        public static bool Loaded { get { Probe(); return loaded; } }
        /// <summary>Use the C++ core for new models (user setting; the environment variable EASTDYNAMICS_ENGINE=managed turns it off).</summary>
        public static bool Enabled = !string.Equals(Environment.GetEnvironmentVariable("EASTDYNAMICS_ENGINE"), "managed", StringComparison.OrdinalIgnoreCase);
        public static bool Active => Enabled && Loaded;
        /// <summary>Why the native core is not in use (empty when it is).</summary>
        public static string LastError = "";
        public static string Describe() => Active ? "C++ native core" + (info.Length > 0 ? " (" + info + ")" : "") : Loaded ? "C# managed engine (C++ core turned off)" : "C# managed engine (C++ core not found" + (LastError.Length > 0 ? ": " + LastError : "") + ")";

        static void Probe()
        {
            if (System.Threading.Interlocked.CompareExchange(ref probed, 1, 0) != 0) return;
            try
            {
                int v = ed_abi_version();
                if (v != AbiVersion) { LastError = $"EastDynamicsCore interface {v}, expected {AbiVersion}"; return; }
                try { info = Marshal.PtrToStringAnsi(ed_build_info()) ?? ""; } catch { }
                loaded = true;
            }
            catch (Exception ex) when (ex is DllNotFoundException || ex is EntryPointNotFoundException || ex is BadImageFormatException) { LastError = ex.GetType().Name + ": " + ex.Message; }
        }

        [ThreadStatic] static double[] outBuf;
        internal static double[] OutBuffer() => outBuf ?? (outBuf = new double[OutN]);
        [ThreadStatic] static double[] stBuf;
        internal static double[] StateBuffer() => stBuf ?? (stBuf = new double[DriverStateN]);

        /// <summary>Copies a packed native output block into a ModelOut (same field order as native/src/model.hpp, namespace O).</summary>
        internal static void UnpackOut(double[] b, Dynamics.ModelOut o)
        {
            o.Ax = b[0]; o.Ay = b[1]; o.Beta = b[2]; o.Drag = b[3]; o.Down = b[4]; o.PowerMech = b[5]; o.PowerElec = b[6]; o.LltdFront = b[7]; o.YawMoment = b[8]; o.FxTotal = b[9]; o.FyTotal = b[10];
            o.FrontRH = b[11]; o.RearRH = b[12]; o.ClA = b[13]; o.CdA = b[14]; o.AeroFront = b[15];
            Array.Copy(b, 16, o.Fz, 0, 4); Array.Copy(b, 20, o.Fx, 0, 4); Array.Copy(b, 24, o.Fy, 0, 4); Array.Copy(b, 28, o.Mz, 0, 4);
            Array.Copy(b, 32, o.Alpha, 0, 4); Array.Copy(b, 36, o.Kappa, 0, 4); Array.Copy(b, 40, o.Camber, 0, 4); Array.Copy(b, 44, o.Steer, 0, 4);
            Array.Copy(b, 48, o.Travel, 0, 4); Array.Copy(b, 52, o.TravelRate, 0, 4); Array.Copy(b, 56, o.Jack, 0, 4); Array.Copy(b, 60, o.SuspForce, 0, 4);
            Array.Copy(b, 64, o.DriveT, 0, 4); Array.Copy(b, 68, o.BrakeT, 0, 4); Array.Copy(b, 72, o.FxBody, 0, 4); Array.Copy(b, 76, o.FyBody, 0, 4);
            Array.Copy(b, 80, o.ElemLen, 0, 4); Array.Copy(b, 84, o.ElemVel, 0, 4); Array.Copy(b, 88, o.ElemForce, 0, 4); Array.Copy(b, 92, o.DamperForce, 0, 4);
            Array.Copy(b, 96, o.RockerTheta, 0, 4);
            o.Rack = b[100]; o.RackForce = b[101]; o.SteeringTorque = b[102];
            Array.Copy(b, 103, o.CompSteer, 0, 4); Array.Copy(b, 107, o.CompCamber, 0, 4); Array.Copy(b, 111, o.RoadMu, 0, 4);
            o.Grade = b[115]; o.Bank = b[116]; o.TvDelta = b[117]; o.YawRateRef = b[118]; o.AssistTorque = b[119]; o.PressureF = b[120]; o.PressureR = b[121];
            o.SideForce = b[122]; o.AeroYawMoment = b[123]; o.AeroRollMoment = b[124]; Array.Copy(b, 125, o.BrakePower, 0, 4);
        }

        // ------------------------------------------------------------------ expressions -> prefix trees for the native evaluator
        static readonly string[] Fns = Expr.Functions;
        static readonly Dictionary<string, int> BinOps = new Dictionary<string, int> { { "+", 0 }, { "-", 1 }, { "*", 2 }, { "/", 3 }, { "%", 4 }, { "**", 5 }, { "<", 6 }, { "<=", 7 }, { ">", 8 }, { ">=", 9 }, { "==", 10 }, { "!=", 11 }, { "&&", 12 }, { "||", 13 } };
        /// <summary>Variable slots of sourced inputs: v (the input variable, km/h), hf, hr (mm), yaw (deg).</summary>
        static int VarIndex(string name) => name == "v" || name == "x" || name == "T" || name == "Fz" || name == "t" || name == "s" ? 0 : name == "hf" || name == "n" ? 1 : name == "hr" ? 2 : name == "yaw" ? 3 : -1;

        internal static double[] CompileExpr(Expr e)
        {
            if (e == null) return new double[0];
            var code = new List<double>(); Emit(e.Root, code); return code.ToArray();
        }
        static void Emit(ExprNode n, List<double> c)
        {
            int at = c.Count;
            switch (n)
            {
                case NumNode k: c.Add(0); c.Add(3); c.Add(k.V); return;
                case IdentNode id:
                    {
                        double? konst = id.Name == "pi" ? Math.PI : id.Name == "e" ? Math.E : id.Name == "true" ? 1 : id.Name == "false" ? 0 : (double?)null;
                        if (konst.HasValue) { c.Add(0); c.Add(3); c.Add(konst.Value); } else { c.Add(1); c.Add(3); c.Add(VarIndex(id.Name)); }
                        return;
                    }
                case UnaryNode u: c.Add(2); c.Add(0); c.Add(u.Op == "-" ? 0 : u.Op == "!" ? 1 : 2); Emit(u.A, c); break;
                case BinaryNode b: c.Add(3); c.Add(0); c.Add(BinOps.TryGetValue(b.Op, out var op) ? op : 99); Emit(b.A, c); Emit(b.B, c); break;
                case CallNode call: c.Add(4); c.Add(0); c.Add(Array.IndexOf(Fns, call.Name)); c.Add(call.Args.Count); foreach (var a in call.Args) Emit(a, c); break;
                case CondNode cn: c.Add(5); c.Add(0); c.Add(cn.Else != null ? 1 : 0); Emit(cn.Cond, c); Emit(cn.Then, c); if (cn.Else != null) Emit(cn.Else, c); break;
                default: c.Add(0); c.Add(3); c.Add(double.NaN); return;
            }
            c[at + 1] = c.Count - at;
        }

        internal static void WriteSource(List<double> b, int id, ParamSource s)
        {
            // id, mode, active, interpolation, extrapolation, input gain / offset, output gain / offset, coefficient,
            // 1-D table (n, x, y), spline second derivatives (m), 2-D table (rows, row values, z), expression (prefix code)
            var rec = new List<double> { id, (int)s.Mode, s.Active ? 1 : 0, (int)s.Interp, (int)s.Extrap, s.InGain, s.InOffset, s.OutGain, s.OutOffset, s.Coefficient };
            bool map = s.Mode == SourceMode.Map1D && s.Active, map2 = s.Mode == SourceMode.Map2D && s.Active;
            var xs = map || map2 ? s.X : new double[0]; var ys = map ? s.Y : new double[0];
            rec.Add(xs.Length); rec.AddRange(xs); rec.AddRange(map ? ys : new double[xs.Length]);
            var M = map ? s.SplineM() : new double[0]; rec.Add(M.Length); rec.AddRange(M);
            var rows = map2 ? s.Rows : new double[0]; rec.Add(rows.Length); rec.AddRange(rows); var z = map2 ? s.Z : new double[0]; rec.Add(z.Length); rec.AddRange(z);
            var code = s.Mode == SourceMode.Expression ? CompileExpr(s.CompiledExpr) : new double[0];
            rec.Add(code.Length); rec.AddRange(code);
            Record(b, 11, rec);
        }

        internal static void Record(List<double> b, int tag, IList<double> payload) { b.Add(tag); b.Add(payload.Count); b.AddRange(payload); }
        internal static void Curve(List<double> b, int id, double[] x, double[] y)
        {
            int n = x == null || y == null ? 0 : Math.Min(x.Length, y.Length);
            var rec = new List<double>(2 + 2 * n) { id, n }; for (int i = 0; i < n; i++) rec.Add(x[i]); for (int i = 0; i < n; i++) rec.Add(y[i]);
            Record(b, 3, rec);
        }
        internal static void V3(List<double> l, Vec3 v) { l.Add(v.X); l.Add(v.Y); l.Add(v.Z); }
    }

    /// <summary>Owned pointer to a native object.</summary>
    public sealed class NativeHandle : SafeHandle
    {
        readonly Action<IntPtr> free;
        public NativeHandle(IntPtr p, Action<IntPtr> free) : base(IntPtr.Zero, true) { SetHandle(p); this.free = free; }
        public override bool IsInvalid => handle == IntPtr.Zero;
        protected override bool ReleaseHandle() { try { free?.Invoke(handle); } catch { } return true; }
        public IntPtr Ptr => handle;
    }
}
