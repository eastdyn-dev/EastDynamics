// EastDynamics - time integration (RK4), channel recording and road roughness (ISO 8608).
using System;
using System.Collections.Generic;
using System.Linq;
using EastLap.Core;
using EastLap.Native;

namespace EastLap.Dynamics
{
    public sealed class SimResult
    {
        public string Name = "Run";
        /// <summary>Id in the results library (empty = not stored).</summary>
        public string RunId = "";
        public Dictionary<string, double[]> Ch = new Dictionary<string, double[]>();
        public Dictionary<string, string> Units = new Dictionary<string, string>();
        public Dictionary<string, double> Scalars = new Dictionary<string, double>();
        public List<string> Notes = new List<string>();
        public double[] this[string k] => Ch.TryGetValue(k, out var v) ? v : null;
        public int Length => Ch.Count == 0 ? 0 : Ch.Values.First().Length;
        public IEnumerable<string> Names => Ch.Keys;
    }

    public sealed class Recorder
    {
        readonly Dictionary<string, List<double>> d = new Dictionary<string, List<double>>();
        readonly Dictionary<string, string> u = new Dictionary<string, string>();
        public void Add(string k, double v, string unit = "") { if (!d.TryGetValue(k, out var l)) { l = new List<double>(); d[k] = l; u[k] = unit; } l.Add(v); }
        public SimResult ToResult(string name)
        {
            var r = new SimResult { Name = name }; int n = d.Count == 0 ? 0 : d.Values.Min(l => l.Count);
            foreach (var kv in d) { r.Ch[kv.Key] = kv.Value.Take(n).ToArray(); r.Units[kv.Key] = u[kv.Key]; }
            return r;
        }
    }

    public sealed class RoadProfile
    {
        readonly double[] zl, zr; readonly double dx; readonly double len;
        public static readonly double[] ClassGd = { 0, 16e-6, 64e-6, 256e-6 };
        public RoadProfile(int roadClass, double length, int seed, double dx = 0.02)
        {
            this.dx = dx; len = Math.Max(10, length + 10); int n = (int)(len / dx) + 2; zl = new double[n]; zr = new double[n];
            if (roadClass <= 0) return;
            var rng = new Random(seed); double gd0 = ClassGd[Math.Min(3, roadClass)], n0 = 0.1;
            int K = 160; double nmin = 0.02, nmax = 8.0;
            for (int k = 0; k < K; k++)
            {
                double nk = nmin * Math.Pow(nmax / nmin, (k + 0.5) / K), dn = nk * (Math.Pow(nmax / nmin, 1.0 / K) - 1);
                double A = Math.Sqrt(2 * gd0 * Math.Pow(nk / n0, -2) * dn);
                double phL = rng.NextDouble() * 2 * Math.PI, phR = nk < 0.15 ? phL : rng.NextDouble() * 2 * Math.PI; // long waves correlated L/R
                for (int i = 0; i < n; i++) { double x = i * dx; zl[i] += A * Math.Cos(2 * Math.PI * nk * x + phL); zr[i] += A * Math.Cos(2 * Math.PI * nk * x + phR); }
            }
        }
        /// <summary>The left and right wheel-track profiles (m) at spacing Dx (m), for the multibody engine's road.</summary>
        public double[] Left => zl; public double[] Right => zr; public double Dx => dx;
        NativeHandle native; readonly object nativeLock = new object();
        /// <summary>The profile in the C++ core (created on first use).</summary>
        internal IntPtr NativePtr()
        {
            if (native != null) return native.Ptr;
            lock (nativeLock)
            {
                if (native == null) { var p = NativeCore.ed_road_create(zl, zr, zl.Length, dx, len); if (p == IntPtr.Zero) return IntPtr.Zero; native = new NativeHandle(p, NativeCore.ed_road_free); }
                return native.Ptr;
            }
        }
        public double Height(bool left, double s)
        {
            s = s % len; if (s < 0) s += len; double f = s / dx; int i = (int)f; double t = f - i; var a = left ? zl : zr;
            if (i + 1 >= a.Length) return a[a.Length - 1]; return a[i] + (a[i + 1] - a[i]) * t;
        }
    }

    /// <summary>The road along a run: grade and banking (from the track's elevation and bank columns, or the constant grade and
    /// bank of the conditions), the road friction map, and the wind profile. Fills the RoadEnv the model reads at every step.</summary>
    public sealed class Course
    {
        public Track Track; public Model.Conditions Cond; public bool TrackGeom; public double HalfTrack = 0.6;
        public double ConstGrade, ConstBank, BaseMu = 1;
        /// <summary>The course for a run on track t (null: an open-loop event on the flat ground along +x), or null when the road
        /// is flat, the friction 1 and the wind constant.</summary>
        public static Course For(Model.SimSettings s, Track t = null, VehicleModel m = null)
        {
            var c = s?.Cond; if (c == null) return null;
            bool geom = t != null && c.UseTrackElevation && (t.Z != null || t.Bank != null);
            if (!geom && !c.RoadActive) return null;
            var k = new Course { Track = t, Cond = c, TrackGeom = geom, ConstGrade = Math.Atan(c.RoadGradePct / 100), ConstBank = c.RoadBankDeg * Geo.Deg, BaseMu = c.RoadMu <= 0 ? 1 : c.RoadMu };
            if (m != null) k.HalfTrack = 0.5 * (m.Yc[0] - m.Yc[1]);
            return k;
        }
        public bool Fill(RoadEnv e, double t, double dist, double[] x, ref double sGuess)
        {
            e.Active = true; double s = dist, n = 0;
            bool needS = Track != null && (TrackGeom || Cond.FrictionMap.Active);
            if (needS)
            {
                if (double.IsNaN(sGuess)) Track.Project(x[S.X], x[S.Y], Track.Length / 2, Track.Length, out s, out n);
                else Track.Project(x[S.X], x[S.Y], sGuess, 25, out s, out n);
                sGuess = s;
            }
            if (TrackGeom) { e.Grade = Track.GradeAt(s); e.Bank = Track.BankAt(s); e.Heading = Track.PsiAt(s); }
            else { e.Grade = ConstGrade; e.Bank = ConstBank; e.Heading = 0; }
            if (Cond.FrictionMap.Active)
            {
                double psi = x[S.Psi] - e.Heading, cy = Math.Cos(psi);
                for (int i = 0; i < 4; i++)
                {
                    double ni = n + (i % 2 == 0 ? HalfTrack : -HalfTrack) * cy;
                    e.Mu[i] = BaseMu * Cond.FrictionMap.Eval(1, "s", s, k => k == "n" ? ni : double.NaN, "n");
                }
            }
            else for (int i = 0; i < 4; i++) e.Mu[i] = BaseMu;
            e.WindSet = Cond.WindSpeedSource.Active || Cond.WindDirSource.Active;
            if (e.WindSet)
            {
                Func<string, double> vars = k => k == "s" ? dist : k == "t" ? t : double.NaN;
                double w = Cond.WindSpeedSource.Eval(Cond.WindKmh, "t", t, vars) / 3.6, a = Cond.WindDirSource.Eval(Cond.WindFromDeg, "t", t, vars) * Geo.Deg;
                e.WindX = -w * Math.Cos(a); e.WindY = -w * Math.Sin(a);
            }
            return true;
        }
    }

    /// <summary>Things a run's script and imported channels do at every step (see Analysis/RunScript.cs).</summary>
    public interface IRunHooks
    {
        /// <summary>Before the step: may change the controls; return false to stop the run.</summary>
        bool Before(Simulator sim, double[] x, ref Controls c);
        /// <summary>After the step (the state is the new one).</summary>
        void After(Simulator sim, double[] x, Controls c);
    }

    public sealed class Simulator
    {
        public readonly VehicleModel M; public double Dt;
        public RoadProfile Road;
        readonly double[] k1 = new double[S.N], k2 = new double[S.N], k3 = new double[S.N], k4 = new double[S.N], tmp = new double[S.N];
        public double Distance; // travelled distance (m) for road input
        /// <summary>Time since the start of the run (s), advanced by every step.</summary>
        public double Time;
        /// <summary>The integration method (from the simulation settings) and the road course (null = flat).</summary>
        public Model.IntegratorKind Method; public Course Course; public IRunHooks Hooks;
        /// <summary>Set by a script event (STOP) or by the hooks: the run should end.</summary>
        public bool StopRequested; public string StopReason = "";
        readonly RoadEnv env = new RoadEnv(); readonly double[] envBuf = new double[RoadEnv.N]; readonly double[] hist = new double[S.N + 1]; double sGuess = double.NaN; bool histOk;
        /// <summary>The road under the car at the last step (null when flat).</summary>
        public RoadEnv Env => Course != null ? env : null;
        /// <summary>A simulator with RK4 on flat ground (what the envelope, the NMPC's predictions and the quasi-static tools use);
        /// ForRun turns on the run settings: the chosen integrator and the road course.</summary>
        public Simulator(VehicleModel m, double dt) { M = m; Dt = dt; Method = Model.IntegratorKind.RungeKutta4; }
        /// <summary>The simulation settings' integrator and the road (grade, banking, friction, wind profile; on track t if given).</summary>
        public Simulator ForRun(Track t = null)
        {
            Method = M.Sim?.Integrator ?? Model.IntegratorKind.RungeKutta4; Course = Course.For(M.Sim, t, M);
            var sc = Analysis.RunScript.For(M); Hooks = sc; Analysis.RunScript.Last = sc; Analysis.RunScript.LastSim = this;
            return this;
        }
        /// <summary>The state array of the latest step (the run's final state once it has ended).</summary>
        public double[] LastX;
        /// <summary>The controls the latest step used after the run hooks (script events, imported channels) changed them.</summary>
        public Controls Applied; public bool HasApplied;
        /// <summary>The controls the model is really running on: the caller's, or the hooks' version of them.</summary>
        public Controls Effective(Controls c) => Hooks != null && HasApplied ? Applied : c;

        void Road4(double dist, double[] r)
        {
            if (Road == null) { r[0] = r[1] = r[2] = r[3] = 0; return; }
            double wb = M.XFront - M.XRear;
            r[0] = Road.Height(true, dist + wb); r[1] = Road.Height(false, dist + wb); r[2] = Road.Height(true, dist); r[3] = Road.Height(false, dist);
        }
        bool FillEnv(double[] x) { if (Course == null) return false; Course.Fill(env, Time, Distance, x, ref sGuess); env.Pack(envBuf); return true; }

        public void Step(double[] x, Controls c)
        {
            LastX = x;
            if (Hooks != null) { if (!Hooks.Before(this, x, ref c)) StopRequested = true; Applied = c; HasApplied = true; }
            bool envOn = FillEnv(x);
            var nh = M.NativeModel;
            if (nh != null && x.Length >= S.N)
            {
                NativeCore.ed_step_env(nh.Ptr, Road != null ? Road.NativePtr() : IntPtr.Zero, envOn ? envBuf : null, (int)Method, hist, Dt, x, ref c, ref Distance);
                GC.KeepAlive(nh); GC.KeepAlive(Road);
            }
            else StepManaged(x, c, envOn ? env : null);
            Time += Dt;
            Hooks?.After(this, x, c);
        }

        void StepManaged(double[] x, Controls c, RoadEnv e)
        {
            var r = new double[4]; double u0 = x[S.U];
            Road4(Distance, r); M.Derivative(x, c, k1, null, r[0], r[1], r[2], r[3], e);
            switch (Method)
            {
                case Model.IntegratorKind.RungeKutta2:
                    for (int i = 0; i < S.N; i++) tmp[i] = x[i] + Dt * k1[i];
                    Road4(Distance + Dt * x[S.U], r); M.Derivative(tmp, c, k2, null, r[0], r[1], r[2], r[3], e);
                    for (int i = 0; i < S.N; i++) x[i] += 0.5 * Dt * (k1[i] + k2[i]);
                    break;
                case Model.IntegratorKind.Euler: for (int i = 0; i < S.N; i++) x[i] += Dt * k1[i]; break;
                case Model.IntegratorKind.AdamsBashforth2:
                case Model.IntegratorKind.AdamsMoulton2:
                    {
                        bool have = histOk;
                        for (int i = 0; i < S.N; i++) tmp[i] = x[i] + Dt * (have ? 1.5 * k1[i] - 0.5 * hist[1 + i] : k1[i]);
                        if (Method == Model.IntegratorKind.AdamsMoulton2)
                        {
                            Road4(Distance + Dt * x[S.U], r); M.Derivative(tmp, c, k2, null, r[0], r[1], r[2], r[3], e);
                            for (int i = 0; i < S.N; i++) tmp[i] = x[i] + 0.5 * Dt * (k1[i] + k2[i]);
                        }
                        for (int i = 0; i < S.N; i++) { x[i] = tmp[i]; hist[1 + i] = k1[i]; }
                        hist[0] = 1; histOk = true;
                        break;
                    }
                default:
                    for (int i = 0; i < S.N; i++) tmp[i] = x[i] + 0.5 * Dt * k1[i];
                    Road4(Distance + 0.5 * Dt * x[S.U], r); M.Derivative(tmp, c, k2, null, r[0], r[1], r[2], r[3], e);
                    for (int i = 0; i < S.N; i++) tmp[i] = x[i] + 0.5 * Dt * k2[i];
                    M.Derivative(tmp, c, k3, null, r[0], r[1], r[2], r[3], e);
                    for (int i = 0; i < S.N; i++) tmp[i] = x[i] + Dt * k3[i];
                    Road4(Distance + Dt * x[S.U], r); M.Derivative(tmp, c, k4, null, r[0], r[1], r[2], r[3], e);
                    for (int i = 0; i < S.N; i++) x[i] += Dt / 6.0 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
                    break;
            }
            Distance += 0.5 * (u0 + x[S.U]) * Dt;
        }

        /// <summary>n steps with fixed controls (no outputs): one native call when nothing per-step is attached.</summary>
        public void Steps(double[] x, Controls c, int n)
        {
            var nh = M.NativeModel;
            if (nh != null && x.Length >= S.N && Hooks == null && Course == null)
            {
                NativeCore.ed_steps_env(nh.Ptr, Road != null ? Road.NativePtr() : IntPtr.Zero, null, (int)Method, hist, Dt, n, x, ref c, ref Distance);
                GC.KeepAlive(nh); GC.KeepAlive(Road); Time += n * Dt; return;
            }
            for (int i = 0; i < n; i++) Step(x, c);
        }

        public ModelOut Outputs(double[] x, Controls c)
        {
            c = Effective(c);
            bool envOn = Course != null; if (envOn) env.Pack(envBuf);
            var nh = M.NativeModel;
            if (nh != null && x.Length >= S.N)
            {
                var ob = NativeCore.OutBuffer(); var on = new ModelOut();
                NativeCore.ed_outputs_env(nh.Ptr, Road != null ? Road.NativePtr() : IntPtr.Zero, envOn ? envBuf : null, Distance, x, ref c, ob);
                GC.KeepAlive(nh); GC.KeepAlive(Road); NativeCore.UnpackOut(ob, on); return on;
            }
            var o = new ModelOut(); var d = new double[S.N]; var r = new double[4]; Road4(Distance, r);
            M.Derivative(x, c, d, o, r[0], r[1], r[2], r[3], envOn ? env : null); return o;
        }

        public static readonly string[] Corners = { "FL", "FR", "RL", "RR" };
        // channel names per corner, built once (Record runs every logged sample)
        static string[] Names(string p) => Corners.Select(k => p + k).ToArray();
        static readonly string[] nFz = Names("Fz_"), nFx = Names("Fx_"), nFy = Names("Fy_"), nMz = Names("Mz_"), nSa = Names("slip_angle_"), nSr = Names("slip_ratio_"), nCam = Names("camber_"),
            nWs = Names("wheel_steer_"), nTr = Names("travel_"), nTrr = Names("travel_rate_"), nJk = Names("jacking_"), nDt = Names("drive_torque_"), nBt = Names("brake_torque_"),
            nMu = Names("mu_used_"), nFxb = Names("FxBody_"), nFyb = Names("FyBody_"), nWsp = Names("wheel_speed_"),
            nTb = Names("disc_temp_"), nBp = Names("brake_power_"), nCs = Names("compliance_steer_"), nCc = Names("compliance_camber_"), nRm = Names("road_mu_");
        static string[] ElemNames(string el) => new[] { el + "_length", el + "_velocity", el + "_force", el + "_damper_force", el + "_position" };
        static readonly System.Collections.Concurrent.ConcurrentDictionary<string, string[]> elemCache = new System.Collections.Concurrent.ConcurrentDictionary<string, string[]>();

        public static void Record(Recorder rec, double t, double[] x, Controls c, ModelOut o, VehicleModel m, double s = double.NaN, double n = double.NaN)
        {
            rec.Add("time", t, "s"); rec.Add("x", x[S.X], "m"); rec.Add("y", x[S.Y], "m"); rec.Add("heading", x[S.Psi] * Geo.Rad, "deg");
            rec.Add("speed", x[S.U], "m/s"); rec.Add("speed_kmh", x[S.U] * 3.6, "km/h"); rec.Add("lateral_velocity", x[S.V], "m/s");
            rec.Add("yaw_rate", x[S.R] * Geo.Rad, "deg/s"); rec.Add("ax", o.Ax / Geo.G, "g"); rec.Add("ay", o.Ay / Geo.G, "g"); rec.Add("body_slip", o.Beta * Geo.Rad, "deg");
            rec.Add("roll", x[S.Phi] * Geo.Rad, "deg"); rec.Add("pitch", x[S.Theta] * Geo.Rad, "deg"); rec.Add("heave", x[S.Z] * 1000, "mm");
            rec.Add("roll_rate", x[S.P] * Geo.Rad, "deg/s"); rec.Add("pitch_rate", x[S.Q] * Geo.Rad, "deg/s");
            rec.Add("rack", o.Rack, "mm"); rec.Add("rack_command", Stats.Clamp(c.Rack, -m.RackCommandLimit, m.RackCommandLimit), "mm"); rec.Add("rack_compliance", o.Rack - Stats.Clamp(c.Rack, -m.MaxRack, m.MaxRack), "mm");
            rec.Add("rack_force", o.RackForce, "N"); rec.Add("steering_torque", o.SteeringTorque, "Nm"); rec.Add("steer", 0.5 * (o.Steer[0] + o.Steer[1]) * Geo.Rad, "deg"); rec.Add("throttle", c.Throttle, "-"); rec.Add("brake", c.Brake, "-");
            // driver / logger style channels (what a data logger on the real car records)
            var vs = m.Veh.Steering; rec.Add("steering_wheel", vs.RackMmPerRev > 0 ? Stats.Clamp(c.Rack, -m.RackCommandLimit, m.RackCommandLimit) / vs.RackMmPerRev * 360 : 0, "deg");
            rec.Add("throttle_pos", 100 * Stats.Clamp(c.Throttle, 0, 1), "%"); rec.Add("brake_pos", 100 * Stats.Clamp(c.Brake, 0, 1), "%"); rec.Add("brake_pressure", Stats.Clamp(c.Brake, 0, 1) * m.Veh.Brakes.MaxLinePressureBar, "bar");
            { double om = 0; int nd = 0; for (int i = 0; i < 4; i++) if (m.Driven[i]) { om += Math.Abs(x[S.Om + i]); nd++; } rec.Add("motor_rpm", m.MotorRpm(om / Math.Max(1, nd)), "rpm"); }
            { double wb = m.XFront - m.XRear, u = Math.Max(Math.Abs(x[S.U]), 1); rec.Add("understeer_angle", (Math.Abs(0.5 * (o.Steer[0] + o.Steer[1])) - Math.Abs(wb * x[S.R] / u)) * Geo.Rad, "deg"); } // understeer angle: + = more steer than the kinematic (Ackermann) angle
            { double pack = m.Veh.Powertrain.PackEnergyKwh(); rec.Add("state_of_charge", pack > 0 ? 100 * (1 - x[S.Energy] / 3.6e6 / pack) : double.NaN, "%"); }
            if (!double.IsNaN(s)) { rec.Add("distance", s, "m"); rec.Add("lateral_offset", n, "m"); }
            for (int i = 0; i < 4; i++)
            {
                rec.Add(nFz[i], o.Fz[i], "N"); rec.Add(nFx[i], o.Fx[i], "N"); rec.Add(nFy[i], o.Fy[i], "N"); rec.Add(nMz[i], o.Mz[i], "Nm");
                rec.Add(nSa[i], o.Alpha[i] * Geo.Rad, "deg"); rec.Add(nSr[i], o.Kappa[i], "-"); rec.Add(nCam[i], o.Camber[i] * Geo.Rad, "deg");
                rec.Add(nWs[i], o.Steer[i] * Geo.Rad, "deg"); rec.Add(nTr[i], o.Travel[i] * 1000, "mm"); rec.Add(nTrr[i], o.TravelRate[i], "m/s");
                rec.Add(nJk[i], o.Jack[i], "N"); rec.Add(nDt[i], o.DriveT[i], "Nm"); rec.Add(nBt[i], o.BrakeT[i], "Nm");
                double mu = o.Fz[i] > 10 ? Math.Sqrt(o.Fx[i] * o.Fx[i] + o.Fy[i] * o.Fy[i]) / o.Fz[i] : 0; rec.Add(nMu[i], mu, "-");
                rec.Add(nFxb[i], o.FxBody[i], "N"); rec.Add(nFyb[i], o.FyBody[i], "N");
                rec.Add(nWsp[i], x[S.Om + i] * m.Rw[i] * 3.6, "km/h");
            }
            bool c0 = m.T.Rockers[0] != null && m.T.Rockers[0].Corner, c1 = m.T.Rockers[1] != null && m.T.Rockers[1].Corner;
            string[] el = { c0 ? "front_left_spring" : "front_heave", c0 ? "front_right_spring" : "front_roll", c1 ? "rear_left_spring" : "rear_heave", c1 ? "rear_right_spring" : "rear_roll" };
            for (int e = 0; e < 4; e++)
            {
                var nm = elemCache.GetOrAdd(el[e], ElemNames);
                rec.Add(nm[0], o.ElemLen[e], "mm"); rec.Add(nm[1], o.ElemVel[e], "m/s");
                rec.Add(nm[2], o.ElemForce[e], "N"); rec.Add(nm[3], o.DamperForce[e], "N");
                rec.Add(nm[4], m.StaticElementLength(e) - o.ElemLen[e], "mm"); // + = compression (bump) from the design pose
            }
            rec.Add("lltd_front", o.LltdFront, "-"); rec.Add("yaw_moment", o.YawMoment, "Nm"); rec.Add("yaw_accel", o.YawMoment / m.Izz * Geo.Rad, "deg/s2");
            rec.Add("Cn", o.YawMoment / (m.M * Geo.G * Math.Max(0.5, m.XFront - m.XRear)), "-"); rec.Add("power_mech", o.PowerMech / 1000, "kW"); rec.Add("power_elec", o.PowerElec / 1000, "kW");
            rec.Add("energy", x[S.Energy] / 3.6e6, "kWh"); rec.Add("drag", o.Drag, "N"); rec.Add("downforce", o.Down, "N");
            rec.Add("ride_height_front", o.FrontRH, "mm"); rec.Add("ride_height_rear", o.RearRH, "mm");
            // vehicle model depth, road and environment
            if (m.BrakeThermal) for (int i = 0; i < 4; i++) rec.Add(nTb[i], x[S.Tb + i], "degC");
            if (m.BrakeThermal || m.BrakeHyd) for (int i = 0; i < 4; i++) rec.Add(nBp[i], o.BrakePower[i] / 1000, "kW");
            rec.Add("brake_pressure_front", o.PressureF, "bar"); rec.Add("brake_pressure_rear", o.PressureR, "bar");
            if (m.CompOn) for (int i = 0; i < 4; i++) { rec.Add(nCs[i], o.CompSteer[i] * Geo.Rad, "deg"); rec.Add(nCc[i], o.CompCamber[i] * Geo.Rad, "deg"); }
            if (o.Grade != 0 || o.Bank != 0 || o.RoadMu.Any(q => q != 1)) { rec.Add("road_grade", o.Grade * Geo.Rad, "deg"); rec.Add("road_bank", o.Bank * Geo.Rad, "deg"); for (int i = 0; i < 4; i++) rec.Add(nRm[i], o.RoadMu[i], "-"); }
            if (m.TvOn) { rec.Add("tv_torque_delta", o.TvDelta, "Nm"); rec.Add("yaw_rate_reference", o.YawRateRef * Geo.Rad, "deg/s"); }
            if (m.AssistOn) rec.Add("steering_assist_torque", o.AssistTorque, "Nm");
            if (m.TwistOn) rec.Add("chassis_twist", x[S.Tw] * Geo.Rad, "deg");
            if (m.AeroSideOn) { rec.Add("aero_side_force", o.SideForce, "N"); rec.Add("aero_yaw_moment", o.AeroYawMoment, "Nm"); rec.Add("aero_roll_moment", o.AeroRollMoment, "Nm"); }
            if (c.SteerByTorque > 0.5) { rec.Add("steering_wheel_torque", c.SteerTorque, "Nm"); rec.Add("steering_wheel_free", vs.RackMmPerRev > 0 ? x[S.Sw] / vs.RackMmPerRev * 360 : 0, "deg"); }
            rec.Add("ride_height_change_front", o.FrontRH - m.AeroRefFront, "mm"); rec.Add("ride_height_change_rear", o.RearRH - m.AeroRefRear, "mm"); rec.Add("ClA", o.ClA, "m2"); rec.Add("CdA", o.CdA, "m2"); rec.Add("aero_balance_front", 100 * o.AeroFront, "%");
        }
    }
}
