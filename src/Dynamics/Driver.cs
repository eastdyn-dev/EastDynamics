// EastDynamics - path- and speed-following driver for the 15-DOF lap (the NMPC's base policy).
using System;
using EastLap.Core;
using EastLap.Native;

namespace EastLap.Dynamics
{
    public sealed class PathDriver
    {
        readonly Track path; readonly double[] vRef, aRef; readonly VehicleModel m; readonly Model.SimSettings set;
        public double CurS, CurN, HeadingErr; double sGuess, yawInt, rackPrev, speedInt;
        public double SpeedScale = 1; public double[] LocalScale;
        readonly double wheelbase;

        public PathDriver(VehicleModel model, Track path, double[] vRef, double[] aRef, Model.SimSettings s)
        {
            m = model; this.path = path; this.vRef = vRef; this.aRef = aRef; set = s; wheelbase = m.XFront - m.XRear;
            LocalScale = new double[path.N]; for (int i = 0; i < path.N; i++) LocalScale[i] = 1;
            var mh = m.NativeModel;
            if (mh != null && vRef != null && aRef != null && vRef.Length == path.N && aRef.Length == path.N)
            {
                var th = path.NativeHandle();
                if (th != null)
                {
                    var p = NativeCore.ed_driver_create(mh.Ptr, th.Ptr, vRef, aRef, path.N, new[] { s.DriverPreviewTime, s.DriverLateralGain, s.DriverHeadingGain, s.DriverSpeedGain, s.DriverYawRateGain });
                    if (p != IntPtr.Zero) native = new NativeHandle(p, NativeCore.ed_driver_free);
                }
            }
        }
        /// <summary>The driver in the C++ core (shares the model and path; its controller state stays here, so clones are independent).</summary>
        NativeHandle native;
        internal IntPtr NativePtr => native != null ? native.Ptr : IntPtr.Zero;
        internal void PackState(double[] st) { st[0] = sGuess; st[1] = yawInt; st[2] = rackPrev; st[3] = speedInt; st[4] = CurS; st[5] = CurN; st[6] = HeadingErr; }
        void UnpackState(double[] st) { sGuess = st[0]; yawInt = st[1]; rackPrev = st[2]; speedInt = st[3]; CurS = st[4]; CurN = st[5]; HeadingErr = st[6]; }
        /// <summary>Sends the local and global speed scales to the native driver (called at Reset, after LapSim relieved the plan).</summary>
        internal void SyncScale() { if (native != null) { NativeCore.ed_driver_set_scale(native.Ptr, LocalScale, LocalScale.Length, SpeedScale); GC.KeepAlive(native); } }
        int Idx(double s) { int i = (int)Math.Floor(path.Wrap(s) / path.Length * path.N); return Math.Max(0, Math.Min(path.N - 1, i)); }
        public double VRefAt(double s) { int i = Idx(s); return vRef[i] * LocalScale[i] * SpeedScale; }
        double ARefAt(double s) { int i = Idx(s); return aRef[i] * (LocalScale[i] * SpeedScale) * (LocalScale[i] * SpeedScale); }

        /// <summary>Copy of the driver with its controller state, for NMPC predictions (path and speed plan shared, read-only).</summary>
        public PathDriver Clone() => (PathDriver)MemberwiseClone();

        public void Reset(double s0) { sGuess = s0; yawInt = 0; rackPrev = 0; speedInt = 0; SyncScale(); }

        public Controls Update(double[] x, double dt)
        {
            if (native != null && x.Length >= S.N)
            {
                var st = NativeCore.StateBuffer(); PackState(st);
                NativeCore.ed_driver_update(native.Ptr, st, x, dt, out var cn); GC.KeepAlive(native);
                UnpackState(st); return cn;
            }
            double u = Math.Max(0.5, x[S.U]);
            path.Project(x[S.X], x[S.Y], sGuess, 8 + u * 0.2, out double s, out double n);
            sGuess = s; CurS = s; CurN = n;
            double psiP = path.PsiAt(s); double e = x[S.Psi] - psiP; while (e > Math.PI) e -= 2 * Math.PI; while (e < -Math.PI) e += 2 * Math.PI; HeadingErr = e;
            double Lp = Math.Max(2.5, set.DriverPreviewTime * u);
            // velocity-heading error (course angle relative to the path tangent)
            double eV = e + Math.Atan2(x[S.V], u);
            // mean path curvature over the near part of the preview window (feed-forward): 0.05 .. 0.55 Lp gives the car's response
            // its lead without averaging away (and cutting) the bends of a slalom; the same law as native/src/drive.cpp
            double kff = 0; for (int i = 0; i < 5; i++) kff += path.KAt(s + Lp * (0.05 + 0.125 * i)); kff /= 5;
            // predicted offset at the preview distance along the current course; the path's own bend (k Lp^2/2) is
            // covered by the curvature feed-forward, giving the pure-pursuit law k = k_path - 2 n_pred / Lp^2
            double nPred = n + set.DriverHeadingGain * Lp * Math.Sin(eV);
            // curvature command (pure-pursuit-like correction on top of the feed-forward)
            double kCmd = kff - set.DriverLateralGain * 2 * nPred / (Lp * Lp);
            double rRef = u * kCmd;
            // steady-state steer for the commanded curvature (Ackermann) + adaptive understeer compensation
            double delta = Math.Atan(wheelbase * kCmd);
            yawInt += (rRef - x[S.R]) * dt; yawInt = Stats.Clamp(yawInt, -0.6, 0.6);
            delta += set.DriverYawRateGain * (rRef - x[S.R]) + 0.8 * yawInt;
            double rack = m.RackFor(delta);
            // steering rate limit (rack mm/s)
            double maxRate = 400 * dt; rack = Stats.Clamp(rack, rackPrev - maxRate, rackPrev + maxRate);
            double lim = m.RackCommandLimit, rate = Math.Abs(rack) < lim ? (rack - rackPrev) / Math.Max(1e-6, dt) : 0; rackPrev = rack;
            var c = new Controls { Rack = Stats.Clamp(rack, -lim, lim), RackRate = rate };
            // longitudinal
            double vr = VRefAt(s + u * 0.15), ar = ARefAt(s + u * 0.15);
            double err = vr - x[S.U]; speedInt = Stats.Clamp(speedInt + err * dt, -2, 2);
            double aCmd = ar + set.DriverSpeedGain * err + 0.5 * speedInt;
            double drag = 0.5 * m.Veh.Aero.Rho * u * u * m.CdANom, rr = m.Veh.Tyres.RollingResistance * m.M * Geo.G;
            double Freq = m.M * aCmd + drag + rr;
            if (Freq >= 0)
            {
                double Fmax = 0; for (int i = 0; i < 4; i++) Fmax += m.MaxWheelTorque(i, x[S.Om + i]) / m.Rw[i];
                Fmax = Math.Min(Fmax, m.Veh.Powertrain.PowerLimitKw * 1000 * m.Veh.Powertrain.Efficiency / u);
                c.Throttle = Fmax > 1 ? Stats.Clamp(Freq / Fmax, 0, 1) : 0;
            }
            else
            {
                double Bmax = 0; for (int i = 0; i < 4; i++) Bmax += m.TbMax[i] / m.Rw[i];
                c.Brake = Stats.Clamp(-Freq / Bmax, 0, 1);
            }
            return c;
        }
    }
}
