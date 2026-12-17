// EastDynamics - EV powertrain, losses and state of charge (port of the DaveLap3D chain, "EV powertrain, losses and
// state of charge" document): wheel / hub torque -> gearbox -> motor (copper loss at winding temperature, iron + rotor loss
// paid as drag, surface-PM field weakening) -> inverter -> pack (series resistance, quadratic cell current, OCV table) ->
// SoC by coulomb counting. Plus the motor torque envelope vs SoC (voltage, phase current, shaft power and inverter DC
// current limits), the SoC-corrected endurance laps and the energy strategies (torque limit, pack power cap, motor speed
// cap, lift and coast).
using System;
using System.Collections.Generic;
using System.Linq;
using EastLap.Core;
using EastLap.Model;

namespace EastLap.Dynamics
{
    public struct MotorPoint
    {
        public double Rpm, Tm, Omega, Pfe, Pcu, FwCu, Pin, Pinv, Pdc, Pshaft, Iph, Id, Iq; public bool VoltageLimited;
    }
    public struct PackStep { public double P, Voc, Ic, Ipk, Vt, Loss, PMax; public bool Capped; }

    public sealed class EvChain
    {
        public readonly PowertrainSetup P; public readonly double RTyre; public readonly int Nm;
        public double Rph => P.WindingR * (1 + P.WindingAlpha * (P.WindingTempC - 20));
        public double Psi => P.PolePairs > 0 ? P.Kv * Math.Sqrt(2.0 / 3.0) / P.PolePairs : 0;
        public bool Fw => P.PolePairs > 0 && P.PhaseInductance > 0;
        public double RPack => P.Ns * P.CellR / Math.Max(1, P.Np);

        public EvChain(PowertrainSetup p, double rTyre) { P = p; RTyre = rTyre; Nm = Math.Max(1, p.Motors); }

        public static double IronLoss(PowertrainSetup p, double rpm)
        {
            double f = p.RotLossRpm.Length > 1 ? Interp.Lin(Math.Abs(rpm), p.RotLossRpm, p.RotLossW) : 0;
            double s = p.SpinLossRpm != null && p.SpinLossRpm.Length > 1 ? Interp.Lin(Math.Abs(rpm), p.SpinLossRpm, p.SpinLossW) : 0;
            return Math.Max(0, f) + Math.Max(0, s);
        }
        /// <summary>Motor drag torque (N m at the motor): (iron + rotor + spin loss) / omega, held at its 2,500 rpm value below that speed.</summary>
        public static double DragTorque(PowertrainSetup p, double rpm)
        {
            rpm = Math.Abs(rpm); if (rpm < 1e-6) return 0; double r = Math.Max(rpm, 2500);
            return IronLoss(p, r) / (r * 2 * Math.PI / 60);
        }
        public double Pfe(double rpm) => IronLoss(P, rpm);
        public double Td(double rpm) => P.MotorDragInSolve ? DragTorque(P, rpm) : 0;
        public double RpmFromSpeed(double v) => Math.Abs(v) * P.Ratio * 60 / (2 * Math.PI * RTyre);

        /// <summary>Motor and inverter at electromagnetic torque tm (N m, negative = regen) and speed, on bus voltage vdc.</summary>
        public MotorPoint Motor(double tm, double rpm, double vdc)
        {
            var m = new MotorPoint { Rpm = rpm, Tm = tm, Omega = Math.Abs(rpm) * 2 * Math.PI / 60 }; double w = m.Omega;
            m.Pfe = Pfe(rpm); double R = Rph, kt = P.Kt;
            double iq = Math.Sqrt(2) * kt * tm, id = 0;
            if (Fw && w > 0 && (Math.Abs(tm) > 1e-9 || P.FwHoldWhenCoasting))
            {
                double we = P.PolePairs * w, a = R, b = we * P.PhaseInductance, wp = we * Psi, vmax = P.ModulationLimit * vdc / Math.Sqrt(3);
                double vd0 = -b * iq, vq0 = a * iq + wp;
                if (vd0 * vd0 + vq0 * vq0 > vmax * vmax)
                {
                    double A = a * a + b * b, B = 2 * b * wp, C = b * b * iq * iq + (a * iq + wp) * (a * iq + wp) - vmax * vmax, disc = B * B - 4 * A * C;
                    if (disc >= 0) id = (-B + Math.Sqrt(disc)) / (2 * A); else { id = -B / (2 * A); m.VoltageLimited = true; }
                }
            }
            m.Id = id; m.Iq = iq; m.Iph = Math.Sqrt((id * id + iq * iq) / 2);
            m.Pcu = P.Phases * m.Iph * m.Iph * R; m.FwCu = m.Pcu - P.Phases * (kt * tm) * (kt * tm) * R;
            m.Pshaft = tm * w - m.Pfe;
            m.Pin = tm * w + m.Pcu + (P.MotorDragInSolve ? 0 : m.Pfe); // drag in solve: the car pays the iron loss as drag
            m.Pinv = P.InverterLoss * Math.Abs(m.Pin); m.Pdc = m.Pin + m.Pinv;
            return m;
        }

        public double Voc(double soc) => Interp.Lin(Stats.Clamp(soc, 0, 1), P.SocX, P.SocV);
        /// <summary>Pack step at total DC demand p (W): a Ic^2 + b Ic + c = 0 with a = Ns Np rc, b = -Ns Np voc, c = p; small root.</summary>
        public PackStep Pack(double p, double soc)
        {
            var s = new PackStep { P = p, Voc = Voc(soc) }; double a = P.Ns * P.Np * P.CellR, b = -P.Ns * P.Np * s.Voc;
            s.PMax = b * b / (4 * a); double c = p; if (c > s.PMax) { c = s.PMax; s.Capped = true; }
            double disc = Math.Max(0, b * b - 4 * a * c); s.Ic = 2 * c / (-b + Math.Sqrt(disc));
            s.Ipk = P.Np * s.Ic; s.Vt = P.Ns * (s.Voc - P.CellR * s.Ic); s.Loss = a * s.Ic * s.Ic; return s;
        }

        /// <summary>One node: every motor at its torque and speed, the bus voltage iterated to a fixed point (at most six passes, 0.01 V).</summary>
        public (MotorPoint[] m, PackStep pk) Node(double[] tm, double[] rpm, double soc, double vGuess)
        {
            double v = vGuess > 0 ? vGuess : P.Ns * Voc(soc); var ms = new MotorPoint[tm.Length]; PackStep pk = default(PackStep);
            for (int it = 0; it < 6; it++)
            {
                double tot = 0; for (int k = 0; k < tm.Length; k++) { ms[k] = Motor(tm[k], rpm[k], v); tot += ms[k].Pdc; }
                pk = Pack(tot, soc); bool done = Math.Abs(pk.Vt - v) < 0.01; v = pk.Vt; if (done) break;
            }
            return (ms, pk);
        }

        // ------------------------------------------------------------------ torque envelope
        public sealed class Limits { public double TorqueCap = double.PositiveInfinity, PackPowerCap = 0, SpeedCapRpm = 0; }
        public double Curve(double rpm, Limits lim = null) => Math.Min(P.MaxTorqueAt(Math.Abs(rpm)), lim != null ? lim.TorqueCap : double.PositiveInfinity);

        /// <summary>Largest electromagnetic torque per motor at rpm and SoC that meets the voltage, phase-current, shaft-power and DC-current limits, all motors at that torque loading the pack.</summary>
        public double Envelope(double rpm, double soc, Limits lim, out string binding)
        {
            binding = "none"; double top = Curve(rpm, lim); if (lim != null && lim.SpeedCapRpm > 0 && rpm > lim.SpeedCapRpm) { binding = "speed cap"; return 0; }
            if (top <= 0) { binding = "curve"; return 0; }
            string why = "";
            Func<double, bool> ok = t =>
            {
                var tmA = Enumerable.Repeat(t, Nm).ToArray(); var rA = Enumerable.Repeat(rpm, Nm).ToArray(); var nd = Node(tmA, rA, soc, 0); var m = nd.m[0];
                if (Fw && m.VoltageLimited) { why = "voltage"; return false; }
                if (P.MaxPhaseCurrent > 0 && m.Iph > P.MaxPhaseCurrent) { why = $"phase {P.MaxPhaseCurrent:F0} A"; return false; }
                if (P.MaxMotorPower > 0 && m.Pshaft > P.MaxMotorPower) { why = "motor power"; return false; }
                if (P.MaxDcCurrent > 0 && m.Pdc / Math.Max(1, nd.pk.Vt) > P.MaxDcCurrent) { why = $"DC {P.MaxDcCurrent:F0} A"; return false; }
                if (lim != null && lim.PackPowerCap > 0 && Nm * m.Pdc > lim.PackPowerCap) { why = "pack power cap"; return false; }
                if (nd.pk.Capped) { why = "pack max power"; return false; }
                return true;
            };
            if (ok(top)) { binding = lim != null && lim.TorqueCap < P.MaxTorqueAt(Math.Abs(rpm)) ? "torque limit" : "none"; return top; }
            double lo = 0, hi = top; string last = why;
            for (int i = 0; i < 30; i++) { double mid = 0.5 * (lo + hi); if (ok(mid)) lo = mid; else { hi = mid; last = why; } }
            binding = last; return lo;
        }

        /// <summary>Envelope table Tenv(rpm, SoC): 101 speeds x 41 SoCs, read bilinearly.</summary>
        public sealed class EnvelopeTable
        {
            public double[] Rpm, Soc; public double[,] T;
            public double At(double rpm, double soc)
            {
                double fr = Stats.Clamp(rpm / Rpm[Rpm.Length - 1], 0, 1) * (Rpm.Length - 1), fs = Stats.Clamp(soc, 0, 1) * (Soc.Length - 1);
                int i = Math.Min(Rpm.Length - 2, (int)fr), j = Math.Min(Soc.Length - 2, (int)fs); double a = fr - i, b = fs - j;
                return (1 - a) * (1 - b) * T[i, j] + a * (1 - b) * T[i + 1, j] + (1 - a) * b * T[i, j + 1] + a * b * T[i + 1, j + 1];
            }
        }
        public EnvelopeTable Table(Limits lim, int nr = 101, int ns = 41)
        {
            double rmax = Math.Max(P.RpmLimit, P.TorqueRpm.Length > 0 ? P.TorqueRpm.Max() : 0);
            var t = new EnvelopeTable { Rpm = Interp.Linspace(0, rmax, nr), Soc = Interp.Linspace(0, 1, ns), T = new double[nr, ns] };
            System.Threading.Tasks.Parallel.For(0, nr, i => { for (int j = 0; j < ns; j++) t.T[i, j] = Envelope(t.Rpm[i], t.Soc[j], lim, out _); });
            return t;
        }
    }

    // ===================================================================== lap chain, endurance and strategies
    public sealed class LapSample
    {
        public double[] T, S, V, Ax, Dt; public double[][] Hub, Brake, Rpm; // per motor: hub drive torque (N m at the wheel), hydraulic brake torque, motor rpm
        public double Mass; public int Motors; public double Length;
        /// <summary>Speed-independent resistance (rolling resistance on the weight), N; the rest of the solved resistance scales with v^2.</summary>
        public double R0;
    }

    public sealed class ChainResult
    {
        public string Name = ""; public double[] T, S, V, Soc, Vt, Ipk, Pdc, Pwheel, PackLoss, MotorLoss, InvLoss, GbLoss, Tm, Iph, Tenv, FwCu;
        public double LapTime, EnergyOutWh, RegenWh, PackLossWh, MotorLossWh, InvLossWh, GbLossWh, SocStart, SocEnd, MinVt; public int Slowed, OverDc, OverPhase, VoltLimited;
        public double CutoffS = double.NaN;
    }

    public sealed class EnduranceSettings
    {
        public int Laps = 18; public double StartSoc = 0.98, CutoffCellV = 3.0;
        /// <summary>Correct the speed trace where the motors cannot give the solved torque at the point's SoC (DaveLap3D section 10.2).</summary>
        public bool SocCorrection = true;
        public double LiftDistance = 0, LiftMinSpeed = 0;
    }

    public sealed class StrategyRow { public string Lever = "", Setting = ""; public double Lap, Plus, WhPerLap, SavedWh, SPer10Wh, CutoffLap = double.NaN, SocEnd; }

    public static class EvEnergy
    {
        static double vSPrev0(LapSample ls, int i) => ls.V[i - 1];

        /// <summary>Per-motor hub torques, brake torques and motor speeds from a 15-DOF lap.</summary>
        public static LapSample FromLap(SimResult r, VehicleModel m)
        {
            var pt = m.Veh.Powertrain; var wheels = Enumerable.Range(0, 4).Where(i => m.Driven[i]).ToArray(); string[] key = { "FL", "FR", "RL", "RR" };
            int n = r["time"].Length; var ls = new LapSample { T = r["time"], S = r["distance"] ?? new double[n], V = r["speed"], Ax = r["ax"].Select(a => a * Geo.G).ToArray(), Mass = m.M, Length = 0 };
            bool single = pt.Type == DriveType.SingleMotorDifferential || pt.Motors < wheels.Length; int nm = single ? Math.Max(1, pt.Motors) : wheels.Length; ls.Motors = nm;
            ls.Hub = new double[nm][]; ls.Brake = new double[nm][]; ls.Rpm = new double[nm][];
            for (int k = 0; k < nm; k++) { ls.Hub[k] = new double[n]; ls.Brake[k] = new double[n]; ls.Rpm[k] = new double[n]; }
            for (int i = 0; i < n; i++)
            {
                if (single)
                {
                    double h = 0, b = 0, w = 0; foreach (var wi in wheels) { h += r["drive_torque_" + key[wi]][i]; b += r["brake_torque_" + key[wi]][i]; w += r["wheel_speed_" + key[wi]][i] / 3.6 / m.Rw[wi]; }
                    for (int k = 0; k < nm; k++) { ls.Hub[k][i] = h / nm; ls.Brake[k][i] = b / nm; ls.Rpm[k][i] = m.MotorRpm(w / wheels.Length); }
                }
                else for (int k = 0; k < nm; k++) { int wi = wheels[k]; ls.Hub[k][i] = r["drive_torque_" + key[wi]][i]; ls.Brake[k][i] = r["brake_torque_" + key[wi]][i]; ls.Rpm[k][i] = m.MotorRpm(r["wheel_speed_" + key[wi]][i] / 3.6 / m.Rw[wi]); }
            }
            ls.Dt = new double[n]; for (int i = 1; i < n; i++) ls.Dt[i] = ls.T[i] - ls.T[i - 1]; if (n > 1) ls.Dt[0] = ls.Dt[1];
            ls.Length = ls.S.Length > 0 ? ls.S[n - 1] : 0; ls.R0 = m.Veh.Tyres.RollingResistance * m.M * Geo.G;
            return ls;
        }

        /// <summary>
        /// One lap through the chain from a starting SoC. With an envelope table the speed is corrected where the solved lap needed
        /// more motor torque than the envelope at the point's SoC (or where a strategy limits the drive); without it the solved trace is used.
        /// </summary>
        public static ChainResult Lap(EvChain ch, LapSample ls, double soc0, EvChain.EnvelopeTable env, EnduranceSettings es, double[] liftMask = null)
        {
            var P = ch.P; int n = ls.V.Length, nm = ls.Motors; double G = P.Ratio, eta = Math.Max(0.5, P.Efficiency), r = ch.RTyre, M = ls.Mass;
            var c = new ChainResult { T = new double[n], S = ls.S, V = new double[n], Soc = new double[n], Vt = new double[n], Ipk = new double[n], Pdc = new double[n], Pwheel = new double[n], PackLoss = new double[n],
                MotorLoss = new double[n], InvLoss = new double[n], GbLoss = new double[n], Tm = new double[n], Iph = new double[n], Tenv = new double[n], FwCu = new double[n], SocStart = soc0, MinVt = double.MaxValue };
            double soc = soc0, vbus = 0, t = 0, v = ls.V[0]; double cutV = es.CutoffCellV * P.Ns;
            var tm = new double[nm]; var rpm = new double[nm];
            for (int i = 0; i < n; i++)
            {
                double vs = ls.V[i];
                // ---- speed: the solved trace unless the motors cannot give the solved torque (or a strategy forbids drive)
                if (i > 0)
                {
                    double ds = Math.Max(1e-6, ls.S[i] - ls.S[i - 1]); if (ls.S[i] < ls.S[i - 1]) ds = vs * ls.Dt[i];
                    double vPrev = v, aS = ls.Ax[i - 1];
                    double tSol = 0; for (int k = 0; k < nm; k++) tSol += ls.Hub[k][i - 1]; tSol /= nm; // hub torque per motor
                    double fDriveS = nm * tSol / r; double resistS = fDriveS - M * aS; // everything that is not drive in the solved lap
                    // at a lower speed the aero and cornering drag fall with v^2; rolling resistance on the weight does not
                    double resist = vPrev < vSPrev0(ls, i) - 1e-6 ? ls.R0 + (resistS - ls.R0) * vPrev * vPrev / Math.Max(0.25, vSPrev0(ls, i) * vSPrev0(ls, i)) : resistS;
                    bool lifting = liftMask != null && Stats.Finite(liftMask[i - 1]) && vPrev > liftMask[i - 1];
                    bool drive = tSol > 1e-6 && !lifting;
                    double rpmP = ch.RpmFromSpeed(vPrev), tEnvHub = env != null ? env.At(rpmP, soc) * G * eta : double.PositiveInfinity;
                    bool braking = ls.Brake.Any(b => b[i - 1] > 1e-6) || (aS < -1 && tSol < 1e-6);
                    double aNew;
                    if (lifting) aNew = -Math.Max(0, resist) / M; // coasting: only the resistances
                    else if (drive)
                    {
                        double fCap = nm * Math.Min(tEnvHub, double.MaxValue) / r;
                        double fGrip = fDriveS * (vPrev < vs - 1e-6 ? Math.Min(2.0, vs * vs / Math.Max(1, vPrev * vPrev)) : 1.0); // friction reserve grows as the lateral force falls with v^2
                        double fUse = vPrev < vs - 1e-6 ? Math.Min(fCap, Math.Max(fDriveS, fGrip)) : Math.Min(fCap, fDriveS);
                        aNew = (fUse - resist) / M;
                    }
                    else aNew = braking && vPrev < vs - 1e-6 ? 0 : aS; // behind the trace at a braking point: carry the speed until the solved braking curve is met
                    // step v^2 relative to the solved trace, so a point that is not changed keeps the solved speed exactly
                    double vSPrev = ls.V[i - 1];
                    double vNew = Math.Sqrt(Math.Max(0.25, vPrev * vPrev + (vs * vs - vSPrev * vSPrev) + 2 * (aNew - aS) * ds));
                    if (vPrev < vSPrev - 1e-6 && !drive && !braking) vNew = Math.Sqrt(Math.Max(0.25, vPrev * vPrev + 2 * aNew * ds));
                    if (!es.SocCorrection && env == null && liftMask == null) vNew = vs;
                    v = Math.Min(vNew, vs); if (v < vs - 1e-3) c.Slowed++;
                    // time: the solved step where the speed is unchanged, scaled by the speed ratio where it is not
                    double dt = ls.Dt[i] * Math.Max(0.1, vSPrev + vs) / Math.Max(0.2, vPrev + v); t += dt;
                }
                else v = vs;
                c.T[i] = t; c.V[i] = v;
                // ---- motors at this point: torque from the (possibly corrected) drive, regen while braking, drag only when coasting
                double scaleV = vs > 0.1 ? v / vs : 1; bool slowedHere = v < vs - 1e-3;
                for (int k = 0; k < nm; k++)
                {
                    rpm[k] = slowedHere ? ch.RpmFromSpeed(v) : ls.Rpm[k][i]; double td = ch.Td(rpm[k]);
                    double hub = ls.Hub[k][i], brk = ls.Brake[k][i];
                    if (liftMask != null && Stats.Finite(liftMask[i]) && v > liftMask[i]) hub = 0;
                    double tEnv = env != null ? env.At(rpm[k], soc) : P.MaxTorqueAt(rpm[k]);
                    if (hub > 1e-6) tm[k] = Math.Min(hub / (G * eta), tEnv); // electromagnetic torque (the solver's request covers the drag)
                    else if (brk > 1e-6 && P.RegenTorque > 0 && rpm[k] > P.RegenMinRpm)
                    {
                        double scale = Math.Min(1, P.MaxTorqueAt(rpm[k]) / P.RegenTorque); double trgHub = Math.Min(P.RegenTorque * scale * G / eta, brk); // regen takes what it can of the braking demand
                        double hm = -(trgHub + td * G / eta); tm[k] = hm * eta / G + td;
                    }
                    else tm[k] = 0; // coasting: TM = 0 exactly (the drag is paid by the car)
                    c.Tenv[i] += tEnv / nm;
                }
                var nd = ch.Node(tm, rpm, soc, vbus); vbus = nd.pk.Vt;
                double dtI = i > 0 ? c.T[i] - c.T[i - 1] : 0;
                double pw = 0, ml = 0, il = 0, gl = 0, iph = 0, fw = 0, tmx = 0;
                for (int k = 0; k < nm; k++)
                {
                    var m = nd.m[k]; double hm = m.Tm >= 0 ? (m.Tm - ch.Td(rpm[k])) * G * eta : (m.Tm - ch.Td(rpm[k])) * G / eta; double wW = m.Omega / G;
                    double pgb = hm * wW; pw += pgb; gl += Math.Abs(m.Pshaft - pgb); ml += m.Pcu + m.Pfe; il += m.Pinv; iph = Math.Max(iph, m.Iph); fw += m.FwCu; if (Math.Abs(m.Tm) > Math.Abs(tmx)) tmx = m.Tm;
                    if (P.MaxDcCurrent > 0 && m.Pdc / Math.Max(1, nd.pk.Vt) > P.MaxDcCurrent * 1.001) c.OverDc++;
                    if (P.MaxPhaseCurrent > 0 && m.Iph > P.MaxPhaseCurrent * 1.001) c.OverPhase++;
                    if (m.VoltageLimited) c.VoltLimited++;
                }
                c.Pdc[i] = nd.pk.P; c.Vt[i] = nd.pk.Vt; c.Ipk[i] = nd.pk.Ipk; c.PackLoss[i] = nd.pk.Loss; c.MotorLoss[i] = ml; c.InvLoss[i] = il; c.GbLoss[i] = gl; c.Pwheel[i] = pw; c.Tm[i] = tmx; c.Iph[i] = iph; c.FwCu[i] = fw;
                if (nd.pk.Ipk > 0) c.EnergyOutWh += nd.pk.Vt * nd.pk.Ipk * dtI / 3600; else c.RegenWh += -nd.pk.Vt * nd.pk.Ipk * dtI / 3600;
                c.PackLossWh += nd.pk.Loss * dtI / 3600; c.MotorLossWh += ml * dtI / 3600; c.InvLossWh += il * dtI / 3600; c.GbLossWh += gl * dtI / 3600;
                soc -= nd.pk.Ic * dtI / (P.CellAh * 3600); c.Soc[i] = soc; c.MinVt = Math.Min(c.MinVt, nd.pk.Vt);
                if (double.IsNaN(c.CutoffS) && nd.pk.Vt < cutV) c.CutoffS = ls.S[i];
            }
            c.LapTime = t; c.SocEnd = soc; return c;
        }

        /// <summary>
        /// Lift-and-coast windows: L m before each braking zone of the solved lap, only over driving points (DaveLap3D 10.5). The value
        /// is the corner's exit (minimum) speed: the car coasts until it meets the braking curve or falls to that speed. NaN = no lift.
        /// </summary>
        public static double[] LiftMask(LapSample ls, double L, double minSpeed)
        {
            int n = ls.V.Length; var mask = Enumerable.Repeat(double.NaN, n).ToArray(); if (L <= 0) return mask;
            int i = 0;
            while (i < n)
            {
                bool drive = ls.Hub.Any(h => h[i] > 1e-6);
                if (ls.Ax[i] < -1 && !drive)
                {
                    int j = i; double peak = 0, v0 = ls.V[i], vmin = ls.V[i];
                    while (j < n && ls.Ax[j] < -1 && !ls.Hub.Any(h => h[j] > 1e-6)) { peak = Math.Min(peak, ls.Ax[j]); vmin = Math.Min(vmin, ls.V[j]); j++; }
                    if (peak <= -3 && v0 - ls.V[Math.Min(n - 1, j)] >= 2 && v0 >= minSpeed)
                        for (int k = i - 1; k >= 0 && ls.S[i] - ls.S[k] <= L; k--) { if (!ls.Hub.Any(h => h[k] > 1e-6)) break; mask[k] = vmin; }
                    i = j;
                }
                else i++;
            }
            return mask;
        }

        public static List<ChainResult> Event(EvChain ch, LapSample ls, EnduranceSettings es, EvChain.Limits lim, out EvChain.EnvelopeTable env, Action<string, double> progress = null)
        {
            env = es.SocCorrection || lim != null ? ch.Table(lim) : null;
            var mask = es.LiftDistance > 0 ? LiftMask(ls, es.LiftDistance, es.LiftMinSpeed) : null;
            var laps = new List<ChainResult>(); double soc = es.StartSoc;
            for (int l = 0; l < Math.Max(1, es.Laps); l++)
            {
                progress?.Invoke($"Lap {l + 1}/{es.Laps}", (double)l / es.Laps);
                var c = Lap(ch, ls, soc, env, es, mask); c.Name = $"Lap {l + 1}"; laps.Add(c); soc = c.SocEnd;
            }
            return laps;
        }

        /// <summary>Strategy comparison (DaveLap3D table 10d): each lever slows the solved lap; lap time and pack energy of lap 1, event SoC and cutoff.</summary>
        public static List<StrategyRow> Strategies(EvChain ch, LapSample ls, EnduranceSettings es, Action<string, double> progress = null)
        {
            var rows = new List<StrategyRow>(); var P = ch.P; double tl = P.MotorTorqueLimit > 0 ? P.MotorTorqueLimit : P.TorqueNm.Max();
            var cases = new List<(string lever, string set, EvChain.Limits lim, double lift)>
            {
                ("Reference", "vehicle limits", new EvChain.Limits(), 0),
                ("Torque limit", $"torque {0.85 * tl:F1} N m", new EvChain.Limits { TorqueCap = 0.85 * tl }, 0),
                ("Torque limit", $"torque {0.65 * tl:F1} N m", new EvChain.Limits { TorqueCap = 0.65 * tl }, 0),
                ("Pack power cap", "pack 35 kW", new EvChain.Limits { PackPowerCap = 35000 }, 0),
                ("Pack power cap", "pack 27 kW", new EvChain.Limits { PackPowerCap = 27000 }, 0),
                ("Pack power cap", "pack 22 kW", new EvChain.Limits { PackPowerCap = 22000 }, 0),
                ("Motor speed cap", $"speed {0.85 * P.RpmLimit:F0} rpm", new EvChain.Limits { SpeedCapRpm = 0.85 * P.RpmLimit }, 0),
                ("Motor speed cap", $"speed {0.75 * P.RpmLimit:F0} rpm", new EvChain.Limits { SpeedCapRpm = 0.75 * P.RpmLimit }, 0),
                ("Lift and coast", "lift 5 m", new EvChain.Limits(), 5), ("Lift and coast", "lift 10 m", new EvChain.Limits(), 10), ("Lift and coast", "lift 20 m", new EvChain.Limits(), 20),
            };
            StrategyRow refRow = null; int ci = 0;
            foreach (var cs in cases)
            {
                progress?.Invoke($"{cs.lever}: {cs.set}", (double)ci++ / cases.Count);
                var e2 = IO.Json.Clone(es); e2.LiftDistance = cs.lift; e2.SocCorrection = true;
                var laps = Event(ch, ls, e2, cs.lim, out _);
                var l1 = laps[0]; double wh = l1.EnergyOutWh - l1.RegenWh + l1.PackLossWh; // energy drawn from the cells, net of regen
                var row = new StrategyRow { Lever = cs.lever, Setting = cs.set, Lap = l1.LapTime, WhPerLap = wh, SocEnd = laps.Last().SocEnd };
                int cut = laps.FindIndex(q => Stats.Finite(q.CutoffS)); if (cut >= 0) row.CutoffLap = cut + laps[cut].CutoffS / Math.Max(1, ls.Length);
                if (refRow == null) refRow = row; row.Plus = row.Lap - refRow.Lap; row.SavedWh = refRow.WhPerLap - row.WhPerLap; row.SPer10Wh = row.SavedWh > 0.5 ? 10 * row.Plus / row.SavedWh : double.NaN;
                rows.Add(row);
            }
            return rows;
        }
    }
}
