// EastDynamics: Assetto Corsa car data export.
// Turns a vehicle into the physics files of an Assetto Corsa car (content/cars/<name>/data): the suspension from the hardpoints with
// the wheel rates, dampers and static loads of the 15-DOF model, the tyres fitted to the PAC2002 curves (with the grip scale),
// the aero from the active package's ride-height map, the electric drive as a torque curve on one fixed gear, and the brakes.
// Assetto Corsa's frames: x sideways, y up, z forward, origin at the sprung centre of gravity; suspension points relative to the
// wheel centre, written for the right-hand wheel with +x inboard.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.Model;
using EastLap.Tyres;

namespace EastLap.IO
{
    /// <summary>Assetto Corsa's tyre curve (tyres.ini VERSION 10) for the exporter's fit and its checks.</summary>
    public sealed class AcTyreParams
    {
        public double Fz0, DyRef, LsExpY, DxRef, LsExpX, FrictionLimitAngleDeg, FlexGain, FalloffLevel, FalloffSpeed, CxMult, CamberGain, DCamber0, DCamber1;

        double MaxSlip(double fz)
        {
            double ms0 = Math.Tan(FrictionLimitAngleDeg * Geo.Deg), ms1 = Math.Tan((FlexGain + 1) * FrictionLimitAngleDeg * Geo.Deg);
            return (fz - Fz0) / Fz0 * (ms1 - ms0) + ms0;
        }
        /// <summary>Normalised force (share of the peak) at combined slip s for a peak slip ms: a brush curve to the peak, then the fall-off.</summary>
        double Shape(double s, double ms)
        {
            if (s > ms) return FalloffLevel + (1 - FalloffLevel) / ((s - ms) * FalloffSpeed + 1);
            double n = s / ms; return (1 - n) * (1 - n) * 3 * n + (3 - 2 * n) * n * n;
        }
        public double Dy(double fz) => DyRef * Math.Pow(fz / Fz0, LsExpY - 1);
        public double Dx(double fz) => DxRef * Math.Pow(fz / Fz0, LsExpX - 1);
        /// <summary>Pure lateral force magnitude at slip angle alpha (rad) and load fz (N), zero camber.</summary>
        public double Fy(double alpha, double fz) { double s = Math.Abs(Math.Tan(alpha)); return s == 0 ? 0 : Shape(s, MaxSlip(fz)) * Dy(fz) * fz; }
        /// <summary>Pure longitudinal force magnitude at slip ratio kappa.</summary>
        public double Fx(double kappa, double fz) { double s = Math.Abs(kappa / (1 + kappa)); return s == 0 ? 0 : Shape(s, MaxSlip(fz) / CxMult) * Dx(fz) * fz; }
    }

    public sealed class AcExport
    {
        /// <summary>Text files of the data folder (content/cars/&lt;car&gt;/data), by file name.</summary>
        public readonly Dictionary<string, string> Files = new Dictionary<string, string>();
        /// <summary>Other files of the car folder, by path relative to it: the placeholder model, its collider, the launcher's json.</summary>
        public readonly Dictionary<string, byte[]> Extra = new Dictionary<string, byte[]>();
        public readonly List<string> Notes = new List<string>();
        /// <summary>Side-by-side numbers of the 15-DOF model and the exported car (name, EastDynamics, Assetto Corsa, unit).</summary>
        public readonly List<(string name, double ed, double ac, string unit)> Checks = new List<(string, double, double, string)>();
        public AcTyreParams FrontTyre, RearTyre;

        static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
        static string F(double v, int dp = 4) => Math.Round(v, dp).ToString("0.##########", Inv);
        static string V3(double x, double y, double z) => $"{F(x, 5)}, {F(y, 5)}, {F(z, 5)}";

        /// <summary>Builds the data files of the car. carName is the screen name; the folder name is up to the caller.</summary>
        public static AcExport Build(Project p, string carName = null, string folder = "eastdynamics_car")
        {
            var v = p.Vehicle; var e = new AcExport();
            if (!TyreFactory.HasModel(v.Tyres, true)) throw new InvalidOperationException("The car has no tyre model (.tir): Assetto Corsa's tyres are fitted to it.");
            var m = new VehicleModel(v, VehicleTables.Build(v), p.Sim);
            var d = m.D; var cg = d.SprungCG;
            string name = string.IsNullOrWhiteSpace(carName) ? (string.IsNullOrWhiteSpace(v.Name) ? "EastDynamics car" : v.Name) : carName;
            name = new string(name.Select(ch => char.IsControl(ch) ? ' ' : ch).ToArray()).Trim(); // one line in car.ini

            // ---------------------------------------------------------------- layout (right-hand wheels, design pose)
            Vec3 wf = v.Front.P("wheelc", false), wr = v.Rear.P("wheelc", false);
            double wb = (wf.X - wr.X) / 1000, cgLoc = 1 - (wf.X - cg.X) / 1000 / wb;
            double hs = cg.Z / 1000;
            // ---------------------------------------------------------------- tyres (fitted first: the radius and loads feed the suspension)
            var tyreText = new StringBuilder();
            tyreText.AppendLine("[HEADER]\nVERSION=10\n\n[COMPOUND_DEFAULT]\nINDEX=0\n");
            var axleTyres = new AcTyreParams[2]; var radius = new double[2];
            for (int a = 0; a < 2; a++)
            {
                int i = 2 * a + 1; var ty = m.Tyre[i]; string sec = a == 0 ? "FRONT" : "REAR";
                var fit = FitTyre(ty, m.Fz0[i], e.Notes, sec.ToLowerInvariant());
                axleTyres[a] = fit;
                // loaded radius at the static load = the design wheel-centre height, so the car sits at its design pose
                radius[a] = m.WcZ0[i] / 1000 + m.Fz0[i] / m.Kt[i];
                double relax = v.Tyres.RelaxationLength / (2 * (0.3 * (m.Fz0[i] / 2000 - 1) + 1));
                double width = 0.19, rim = 0.127;
                tyreText.AppendLine($"[{sec}]");
                tyreText.AppendLine($"NAME=EastDynamics fit ({(a == 0 ? v.Tyres.FrontTirName : (v.Tyres.RearOwnModel ? v.Tyres.RearTirName : v.Tyres.FrontTirName))})");
                tyreText.AppendLine("SHORT_NAME=ED");
                tyreText.AppendLine($"WIDTH={F(width)}\nRADIUS={F(radius[a])}\nRIM_RADIUS={F(rim)}");
                tyreText.AppendLine($"ANGULAR_INERTIA={F(m.Iw[i] - (m.Driven[i] ? v.Powertrain.RotorInertia * v.Powertrain.Ratio * v.Powertrain.Ratio : 0))}");
                tyreText.AppendLine($"DAMP={F(Math.Max(1, m.Ct[i]), 1)}\nRATE={F(m.Kt[i], 0)}");
                tyreText.AppendLine($"DY_REF={F(fit.DyRef)}\nDX_REF={F(fit.DxRef)}\nFZ0={F(fit.Fz0, 1)}\nLS_EXPY={F(fit.LsExpY)}\nLS_EXPX={F(fit.LsExpX)}");
                tyreText.AppendLine($"FLEX=0\nFLEX_GAIN={F(fit.FlexGain)}\nFRICTION_LIMIT_ANGLE={F(fit.FrictionLimitAngleDeg, 3)}\nXMU=0\nCX_MULT={F(fit.CxMult)}");
                tyreText.AppendLine($"FALLOFF_LEVEL={F(fit.FalloffLevel)}\nFALLOFF_SPEED={F(fit.FalloffSpeed, 3)}\nCOMBINED_FACTOR=2\nBRAKE_DX_MOD=0");
                tyreText.AppendLine($"SPEED_SENSITIVITY=0\nRELAXATION_LENGTH={F(relax)}");
                tyreText.AppendLine($"ROLLING_RESISTANCE_0={F(1000 * v.Tyres.RollingResistance, 3)}\nROLLING_RESISTANCE_1=0\nROLLING_RESISTANCE_SLIP=0");
                tyreText.AppendLine($"CAMBER_GAIN={F(fit.CamberGain)}\nDCAMBER_0={F(fit.DCamber0, 6)}\nDCAMBER_1={F(fit.DCamber1, 6)}");
                tyreText.AppendLine("PRESSURE_STATIC=12\nPRESSURE_IDEAL=12\nPRESSURE_SPRING_GAIN=0.001\nPRESSURE_FLEX_GAIN=0\nPRESSURE_RR_GAIN=0\nPRESSURE_D_GAIN=0");
                tyreText.AppendLine($"WEAR_CURVE=ed_wear.lut\nRADIUS_ANGULAR_K=0\n");
                tyreText.AppendLine($"[THERMAL_{sec}]\nSURFACE_TRANSFER=0.0\nPATCH_TRANSFER=0.0\nCORE_TRANSFER=0.0\nINTERNAL_CORE_TRANSFER=0.0\nFRICTION_K=0\nROLLING_K=0\nSURFACE_ROLLING_K=0");
                tyreText.AppendLine("PERFORMANCE_CURVE=ed_tcurve.lut\nGRAIN_GAMMA=1\nGRAIN_GAIN=0\nBLISTER_GAMMA=1\nBLISTER_GAIN=0\nCOOL_FACTOR=1\n");
                if (a == 0) e.FrontTyre = fit; else e.RearTyre = fit;
            }
            tyreText.AppendLine("[ADDITIONAL1]\nBLANKETS_TEMP=80\nPRESSURE_TEMPERATURE_GAIN=0\nCAMBER_TEMP_SPREAD_K=0\n\n[EXPLOSION]\nTEMPERATURE=400");
            e.Files["tyres.ini"] = tyreText.ToString();
            e.Files["ed_tcurve.lut"] = "0|1\n50|1\n80|1\n120|1\n200|1\n400|1\n";
            e.Files["ed_wear.lut"] = "0|100\n10000|100\n";

            // ---------------------------------------------------------------- suspension
            var sus = new StringBuilder();
            sus.AppendLine("[HEADER]\nVERSION=3\n");
            sus.AppendLine($"[BASIC]\nWHEELBASE={F(wb, 5)}\nCG_LOCATION={F(cgLoc, 5)}\n");
            var arb = new double[2]; var heave = new (double k, double rod, double[] damp)[2]; var wheel = new (double k, double rod, double[] damp)[2];
            for (int a = 0; a < 2; a++)
            {
                var ax = a == 0 ? v.Front : v.Rear; var sp = v.Springs(a == 0 ? "front" : "rear"); int i = 2 * a + 1;
                var rates = m.WheelRates(a);
                double kh = rates.heave, kr = rates.roll; // per-wheel rates with the wheels moving together / opposite (N/m)
                // the heave springs carry heave (they act on the mean of the two wheels and can pull, like the model's heave
                // element) and the anti-roll bar carries roll (two-sided, per-wheel rate 2 k); the corner springs are a token 1 N/m,
                // which keeps the per-wheel bump stops alive (Assetto Corsa switches them off at 0) and passes their rod length on
                // to the heave spring
                double kw = 1, kHeave = Math.Max(0, kh - kw); arb[a] = Math.Max(0, kr - kw) / 2;
                double load = m.Fz0[i] - m.Mw[i] * Geo.G; double rod = load / (kw + kHeave);
                // dampers: per-wheel force-speed curves of the model in heave and in roll, fitted with Assetto Corsa's two-slope damper
                var dHeave = FitDamper(vv => -m.AxleForcesAt(a, 0, 0, vv, vv).qR, m.AxleForcesAt(a, 0, 0, 0, 0).qR);
                var dRoll = FitDamper(vv => -m.AxleForcesAt(a, 0, 0, -vv, vv).qR, m.AxleForcesAt(a, 0, 0, 0, 0).qR);
                double[] dWheel = dRoll, dExtra = new double[6];
                for (int k = 0; k < 6; k++) dExtra[k] = k % 3 == 2 ? dHeave[k] : Math.Max(0, dHeave[k] - dRoll[k]);
                if (dHeave[0] < dRoll[0] || dHeave[3] < dRoll[3]) e.Notes.Add($"{(a == 0 ? "Front" : "Rear")}: the roll damping is higher than the heave damping; Assetto Corsa's heave damper cannot take damping away, so heave is over-damped.");
                wheel[a] = (kw, rod, dWheel); heave[a] = (kHeave, rod, dExtra);
                e.Checks.Add(($"{(a == 0 ? "Front" : "Rear")} heave wheel rate", kh / 1000, (kw + kHeave) / 1000, "N/mm"));
                e.Checks.Add(($"{(a == 0 ? "Front" : "Rear")} roll wheel rate", kr / 1000, (kw + 2 * arb[a]) / 1000, "N/mm"));

                Vec3 W = ax.P("wheelc", false);
                Func<string, string> hp = role => { var q = ax.P(role, false); return V3((q.Y - W.Y) / 1000, (q.Z - W.Z) / 1000, (q.X - W.X) / 1000); };
                var align = StaticAlignment(ax);
                double armZ = (ax.P("toe_o", false).X - W.X) / 1000;
                double toeOut = -align.toeInDeg * Geo.Deg * armZ; // rod shift (m, + outboard) that gives the static toe
                string sec = a == 0 ? "FRONT" : "REAR";
                sus.AppendLine($"[{sec}]\nTYPE=DWB");
                sus.AppendLine($"BASEY={F((W.Z - cg.Z) / 1000, 5)}\nTRACK={F(2 * Math.Abs(W.Y) / 1000, 5)}\nROD_LENGTH={F(rod, 5)}\nHUB_MASS={F(m.Mw[i], 3)}\nRIM_OFFSET=0");
                sus.AppendLine($"WBCAR_TOP_FRONT={hp("uwb_f")}\nWBCAR_TOP_REAR={hp("uwb_r")}\nWBCAR_BOTTOM_FRONT={hp("lwb_f")}\nWBCAR_BOTTOM_REAR={hp("lwb_r")}");
                sus.AppendLine($"WBTYRE_TOP={hp("uwb_o")}\nWBTYRE_BOTTOM={hp("lwb_o")}\nWBCAR_STEER={hp("toe_i")}\nWBTYRE_STEER={hp("toe_o")}");
                sus.AppendLine($"TOE_OUT={F(toeOut, 6)}\nSTATIC_CAMBER={F(align.camberDeg, 3)}");
                sus.AppendLine($"SPRING_RATE={F(kw, 0)}\nPROGRESSIVE_SPRING_RATE=0");
                // stops at the wheel. The model's bump stop is progressive, F = rate d (1 + d / 10 mm), and its droop stop linear; Assetto
                // Corsa has one rate for both, and its progressive term would cancel the droop stop, so it gets the bump stop's
                // secant rate over its first 10 mm (2 x rate)
                sus.AppendLine($"BUMP_STOP_RATE={F(2 * sp.BumpStopRate * 1000, 0)}\nBUMP_STOP_PROGRESSIVE=0");
                sus.AppendLine($"BUMPSTOP_UP={F(sp.BumpStopTravel / 1000, 4)}\nBUMPSTOP_DN={F(-sp.DroopLimit / 1000, 4)}\nPACKER_RANGE=0");
                AppendDamper(sus, dWheel);
                sus.AppendLine();
                e.Checks.Add(($"{(a == 0 ? "Front" : "Rear")} static camber", align.camberDeg, align.camberDeg, "deg"));
                e.Checks.Add(($"{(a == 0 ? "Front" : "Rear")} static toe-in", align.toeInDeg, align.toeInDeg, "deg"));
            }
            sus.AppendLine($"[ARB]\nFRONT={F(arb[0], 0)}\nREAR={F(arb[1], 0)}\n");
            for (int a = 0; a < 2; a++)
            {
                sus.AppendLine($"[HEAVE_{(a == 0 ? "FRONT" : "REAR")}]");
                sus.AppendLine($"SPRING_RATE={F(heave[a].k, 0)}\nPROGRESSIVE_SPRING_RATE=0\nROD_LENGTH={F(heave[a].rod, 5)}\nBUMP_STOP_RATE=0\nBUMPSTOP_UP=0\nBUMPSTOP_DN=0\nPACKER_RANGE=0");
                AppendDamper(sus, heave[a].damp);
                sus.AppendLine();
            }
            sus.AppendLine("[GRAPHICS_OFFSETS]\nWHEEL_LF=0\nSUSP_LF=0\nWHEEL_RF=0\nSUSP_RF=0\nWHEEL_LR=0\nSUSP_LR=0\nWHEEL_RR=0\nSUSP_RR=0\n");
            sus.AppendLine("[DAMAGE]\nMIN_VELOCITY=40\nGAIN=0\nMAX_DAMAGE=0\nDEBUG_LOG=0");
            e.Files["suspensions.ini"] = sus.ToString();

            // ---------------------------------------------------------------- body
            double ms = d.SprungMass, total = d.TotalMass;
            // Assetto Corsa gives the body the inertia of a solid box: x width (pitch axis), y height (yaw axis), z length (roll axis)
            // the hubs are bodies of their own with the inertia of a 0.2 x 0.6 x 0.6 m box each, which turns with the car: take it off
            double hubM = 2 * m.Mw[1] + 2 * m.Mw[3], hubRoll = hubM * (0.04 + 0.36) / 12, hubPitch = hubM * (0.36 + 0.36) / 12, hubYaw = hubM * (0.04 + 0.36) / 12;
            double iRoll = Math.Max(0.05 * d.SprungIxx, d.SprungIxx - hubRoll), iPitch = Math.Max(0.05 * d.SprungIyy, d.SprungIyy - hubPitch), iYaw = Math.Max(0.05 * d.SprungIzz, d.SprungIzz - hubYaw);
            double sum = 6 * (iRoll + iPitch + iYaw) / ms;
            double bx = Math.Sqrt(Math.Max(1e-4, sum - 12 * iPitch / ms)), by = Math.Sqrt(Math.Max(1e-4, sum - 12 * iYaw / ms)), bz = Math.Sqrt(Math.Max(1e-4, sum - 12 * iRoll / ms));
            e.Checks.Add(("Total mass", total, total, "kg"));
            e.Checks.Add(("Sprung mass", ms, total - 2 * m.Mw[1] - 2 * m.Mw[3], "kg"));
            e.Checks.Add(("Sprung roll inertia (body + hub boxes)", d.SprungIxx, ms / 12 * (bx * bx + by * by) + hubRoll, "kg m2"));
            e.Checks.Add(("Sprung pitch inertia (body + hub boxes)", d.SprungIyy, ms / 12 * (by * by + bz * bz) + hubPitch, "kg m2"));
            e.Checks.Add(("Sprung yaw inertia (body + hub boxes)", d.SprungIzz, ms / 12 * (bx * bx + bz * bz) + hubYaw, "kg m2"));
            e.Checks.Add(("Sprung CG height", cg.Z, cg.Z, "mm"));

            // steering: the rack moves RackMmPerRev per turn of the wheel; Assetto Corsa moves the rods by LINEAR_STEER_ROD_RATIO per degree
            // of its steer signal (handwheel degrees / STEER_RATIO), so the ratio cancels and only its sign (the arm side) matters
            var st = v.Steering; double rackPerDeg = st.RackMmPerRev / 1000 / 360; // m of rack per handwheel degree
            double dSteer = Math.Abs(m.SteerFor(1) - m.SteerFor(-1)) / 2 / Geo.Deg; // road-wheel deg per mm of rack at centre
            double ratio = dSteer > 1e-6 ? (360 / st.RackMmPerRev) / dSteer : 12;
            var steerAx = v.Front.Layout.Toe == ToeLink.Steering ? v.Front : v.Rear;
            bool armBehind = steerAx.P("toe_o", false).X < steerAx.P("wheelc", false).X;
            double steerLock = st.MaxRackTravel / 1000 / rackPerDeg;
            e.Checks.Add(("Steering ratio at centre (handwheel / road wheel)", ratio, ratio, "-"));
            e.Checks.Add(("Steering lock (handwheel, centre to lock)", steerLock, Math.Round(steerLock), "deg"));
            Vec3 eye = st.Column != null && st.Column.Enabled ? st.Column.Wheel + new Vec3(-450, 0, 330) : new Vec3(cg.X - 300, 0, 900);

            var car = new StringBuilder();
            car.AppendLine("[HEADER]\nVERSION=2\n");
            car.AppendLine($"[INFO]\nSCREEN_NAME={name}\nSHORT_NAME={Short(name)}\n");
            car.AppendLine($"[BASIC]\nGRAPHICS_OFFSET=0,{F(-hs, 4)},0\nGRAPHICS_PITCH_ROTATION=0\nTOTALMASS={F(total, 2)}\nINERTIA={F(bx, 4)},{F(by, 4)},{F(bz, 4)}\n");
            car.AppendLine($"[GRAPHICS]\nDRIVEREYES=0,{F((eye.Z - cg.Z) / 1000, 3)},{F((eye.X - cg.X) / 1000, 3)}\nONBOARD_EXPOSURE=30\nOUTBOARD_EXPOSURE=34\nON_BOARD_PITCH_ANGLE=5\nBUMPER_CAMERA_POS=0,0.1,1.6\nBUMPER_CAMERA_PITCH=0\nBONNET_CAMERA_POS=0,0.6,0.8\nBONNET_CAMERA_PITCH=0\nMIRROR_POSITION=0,0.6,0.4\nUSE_ANIMATED_SUSPENSIONS=0\nSHAKE_MUL=0.5\nFUEL_LIGHT_MIN_LITERS=0\n");
            car.AppendLine($"[CONTROLS]\nFFMULT=1.5\nSTEER_ASSIST=1\nSTEER_LOCK={F(Math.Round(steerLock), 0)}\nSTEER_RATIO={F(armBehind ? -ratio : ratio, 3)}\nLINEAR_STEER_ROD_RATIO={F(rackPerDeg * ratio, 6)}\n");
            car.AppendLine("[FUEL]\nCONSUMPTION=0\nFUEL=0.1\nMAX_FUEL=0.1\n");
            car.AppendLine($"[FUELTANK]\nPOSITION=0,0,0\n");
            car.AppendLine($"[RIDE]\nPICKUP_FRONT_HEIGHT={F(v.Aero.RefFrontRH / 1000, 4)}\nPICKUP_REAR_HEIGHT={F(v.Aero.RefRearRH / 1000, 4)}\n");
            car.AppendLine("[RULES]\nMIN_HEIGHT=0.0\n");
            car.AppendLine("[PIT_STOP]\nTYRE_CHANGE_TIME_SEC=10\nFUEL_LITER_TIME_SEC=0.5\nBODY_REPAIR_TIME_SEC=1\nENGINE_REPAIR_TIME_SEC=2\nSUSP_REPAIR_TIME_SEC=2");
            e.Files["car.ini"] = car.ToString();

            // ---------------------------------------------------------------- aero: drag at the centre of pressure, downforce at each axle
            var ae = v.Aero; var nom = ae.Nominal(1 - d.AeroRearFraction); var map = ae.Live && ae.Mode == AeroMode.RideHeightMap ? ae.Map() : null;
            double f0 = ae.RefFrontRH, r0 = ae.RefRearRH, clF = nom.ClA * nom.FrontShare, clR = nom.ClA * (1 - nom.FrontShare);
            var aero = new StringBuilder();
            aero.AppendLine("[HEADER]\nVERSION=3\n");
            aero.AppendLine($"[WING_0]\nNAME=BODY\nCHORD=1\nSPAN=1\nPOSITION=0,{F((v.CoP.Z - cg.Z) / 1000, 4)},{F((v.CoP.X - cg.X) / 1000, 4)}\nLUT_AOA_CL=ed_aero_zero.lut\nLUT_AOA_CD=ed_aero_one.lut\nCL_GAIN=0\nCD_GAIN={F(nom.CdA)}\nANGLE=0\nLUT_GH_CL=\nLUT_GH_CD=\nYAW_CL_GAIN=0\n");
            string ghF = "", ghR = "";
            if (map != null && clF > 1e-6 && clR > 1e-6)
            {
                var sf = new StringBuilder(); var sr = new StringBuilder();
                for (double dh = -40; dh <= 40.001; dh += 5)
                {
                    var cf = map.Eval(f0 + dh, r0); var cr = map.Eval(f0, r0 + dh);
                    sf.AppendLine($"{F((f0 + dh) / 1000, 4)}|{F(Math.Max(0, cf.ClA * cf.FrontShare) / clF)}");
                    sr.AppendLine($"{F((r0 + dh) / 1000, 4)}|{F(Math.Max(0, cr.ClA * (1 - cr.FrontShare)) / clR)}");
                }
                bool flat = sf.ToString().Split('\n').Concat(sr.ToString().Split('\n')).Where(l => l.Contains('|')).All(l => Math.Abs(double.Parse(l.Split('|')[1], Inv) - 1) < 1e-3);
                if (!flat) { e.Files["ed_gh_front.lut"] = sf.ToString(); e.Files["ed_gh_rear.lut"] = sr.ToString(); ghF = "ed_gh_front.lut"; ghR = "ed_gh_rear.lut"; }
            }
            Vec3 pf = v.Front.P("contact", false), pr = v.Rear.P("contact", false);
            aero.AppendLine($"[WING_1]\nNAME=FRONT_DOWNFORCE\nCHORD=1\nSPAN=1\nPOSITION=0,{F((f0 - cg.Z) / 1000, 4)},{F((pf.X - cg.X) / 1000, 4)}\nLUT_AOA_CL=ed_aero_one.lut\nLUT_AOA_CD=ed_aero_zero.lut\nCL_GAIN={F(clF)}\nCD_GAIN=0\nANGLE=0\nLUT_GH_CL={ghF}\nLUT_GH_CD=\nYAW_CL_GAIN=0\n");
            aero.AppendLine($"[WING_2]\nNAME=REAR_DOWNFORCE\nCHORD=1\nSPAN=1\nPOSITION=0,{F((r0 - cg.Z) / 1000, 4)},{F((pr.X - cg.X) / 1000, 4)}\nLUT_AOA_CL=ed_aero_one.lut\nLUT_AOA_CD=ed_aero_zero.lut\nCL_GAIN={F(clR)}\nCD_GAIN=0\nANGLE=0\nLUT_GH_CL={ghR}\nLUT_GH_CD=\nYAW_CL_GAIN=0");
            e.Files["aero.ini"] = aero.ToString();
            e.Files["ed_aero_one.lut"] = "-90|1\n90|1\n"; e.Files["ed_aero_zero.lut"] = "-90|0\n90|0\n";
            e.Checks.Add(("ClA (static ride heights)", nom.ClA, clF + clR, "m2"));
            e.Checks.Add(("CdA", nom.CdA, nom.CdA, "m2"));
            e.Checks.Add(("Aero front share", nom.FrontShare, clF / Math.Max(1e-9, clF + clR), "-"));
            if (map == null && ae.Live) e.Notes.Add("Aero: the coefficients are set by value maps or expressions; the export uses their values at the static ride heights.");

            // ---------------------------------------------------------------- drive: the motors as one engine on a single fixed gear
            var pt = v.Powertrain; double G = pt.Ratio; int rw = m.Driven[3] ? 3 : 1; int nDriven = m.Driven.Count(x => x);
            double plim = pt.PowerLimitKw * 1000 * pt.Efficiency, rpmMax = pt.RpmLimit > 0 ? pt.RpmLimit : 20000;
            var power = new StringBuilder(); double topRpm = 0;
            for (double rpm = 0; rpm <= rpmMax + 1e-6; rpm += Math.Max(100, Math.Round(rpmMax / 80 / 50) * 50))
            {
                double omegaW = rpm * 2 * Math.PI / 60 / G;
                double t = nDriven * m.MaxWheelTorque(rw, omegaW) / G; // at the motor shaft, efficiency included
                if (rpm > 0) t = Math.Min(t, plim / (rpm * 2 * Math.PI / 60));
                power.AppendLine($"{F(rpm, 0)}|{F(t, 3)}"); if (t > 0) topRpm = rpm;
            }
            e.Files["power.lut"] = power.ToString();
            double dragT = nDriven * m.MotorDragHub(rw, rpmMax * 2 * Math.PI / 60 / G) / G;
            double idle = Math.Round(Math.Max(100, 0.6 / Math.Max(0.1, radius[1]) * G * 60 / (2 * Math.PI)) / 10) * 10; // about 0.6 m/s
            e.Files["engine.ini"] = $"[HEADER]\nVERSION=1\nPOWER_CURVE=power.lut\nCOAST_CURVE=FROM_COAST_REF\n\n[ENGINE_DATA]\nALTITUDE_SENSITIVITY=0\nINERTIA={F(Math.Max(1e-5, pt.RotorInertia * pt.Motors), 6)}\nLIMITER={F(rpmMax, 0)}\nLIMITER_HZ=50\nMINIMUM={F(idle, 0)}\n\n[COAST_REF]\nRPM={F(rpmMax, 0)}\nTORQUE={F(Math.Abs(dragT), 4)}\nNON_LINEARITY=0\n\n[TURBO]\nBOOST_THRESHOLD=0\nTURBO_BOOST_THRESHOLD=0\n\n[DAMAGE]\nTURBO_BOOST_THRESHOLD=10\nTURBO_DAMAGE_K=0\nRPM_THRESHOLD={F(rpmMax * 1.2, 0)}\nRPM_DAMAGE_K=0\n";
            string traction = m.Driven[0] && m.Driven[2] ? "AWD" : m.Driven[0] ? "FWD" : "RWD";
            if (traction == "AWD") e.Notes.Add("Drive: four driven wheels are exported as Assetto Corsa's AWD with a 50/50 split; check drivetrain.ini.");
            if (pt.TorqueVectoring) e.Notes.Add("Drive: torque vectoring is not exported (Assetto Corsa has no yaw-rate controller); the axle behaves as an open differential.");
            e.Files["drivetrain.ini"] = $"[HEADER]\nVERSION=3\n\n[TRACTION]\nTYPE={traction}\n\n[GEARS]\nCOUNT=1\nGEAR_R=-1.000\nGEAR_1=1.000\nFINAL={F(G, 4)}\n\n[DIFFERENTIAL]\nPOWER={F(pt.LsdLockDrive, 3)}\nCOAST={F(pt.LsdLockCoast, 3)}\nPRELOAD={F(pt.LsdPreload, 1)}\n\n[GEARBOX]\nCHANGE_UP_TIME=50\nCHANGE_DN_TIME=50\nAUTO_CUTOFF_TIME=0\nSUPPORTS_SHIFTER=0\nVALID_SHIFT_RPM_WINDOW={F(rpmMax, 0)}\nCONTROLS_WINDOW_GAIN=0.4\nINERTIA=0.00001\n\n[CLUTCH]\nMAX_TORQUE={F(Math.Max(100, 4 * nDriven * pt.MaxTorqueAt(0)), 0)}\n\n[AUTOCLUTCH]\nUPSHIFT_PROFILE=NONE\nDOWNSHIFT_PROFILE=NONE\nUSE_ON_CHANGES=1\nMIN_RPM={F(idle * 1.5, 0)}\nMAX_RPM={F(idle * 3, 0)}\nFORCED_ON=1\n\n[AUTOBLIP]\nELECTRONIC=1\nPOINT_0=10\nPOINT_1=20\nPOINT_2=30\nLEVEL=0\n\n[AUTO_SHIFTER]\nUP={F(rpmMax, 0)}\nDOWN=0\nSLIP_THRESHOLD=1\nGAS_CUTOFF_TIME=0\n\n[DOWNSHIFT_PROTECTION]\nACTIVE=0\nDEBUG=0\nOVERREV=0\nLOCK_N=0\n\n[DAMAGE]\nRPM_WINDOW_K=0\n";
            double topKmh = topRpm / G * 2 * Math.PI / 60 * m.Rw[rw] * 3.6;
            e.Checks.Add(("Peak drive force at the wheels", nDriven * m.MaxWheelTorque(rw, 1) / m.Rw[rw], double.Parse(e.Files["power.lut"].Split('\n')[0].Split('|')[1], Inv) * G / m.Rw[rw], "N"));
            e.Checks.Add(("Motor speed limit as road speed", rpmMax / G * 2 * Math.PI / 60 * m.Rw[rw] * 3.6, topKmh, "km/h"));

            // ---------------------------------------------------------------- brakes
            var b = v.Brakes;
            double maxT = m.TbTotal / 2;
            e.Files["brakes.ini"] = $"[HEADER]\nVERSION=1\n\n[DATA]\nMAX_TORQUE={F(maxT, 1)}\nFRONT_SHARE={F(b.BiasFront, 3)}\nHANDBRAKE_TORQUE=0\nCOCKPIT_ADJUSTABLE=0\nADJUST_STEP=0.5\n";
            e.Checks.Add(("Brake torque per front wheel at full pedal", m.TbMax[1], maxT * b.BiasFront, "N m"));
            e.Checks.Add(("Brake torque per rear wheel at full pedal", m.TbMax[3], maxT * (1 - b.BiasFront), "N m"));
            if (b.Hydraulics) e.Notes.Add("Brakes: the hydraulic model (pedal force, master cylinders, proportioning) is replaced by a fixed front share at full line pressure.");
            if (b.Bias.Active) e.Notes.Add("Brakes: the speed-dependent bias is replaced by the fixed front share.");

            // ---------------------------------------------------------------- electronics and the remaining files a car needs
            double slip = p.Sim.TcSlip > 0 ? p.Sim.TcSlip : 0.12;
            e.Files["electronics.ini"] = $"[ABS]\nPRESENT={(p.Sim.Abs ? 1 : 0)}\nACTIVE={(p.Sim.Abs ? 1 : 0)}\nSLIP_RATIO_LIMIT={F(slip, 3)}\nCURVE=ed_abs.lut\nRATE_HZ=333\n\n[TRACTION_CONTROL]\nPRESENT={(p.Sim.TractionControl ? 1 : 0)}\nACTIVE={(p.Sim.TractionControl ? 1 : 0)}\nSLIP_RATIO_LIMIT={F(slip, 3)}\nCURVE=ed_tc.lut\nRATE_HZ=333\nMIN_SPEED_KMH=5\n";
            e.Files["ed_abs.lut"] = $"0|{F(slip, 3)}\n1|{F(slip, 3)}\n";
            e.Files["ed_tc.lut"] = $"0|{F(slip, 3)}\n1|{F(slip, 3)}\n";
            e.Files["setup.ini"] = $"[DISPLAY_METHOD]\nSHOW_CLICKS=0\n\n[FRONT_BIAS]\nSHOW_CLICKS=0\nTAB=BRAKES\nNAME=Front brake bias\nMIN=40\nMAX=80\nSTEP=1\nPOS_X=0\nPOS_Y=0\nHELP=HELP_BRAKE_BIAS\n";
            e.Files["ai.ini"] = $"[HEADER]\nVERSION=2\n\n[GEARS]\nUP={F(rpmMax * 0.98, 0)}\nDOWN=0\nSLIP_THRESHOLD=1.05\nGAS_CUTOFF_TIME=0\n";
            e.Files["damage.ini"] = "[HEADER]\nVERSION=1\n\n[DAMAGE]\nSPEED_DAMAGE_COEFF=0\nSURFACE_DAMAGE_COEFF=0\nZONE_FRONT_CL=0\nZONE_REAR_CL=0\n";
            e.Files["fuel_cons.ini"] = "[FUEL_EVAL]\nKM_PER_LITER=1000\n";
            double len = Math.Max(2.0, (wf.X - wr.X) / 1000 + 1.2), hcol = 0.25;
            e.Files["colliders.ini"] = $"[COLLIDER_0]\nCENTER=0,{F(0.18 - hs + hcol / 2, 3)},{F(((wf.X + wr.X) / 2 - cg.X) / 1000, 3)}\nSIZE=1.0,{F(hcol, 3)},{F(len, 3)}\nGROUND_ENABLE=1\n";
            e.Files["sounds.ini"] = "[ENGINE]\nPOSITION=0,0.2,-0.5\n\n[GEARBOX]\nPOSITION=0,0.2,-0.5\n";

            // ---------------------------------------------------------------- placeholder model, cameras, launcher data
            {
                var wheels = new double[4][];
                for (int i = 0; i < 4; i++)
                {
                    var ax = i < 2 ? v.Front : v.Rear; var w = ax.P("wheelc", i % 2 == 0);
                    wheels[i] = new[] { w.Y / 1000, m.WcZ0[i] / 1000, (w.X - cg.X) / 1000 };
                }
                var model = AcPlaceholder.Build(wheels, radius, 0.19, hs);
                e.Extra[folder + ".kn5"] = model.car; e.Extra["collider.kn5"] = model.collider;
                e.Files["lods.ini"] = $"[LOD_0]\nFILE={folder}.kn5\nIN=0\nOUT=1500\n\n[COCKPIT_HR]\nDISTANCE_SWITCH=10\n";
                double ey = (eye.Z - cg.Z) / 1000 + hs, ez = (eye.X - cg.X) / 1000;
                e.Files["cameras.ini"] = $"[HEADER]\nVERSION=3\nCAMERA_COUNT=1\n\n[CAMERA_0]\nPOSITION=0,{F(ey + 0.3, 3)},{F(ez - 1.8, 3)}\nFORWARD=0,-0.15,1\nUP=0,1,0\nFOV=56\nNEAR=0.1\nEXPOSURE=34\n";
                e.Files["dash_cam.ini"] = $"[DASH_CAM]\nPOS=0,{F(ey - hs + 0.1, 3)},{F(ez + 0.6, 3)}\nEXP=30\n";
                double kw = pt.PowerLimitKw, topK = Math.Min(topKmh, rpmMax / G * 2 * Math.PI / 60 * m.Rw[rw] * 3.6);
                string J(string s) { var sb = new StringBuilder(); foreach (char ch in s ?? "") { if (ch == '\\' || ch == '"') sb.Append('\\').Append(ch); else if (ch < 0x20) sb.Append("\\u").Append(((int)ch).ToString("x4")); else sb.Append(ch); } return sb.ToString(); }
                var ui = $"{{\n  \"name\": \"{J(name)}\",\n  \"brand\": \"EastDynamics\",\n  \"description\": \"Physics exported from EastDynamics ({J(v.Name)}). The 3D model is a placeholder.\",\n  \"tags\": [\"#Formula Student\", \"electric\", \"{traction.ToLowerInvariant()}\", \"EastDynamics\"],\n  \"class\": \"race\",\n  \"specs\": {{\n    \"bhp\": \"{F(kw * 1.341, 0)}bhp\",\n    \"torque\": \"{F(double.Parse(e.Files["power.lut"].Split('\n')[0].Split('|')[1], Inv) * G, 0)}Nm\",\n    \"weight\": \"{F(total, 0)}kg\",\n    \"topspeed\": \"{F(topK, 0)}km/h\",\n    \"pwratio\": \"{F(total / (kw * 1.341), 2)}kg/hp\"\n  }},\n  \"author\": \"EastDynamics export\",\n  \"version\": \"1.0\"\n}}\n";
                e.Extra["ui/ui_car.json"] = Encoding.UTF8.GetBytes(ui);
                e.Extra["skins/default/ui_skin.json"] = Encoding.UTF8.GetBytes("{\n  \"skinname\": \"Default\",\n  \"drivername\": \"\",\n  \"country\": \"\",\n  \"team\": \"\",\n  \"number\": \"0\"\n}\n");
            }

            // ---------------------------------------------------------------- notes
            e.Notes.Add($"Tyres: fitted to {(!v.Tyres.RearOwnModel || v.Tyres.RearTirName == v.Tyres.FrontTirName ? v.Tyres.FrontTirName : v.Tyres.FrontTirName + " (front) and " + v.Tyres.RearTirName + " (rear)")} with the grip scale {F(v.Tyres.GripScale, 3)} built in. Assetto Corsa's own tyre curve (a brush shape with a load-dependent peak slip) replaces PAC2002; combined slip is its friction-circle method. Temperature, pressure and wear are switched off (flat curves) to match the model.");
            e.Notes.Add("Suspension: Assetto Corsa builds the wishbones and toe links from the hardpoints, so camber gain, bump steer, roll centres and anti-geometry come from the same points. The push rods and rockers are replaced by wheel rates: Assetto Corsa's heave springs carry the model's heave rate, its anti-roll bars the roll rate, and the dampers are split the same way (corner dampers = the roll damping, heave dampers = the extra damping in heave).");
            e.Notes.Add("Bump and droop stops: Assetto Corsa has one linear rate for both, set to the bump stop's average rate over its first 10 mm (the model's bump stop is progressive and its droop stop stiffer).");
            e.Notes.Add("Static camber and toe are added on top of the geometry (Assetto Corsa's hub starts square to the body), so they match at the design pose.");
            e.Notes.Add("Drive: the motor torque envelope, power limit and drivetrain efficiency are one torque curve at the motor shaft on a single fixed gear (FINAL = the reduction ratio), with an automatic clutch for pulling away.");
            return e;
        }

        static string Short(string name) { var s = new string(name.Where(char.IsLetterOrDigit).ToArray()).ToUpperInvariant(); return s.Length > 4 ? s.Substring(s.Length - 4) : s; }

        static void AppendDamper(StringBuilder sb, double[] dmp)
        {
            // dmp: bump slow, bump fast, bump knee (m/s), rebound slow, rebound fast, rebound knee
            sb.AppendLine($"DAMP_BUMP={F(dmp[0], 0)}\nDAMP_FAST_BUMP={F(Math.Max(1, dmp[1]), 0)}\nDAMP_FAST_BUMPTHRESHOLD={F(Math.Max(0.001, dmp[2]), 4)}");
            sb.AppendLine($"DAMP_REBOUND={F(dmp[3], 0)}\nDAMP_FAST_REBOUND={F(Math.Max(1, dmp[4]), 0)}\nDAMP_FAST_REBOUNDTHRESHOLD={F(Math.Max(0.001, dmp[5]), 4)}");
        }

        /// <summary>Two-slope fit of a per-wheel damping force curve F(v) (N, + resisting, v + bump): slow and fast rates and the knee
        /// speed for bump and for rebound. q0 is the static force to take off.</summary>
        static double[] FitDamper(Func<double, double> force, double q0)
        {
            var r = new double[6];
            for (int dir = 0; dir < 2; dir++)
            {
                double sgn = dir == 0 ? 1 : -1; Func<double, double> f = x => sgn * (force(sgn * x) + q0);
                double slow = f(0.002) / 0.002;
                double v1 = 0.6, v2 = 0.8, fast = (f(v2) - f(v1)) / (v2 - v1);
                // knee where the two lines meet: slow k = f(v1) - fast (v1 - k)
                double knee = Math.Abs(slow - fast) > 1e-6 ? (f(v1) - fast * v1) / (slow - fast) : 0.2;
                r[3 * dir] = Math.Max(0, slow); r[3 * dir + 1] = Math.Max(0, fast); r[3 * dir + 2] = Stats.Clamp(knee, 0.001, 1);
            }
            return r;
        }

        /// <summary>Static camber (deg, - = top in) and toe-in (deg) of an axle's right-hand wheel from its bearing points.</summary>
        public static (double camberDeg, double toeInDeg) StaticAlignment(AxleDef ax)
        {
            var a = ax.P("brg_o", false) - ax.P("brg_i", false); // spin axis, pointing out of the car (-y on the right)
            double horiz = Math.Sqrt(a.X * a.X + a.Y * a.Y);
            double camber = -Math.Atan2(a.Z, horiz) / Geo.Deg;
            double toeIn = Math.Atan2(a.X, -a.Y) / Geo.Deg;
            return (camber, toeIn);
        }

        /// <summary>Fits Assetto Corsa's tyre curve to the model's tyre (grip scale included) around the static load.</summary>
        public static AcTyreParams FitTyre(Pac2002 ty, double fzStatic, List<string> notes, string axle)
        {
            double fz0 = Math.Round(fzStatic / 10) * 10;
            double[] loads = { 0.4, 0.6, 0.8, 1.0, 1.25, 1.5, 1.8, 2.2 }; var fzs = loads.Select(x => x * fz0).ToArray();
            double FyP(double al, double fz, double g = 0) { ty.VehicleForces(false, 0, al, g, fz, out _, out var fy, out _); return Math.Abs(fy); }
            double FxP(double k, double fz) { ty.VehicleForces(false, k, 0, 0, fz, out var fx, out _, out _); return Math.Abs(fx); }
            var al = Enumerable.Range(1, 300).Select(i => i * 0.1 * Geo.Deg).ToArray(); // to 30 deg
            var ka = Enumerable.Range(1, 300).Select(i => i * 0.002).ToArray(); // to 0.6
            // peak friction and its slip per load
            var muY = new double[fzs.Length]; var muX = new double[fzs.Length]; var aPk = new double[fzs.Length]; var kPk = new double[fzs.Length];
            for (int j = 0; j < fzs.Length; j++)
            {
                double best = 0; foreach (var x in al) { double f = FyP(x, fzs[j]); if (f > best) { best = f; aPk[j] = x; } }
                muY[j] = best / fzs[j]; best = 0; foreach (var x in ka) { double f = FxP(x, fzs[j]); if (f > best) { best = f; kPk[j] = x; } }
                muX[j] = best / fzs[j];
            }
            // D = DREF (Fz / FZ0)^(LS_EXP - 1): a straight line in logs
            (double dref, double exp) PowFit(double[] mu)
            {
                var xs = fzs.Select(f => Math.Log(f / fz0)).ToArray(); var ys = mu.Select(x => Math.Log(x)).ToArray();
                double mx = xs.Average(), my = ys.Average(), sxy = 0, sxx = 0; for (int i = 0; i < xs.Length; i++) { sxy += (xs[i] - mx) * (ys[i] - my); sxx += (xs[i] - mx) * (xs[i] - mx); }
                double slope = sxy / sxx; return (Math.Exp(my - slope * mx), slope + 1);
            }
            var py = PowFit(muY); var px = PowFit(muX);
            var t = new AcTyreParams { Fz0 = fz0, DyRef = py.dref, LsExpY = py.exp, DxRef = px.dref, LsExpX = px.exp, FalloffLevel = 0.9, FalloffSpeed = 2, CxMult = 1, FlexGain = 0 };
            // shape: the peak slip angle at FZ0 and 2 FZ0, the fall-off and the longitudinal stiffness multiplier, by least squares over the curves
            double Cost(AcTyreParams q)
            {
                double c = 0;
                for (int j = 0; j < fzs.Length; j++)
                {
                    double w = Math.Exp(-Math.Pow(Math.Log(fzs[j] / fz0), 2) / 0.5); // weight the loads near the static one
                    for (int i = 0; i < al.Length; i += 2) { double ref_ = FyP(al[i], fzs[j]); double dd = (q.Fy(al[i], fzs[j]) - ref_) / (muY[j] * fzs[j]); c += w * dd * dd * (al[i] < 2.5 * aPk[j] ? 3 : 1); }
                    for (int i = 0; i < ka.Length; i += 3) { double ref_ = FxP(ka[i], fzs[j]); double dd = (q.Fx(ka[i], fzs[j]) - ref_) / (muX[j] * fzs[j]); c += 0.5 * w * dd * dd * (ka[i] < 2.5 * kPk[j] ? 3 : 1); }
                }
                return c;
            }
            double angle0 = aPk[3] / Geo.Deg; t.FrictionLimitAngleDeg = angle0; t.CxMult = Math.Tan(aPk[3]) / (kPk[3] / (1 + kPk[3]));
            // coordinate search (smooth and cheap enough: a few thousand curve evaluations)
            var keys = new (Func<AcTyreParams, double> get, Action<AcTyreParams, double> set, double step, double lo, double hi)[]
            {
                (q => q.FrictionLimitAngleDeg, (q, x) => q.FrictionLimitAngleDeg = x, 1.0, 1, 30),
                (q => q.FlexGain, (q, x) => q.FlexGain = x, 0.1, -0.5, 2),
                (q => q.FalloffLevel, (q, x) => q.FalloffLevel = x, 0.05, 0.4, 1),
                (q => q.FalloffSpeed, (q, x) => q.FalloffSpeed = x, 1.0, 0.1, 40),
                (q => q.CxMult, (q, x) => q.CxMult = x, 0.1, 0.2, 5),
            };
            double cost = Cost(t);
            for (int pass = 0; pass < 40; pass++)
            {
                bool any = false;
                foreach (var k in keys)
                {
                    double step = k.step / (1 + pass / 4.0);
                    foreach (var s in new[] { step, -step })
                    {
                        double old = k.get(t), nv = Stats.Clamp(old + s, k.lo, k.hi); if (nv == old) continue;
                        k.set(t, nv); double c = Cost(t); if (c < cost) { cost = c; any = true; } else k.set(t, old);
                    }
                }
                if (!any && pass > 8) break;
            }
            // camber: thrust as an added slip angle, peak loss with inclination (both at FZ0)
            double h = 0.25 * Geo.Deg, g = 2 * Geo.Deg;
            double ky = (FyP(h, fz0) - FyP(-h, fz0)) / (2 * h);
            ty.VehicleForces(false, 0, 0, -g, fz0, out _, out var fyg, out _);
            t.CamberGain = ky > 1e-6 ? Math.Abs(fyg) / ky / Math.Sin(g) : 0;
            double mu0 = 0, mug = 0; foreach (var x in al) { mu0 = Math.Max(mu0, FyP(x, fz0)); mug = Math.Max(mug, Math.Max(FyP(x, fz0, -3 * g / 2), FyP(-x, fz0, -3 * g / 2))); }
            double ratio = mug / Math.Max(1e-9, mu0), gg = 3 * Geo.Deg;
            // AC: D / (1 + c DCAMBER_0 - c^2 DCAMBER_1), c = -|camber| on the favourable side; 0 in either key means its defaults, so keep both off zero
            t.DCamber0 = 1e-4; double dc1 = (1 - 1 / ratio) / (gg * gg); t.DCamber1 = Math.Abs(dc1) < 1e-4 ? -1e-4 : dc1;
            // report
            double rmsY = 0; int n = 0; for (int i = 0; i < al.Length; i += 5) { double dd = (t.Fy(al[i], fz0) - FyP(al[i], fz0)) / (muY[3] * fz0); rmsY += dd * dd; n++; }
            notes?.Add($"Tyre fit ({axle}): FZ0 {F(fz0, 0)} N, peak mu_y {F(muY[3], 3)} at {F(aPk[3] / Geo.Deg, 1)} deg, mu_x {F(muX[3], 3)} at slip ratio {F(kPk[3], 3)}; lateral curve RMS error {F(100 * Math.Sqrt(rmsY / n), 1)} % of the peak.");
            return t;
        }

        /// <summary>A folder name Assetto Corsa accepts: lower case letters, digits and underscores.</summary>
        public static string FolderName(string name)
        {
            var sb = new StringBuilder(); foreach (char ch in (name ?? "").ToLowerInvariant()) sb.Append(ch < 128 && char.IsLetterOrDigit(ch) ? ch : '_');
            var f = System.Text.RegularExpressions.Regex.Replace(sb.ToString(), "_+", "_").Trim('_'); return f.Length == 0 ? "eastdynamics_car" : f;
        }
        /// <summary>Builds the car and writes it as a car folder (data/ unpacked, CRLF line ends) with EastDynamics-export.txt. The folder's own name names the model file.</summary>
        public static AcExport Write(Project p, string dir, string carName)
        {
            var folder = Path.GetFileName(Path.GetFullPath(dir).TrimEnd('/', '\\'));
            var e = Build(p, carName, folder);
            Directory.CreateDirectory(Path.Combine(dir, "data"));
            foreach (var kv in e.Files) File.WriteAllText(Path.Combine(dir, "data", kv.Key), kv.Value.Replace("\r\n", "\n").Replace("\n", "\r\n"));
            foreach (var kv in e.Extra) { var f = Path.Combine(dir, kv.Key); Directory.CreateDirectory(Path.GetDirectoryName(f)); File.WriteAllBytes(f, kv.Value); }
            File.WriteAllText(Path.Combine(dir, "EastDynamics-export.txt"), e.Report(carName));
            return e;
        }

        /// <summary>A readable summary of the checks and notes (written next to the data folder).</summary>
        public string Report(string carName)
        {
            var sb = new StringBuilder();
            sb.AppendLine($"Assetto Corsa physics exported from EastDynamics: {carName}");
            sb.AppendLine();
            sb.AppendLine("Quantity | EastDynamics | Assetto Corsa | Unit");
            foreach (var c in Checks) sb.AppendLine($"{c.name} | {F(c.ed, 3)} | {F(c.ac, 3)} | {c.unit}");
            sb.AppendLine();
            foreach (var n in Notes) sb.AppendLine("- " + n);
            return sb.ToString();
        }
    }
}
