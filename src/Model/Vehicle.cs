// EastDynamics - vehicle definition: hardpoint template (same roles as the HTML Vehicle builder / DaveLap3D template),
// part masses with reference points, chassis, springs, dampers, tyres, aero, powertrain, brakes and steering.
// Coordinates follow DaveLap3D: x forward from the rear axle line, y to the LEFT, z up from the ground, millimetres.
using System;
using System.Collections.Generic;
using System.Linq;
using EastLap.Core;
using EastLap.IO;
using EastLap.Kinematics;

namespace EastLap.Model
{
    public enum RodType { Pushrod, Pullrod }
    public enum ToeLink { Steering, TieRod }
    public enum SpringLayout { HeaveRoll, Corner }
    public enum DriveLayout { RearWheelDrive, FrontWheelDrive, AllWheelDrive }
    public enum DriveType { HubMotors, InboardMotorsHalfshafts, SingleMotorDifferential }
    /// <summary>Differential of a single-motor axle: open or clutch limited-slip (the LSD preload and lock ratios; all zero =
    /// open), a viscous coupling, or locked (a spool, as a very stiff viscous coupling).</summary>
    public enum DiffKind { OpenOrLsd, Viscous, Locked }

    public sealed class RoleInfo
    {
        public string Key, Group, Label, Hint; public Func<AxleLayout, string> Node; public Func<AxleLayout, bool> When;
        public bool Active(AxleLayout c) => When == null || When(c);
    }

    public sealed class AxleLayout
    {
        public RodType Rod = RodType.Pushrod;
        public RodMount RodOn = RodMount.UpperWishbone;
        public ToeLink Toe = ToeLink.TieRod;
        public SpringLayout Springs = SpringLayout.HeaveRoll;
        public string RodWord => Rod == RodType.Pullrod ? "pullrod" : "pushrod";
        public string ToeWord => Toe == ToeLink.Steering ? "steering" : "tierod";
    }

    public sealed class PointPair
    {
        public Vec3 L; public Vec3 R; public bool Mirror = true;
        public Vec3 Right => Mirror ? L.MirrorY() : R;
        public PointPair() { }
        public PointPair(Vec3 l) { L = l; R = l.MirrorY(); }
    }

    public sealed class MassPair
    {
        public double L, R; public bool Mirror = true;
        /// <summary>Reference-point expressions (corner-local names allowed). Blank = template default.</summary>
        public string OriginL = "", OriginR = ""; public bool OriginMirror = true;
        /// <summary>The part's own inertia about its centre of mass along the vehicle axes (x forward, y left, z up), kg m^2,
        /// left and right side (with Mirror the right side uses the left's). Products of inertia are not modelled.</summary>
        public double IxxL, IyyL, IzzL, IxxR, IyyR, IzzR;
        /// <summary>Share of the part's mass carried as unsprung; below zero: the template's value for the part.</summary>
        public double Share = -1;
        public double Right => Mirror ? L : R;
        public double Mass(bool left) => left ? L : Right;
        /// <summary>Own inertia of one side (kg m^2).</summary>
        public Vec3 Inertia(bool left) => left || Mirror ? new Vec3(IxxL, IyyL, IzzL) : new Vec3(IxxR, IyyR, IzzR);
        public void SetInertia(bool left, Vec3 i) { if (left) { IxxL = i.X; IyyL = i.Y; IzzL = i.Z; } else { IxxR = i.X; IyyR = i.Y; IzzR = i.Z; } }
        /// <summary>The unsprung share in force (this part's own value, or the template's).</summary>
        public double ShareOr(double template) => Share >= 0 ? Math.Min(1, Share) : template;
    }

    public static class Template
    {
        public static readonly string[] Axles = { "rear", "front" };
        public static readonly string[] Sides = { "right", "left" };
        public static readonly RoleInfo[] Roles =
        {
            new RoleInfo{Key="contact",Group="Wheel",Label="Tyre contact patch",Node=c=>"contactpatch",Hint="Where the tyre meets the ground; z must be 0. Node 0 of the wheel hub."},
            new RoleInfo{Key="wheelc",Group="Wheel",Label="Wheel centre",Node=c=>"wheelcenter",Hint="Centre of the wheel on the spin axis; its height is the loaded radius."},
            new RoleInfo{Key="brg_o",Group="Wheel",Label="Outboard wheel bearing",Node=c=>"bearingoutboard",Hint="Centre of the outboard hub bearing."},
            new RoleInfo{Key="brg_i",Group="Wheel",Label="Inboard wheel bearing",Node=c=>"bearinginboard",Hint="Inboard hub bearing; outboard->inboard bearing line is the spin axis (sets static camber/toe)."},
            new RoleInfo{Key="rotor",Group="Brake and motor",Label="Brake rotor centre",Node=c=>"brakerotorcenter",Hint="Rotor centre on the spin axis."},
            new RoleInfo{Key="pad",Group="Brake and motor",Label="Brake pad centre",Node=c=>"brakepadcenter",Hint="Centre of pad contact on the rotor face."},
            new RoleInfo{Key="cal_b",Group="Brake and motor",Label="Calliper bolt centroid",Node=c=>"calliperboltcentroid",Hint="Where the calliper is fixed to the upright."},
            new RoleInfo{Key="motor",Group="Brake and motor",Label="Motor centre",Node=c=>"motorcenter",Hint="Motor rotor centre on the spin axis (or reaction mount)."},
            new RoleInfo{Key="mot_b",Group="Brake and motor",Label="Motor bolt centroid",Node=c=>"motorboltcentroid",Hint="Centroid of the motor-to-upright bolts."},
            new RoleInfo{Key="uwb_f",Group="Upper wishbone",Label="Front chassis pickup",Node=c=>"upperwishbonefrontpickup",Hint="Front inboard joint of the upper wishbone."},
            new RoleInfo{Key="uwb_r",Group="Upper wishbone",Label="Rear chassis pickup",Node=c=>"upperwishbonerearpickup",Hint="Rear inboard joint of the upper wishbone."},
            new RoleInfo{Key="uwb_o",Group="Upper wishbone",Label="Outboard ball joint",Node=c=>"upperwishboneoutboardjoint",Hint="Upper ball joint on the upright."},
            new RoleInfo{Key="lwb_f",Group="Lower wishbone",Label="Front chassis pickup",Node=c=>"lowerwishbonefrontpickup",Hint="Front inboard joint of the lower wishbone."},
            new RoleInfo{Key="lwb_r",Group="Lower wishbone",Label="Rear chassis pickup",Node=c=>"lowerwishbonerearpickup",Hint="Rear inboard joint of the lower wishbone."},
            new RoleInfo{Key="lwb_o",Group="Lower wishbone",Label="Outboard ball joint",Node=c=>"lowerwishboneoutboardjoint",Hint="Lower ball joint on the upright."},
            new RoleInfo{Key="toe_i",Group="Toe link",Label="Inboard end",Node=c=>"inboard"+c.ToeWord+"joint",Hint="Tie rod end on the rack (steered) or toe-link pickup on the chassis."},
            new RoleInfo{Key="toe_o",Group="Toe link",Label="Outboard end",Node=c=>"outboard"+c.ToeWord+"joint",Hint="Toe link ball joint on the upright steering arm."},
            new RoleInfo{Key="rod_w",Group="Push / pull rod",Label="Wheel end",Node=c=>c.RodWord+"wheelend",Hint="Rod end on the wishbone or upright."},
            new RoleInfo{Key="rod_r",Group="Push / pull rod",Label="Rocker end",Node=c=>c.RodWord+"rockerend",Hint="Rod end on the rocker."},
            new RoleInfo{Key="rk_f",Group="Rocker",Label="Front pivot bearing",Node=c=>"rockerbearingfront",Hint="The two pivot bearings define the rocker axis."},
            new RoleInfo{Key="rk_r",Group="Rocker",Label="Rear pivot bearing",Node=c=>"rockerbearingrear",Hint="Rear rocker bearing on the chassis."},
            new RoleInfo{Key="heave",Group="Spring mounts",Label="Heave element mount",Node=c=>"heavespring",When=c=>c.Springs==SpringLayout.HeaveRoll,Hint="Heave spring/damper eye on this rocker; runs to the matching point on the opposite rocker."},
            new RoleInfo{Key="roll",Group="Spring mounts",Label="Roll element mount",Node=c=>"rollspring",When=c=>c.Springs==SpringLayout.HeaveRoll,Hint="Roll spring/damper eye on this rocker; often deliberately asymmetric."},
            new RoleInfo{Key="spr_r",Group="Spring mounts",Label="Coil-over, rocker end",Node=c=>"springrocker",When=c=>c.Springs==SpringLayout.Corner,Hint="Coil-over eye on the rocker."},
            new RoleInfo{Key="spr_c",Group="Spring mounts",Label="Coil-over, chassis end",Node=c=>"springchassis",When=c=>c.Springs==SpringLayout.Corner,Hint="Coil-over eye on the chassis."},
        };
        public static readonly string[] NodeOrder = { "contact", "wheelc", "toe_i", "lwb_f", "lwb_o", "lwb_r", "toe_o", "rod_r", "rod_w", "uwb_f", "uwb_o", "uwb_r", "brg_o", "brg_i", "rotor", "pad", "motor", "cal_b", "mot_b", "heave", "roll", "spr_r", "spr_c", "rk_f", "rk_r" };
        public static RoleInfo Role(string k) => Roles.First(r => r.Key == k);

        public sealed class MassRole { public string Key, Label, Type; public Func<AxleLayout, string> Body; public bool Unsprung; public double UnsprungShare; }
        public static readonly MassRole[] MassRoles =
        {
            new MassRole{Key="hub",Label="Wheel, tyre and hub",Type="WHEELHUB",Body=c=>"wheelandhub",UnsprungShare=1},
            new MassRole{Key="rotor",Label="Brake rotor",Type="ROTOR",Body=c=>"rotor",UnsprungShare=1},
            new MassRole{Key="cal",Label="Calliper",Type="CALLIPER",Body=c=>"calliper",UnsprungShare=1},
            new MassRole{Key="motor",Label="Motor (or reaction mount)",Type="MOTOR",Body=c=>"motor",UnsprungShare=1},
            new MassRole{Key="uwb",Label="Upper wishbone",Type="WISHBONE",Body=c=>"upperwishbone",UnsprungShare=0.5},
            new MassRole{Key="lwb",Label="Lower wishbone",Type="WISHBONE",Body=c=>"lowerwishbone",UnsprungShare=0.5},
            new MassRole{Key="toe",Label="Toe link / tie rod",Type="ROD",Body=c=>c.ToeWord,UnsprungShare=0.5},
            new MassRole{Key="rod",Label="Push / pull rod",Type="ROD",Body=c=>c.RodWord,UnsprungShare=0.5},
            new MassRole{Key="upright",Label="Upright",Type="UPRIGHT",Body=c=>"upright",UnsprungShare=1},
            new MassRole{Key="rocker",Label="Rocker",Type="ROCKER",Body=c=>"rocker",UnsprungShare=0},
        };
        public static readonly Dictionary<string, string> DefaultOrigin = new Dictionary<string, string>
        {
            {"hub","{brg_o}"},{"rotor","{rotor}"},{"cal","0.5 * ({pad} + {cal_b})"},{"motor","{motor}"},
            {"uwb","1.0 / 3.0 * ({uwb_f} + {uwb_r} + {uwb_o})"},{"lwb","1.0 / 3.0 * ({lwb_f} + {lwb_o} + {lwb_r})"},
            {"toe","0.5 * ({toe_i} + {toe_o})"},{"rod","0.5 * ({rod_r} + {rod_w})"},{"upright","0.5 * ({brg_o} + {brg_i})"},{"rocker","0.5 * ({rk_f} + {rk_r})"}
        };
    }

    public sealed class AxleDef
    {
        public string Axle = "front";
        public AxleLayout Layout = new AxleLayout();
        public Dictionary<string, PointPair> Points = new Dictionary<string, PointPair>();
        public Dictionary<string, MassPair> Masses = new Dictionary<string, MassPair>();
        public Vec3 P(string role, bool left)
        {
            if (!Points.TryGetValue(role, out var pp)) return Vec3.Zero;
            return left ? pp.L : pp.Right;
        }
        public bool Has(string role) => Points.ContainsKey(role);
        public string NodeName(string side, string role) => $"{Axle}_{side}_{Template.Role(role).Node(Layout)}";
    }

    public sealed class DamperCurve
    {
        /// <summary>Damper element coefficients in N/(m/s). Bump = element compressing (velocity &lt; 0).</summary>
        public double LowSpeedBump = 3000, HighSpeedBump = 1200, KneeBump = 0.05;
        public double LowSpeedRebound = 4500, HighSpeedRebound = 1800, KneeRebound = 0.05;
        /// <summary>Optional measured table: velocity (m/s, + rebound) and force (N, + resisting extension). Used when non-empty.</summary>
        public double[] TableV = new double[0], TableF = new double[0];
        public double Force(double v)
        {
            if (TableV != null && TableV.Length >= 2) return Interp.LinExtrap(v, TableV, TableF);
            if (v >= 0) return v <= KneeRebound ? LowSpeedRebound * v : LowSpeedRebound * KneeRebound + HighSpeedRebound * (v - KneeRebound);
            double a = -v; double f = a <= KneeBump ? LowSpeedBump * a : LowSpeedBump * KneeBump + HighSpeedBump * (a - KneeBump);
            return -f;
        }
        public DamperCurve Clone() { var c = (DamperCurve)MemberwiseClone(); c.TableV = (double[])TableV.Clone(); c.TableF = (double[])TableF.Clone(); return c; }
    }

    public sealed class AxleSprings
    {
        /// <summary>Element axial rates in N/mm (DaveLap SpringBtoB units).</summary>
        public double HeaveK = 105.08, RollK = 52.54, CornerK = 60;
        /// <summary>Anti-roll bar rate expressed at the wheel, N/mm per mm of opposite wheel travel (0 = none).</summary>
        public double ArbWheelRate = 0;
        /// <summary>Damper on the heave element / roll element (heave-roll layout) or each coil-over (corner layout).</summary>
        public DamperCurve HeaveDamper = new DamperCurve(), RollDamper = new DamperCurve(), CornerDamper = new DamperCurve();
        /// <summary>Wheel travel at which the bump stop engages (mm, + bump) and droop limit (mm, negative).</summary>
        public double BumpStopTravel = 35, DroopLimit = -45, BumpStopRate = 400;
        /// <summary>Spring preload offsets (mm of element length) on top of the automatic ride-height preload.</summary>
        public double HeavePreloadOffset = 0, RollPreloadOffset = 0;
        /// <summary>Static ride height change of the axle (mm, + = higher), as set with the spring platforms or push-rod length: the
        /// 15-DOF car settles with both wheels at -RideHeightOffset of travel, so the body, its CG and the aero ride heights move by this
        /// much and the wheels sit at that point of their kinematic curves (camber, toe, roll centre). Needs rocker data.</summary>
        public double RideHeightOffset = 0;
        /// <summary>Rate of the heave / roll / corner element as a value (the rates above), a 1-D map or an expression of travel x (mm).</summary>
        public ParamSource HeaveRate = new ParamSource(), RollRate = new ParamSource(), CornerRate = new ParamSource();
        /// <summary>Coulomb friction of each spring / damper element (N, 0 = none: seals, bushings, the rocker bearings) and the element
        /// speed over which it builds up (m/s): the spring hysteresis seen on a K&amp;C rig.</summary>
        public double ElementFriction = 0, FrictionVelocity = 0.005;
        /// <summary>Bump stop force (N) as a configurable function of its compression x (mm) past the engagement travel (overrides
        /// BumpStopRate and its progressive term when set), and the rebound (droop) stop rate (N/mm at the wheel).</summary>
        public ParamSource BumpStopForce = new ParamSource(); public double ReboundStopRate = 2000;
        /// <summary>Compliance steer and camber of the 15-DOF model (K&amp;C rig values, per wheel): steer per kN of tyre lateral force
        /// (deg/kN, + = the wheel steers towards the force, which adds steer; front values are usually negative, toward understeer),
        /// toe per kN of longitudinal force (deg/kN, + = toe-in under traction), steer per kN m of aligning moment (deg/kNm, + = with
        /// the moment) and camber per kN of lateral force (deg/kN, + = the outer wheel gains positive camber).</summary>
        public double SteerPerFy = 0, ToePerFx = 0, SteerPerMz = 0, CamberPerFy = 0;
    }

    /// <summary>How longitudinal and lateral slip interact when both are present.</summary>
    public enum CombinedSlip
    {
        /// <summary>Magic Formula combined slip when the files carry both Fx (RBX..) and Fy (RBY..) reduction terms, else the slip ellipse.</summary>
        Auto,
        /// <summary>PAC2002 weighting functions Gxa / Gyk. Missing terms fall back to the friction ellipse for that direction.</summary>
        MagicFormula,
        /// <summary>Friction ellipse in normalised slip (similarity method): both forces fall off together inside the ellipse.</summary>
        EllipseSlip,
        /// <summary>Pure-slip forces, clipped onto the friction ellipse only when the pair would exceed it.</summary>
        EllipseForce,
        /// <summary>No interaction (pure-slip forces). For comparison only: over-predicts combined grip.</summary>
        Independent
    }

    /// <summary>
    /// User scaling factors (PAC2002 "L" factors). They multiply the factors already in the .tir files, so 1 = as fitted.
    /// Lateral: LMUY peak friction, LKY cornering stiffness, LCY shape, LEY curvature, LHY / LVY shifts, LGAY / LKYG camber.
    /// Longitudinal: LMUX peak friction, LKX slip stiffness, LCX shape, LEX curvature, LHX / LVX shifts.
    /// Combined: LXAL (Fx loss with slip angle), LYKA (Fy loss with slip ratio), LVYKA (kappa-induced Fy). Aligning: LTR trail, LRES residual.
    /// </summary>
    public sealed class TyreScaling
    {
        public double LFZO = 1;
        public double LMUY = 1, LKY = 1, LCY = 1, LEY = 1, LHY = 1, LVY = 1, LGAY = 1, LKYG = 1;
        public double LMUX = 1, LKX = 1, LCX = 1, LEX = 1, LHX = 1, LVX = 1;
        public double LXAL = 1, LYKA = 1, LVYKA = 1;
        public double LTR = 1, LRES = 1;
        public static readonly string[] Keys = { "LMUY", "LKY", "LCY", "LEY", "LHY", "LVY", "LGAY", "LKYG", "LMUX", "LKX", "LCX", "LEX", "LHX", "LVX", "LXAL", "LYKA", "LVYKA", "LTR", "LRES", "LFZO" };
        public double this[string k]
        {
            get { var f = typeof(TyreScaling).GetField(k); return f == null ? 1 : (double)f.GetValue(this); }
            set { var f = typeof(TyreScaling).GetField(k); if (f != null) f.SetValue(this, value); }
        }
        public bool IsIdentity { get { foreach (var k in Keys) if (Math.Abs(this[k] - 1) > 1e-12) return false; return true; } }
    }

    public sealed class TyreSetup
    {
        /// <summary>Lateral model (Fy, Mz) per axle: the .tir name and its full text.</summary>
        public string FrontTirName = "", RearTirName = "", FrontTirText = "", RearTirText = "";
        /// <summary>Longitudinal model (Fx and its combined-slip terms) per axle. Empty = use the lateral file's own Fx (or the similarity fallback when it has none).</summary>
        public string FrontFxTirName = "", FrontFxTirText = "", RearFxTirName = "", RearFxTirText = "";
        /// <summary>Force the similarity fallback for Fx (mu_x = MuXOverMuY x mu_y) even when a longitudinal fit exists.</summary>
        public bool FrontFxFallback = false, RearFxFallback = false;
        /// <summary>When false the rear uses the front model (files, edits and scaling).</summary>
        public bool RearOwnModel = false;
        /// <summary>Coefficient edits on top of the files, keyed "Y:PDY1" (lateral file) or "X:PDX1" (longitudinal file).</summary>
        public Dictionary<string, double> FrontEdits = new Dictionary<string, double>(), RearEdits = new Dictionary<string, double>();
        public TyreScaling FrontScaling = new TyreScaling(), RearScaling = new TyreScaling();
        /// <summary>Combined-slip method and friction-ellipse exponent (2 = ellipse, higher = squarer, more combined grip).</summary>
        public CombinedSlip Combined = CombinedSlip.Auto;
        public double TyreEllipseExponent = 2.0;
        /// <summary>Reference slips that normalise the slip ellipse (0 = automatic: 99 % of the peak force at nominal load).</summary>
        public double RefSlipRatio = 0, RefSlipAngleDeg = 0;
        /// <summary>Track correlation friction scaling applied to the PAC2002 forces (0.65 = the optimiser's MMM correlation).</summary>
        public double GripScale = 0.65;
        public double MuXOverMuY = 0.95, PeakSlipRatio = 0.12;
        /// <summary>Lateral relaxation length (m), 0 to disable.</summary>
        public double RelaxationLength = 0.25;
        /// <summary>Relaxation length as a configurable function of the wheel load Fz (N) (value mode: RelaxationLength).</summary>
        public ParamSource RelaxationSource = new ParamSource();
        public double RollingResistance = 0.015;
        /// <summary>Vertical stiffness override in N/mm (0 = from .tir).</summary>
        public double VerticalStiffnessOverride = 0;
        /// <summary>Spin inertia per wheel including tyre, rim, hub, rotor (kg m^2), excluding motor.</summary>
        public double WheelInertia = 0.28;
    }

    public sealed class AeroSetup
    {
        /// <summary>Fixed coefficients (used when no package is active, or as the package's manual values).</summary>
        public double ClA = 2.8, CdA = 1.2, FrontShare = 0.45, Rho = 1.204, DrsCdAReduction = 0;
        /// <summary>Shift of the downforce front share (fraction, + = centre of pressure forward) on top of any mode (fixed, package, map): for CoP studies.</summary>
        public double BalanceShift = 0;
        /// <summary>When true the downforce balance follows the CoP x position; otherwise FrontShare is used (fixed mode only).</summary>
        public bool BalanceFromCoP = true;
        public List<AeroPackage> Packages = new List<AeroPackage>();
        /// <summary>Package used by the simulations ("" = the fixed values above).</summary>
        public string ActivePackage = "";
        /// <summary>Fixed: the package's values at the static ride heights. RideHeightMap: the 15-DOF model reads the map at its live ride heights.</summary>
        public AeroMode Mode = AeroMode.RideHeightMap;
        /// <summary>Static front / rear ride heights of the car in the CFD convention (mm). 0 = the package's first (baseline) case.</summary>
        public double StaticFrontRH = 0, StaticRearRH = 0;
        /// <summary>Scale factors on the active coefficients (sweeps / sensitivities).</summary>
        public double ClAScale = 1, CdAScale = 1;
        /// <summary>Optional value / map / expression overrides of ClA, CdA and the front share (variables v km/h, hf, hr mm, yaw deg);
        /// when set they replace the fixed value or the package's coefficient. Reference speed for quasi-static tools (km/h).</summary>
        public ParamSource ClASource = new ParamSource(), CdASource = new ParamSource(), BalanceSource = new ParamSource();
        public double SourceRefSpeedKmh = 60;
        /// <summary>The other three of the six aero loads, as configurable functions of the aero yaw angle (deg): side force area CyA
        /// (m2, + = to the left, at the centre of pressure), yaw moment CnA l (m3, + = nose left) and roll moment ClA l (m3, + = left
        /// side down). Value mode = none.</summary>
        public ParamSource SideForceSource = new ParamSource(), YawMomentSource = new ParamSource(), RollMomentSource = new ParamSource();
        public bool SourcesActive => ClASource.Active || CdASource.Active || BalanceSource.Active;
        AeroCoeffs ApplySources(AeroCoeffs c, double vKmh, double hf, double hr, double yaw)
        {
            if (!SourcesActive) return c;
            Func<string, double> vars = k => k == "hf" ? hf : k == "hr" ? hr : k == "yaw" ? yaw : k == "v" ? vKmh : double.NaN;
            c.ClA = ClASource.Eval(c.ClA, "v", vKmh, vars); c.CdA = CdASource.Eval(c.CdA, "v", vKmh, vars); c.FrontShare = BalanceSource.Eval(c.FrontShare, "v", vKmh, vars);
            return c;
        }

        AeroMap map; string mapKey;
        public AeroPackage Package => string.IsNullOrEmpty(ActivePackage) ? null : Packages?.FirstOrDefault(p => p.Name == ActivePackage);
        /// <summary>Fitted map of the active package (null when no package / no cases).</summary>
        public AeroMap Map()
        {
            var p = Package; if (p == null || p.Cases == null || !p.Active.Any()) return null;
            string key = p.Name + "|" + StaticFrontRH + "|" + StaticRearRH + "|" + string.Join(";", p.Active.Select(c => $"{c.FrontRH},{c.RearRH},{c.Yaw},{c.ClA},{c.CdA},{c.FrontShare}"));
            if (map == null || key != mapKey) { map = AeroMap.Fit(p, StaticFrontRH, StaticRearRH); mapKey = key; }
            return map;
        }
        public double RefFrontRH => Map()?.F0 ?? StaticFrontRH;
        public double RefRearRH => Map()?.R0 ?? StaticRearRH;
        public bool Live => (Mode == AeroMode.RideHeightMap && Map() != null) || SourcesActive;
        /// <summary>Coefficients at the static ride heights (what quasi-static tools and the point mass use). frontShareFallback is used in fixed mode (CoP balance).</summary>
        public AeroCoeffs Nominal(double frontShareFallback = double.NaN)
        {
            var p = Package; var m = Map(); AeroCoeffs c;
            if (m != null) c = m.Eval(m.F0, m.R0);
            else if (p != null) c = new AeroCoeffs { ClA = p.ClA, CdA = p.CdA, FrontShare = p.FrontShare };
            else c = new AeroCoeffs { ClA = ClA, CdA = CdA, FrontShare = BalanceFromCoP && !double.IsNaN(frontShareFallback) ? frontShareFallback : FrontShare };
            c = ApplySources(c, SourceRefSpeedKmh, RefFrontRH, RefRearRH, 0);
            c.ClA *= ClAScale; c.CdA *= CdAScale; c.FrontShare = Stats.Clamp(c.FrontShare + BalanceShift, 0, 1); return c;
        }
        /// <summary>Coefficients at live ride heights (mm) and body slip (deg).</summary>
        public AeroCoeffs At(double frontRh, double rearRh, double yawDeg, double frontShareFallback, double speedMs = double.NaN)
        {
            if (!Live) return Nominal(frontShareFallback);
            AeroCoeffs c;
            if (Mode == AeroMode.RideHeightMap && Map() != null) c = Map().Eval(frontRh, rearRh, yawDeg);
            else
            {
                var p = Package;
                c = p != null ? new AeroCoeffs { ClA = p.ClA, CdA = p.CdA, FrontShare = p.FrontShare } : new AeroCoeffs { ClA = ClA, CdA = CdA, FrontShare = BalanceFromCoP && !double.IsNaN(frontShareFallback) ? frontShareFallback : FrontShare };
            }
            c = ApplySources(c, double.IsNaN(speedMs) ? SourceRefSpeedKmh : Math.Abs(speedMs) * 3.6, frontRh, rearRh, yawDeg);
            c.ClA *= ClAScale; c.CdA *= CdAScale; c.FrontShare = Stats.Clamp(c.FrontShare + BalanceShift, 0, 1); return c;
        }
        /// <summary>Freezes the active coefficients into the fixed values (no package), keeping the scales applied.</summary>
        public void FixAtNominal(double frontShareFallback)
        {
            var n = Nominal(frontShareFallback); ClA = n.ClA; CdA = n.CdA; FrontShare = n.FrontShare; ClAScale = CdAScale = 1; ActivePackage = ""; BalanceFromCoP = false;
        }
        public string Describe()
        {
            var p = Package; if (p == null) return $"Fixed: ClA {ClA * ClAScale:F2} m², CdA {CdA * CdAScale:F2} m²";
            var n = Nominal(); return $"{p.Name}{(Live ? " (ride-height map)" : "")}: ClA {n.ClA:F2} m², CdA {n.CdA:F2} m², front {100 * n.FrontShare:F0} %";
        }
    }

    public sealed class PowertrainSetup
    {
        public DriveLayout Layout = DriveLayout.RearWheelDrive;
        public DriveType Type = DriveType.HubMotors;
        public int Motors = 2;
        public double[] TorqueRpm = { 0, 12746, 13734, 14721, 15708, 16695, 17683, 18958 };
        public double[] TorqueNm = { 17, 17, 16.29, 14.97, 12.75, 9.52, 5.36, 0 };
        public double Ratio = 13.46, Efficiency = 0.95, RpmLimit = 18958;
        /// <summary>Accumulator power limit (kW), FSAE 80 kW.</summary>
        public double PowerLimitKw = 80;
        public double RegenLimitKw = 0;
        public double RotorInertia = 0.00012;
        public double PowerBiasRear = 1.0;
        // electrical (DaveLap powertrain block)
        public double Kv = 0.296, Kt = 2.03252, WindingR = 0.126; public int Phases = 3;
        public double[] RotLossRpm = { 0, 2500, 5000, 7500, 10000, 12500, 15000, 17500, 20000 };
        public double[] RotLossW = { 0, 46, 94, 190, 268, 370, 382, 397, 408 };
        public double InverterLoss = 0.02, CellR = 0.01, CellAh = 4.2; public int Ns = 144, Np = 2;
        public double[] SocX = { 0, 0.0576, 0.1518, 0.246, 0.3403, 0.4345, 0.5288, 0.623, 0.7173, 0.8115, 0.9058, 1 };
        public double[] SocV = { 2.468, 3.076, 3.392, 3.488, 3.564, 3.645, 3.732, 3.827, 3.894, 4.014, 4.062, 4.191 };
        // --- DaveLap3D EV chain (motor, inverter, pack): template values, used only where a car file does not give its own
        /// <summary>Winding temperature (deg C) and resistance temperature coefficient (1/K); WindingR is the 20 deg C phase resistance.</summary>
        public double WindingTempC = 100, WindingAlpha = 0.00393;
        /// <summary>Field weakening (surface PM, Ld = Lq): pole pairs, phase inductance (H), modulation limit (Vmax = m Vdc / sqrt 3). 0 = off.</summary>
        public int PolePairs = 4; public double PhaseInductance = 0.000393, ModulationLimit = 1.0; public bool FwHoldWhenCoasting = true;
        /// <summary>Envelope limits: phase current (A rms), motor shaft power (W), inverter DC input current per inverter (A). 0 = off.</summary>
        public double MaxPhaseCurrent = 61, MaxMotorPower = 35349, MaxDcCurrent = 55;
        /// <summary>Datasheet S6 rated torque curve and the inverter torque setting; Build curve sets TorqueRpm/TorqueNm = min(S6, limit).</summary>
        public double[] S6Rpm = { 0, 12096, 17943, 20000 }; public double[] S6Nm = { 24.68, 24.68, 17.0, 12.42 }; public double MotorTorqueLimit = 17;
        /// <summary>The torque curve is built from the S6 rating and the torque limit (DaveLap3D MotorTorqueFromS6).</summary>
        public bool TorqueFromS6;
        /// <summary>Motor iron + rotor drag applied in the lap solve (hub torque opposing rotation), and no-load gearbox / bearing spin loss (W vs rpm).</summary>
        public bool MotorDragInSolve = true; public double[] SpinLossRpm = new double[0], SpinLossW = new double[0];
        /// <summary>Regenerative braking torque per motor (N m, electromagnetic) and the motor speed below which regen cuts out (rpm).</summary>
        public double RegenTorque = 0, RegenMinRpm = 500;
        /// <summary>Apply the motor torque envelope (voltage, phase current, shaft power, DC current at the loaded pack) in the lap solve, at this SoC.</summary>
        public bool EnvelopeInSolve = true; public double EnvelopeSoc = 0.98;
        /// <summary>Limited-slip differential (single motor with differential): preload (N m) and lock ratios of the input torque
        /// on drive and on coast (0..1). All zero = open differential (equal torque to both wheels).</summary>
        public double LsdPreload = 0, LsdLockDrive = 0, LsdLockCoast = 0;
        /// <summary>Differential type (single motor with differential): open / clutch LSD (above), viscous (ViscousCoupling, N m per rad/s
        /// of wheel speed difference) or locked (SpoolCoupling, a stiff viscous coupling).</summary>
        public DiffKind Diff = DiffKind.OpenOrLsd; public double ViscousCoupling = 15, SpoolCoupling = 400;
        /// <summary>Torque vectoring (a motor per wheel, hub or inboard): a yaw-rate controller moves torque from one side to the other.
        /// Reference yaw rate u delta / (L + K u^2) from the road-wheel steer with the target understeer gradient (deg/g), limited by
        /// TvMuLimit g / u; PI gains on the yaw-rate error (N m at the wheel per rad/s, per rad), the largest left-right difference per
        /// axle (N m at the wheel) and the front axle's share when both axles are driven.</summary>
        public bool TorqueVectoring = false; public double TvKp = 300, TvKi = 600, TvMaxDelta = 300, TvUndersteerDegPerG = 0.5, TvMuLimit = 1.5, TvFrontShare = 0.5;
        public double MaxTorqueAt(double rpm) => rpm >= RpmLimit ? 0 : Interp.Lin(rpm, TorqueRpm, TorqueNm);
        /// <summary>Torque curve from the S6 rating and the inverter torque limit, up to the last S6 rpm.</summary>
        public void BuildCurveFromS6()
        {
            var r = new List<double>(); var t = new List<double>();
            for (int i = 0; i <= 40; i++) { double rpm = S6Rpm.Last() * i / 40.0; r.Add(rpm); t.Add(Math.Min(MotorTorqueLimit, Interp.Lin(rpm, S6Rpm, S6Nm))); }
            TorqueRpm = r.ToArray(); TorqueNm = t.ToArray(); RpmLimit = S6Rpm.Last();
        }
        public double PackEnergyKwh()
        {
            double e = 0; var x = SocX; var v = SocV;
            for (int i = 0; i + 1 < x.Length; i++) e += Math.Abs(x[i + 1] - x[i]) * 0.5 * (v[i] + v[i + 1]);
            return e * CellAh * Np * Ns / 1000.0;
        }
    }

    public sealed class BrakeSetup
    {
        public double BiasFront = 0.6, MaxLinePressureBar = 70;
        /// <summary>Front brake bias as a value (BiasFront), a 1-D map or an expression of speed v (km/h).</summary>
        public ParamSource Bias = new ParamSource();
        public double BiasAt(double speedMs) => Stats.Clamp(Bias.Eval(BiasFront, "v", speedMs * 3.6), 0, 1);
        public double DiscFront = 0.2, DiscRear = 0.2, PadHeightFront = 0.03, PadHeightRear = 0.03, PadMuFront = 0.27, PadMuRear = 0.27, PistonAreaFront = 0.0015835, PistonAreaRear = 0.0015835;
        /// <summary>Friction faces per disc (2 for a floating/opposed calliper clamping both faces).</summary>
        public double Faces = 2;
        /// <summary>Brake hydraulics: the brake input is the pedal force (fraction of MaxPedalForce, N) through the pedal ratio and the
        /// balance bar (front share of the push-rod force) to two master cylinders (bore, mm); a proportioning valve limits the rear
        /// pressure above its knee (bar, 0 = none) to Slope of the rise. Off = the line pressure and bias above.</summary>
        public bool Hydraulics = false; public double MaxPedalForce = 1500, PedalRatio = 4.0, BalanceBarFront = 0.58, MasterCylinderFrontMm = 15.875, MasterCylinderRearMm = 17.78, ProportioningKneeBar = 0, ProportioningSlope = 0.5;
        /// <summary>Brake thermal model: lumped disc temperature from the braking power against cooling hA = Cooling + CoolingPerSpeed v
        /// (W/K, v in m/s); the pad friction is multiplied by PadMuFactor(T) (fade). Disc masses (kg), specific heat (J/kg K),
        /// ambient and starting disc temperatures (deg C).</summary>
        public bool Thermal = false; public double DiscMassFront = 0.55, DiscMassRear = 0.55, DiscSpecificHeat = 480, CoolingFront = 3, CoolingRear = 3, CoolingPerSpeed = 0.6, AmbientC = 25, InitialDiscC = 80;
        public ParamSource PadMuFactor = new ParamSource();
        /// <summary>Master cylinder line pressures (Pa) for a pedal force (N): front, rear (after the proportioning valve).</summary>
        public (double front, double rear) LinePressures(double pedalN)
        {
            double push = Math.Max(0, pedalN) * PedalRatio, af = Math.PI / 4 * Math.Pow(MasterCylinderFrontMm / 1000, 2), ar = Math.PI / 4 * Math.Pow(MasterCylinderRearMm / 1000, 2);
            double pf = af > 0 ? push * BalanceBarFront / af : 0, pr = ar > 0 ? push * (1 - BalanceBarFront) / ar : 0, knee = ProportioningKneeBar * 1e5;
            if (knee > 0 && pr > knee) pr = knee + ProportioningSlope * (pr - knee);
            return (pf, pr);
        }
        /// <summary>Brake torque per pascal of line pressure at one wheel (N m / Pa).</summary>
        public double TorquePerPa(bool front) => (front ? PistonAreaFront : PistonAreaRear) * (front ? PadMuFront : PadMuRear) * Faces * 0.5 * ((front ? DiscFront : DiscRear) - (front ? PadHeightFront : PadHeightRear));
        public double MaxTorque(bool front, double pressureBar)
        {
            double rEff = 0.5 * ((front ? DiscFront : DiscRear) - (front ? PadHeightFront : PadHeightRear));
            return pressureBar * 1e5 * (front ? PistonAreaFront : PistonAreaRear) * (front ? PadMuFront : PadMuRear) * Faces * rEff;
        }
    }

    /// <summary>Compliance of the joints and mounts in the multibody model (N/mm; 0 = rigid). Rod ends and spherical bearings are
    /// close to rigid; what usually matters is the chassis tab / insert and the upright, which these stand in for.</summary>
    public sealed class ComplianceSetup
    {
        /// <summary>Wishbone chassis pickups (radial and axial stiffness of the pickup bushing / tab).</summary>
        public double PickupRadial = 0, PickupAxial = 0;
        /// <summary>Outboard ball joints (upright side), rocker pivots, rack mounts.</summary>
        public double BallJoint = 0, RockerPivot = 0, RackMount = 0;
        /// <summary>Axial stiffness of the toe links / tie rods and the push / pull rods (with their rod ends and inserts).</summary>
        public double ToeLink = 0, RodAxial = 0;
        /// <summary>Bushing damping as a fraction of the stiffness (s); keeps the stiff bushings numerically calm.</summary>
        public double BushingDamping = 0.002;
        public bool AnyCompliance => PickupRadial > 0 || PickupAxial > 0 || BallJoint > 0 || RockerPivot > 0 || RackMount > 0 || ToeLink > 0 || RodAxial > 0;
    }

    public sealed class SteeringSetup
    {
        /// <summary>Rack travel per steering-wheel revolution (mm/rev) and lock to lock (deg).</summary>
        public double RackMmPerRev = 87.9, LockToLockDeg = 270, MaxRackTravel = 31.75;
        /// <summary>DaveLap RackGain (mm/rad of road-wheel steer) and bicycle-model cornering stiffnesses, kept for round-trip.</summary>
        public double RackGain = -77.41, CSf = 40000, CSr = 40000;
        /// <summary>Steering rack as a degree of freedom (the 15th): the driver sets the steering wheel angle, the rack moves through the
        /// column compliance against the tyres' kingpin moments (aligning moment, trail, scrub, kingpin inclination and caster jacking).
        /// Off = rigid steering (the rack follows the steering wheel exactly, 14 DOF).</summary>
        public bool RackDof = true;
        /// <summary>Torsional stiffness (N m/rad) and damping (N m s/rad) between the steering wheel and the pinion: column, joints and
        /// the driver's grip, at the steering wheel.</summary>
        public double ColumnStiffness = 300, ColumnDamping = 1.3;
        /// <summary>Moment of inertia (kg m^2) of each front wheel assembly (wheel, tyre, upright, brake) about its steering axis, and of
        /// the pinion and lower column (below the column compliance).</summary>
        public double KingpinInertia = 0.12, PinionInertia = 0.001;
        /// <summary>Viscous rack friction (N s/m) and how far past the rack stop the driver can wind the steering wheel against the column
        /// compliance (percent of rack travel), so full lock is reached under load.</summary>
        public double RackFriction = 200, LockOvertravelPct = 3;
        /// <summary>Power steering: torque added at the pinion per unit of the driver's column torque (0 = manual), optionally a
        /// configurable function of speed; and the steering wheel's own inertia (kg m^2) for steering-torque inputs.</summary>
        public double AssistGain = 0; public ParamSource AssistSource = new ParamSource(); public double SteeringWheelInertia = 0.04;
        /// <summary>The physical steering column (steering wheel, joints, bevel box, pinion) as it is drawn in the 3-D views.</summary>
        public SteeringColumn Column = new SteeringColumn();
    }

    /// <summary>What sits at a bend in the steering column: nothing (the point is not used), a universal joint, or a bevel gearbox.</summary>
    public enum ColumnJoint { None, UniversalJoint, BevelBox }

    /// <summary>
    /// The steering column from the steering wheel to the pinion on the rack, in the vehicle frame (mm; x forward, y left, z up).
    /// The steering wheel turns the column; up to two joints (a universal joint or a bevel box each) turn the drive towards the
    /// pinion, which sits on the steered axle's rack (between the inner tie-rod ends) PinionOffset in front of (+) or behind (-) the
    /// rack axis and PinionY along it. Display only: the steering ratio is RackMmPerRev, whatever the bevel box's own ratio.
    /// </summary>
    public sealed class SteeringColumn
    {
        /// <summary>Draw the column in the 3-D views (off until the points are entered or imported).</summary>
        public bool Enabled = false;
        /// <summary>Centre of the steering wheel on the column axis.</summary>
        public Vec3 Wheel;
        /// <summary>First joint below the steering wheel (None = the column runs straight to the second joint or the pinion).</summary>
        public ColumnJoint Joint1Type = ColumnJoint.None; public Vec3 Joint1;
        /// <summary>Second joint (None = not used). A bevel box here turns the column down to the pinion.</summary>
        public ColumnJoint Joint2Type = ColumnJoint.None; public Vec3 Joint2;
        /// <summary>Pinion position relative to the rack: ahead of the rack axis (+) or behind it (-), and along the rack (+ = left), mm.</summary>
        public double PinionOffset = 0, PinionY = 0;
        /// <summary>Steering wheel diameter, bevel box size (mm) and the bevel box's output turns per input turn (display only).</summary>
        public double WheelDiameter = 260, BevelBoxSize = 60, BevelRatio = 1;
        public SteeringColumn Clone() => (SteeringColumn)MemberwiseClone();
    }

    public sealed class LumpMass
    {
        public string Name = "Mass"; public double Mass; public Vec3 Position; public double Ixx, Iyy, Izz; public bool Enabled = true;
    }

    public static class VehicleState
    {
        /// <summary>No vehicle loaded: neither axle has any hardpoints (a new, blank project). Everything that needs the car waits
        /// until a car file is opened or a vehicle is imported.</summary>
        public static bool IsBlank(this Vehicle v) => v == null || (v.Front?.Points == null || v.Front.Points.Count == 0) && (v.Rear?.Points == null || v.Rear.Points.Count == 0);
        public const string NoVehicle = "No vehicle loaded. Open a car file (File > Open project, Ctrl+O) or import a vehicle (File > Import).";
    }

    /// <summary>Something needed the car while none is loaded.</summary>
    public sealed class NoVehicleException : InvalidOperationException { public NoVehicleException() : base(VehicleState.NoVehicle) { } }

    public sealed class Vehicle
    {
        public string Name = "";
        public AxleDef Front = new AxleDef { Axle = "front" }, Rear = new AxleDef { Axle = "rear" };
        public double ChassisMass = 262.88, RackMass = 0.5;
        public Vec3 ChassisCoG = new Vec3(732, 0, 211), CoP = new Vec3(427, 0, 275);
        /// <summary>Chassis (incl. driver) inertia about its own CoG, kg m^2.</summary>
        public double ChassisIxx = 18, ChassisIyy = 70, ChassisIzz = 80;
        public AxleSprings FrontSprings = new AxleSprings(), RearSprings = new AxleSprings();
        public TyreSetup Tyres = new TyreSetup();
        public AeroSetup Aero = new AeroSetup();
        public PowertrainSetup Powertrain = new PowertrainSetup();
        public BrakeSetup Brakes = new BrakeSetup();
        public SteeringSetup Steering = new SteeringSetup();
        /// <summary>Frame twist: torsional stiffness of the chassis between the axles (N m/deg, 0 = rigid) and its damping (N m s/deg); the
        /// sprung mass's roll inertia is split at the twist line (front share; below zero = by the sprung mass's weight distribution).
        /// With a finite stiffness the front and rear roll differ, which changes the load transfer distribution.</summary>
        public double ChassisTorsion = 0, ChassisTorsionDamping = 0, TwistFrontInertiaShare = -1;
        /// <summary>Joint and mount compliance for the multibody (Chrono) model; all zero = rigid joints.</summary>
        public ComplianceSetup Compliance = new ComplianceSetup();
        /// <summary>Extra DaveLap vehicle-file scalars preserved for round-trip export.</summary>
        public Dictionary<string, double> DaveLapExtra = new Dictionary<string, double>();
        public string Notes = "";
        /// <summary>Additional named sprung masses (driver, accumulator, inverters, aero ...) on top of the chassis mass.</summary>
        public List<LumpMass> Lumps = new List<LumpMass>();

        /// <summary>Chassis mass combined with the enabled lumped masses (mass, CoG) - what DaveLap sees as the chassis body.</summary>
        public (double mass, Vec3 cog) CombinedChassis()
        {
            double m = ChassisMass; var mom = ChassisCoG * ChassisMass;
            foreach (var l in Lumps ?? new List<LumpMass>()) if (l.Enabled && l.Mass > 0) { m += l.Mass; mom += l.Position * l.Mass; }
            return (m, m > 0 ? mom / m : ChassisCoG);
        }

        public AxleDef Axle(string a) => a == "front" ? Front : Rear;
        public AxleSprings Springs(string a) => a == "front" ? FrontSprings : RearSprings;
    }

    /// <summary>Resolved geometry and mass properties derived from a Vehicle.</summary>
    public sealed class VehicleDerived
    {
        public Vehicle V;
        public Dictionary<string, Vec3> Nodes = new Dictionary<string, Vec3>();
        public List<(string name, double mass, Vec3 at, string corner, double unsprungShare)> Parts = new List<(string, double, Vec3, string, double)>();
        /// <summary>Own inertia of the corner parts about their centres of mass (kg m^2), by part name (the chassis and the lumps carry theirs in the vehicle).</summary>
        public Dictionary<string, Vec3> PartInertia = new Dictionary<string, Vec3>();
        public double TotalMass; public Vec3 CG;
        public double[] Unsprung = new double[4]; // FL, FR, RL, RR
        public double SprungMass; public Vec3 SprungCG;
        public double SprungIxx, SprungIyy, SprungIzz, TotalIzz;
        public double WheelbaseMm, FrontTrackMm, RearTrackMm, XFront, XRear;
        public double RearWeightFraction, AeroRearFraction;
        public double[] StaticCornerN = new double[4];
        public List<string> Issues = new List<string>();

        public static readonly string[] CornerNames = { "FL", "FR", "RL", "RR" };

        public static VehicleDerived Compute(Vehicle v)
        {
            var d = new VehicleDerived { V = v };
            d.Nodes["cog"] = v.ChassisCoG; d.Nodes["cop"] = v.CoP;
            foreach (var ax in new[] { v.Front, v.Rear })
                foreach (var side in new[] { "left", "right" })
                    foreach (var role in Template.Roles)
                        if (role.Active(ax.Layout) && ax.Has(role.Key))
                            d.Nodes[$"{ax.Axle}_{side}_{role.Node(ax.Layout)}"] = ax.P(role.Key, side == "left");
            // parts
            d.Parts.Add(("chassis", v.ChassisMass, v.ChassisCoG, null, 0));
            foreach (var l in v.Lumps ?? new List<LumpMass>()) if (l.Enabled && l.Mass > 0) d.Parts.Add(("lump:" + l.Name, l.Mass, l.Position, null, 0));
            var steer = v.Front.Layout.Toe == ToeLink.Steering ? v.Front : v.Rear.Layout.Toe == ToeLink.Steering ? v.Rear : null;
            if (steer != null) d.Parts.Add(("steering_rack", v.RackMass, 0.5 * (steer.P("toe_i", true) + steer.P("toe_i", false)), null, 0));
            foreach (var ax in new[] { v.Front, v.Rear })
                foreach (var side in new[] { "left", "right" })
                {
                    bool left = side == "left"; string corner = (ax.Axle == "front" ? "F" : "R") + (left ? "L" : "R");
                    foreach (var mr in Template.MassRoles)
                    {
                        if (!ax.Masses.TryGetValue(mr.Key, out var mp)) continue;
                        double m = left ? mp.L : mp.Right; if (m <= 0) continue;
                        var at = d.PartOrigin(ax, side, mr.Key); string name = $"{ax.Axle}_{side}_{mr.Body(ax.Layout)}";
                        d.Parts.Add((name, m, at, corner, mp.ShareOr(mr.UnsprungShare)));
                        var own = mp.Inertia(left); if (own.X != 0 || own.Y != 0 || own.Z != 0) d.PartInertia[name] = own;
                    }
                }
            d.TotalMass = d.Parts.Sum(p => p.mass);
            var mom = Vec3.Zero; foreach (var p in d.Parts) mom += p.at * p.mass; d.CG = d.TotalMass > 0 ? mom / d.TotalMass : Vec3.Zero;
            // unsprung split
            for (int i = 0; i < 4; i++) d.Unsprung[i] = d.Parts.Where(p => p.corner == CornerNames[i]).Sum(p => p.mass * p.unsprungShare);
            d.SprungMass = d.TotalMass - d.Unsprung.Sum();
            var ms = Vec3.Zero; foreach (var p in d.Parts) ms += p.at * (p.mass * (1 - p.unsprungShare)); d.SprungCG = d.SprungMass > 0 ? ms / d.SprungMass : d.CG;
            // inertia of the sprung mass about its CG: chassis own inertia + point masses (mm -> m)
            d.SprungIxx = v.ChassisIxx; d.SprungIyy = v.ChassisIyy; d.SprungIzz = v.ChassisIzz;
            foreach (var l in v.Lumps ?? new List<LumpMass>()) if (l.Enabled && l.Mass > 0) { d.SprungIxx += l.Ixx; d.SprungIyy += l.Iyy; d.SprungIzz += l.Izz; }
            foreach (var p in d.Parts)
            {
                double m = p.mass * (1 - p.unsprungShare); var r = (p.at - d.SprungCG) / 1000.0;
                d.SprungIxx += m * (r.Y * r.Y + r.Z * r.Z); d.SprungIyy += m * (r.X * r.X + r.Z * r.Z); d.SprungIzz += m * (r.X * r.X + r.Y * r.Y);
            }
            // the corner parts' own inertia: the sprung share to the sprung mass, the rest to the total yaw inertia
            foreach (var p in d.Parts) if (d.PartInertia.TryGetValue(p.name, out var own)) { double f = 1 - p.unsprungShare; d.SprungIxx += f * own.X; d.SprungIyy += f * own.Y; d.SprungIzz += f * own.Z; }
            d.TotalIzz = d.SprungIzz;
            foreach (var p in d.Parts) { double m = p.mass * p.unsprungShare; var r = (p.at - d.CG) / 1000.0; d.TotalIzz += m * (r.X * r.X + r.Y * r.Y); if (d.PartInertia.TryGetValue(p.name, out var own)) d.TotalIzz += p.unsprungShare * own.Z; }
            // layout
            var fl = v.Front.P("contact", true); var fr = v.Front.P("contact", false); var rl = v.Rear.P("contact", true); var rr = v.Rear.P("contact", false);
            d.XFront = 0.5 * (fl.X + fr.X); d.XRear = 0.5 * (rl.X + rr.X); d.WheelbaseMm = d.XFront - d.XRear;
            d.FrontTrackMm = fl.Y - fr.Y; d.RearTrackMm = rl.Y - rr.Y;
            if (d.WheelbaseMm <= 0) d.Issues.Add("Front contact patches must be ahead of the rear ones (x forward).");
            d.RearWeightFraction = d.WheelbaseMm > 0 ? (d.XFront - d.CG.X) / d.WheelbaseMm : 0.5;
            double copRear = d.WheelbaseMm > 0 ? (d.XFront - v.CoP.X) / d.WheelbaseMm : 0.5;
            d.AeroRearFraction = 1 - v.Aero.Nominal(1 - copRear).FrontShare;
            // static corner loads (left/right split from CG y)
            double W = d.TotalMass * Geo.G, Wr = W * d.RearWeightFraction, Wf = W - Wr;
            double yshareF = d.FrontTrackMm > 0 ? 0.5 + d.CG.Y / d.FrontTrackMm : 0.5, yshareR = d.RearTrackMm > 0 ? 0.5 + d.CG.Y / d.RearTrackMm : 0.5;
            d.StaticCornerN[0] = Wf * yshareF; d.StaticCornerN[1] = Wf * (1 - yshareF); d.StaticCornerN[2] = Wr * yshareR; d.StaticCornerN[3] = Wr * (1 - yshareR);
            foreach (var ax in new[] { v.Front, v.Rear })
            {
                foreach (var key in new[] { "contact", "wheelc", "brg_o", "brg_i", "uwb_f", "uwb_r", "uwb_o", "lwb_f", "lwb_r", "lwb_o", "toe_i", "toe_o" })
                    if (!ax.Has(key)) d.Issues.Add($"{ax.Axle}: missing hardpoint '{Template.Role(key).Label}' ({key}).");
                if (ax.Has("contact") && Math.Abs(ax.P("contact", true).Z) > 0.5) d.Issues.Add($"{ax.Axle}: contact patch z should be 0 (is {ax.P("contact", true).Z:F2} mm).");
            }
            return d;
        }

        public Vec3 PartOrigin(AxleDef ax, string side, string massKey)
        {
            bool left = side == "left"; ax.Masses.TryGetValue(massKey, out var mp);
            string txt = mp == null ? "" : (left || mp.OriginMirror ? mp.OriginL : mp.OriginR);
            if (string.IsNullOrWhiteSpace(txt)) txt = Template.DefaultOrigin[massKey];
            Func<string, Vec3?> look = name =>
            {
                var nm = name.Trim('{', '}');
                var role = Template.Roles.FirstOrDefault(r => r.Key == nm || r.Node(ax.Layout) == nm);
                if (role != null && ax.Has(role.Key)) { var p = ax.P(role.Key, left); return p; }
                if (Nodes.TryGetValue(nm, out var q)) return q;
                return null;
            };
            // template default uses {key} placeholders
            string expr = System.Text.RegularExpressions.Regex.Replace(txt, @"\{(\w+)\}", m => m.Groups[1].Value);
            Vec3 v;
            if (VecExpr.TryEval(expr, look, out v))
            {
                // a literal written for the left side mirrors to the right when mirroring is on
                if (!left && mp != null && mp.OriginMirror && !string.IsNullOrWhiteSpace(mp.OriginL) && expr.TrimStart().StartsWith("(") && !expr.Any(char.IsLetter)) return v.MirrorY();
                return v;
            }
            Issues.Add($"{ax.Axle} {side} {massKey}: reference point '{txt}' does not resolve; using the upright.");
            return 0.5 * (ax.P("brg_o", left) + ax.P("brg_i", left));
        }
    }
}
