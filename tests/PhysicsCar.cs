// EastDynamics physics validation: a made-up example car. Every number here was invented for the tests (it is not any
// team's car, tyre or aero data), and the car is laid out so that its steady-state behaviour can be worked out by hand:
//   - parallel, equal-length, horizontal wishbones (and a toe link parallel to them): the upright translates without
//     rotating, so there is no bump steer, no camber change relative to the body, no scrub at the design pose and the roll
//     centres are on the ground;
//   - no rockers: the springs are given as wheel rates (the 15-DOF model's direct wheel-rate layout), plus a front anti-roll bar;
//   - a PAC2002 tyre whose cornering stiffness is very nearly proportional to load (PKY2 large), so an axle's cornering
//     stiffness is its load times a constant, which makes the bicycle model's understeer gradient a one-liner.
// Ideal() turns off what a hand calculation leaves out (aligning moment, camber thrust, load sensitivity, the rack's
// compliance, the track-correlation grip scale); Car() keeps them, for the energy and engine-against-engine checks.
using System;
using EastLap.Core;
using EastLap.Model;

public static class PhysicsCar
{
    // ---- layout (mm): x forward from the rear axle line, y to the left, z up from the ground
    public const double Wheelbase = 1550, Track = 1200, WheelRadius = 200, ArmLength = 310;
    // ---- masses (kg) and the chassis (with driver) CoG (mm)
    public const double ChassisMass = 230, CornerMass = 10, CgX = 790, CgZ = 300;
    // ---- wheel rates (N/mm) and the front anti-roll bar (N/mm at the wheel)
    public const double FrontRate = 30, RearRate = 35, FrontArb = 10;
    // ---- tyre (made up): vertical stiffness (N/m), nominal load (N), peak friction, cornering stiffness per unit load (1/rad)
    public const double TyreKz = 120000, Fnomin = 1000, MuY = 1.5, KappaFront = 20, KappaRear = 30;
    public const double PKY2 = 20; // large: Kya = PKY1 Fz0 sin(2 atan(Fz / (PKY2 Fz0))) ~ 2 PKY1 / PKY2 x Fz
    // ---- aero (made up)
    public const double ClA = 3.0, CdA = 1.2, Rho = 1.2, AeroFront = 0.45;

    /// <summary>A PAC2002 .tir with made-up coefficients; cornering stiffness per unit load kappa (1/rad).</summary>
    public static string Tir(string name, double kappa)
    {
        double pky1 = kappa * PKY2 / 2;
        return string.Join("\n",
            "[MDI_HEADER]", "FILE_TYPE = 'tir'", "FILE_VERSION = 3.0", "FILE_FORMAT = 'ASCII'",
            "! " + name + ": a made-up tyre for the EastDynamics validation suite (not fitted to any real tyre)",
            "[MODEL]", "PROPERTY_FILE_FORMAT = 'PAC2002'", "USE_MODE = 4",
            "[DIMENSION]", "UNLOADED_RADIUS = 0.205", "WIDTH = 0.19", "RIM_RADIUS = 0.127",
            "[VERTICAL]", $"FNOMIN = {Fnomin}", $"VERTICAL_STIFFNESS = {TyreKz}", "VERTICAL_DAMPING = 50",
            "[LONG_SLIP_RANGE]", "KPUMIN = -0.3", "KPUMAX = 0.3",
            "[SLIP_ANGLE_RANGE]", "ALPMIN = -0.25", "ALPMAX = 0.25",
            "[INCLINATION_ANGLE_RANGE]", "CAMMIN = -0.07", "CAMMAX = 0.07",
            "[VERTICAL_FORCE_RANGE]", "FZMIN = 100", "FZMAX = 3000",
            "[SCALING_COEFFICIENTS]", "LFZO = 1", "LCX = 1", "LMUX = 1", "LEX = 1", "LKX = 1", "LHX = 1", "LVX = 1", "LCY = 1", "LMUY = 1",
            "LEY = 1", "LKY = 1", "LHY = 1", "LVY = 1", "LGAY = 1", "LTR = 1", "LRES = 1", "LXAL = 1", "LYKA = 1", "LVYKA = 1",
            "[LONGITUDINAL_COEFFICIENTS]", "PCX1 = 1.6", "PDX1 = 1.45", "PDX2 = -0.08", "PDX3 = 0", "PEX1 = 0.2", "PEX2 = 0", "PEX3 = 0", "PEX4 = 0",
            "PKX1 = 30", "PKX2 = 0", "PKX3 = 0", "PHX1 = 0", "PHX2 = 0", "PVX1 = 0", "PVX2 = 0",
            "RBX1 = 12", "RBX2 = 10", "RCX1 = 1.0", "REX1 = 0", "REX2 = 0", "RHX1 = 0",
            "[LATERAL_COEFFICIENTS]", "PCY1 = 1.4", $"PDY1 = {MuY}", "PDY2 = -0.1", "PDY3 = 2", "PEY1 = 0", "PEY2 = 0", "PEY3 = 0", "PEY4 = 0",
            $"PKY1 = {pky1}", $"PKY2 = {PKY2}", "PKY3 = 0.3", "PHY1 = 0", "PHY2 = 0", "PHY3 = 0", "PVY1 = 0", "PVY2 = 0", "PVY3 = 0.15", "PVY4 = 0",
            "RBY1 = 10", "RBY2 = 8", "RBY3 = 0", "RCY1 = 1.0", "REY1 = 0", "REY2 = 0", "RHY1 = 0", "RHY2 = 0",
            "RVY1 = 0", "RVY2 = 0", "RVY3 = 0", "RVY4 = 0", "RVY5 = 0", "RVY6 = 0",
            "[ALIGNING_COEFFICIENTS]", "QBZ1 = 8", "QBZ2 = 0", "QBZ3 = 0", "QBZ4 = 0", "QBZ5 = 0", "QBZ9 = 10", "QBZ10 = 0", "QCZ1 = 1.2",
            "QDZ1 = 0.08", "QDZ2 = 0", "QDZ3 = 0", "QDZ4 = 0", "QDZ6 = 0.002", "QDZ7 = 0", "QDZ8 = 0", "QDZ9 = 0",
            "QEZ1 = -1", "QEZ2 = 0", "QEZ3 = 0", "QEZ4 = 0", "QEZ5 = 0", "QHZ1 = 0", "QHZ2 = 0", "QHZ3 = 0", "QHZ4 = 0") + "\n";
    }

    static void Corner(AxleDef ax, double x0, bool steered)
    {
        double yo = Track / 2, yi = yo - ArmLength - 50; // outboard ball joints 40 / 60 mm inboard of the contact patch
        void P(string k, double x, double y, double z) => ax.Points[k] = new PointPair(new Vec3(x, y, z));
        P("contact", x0, yo, 0); P("wheelc", x0, yo, WheelRadius);
        P("brg_o", x0, yo + 20, WheelRadius); P("brg_i", x0, yo - 40, WheelRadius);
        // lower and upper wishbones: horizontal, the same length, pivot axes along x
        P("lwb_o", x0, yo - 40, 110); P("lwb_f", x0 + 150, yo - 40 - ArmLength, 110); P("lwb_r", x0 - 150, yo - 40 - ArmLength, 110);
        P("uwb_o", x0, yo - 60, 290); P("uwb_f", x0 + 150, yo - 60 - ArmLength, 290); P("uwb_r", x0 - 150, yo - 60 - ArmLength, 290);
        // toe link (the tie rod on the front rack): parallel to the wishbones and the same length, steering arm 70 mm behind the axle
        P("toe_o", x0 - 70, yo - 50, WheelRadius); P("toe_i", x0 - 70, yo - 50 - ArmLength, WheelRadius);
        ax.Layout.Toe = steered ? ToeLink.Steering : ToeLink.TieRod;
        ax.Layout.Springs = SpringLayout.Corner;
        ax.Masses["hub"] = new MassPair { L = CornerMass, OriginL = "{wheelc}" };
    }

    /// <summary>The example car, everything on.</summary>
    public static Vehicle Car()
    {
        var v = new Vehicle { Name = "Validation example (made up)" };
        Corner(v.Front, Wheelbase, true); Corner(v.Rear, 0, false);
        v.ChassisMass = ChassisMass; v.ChassisCoG = new Vec3(CgX, 0, CgZ); v.ChassisIxx = 15; v.ChassisIyy = 60; v.ChassisIzz = 70;
        v.CoP = new Vec3(Wheelbase * AeroFront, 0, 280); v.RackMass = 0; // the rack's mass would sit on the front axle line, off the hand calcs
        foreach (var (sp, k, arb) in new[] { (v.FrontSprings, FrontRate, FrontArb), (v.RearSprings, RearRate, 0.0) })
        {
            sp.CornerK = k; sp.ArbWheelRate = arb; sp.BumpStopTravel = 40; sp.DroopLimit = -50;
            sp.CornerDamper = new DamperCurve { LowSpeedBump = 2500, HighSpeedBump = 900, KneeBump = 0.05, LowSpeedRebound = 3500, HighSpeedRebound = 1300, KneeRebound = 0.05 };
        }
        var t = v.Tyres;
        t.FrontTirName = "validation_front.tir"; t.FrontTirText = Tir("validation_front", KappaFront);
        t.RearTirName = "validation_rear.tir"; t.RearTirText = Tir("validation_rear", KappaRear); t.RearOwnModel = true;
        t.GripScale = 1; t.RollingResistance = 0.015; t.RelaxationLength = 0.25; t.WheelInertia = 0.25;
        var a = v.Aero; a.ClA = ClA; a.CdA = CdA; a.Rho = Rho; a.FrontShare = AeroFront; a.BalanceFromCoP = false; a.Mode = AeroMode.Fixed;
        var pt = v.Powertrain;
        pt.Layout = DriveLayout.RearWheelDrive; pt.Type = DriveType.InboardMotorsHalfshafts; pt.Motors = 2; pt.Ratio = 12; pt.Efficiency = 0.95;
        pt.TorqueRpm = new double[] { 0, 10000, 15000, 18000 }; pt.TorqueNm = new double[] { 35, 35, 22, 0 }; pt.RpmLimit = 18000;
        pt.PowerLimitKw = 80; pt.RotorInertia = 0.0002; pt.EnvelopeInSolve = false; pt.MotorDragInSolve = false;
        var st = v.Steering; st.RackMmPerRev = 90; st.MaxRackTravel = 30; st.RackDof = true;
        return v;
    }

    /// <summary>The car a hand calculation describes: no aligning moment, camber thrust or load sensitivity, no rolling resistance
    /// (it pulls harder on the more loaded outside wheels, a small yaw moment of its own), rigid steering.</summary>
    public static Vehicle Ideal(bool aero = false)
    {
        var v = Car();
        foreach (var e in new[] { v.Tyres.FrontEdits, v.Tyres.RearEdits })
            foreach (var k in new[] { "QDZ1", "QDZ6", "PVY3", "PKY3", "PDY2", "PDY3" }) e["Y:" + k] = 0;
        v.Steering.RackDof = false; v.Tyres.RollingResistance = 0;
        if (!aero) { v.Aero.ClA = 0; v.Aero.CdA = 0; }
        return v;
    }

    /// <summary>Slip angle (rad) at which the Ideal() tyre gives a lateral force of a times its load: the PAC2002 lateral force
    /// mu Fz sin(C atan(B alpha)) with no curvature or shifts, solved for alpha. B C mu = kappa (the cornering stiffness per unit load).</summary>
    public static double SlipFor(double a, double kappa)
    {
        const double C = 1.4; double B = kappa / (C * MuY);
        return Math.Tan(Math.Asin(a / MuY) / C) / B;
    }

    public static SimSettings Sim() => new SimSettings { TimeStep = 0.001, TractionControl = true, Abs = true };
}
