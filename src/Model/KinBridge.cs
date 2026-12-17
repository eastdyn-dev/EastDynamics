// EastDynamics - converts builder hardpoints into Kernel A corners and rocker systems.
using System;
using System.Collections.Generic;
using EastLap.Core;
using EastLap.Kinematics;

namespace EastLap.Model
{
    public static class KinBridge
    {
        public static CornerDef Corner(AxleDef ax, bool left)
        {
            Func<string, Vec3> P = k => ax.P(k, left);
            var wc = P("wheelc"); var cp = P("contact");
            var sp = (P("brg_o") - P("brg_i")).Normalized();
            if (sp.Norm2 < 1e-12) sp = new Vec3(0, left ? 1 : -1, 0);
            double R = cp.Norm2 > 0 || wc.Norm2 > 0 ? Vec3.Dist(wc, cp) : 207;
            if (R < 50) R = wc.Z > 50 ? wc.Z : 207;
            var c = new CornerDef
            {
                Axle = ax.Axle, Sgn = left ? 1 : -1,
                CLF = P("lwb_f"), CLA = P("lwb_r"), CUF = P("uwb_f"), CUA = P("uwb_r"), TIE0 = P("toe_i"),
                PL = P("lwb_o"), PU = P("uwb_o"), PS = P("toe_o"), WC = wc, SP0 = sp, TyreRadius = R,
                HasRack = ax.Layout.Toe == ToeLink.Steering,
            };
            var rackAxis = ax.P("toe_i", true) - ax.P("toe_i", false);
            c.RackAxis = rackAxis.Norm > 1e-9 ? rackAxis.Normalized() : Vec3.UnitY;
            if (ax.Layout.RodOn == RodMount.Upright && ax.Has("rod_w")) c.Extra = new[] { P("rod_w") };
            return c;
        }

        public static VehicleParams Params(Vehicle v, VehicleDerived d = null)
        {
            d = d ?? VehicleDerived.Compute(v);
            return new VehicleParams
            {
                WheelbaseMm = d.WheelbaseMm > 0 ? d.WheelbaseMm : 1525, CgHeightMm = d.CG.Z > 0 ? d.CG.Z : 223,
                WeightDistRear = d.RearWeightFraction, BrakeBiasFront = v.Brakes.BiasFront,
                DriveRear = v.Powertrain.Layout == DriveLayout.RearWheelDrive ? 1 : v.Powertrain.Layout == DriveLayout.FrontWheelDrive ? 0 : v.Powertrain.PowerBiasRear
            };
        }

        public static AxleKinematics Axle(Vehicle v, string axle, VehicleParams p = null)
        {
            var ax = v.Axle(axle); p = p ?? Params(v);
            return new AxleKinematics(Corner(ax, true), Corner(ax, false), p);
        }

        public static bool HasRocker(AxleDef ax)
        {
            if (!(ax.Has("rk_f") && ax.Has("rk_r") && ax.Has("rod_r") && ax.Has("rod_w"))) return false;
            return ax.Layout.Springs == SpringLayout.Corner ? ax.Has("spr_r") && ax.Has("spr_c") : ax.Has("heave") && ax.Has("roll");
        }

        public static RockerSystem Rocker(Vehicle v, string axle, AxleKinematics ak)
        {
            var ax = v.Axle(axle); if (!HasRocker(ax)) return null;
            bool corner = ax.Layout.Springs == SpringLayout.Corner;
            Func<bool, RockerDef> rd = left => new RockerDef
            {
                PivFor = ax.P("rk_f", left), PivAft = ax.P("rk_r", left), RodRocker = ax.P("rod_r", left), RodWheel = ax.P("rod_w", left),
                HevPnt = corner ? ax.P("spr_r", left) : ax.P("heave", left), RolPnt = corner ? ax.P("spr_c", left) : ax.P("roll", left)
            };
            return new RockerSystem(ak, rd(true), rd(false), ax.Layout.RodOn, corner);
        }
    }
}
