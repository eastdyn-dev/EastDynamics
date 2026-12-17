// EastDynamics - Kernel A (the kinematic solver behind the 15-DOF model's corner tables) sampled the way the K&C rig
// reports: camber and wheel heading at a given wheel travel and rack position, so the rig and the tables can be overlaid.
using System;
using EastLap.Core;
using EastLap.Dynamics;

namespace EastLap.Chrono
{
    public static class KernelA
    {
        /// <summary>Camber (deg, negative = top in) and wheel heading (deg, + = nose left) of corner i at travel (mm) and rack (mm).</summary>
        public static (double camber, double heading) At(VehicleModel m, int i, double travelMm, double rack)
        {
            var ct = m.T.C[i]; if (!ct.Steered) rack = 0;
            var w = ct.Weights(travelMm, rack);
            double nx = CornerTable.E(ct.Nx, w), ny = CornerTable.E(ct.Ny, w), nz = CornerTable.E(ct.Nz, w);
            double sgn = ct.Left ? 1 : -1; if (Math.Sign(ny) != Math.Sign(sgn)) { nx = -nx; ny = -ny; nz = -nz; }   // outward spin axis
            double camber = -Math.Asin(Math.Max(-1, Math.Min(1, nz))) * Geo.Rad;
            double ax = ct.Left ? nx : -nx, ay = ct.Left ? ny : -ny;  // the +y (left) spindle axis
            return (camber, Math.Atan2(-ax, ay) * Geo.Rad);
        }

        public static readonly string[] Corners = { "FL", "FR", "RL", "RR" };
    }
}
