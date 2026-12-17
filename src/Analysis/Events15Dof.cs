// EastDynamics - 15-DOF versions of full-vehicle events that have no counterpart elsewhere in the core: constant-radius
// cornering with a slow speed ramp (the path-following driver on several laps of a circle), as the multibody car's.
using System;
using System.Linq;
using System.Threading;
using EastLap.Dynamics;
using EastLap.Model;

namespace EastLap.Analysis
{
    public static class Events15Dof
    {
        /// <summary>Constant radius: the car follows a circle (left or right) while the speed ramps from v0 to v1 over the laps;
        /// the run ends at the last lap or when the car can no longer hold the circle.</summary>
        public static SimResult ConstantRadius(VehicleModel m, SimSettings s, double radius, double v0Kmh, double v1Kmh, double laps, bool left, CancellationToken ct = default(CancellationToken))
        {
            radius = Math.Max(3, radius); laps = Math.Max(0.5, laps); int per = 240, n = (int)Math.Ceiling(per * laps) + 1;
            var xs = new double[n]; var ys = new double[n]; var ws = new double[n];
            for (int i = 0; i < n; i++) { double a = 2 * Math.PI * i / per; xs[i] = radius * Math.Sin(a); ys[i] = (left ? 1 : -1) * radius * (1 - Math.Cos(a)); ws[i] = 3; }
            var path = Track.FromPoints(xs, ys, ws, false, 0.25, "Constant radius", 0);
            double v0 = Math.Max(2, v0Kmh / 3.6), v1 = Math.Max(v0 + 0.5, v1Kmh / 3.6), L = path.Length;
            var vref = path.S.Select(sv => v0 + (v1 - v0) * sv / L).ToArray();
            var aref = vref.Select(v => v * (v1 - v0) / L).ToArray();
            var drv = new PathDriver(m, path, vref, aref, s);
            var run = LapSim.Replay(m, path, drv, s, new LapOptions { Name = "Constant radius", RecordDt = 0.01 }, out _, out double fail, ct);
            if (!double.IsNaN(fail)) run.Notes.Add($"The car could not hold the {radius:F1} m circle beyond {fail:F0} m of the run.");
            return run;
        }
    }
}
