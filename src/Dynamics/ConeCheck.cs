// EastDynamics - cones down or out: which of the course's cones the car touches on a lap. The car is a rectangle around its
// CG (the tyres' outer edges: half track + tyre half width either side, from the rear tyres' back to the front tyres' front)
// moved along the driven path with its heading; a cone is struck when that rectangle comes within the cone's base radius of
// its centre. FSAE autocross and endurance add 2 s per cone down or out (a touched cone that stays standing in its box costs
// nothing, so the count is the most it would cost).
using System;
using System.Collections.Generic;
using System.Linq;
using EastLap.Core;

namespace EastLap.Dynamics
{
    public sealed class ConeHit
    {
        /// <summary>Index into Track.Cones, cone position (m), distance along the course (m), time (s), how far the car is into the cone (m).</summary>
        public int Cone; public double X, Y, S, Time, Overlap;
    }

    public sealed class ConeReport
    {
        public List<ConeHit> Hits = new List<ConeHit>();
        /// <summary>Penalty (s) at 2 s per cone down or out.</summary>
        public double PenaltyS => 2.0 * Hits.Count;
        public double WorstOverlap => Hits.Count == 0 ? 0 : Hits.Max(h => h.Overlap);
        /// <summary>The car's footprint used: half width, ahead of / behind the CG (m).</summary>
        public double Half, Front, Rear;
        public string Describe() => Hits.Count == 0 ? "no cones struck" : $"{Hits.Count} cone{(Hits.Count == 1 ? "" : "s")} struck (+{PenaltyS:F0} s), worst {100 * WorstOverlap:F0} cm into a cone";
    }

    public static class ConeCheck
    {
        public const double PenaltyPerCone = 2.0;
        /// <summary>
        /// Cones the car's footprint touches along a path (x, y in m, heading in rad, time in s, optional). The footprint comes
        /// from the steering-lock geometry (wheelbase, CG, half tracks, tyre half width) and a tyre radius.
        /// </summary>
        public static ConeReport Run(Track track, double[] x, double[] y, double[] psi, double[] t, SteeringLock lk, double tyreRadius = 0.23)
        {
            var rep = new ConeReport();
            lk = lk ?? new SteeringLock();
            rep.Half = Math.Max(lk.HalfTrackF, lk.HalfTrackR) + lk.TyreHalfWidth; rep.Front = lk.Wheelbase - lk.RearToCg + tyreRadius; rep.Rear = lk.RearToCg + tyreRadius;
            var cones = track?.Cones; if (cones == null || cones.Count == 0 || x == null || y == null || psi == null) return rep;
            double cr = track.ConeRadius > 0 ? track.ConeRadius : 0.15, reach = Math.Sqrt(Math.Pow(Math.Max(rep.Front, rep.Rear), 2) + rep.Half * rep.Half) + cr;
            // a coarse grid of the cones so each sample only looks at the cones near it
            double cell = Math.Max(2.0, reach); var grid = new Dictionary<long, List<int>>();
            long Key(double px, double py) => ((long)Math.Floor(px / cell) << 32) ^ (uint)(int)Math.Floor(py / cell);
            for (int k = 0; k < cones.Count; k++) { var key = Key(cones[k][0], cones[k][1]); if (!grid.TryGetValue(key, out var l)) grid[key] = l = new List<int>(); l.Add(k); }
            var best = new Dictionary<int, ConeHit>(); int n = Math.Min(x.Length, Math.Min(y.Length, psi.Length));
            for (int i = 0; i < n; i++)
            {
                if (!Stats.Finite(x[i]) || !Stats.Finite(y[i]) || !Stats.Finite(psi[i])) continue;
                double c = Math.Cos(psi[i]), s = Math.Sin(psi[i]); int gx = (int)Math.Floor(x[i] / cell), gy = (int)Math.Floor(y[i] / cell);
                for (int ax = gx - 1; ax <= gx + 1; ax++)
                    for (int ay = gy - 1; ay <= gy + 1; ay++)
                    {
                        if (!grid.TryGetValue(((long)ax << 32) ^ (uint)ay, out var list)) continue;
                        foreach (int k in list)
                        {
                            double dx = cones[k][0] - x[i], dy = cones[k][1] - y[i]; if (dx * dx + dy * dy > reach * reach) continue;
                            double lx = c * dx + s * dy, ly = -s * dx + c * dy;
                            double ex = Math.Max(-rep.Rear - lx, lx - rep.Front), ey = Math.Abs(ly) - rep.Half;
                            double d = ex > 0 && ey > 0 ? Math.Sqrt(ex * ex + ey * ey) : Math.Max(ex, ey);
                            double into = cr - d; if (into <= 0) continue;
                            if (!best.TryGetValue(k, out var h)) best[k] = h = new ConeHit { Cone = k, X = cones[k][0], Y = cones[k][1], Time = t != null && i < t.Length ? t[i] : double.NaN, Overlap = into };
                            else if (into > h.Overlap) h.Overlap = into;
                        }
                    }
            }
            foreach (var h in best.Values) h.S = Station(track, h.X, h.Y);
            rep.Hits = best.Values.OrderBy(h => h.S).ToList();
            return rep;
        }
        static double Station(Track r, double x, double y)
        {
            double b = double.MaxValue, s = 0; for (int i = 0; i < r.N; i++) { double d = (r.X[i] - x) * (r.X[i] - x) + (r.Y[i] - y) * (r.Y[i] - y); if (d < b) { b = d; s = r.S[i]; } }
            return s;
        }
    }
}
