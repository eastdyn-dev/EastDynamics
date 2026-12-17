// EastDynamics - track builder: a course as a reference path (digitised points or straight / arc elements) plus
// cone features along it (slalom, offset slalom, lane change, passing zone, reducing radius, hairpin). The features are
// turned into real left / right course boundaries - slalom and lane-change gates pinch the course to one side of each cone -
// so the optimised racing line has to weave and cannot cut where the cones are. Includes the FSAE course rules check
// (Formula SAE rules: Autocross D.11.1.1, Endurance D.12.2.2) and a preset reconstructed from the FSAE-A 2026 dynamic
// event layout at The Bend.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using EastLap.Core;

namespace EastLap.Dynamics
{
    public enum CourseEvent { Autocross, Endurance }
    public enum FeatureType { Slalom, OffsetSlalom, LaneChange, Passing, ReducingRadius, Hairpin, Chicane }
    public enum PathElement { Straight, Arc, Clothoid }

    public sealed class TrackFeature
    {
        public FeatureType Type = FeatureType.Slalom;
        /// <summary>Start distance along the reference path (m) and length (m).</summary>
        public double Start, Length = 50;
        /// <summary>Slalom cone spacing (m) - for a reducing-radius slalom the first gap; offset slalom lateral cone offset /
        /// lane-change lateral shift (m).</summary>
        public double Spacing = 10, Offset = 1.5;
        /// <summary>Reducing-radius slalom: the last gap (m); the gaps shrink geometrically from Spacing to this, so each bend of
        /// the weave is tighter than the one before. 0 = the event's slalom spacing range (Spacing 0 = its maximum, this 0 = its minimum).</summary>
        public double SpacingEnd = 0;
        /// <summary>+1: the first gate is passed on the left of its cone (lane change: move to the left); -1: the other way.</summary>
        public int Side = 1;
        /// <summary>Hairpin: outside radius of the 180 deg turn (m) around a single apex cone (FSAE minimum 9 m outside diameter).</summary>
        public double Radius = 4.5;
        public string Note = "";
    }

    /// <summary>A hairpin built into the path: the 180 deg arc around the apex cone plus the lead-in / lead-out turns.</summary>
    public sealed class HairpinFit
    {
        public TrackFeature Feature; public bool Ok; public string Message = "";
        /// <summary>Final stations of the replaced window and of the 180 deg arc (m).</summary>
        public double W0, W1, A0, A1;
        /// <summary>Apex cone (centre of the turn), outer radius, reference radius, lead radius (m), turn side (+1 left, -1 right).</summary>
        public double Cx, Cy, Ro, Rp, R1; public int Side;
        /// <summary>Lead-in / lead-out turn angles (deg, + left) and the straight before / after them (m).</summary>
        public double Lead1Deg, Lead2Deg, Straight;
        /// <summary>Length of the parallel lanes either side of the 180 deg arc (m), their final stations, and the lane direction into the turn (rad).</summary>
        public double Lane, U0, U1, Dir;
        /// <summary>Direction from the apex cone to the start of the arc (rad).</summary>
        public double Phi0;
    }

    public sealed class PathSegment
    {
        public PathElement Type = PathElement.Straight;
        /// <summary>Straight: length (m). Arc: centreline radius (m) and turn angle (deg, + left, - right). Clothoid (transition): length (m),
        /// start and end radius (m, 0 = straight, i.e. no curvature), turning to the side of the angle's sign; the curvature changes
        /// linearly with distance, as on roads and in CarSim-style track elements.</summary>
        public double Length = 50, Radius = 20, Angle = 90;
        /// <summary>Arc end radius for a reducing-radius turn (0 = constant radius).</summary>
        public double Radius2 = 0;
    }

    public sealed class TrackDesign
    {
        public string Name = "New track"; public CourseEvent Event = CourseEvent.Endurance;
        /// <summary>Course width between the edge cones (m) and cone base radius (m).</summary>
        public double Width = 4.5, ConeRadius = 0.15;
        /// <summary>Reference path: digitised points (x, y in m, closed loop) when present, else the segments (auto-closed).</summary>
        public List<double[]> Points = new List<double[]>();
        public List<PathSegment> Segments = new List<PathSegment>();
        public List<TrackFeature> Features = new List<TrackFeature>();
        public string Notes = "";
    }

    public sealed class BuiltTrack
    {
        public Track Track; public Track Reference; public List<double[]> Cones = new List<double[]>();
        public double[] LeftX, LeftY, RightX, RightY;
        public List<(string check, string value, string limit, bool ok)> Checks = new List<(string, string, string, bool)>();
        public List<(TrackFeature f, double x, double y)> Labels = new List<(TrackFeature, double, double)>();
        public List<HairpinFit> Hairpins = new List<HairpinFit>();
        /// <summary>Design station (along the drawn reference path, as the features are entered) to the built course station.</summary>
        public Func<double, double> Station = s => s;
    }

    public static class TrackRules
    {
        public sealed class Spec { public double AvgLo, AvgHi, StraightHairpins, StraightWide, TurnDiaLo, TurnDiaHi, HairpinOd, SlalomLo, SlalomHi, MinWidth, Length; public string Rule; }
        /// <summary>Formula SAE course specifications (Autocross D.11.1.1, Endurance D.12.2.2).</summary>
        public static Spec For(CourseEvent e) => e == CourseEvent.Autocross
            ? new Spec { Rule = "Autocross (FSAE D.11.1.1)", AvgLo = 40, AvgHi = 48, StraightHairpins = 60, StraightWide = 45, TurnDiaLo = 23, TurnDiaHi = 45, HairpinOd = 9, SlalomLo = 7.62, SlalomHi = 12.19, MinWidth = 3.5, Length = 800 }
            : new Spec { Rule = "Endurance (FSAE D.12.2.2)", AvgLo = 48, AvgHi = 57, StraightHairpins = 77, StraightWide = 61, TurnDiaLo = 30, TurnDiaHi = 54, HairpinOd = 9, SlalomLo = 9, SlalomHi = 15, MinWidth = 4.5, Length = double.NaN };
    }

    public static class TrackBuilder
    {
        const double Ds = 0.5;

        /// <summary>
        /// Gaps of a reducing-radius slalom: shrinking geometrically from g0 to g1, as many as fit in the length (the cone set is
        /// centred in the feature). Rule defaults when g0 / g1 are 0.
        /// </summary>
        public static double[] ReducingGaps(TrackFeature f, CourseEvent ev, double length)
        {
            var sp = TrackRules.For(ev);
            double g0 = f.Spacing > 0 ? f.Spacing : sp.SlalomHi, g1 = f.SpacingEnd > 0 ? f.SpacingEnd : sp.SlalomLo;
            g0 = Math.Max(3, g0); g1 = Math.Max(3, Math.Min(g0, g1));
            double[] best = { Math.Min(g0, Math.Max(3, length)) };
            for (int n = 2; n < 60; n++)
            {
                double q = Math.Pow(g1 / g0, 1.0 / (n - 1)); var g = Enumerable.Range(0, n).Select(k => g0 * Math.Pow(q, k)).ToArray();
                if (g.Sum() > length + 1e-6) break; best = g;
            }
            return best;
        }

        /// <summary>Rough radius of each bend of a slalom weave with gap g: the line passes each cone with the CG a car half-width
        /// plus clearance (0.75 m) beyond the cone, i.e. a sine of half-period g and that amplitude: R ~ g^2 / (pi^2 A).</summary>
        public static double WeaveRadius(double gap, double coneOffset, double coneR) { double a = 0.75 + coneR + 0.5 * Math.Abs(coneOffset); return gap * gap / (Math.PI * Math.PI * a); }

        /// <summary>Reference path at 0.5 m spacing from the points (smoothed) or the segments.</summary>
        public static Track Reference(TrackDesign d)
        {
            if (d.Points != null && d.Points.Count >= 10)
            {
                var x = d.Points.Select(p => p[0]).ToArray(); var y = d.Points.Select(p => p[1]).ToArray();
                // dense, smoothed loop through the digitised points
                var t0 = Track.FromPoints(x, y, x.Select(_ => d.Width).ToArray(), true, 1.0, d.Name, 12);
                return Track.FromPoints(t0.X, t0.Y, t0.W, true, Ds, d.Name, 4);
            }
            var px = new List<double> { 0 }; var py = new List<double> { 0 }; double psi = Math.PI / 2, cx = 0, cy = 0;
            foreach (var sg in d.Segments)
            {
                if (sg.Type == PathElement.Clothoid)
                {
                    double side = sg.Angle < 0 ? -1 : 1, k1 = sg.Radius > 0.5 ? side / sg.Radius : 0, k2 = sg.Radius2 > 0.5 ? side / sg.Radius2 : 0, L = Math.Max(0.5, sg.Length);
                    int n = Math.Max(4, (int)Math.Ceiling(L / Ds)); double h = L / n;
                    for (int i = 1; i <= n; i++)
                    {
                        double kMid = k1 + (k2 - k1) * (i - 0.5) / n, dpsi = kMid * h;
                        cx += Math.Cos(psi + 0.5 * dpsi) * h; cy += Math.Sin(psi + 0.5 * dpsi) * h; psi += dpsi; px.Add(cx); py.Add(cy);
                    }
                }
                else if (sg.Type == PathElement.Straight)
                {
                    int n = Math.Max(1, (int)Math.Ceiling(sg.Length / Ds));
                    for (int i = 1; i <= n; i++) { px.Add(cx + Math.Cos(psi) * sg.Length * i / n); py.Add(cy + Math.Sin(psi) * sg.Length * i / n); }
                    cx = px.Last(); cy = py.Last();
                }
                else
                {
                    double ang = sg.Angle * Geo.Deg, r1 = Math.Max(1, sg.Radius), r2 = sg.Radius2 > 0 ? sg.Radius2 : r1;
                    double len = Math.Abs(ang) * 0.5 * (r1 + r2); int n = Math.Max(4, (int)Math.Ceiling(len / Ds));
                    for (int i = 1; i <= n; i++)
                    {
                        double f = (i - 0.5) / n, r = r1 + (r2 - r1) * f, dpsi = Math.Sign(ang) * (len / n) / r;
                        cx += Math.Cos(psi + 0.5 * dpsi) * len / n; cy += Math.Sin(psi + 0.5 * dpsi) * len / n; psi += dpsi; px.Add(cx); py.Add(cy);
                    }
                }
            }
            if (px.Count > 2 && Math.Sqrt(px.Last() * px.Last() + py.Last() * py.Last()) < 1e-6) { px.RemoveAt(px.Count - 1); py.RemoveAt(py.Count - 1); }
            bool closed = Math.Sqrt(Math.Pow(px.Last() - px[0], 2) + Math.Pow(py.Last() - py[0], 2)) < 15;
            return Track.FromPoints(px.ToArray(), py.ToArray(), px.Select(_ => d.Width).ToArray(), true, Ds, d.Name, closed ? 1 : 3);
        }

        // ------------------------------------------------------------------ hairpins
        static double WrapPi(double a) { while (a > Math.PI) a -= 2 * Math.PI; while (a < -Math.PI) a += 2 * Math.PI; return a; }

        /// <summary>Exact pose after a chain of (length, curvature) pieces.</summary>
        static (double x, double y, double psi) Integrate(double x, double y, double psi, IEnumerable<(double len, double k)> parts)
        {
            foreach (var (len, k) in parts)
            {
                if (Math.Abs(k) < 1e-12) { x += len * Math.Cos(psi); y += len * Math.Sin(psi); }
                else { x += (Math.Sin(psi + k * len) - Math.Sin(psi)) / k; y += (Math.Cos(psi) - Math.Cos(psi + k * len)) / k; psi += k * len; }
            }
            return (x, y, psi);
        }

        /// <summary>straight d, lead turn th1, parallel lane, 180 deg turn, parallel lane, lead turn th2, straight d.</summary>
        static (double len, double k)[] HairpinParts(double d, double th1, double th2, double r1, double rp, int side, double lane)
            => new[] { (d, 0.0), (Math.Abs(th1) * r1, Math.Sign(th1) / r1), (lane, 0.0), (Math.PI * rp, side / rp), (lane, 0.0), (Math.Abs(th2) * r1, Math.Sign(th2) / r1), (d, 0.0) };

        /// <summary>
        /// Fits a hairpin into the base path around the feature's mid station: from the pose at the window start a straight, a lead
        /// turn, a lane, the full 180 deg turn around the apex cone (outside radius f.Radius), the parallel return lane on the other
        /// side of a cone divider, the second lead turn and a straight that end exactly on the pose at the window end (position and
        /// heading). The parallel lanes (one hairpin radius long) are what force the full 180 deg: the line cannot cut across the
        /// divider, so the U is 2 x radius wide on the outside and the car turns round the apex cone. The two lead turns carry the heading change of the replaced
        /// stretch, so on a straight the course swings out, turns 180 deg and swings back (a keyhole); at a corner it swings wide
        /// first. The lead radius keeps the inside edge of the lead lanes at the hairpin radius. The window grows until it fits.
        /// </summary>
        static HairpinFit FitHairpin(Track r0, TrackFeature f, double width, double coneR, out List<double[]> pts, out double sa, out double sb)
        {
            var hf = new HairpinFit { Feature = f, Side = f.Side >= 0 ? 1 : -1 }; pts = null; sa = sb = 0;
            double ro = Math.Max(1.5, f.Radius), ri = Math.Max(0.05, coneR), rp = 0.5 * (ro + ri), r1 = ro + 0.5 * width;
            hf.Ro = ro; hf.Rp = rp; hf.R1 = r1;
            double lane = ro; hf.Lane = lane;
            double sc = f.Start + 0.5 * f.Length, h = r0.Length / r0.N, l0 = Math.Max(f.Length, 2 * r1 + 2 * rp);
            hf.Message = "could not be fitted: lengthen the feature or move it away from the neighbouring corner";
            for (double lw = l0; lw <= l0 + 80; lw += 2)
            {
                double a = sc - 0.5 * lw, b = sc + 0.5 * lw;
                if (r0.Closed && (a < 0.5 || b > r0.Length - 0.5)) { hf.Message = "crosses the start / finish line: move it"; break; }
                double xa = r0.XAt(a), ya = r0.YAt(a), pa = r0.PsiAt(a), xb = r0.XAt(b), yb = r0.YAt(b), pb = r0.PsiAt(b);
                double dint = 0; for (double s = a; s < b; s += h) dint += r0.KAt(s) * Math.Min(h, b - s);
                double dpsi = dint + WrapPi(pb - pa - dint);
                if (Math.Abs(dpsi) > 150 * Geo.Deg) continue;
                double thm = 0.5 * (dpsi - hf.Side * Math.PI), lim = Math.Min(150 * Geo.Deg - Math.Abs(thm), 120 * Geo.Deg);
                double vx = Math.Cos(pa) + Math.Cos(pa + dpsi), vy = Math.Sin(pa) + Math.Sin(pa + dpsi), v2 = vx * vx + vy * vy;
                if (v2 < 0.25 || lim <= 0) continue;
                // equal straights d at both ends: (Pb - Pa - D(delta)) must be parallel to (ta + tb); delta splits the lead turns
                Func<double, (double rx, double ry)> R = del => { var e = Integrate(xa, ya, pa, HairpinParts(0, thm + del, thm - del, r1, rp, hf.Side, lane)); return (xb - e.x, yb - e.y); };
                Func<double, double> G = del => { var q = R(del); return vx * q.ry - vy * q.rx; };
                double best = double.NaN, bestD = 0, step = 0.5 * Geo.Deg, g0 = G(-lim);
                for (double del = -lim + step; del <= lim + 1e-9; del += step)
                {
                    double g1 = G(del);
                    if (g1 == 0 || Math.Sign(g1) != Math.Sign(g0))
                    {
                        double lo = del - step, hi = del, glo = g0;
                        for (int it = 0; it < 60; it++) { double mid = 0.5 * (lo + hi), gm = G(mid); if (Math.Sign(gm) == Math.Sign(glo)) { lo = mid; glo = gm; } else hi = mid; }
                        double root = 0.5 * (lo + hi); var q = R(root); double dd = (vx * q.rx + vy * q.ry) / v2;
                        if (dd >= -1e-6 && (double.IsNaN(best) || Math.Abs(root) < Math.Abs(best))) { best = root; bestD = Math.Max(0, dd); }
                    }
                    g0 = g1;
                }
                if (double.IsNaN(best)) continue;
                var parts = HairpinParts(bestD, thm + best, thm - best, r1, rp, hf.Side, lane);
                var end = Integrate(xa, ya, pa, parts);
                if (Math.Sqrt(Math.Pow(end.x - xb, 2) + Math.Pow(end.y - yb, 2)) > 0.05) continue;
                // sample the new piece every 0.25 m (exact arcs)
                pts = new List<double[]> { new[] { xa, ya } }; double x = xa, y = ya, psi = pa, u = 0;
                for (int pi = 0; pi < parts.Length; pi++)
                {
                    var (len, k) = parts[pi];
                    if (pi == 2) hf.U0 = u;
                    if (pi == 3) { hf.A0 = u; hf.Cx = x - hf.Side * rp * Math.Sin(psi); hf.Cy = y + hf.Side * rp * Math.Cos(psi); hf.Phi0 = Math.Atan2(y - hf.Cy, x - hf.Cx); hf.Dir = psi; }
                    int m = Math.Max(1, (int)Math.Ceiling(len / 0.25));
                    for (int j = 0; j < m; j++) { var e = Integrate(x, y, psi, new[] { (len / m, k) }); x = e.x; y = e.y; psi = e.psi; pts.Add(new[] { x, y }); }
                    u += len; if (pi == 3) hf.A1 = u; if (pi == 4) hf.U1 = u;
                }
                hf.W0 = 0; hf.W1 = u; hf.Lead1Deg = (thm + best) / Geo.Deg; hf.Lead2Deg = (thm - best) / Geo.Deg; hf.Straight = bestD;
                hf.Ok = true; hf.Message = ""; sa = a; sb = b; return hf;
            }
            pts = null; return hf;
        }

        public static BuiltTrack Build(TrackDesign d)
        {
            var b = new BuiltTrack(); var r0 = Reference(d);
            double cr = Math.Max(0.05, d.ConeRadius);
            // hairpins are geometry: each fitted hairpin replaces its window of the reference path
            var fits = new List<(HairpinFit hf, double sa, double sb, List<double[]> pts)>();
            foreach (var f in d.Features.Where(q => q.Type == FeatureType.Hairpin).OrderBy(q => q.Start))
            {
                var hf = FitHairpin(r0, f, d.Width, cr, out var hp, out double sa, out double sb);
                if (hf.Ok && fits.Any(q => sa < q.sb + 1 && sb > q.sa - 1)) { hf.Ok = false; hf.Message = "overlaps another hairpin: move it"; }
                b.Hairpins.Add(hf); if (hf.Ok) fits.Add((hf, sa, sb, hp));
            }
            var r = r0; var kb = new List<double> { 0 }; var kf = new List<double> { 0 };
            if (fits.Count > 0)
            {
                var xs = new List<double>(); var ys = new List<double>(); double prev = -1, shift = 0;
                void AddBase(double from, double to) { for (int i = 0; i < r0.N; i++) if (r0.S[i] > from + 1e-6 && r0.S[i] < to - 1e-6) { xs.Add(r0.X[i]); ys.Add(r0.Y[i]); } }
                foreach (var w in fits)
                {
                    AddBase(prev, w.sa);
                    foreach (var p in w.pts) { if (xs.Count > 0 && Math.Abs(p[0] - xs[xs.Count - 1]) + Math.Abs(p[1] - ys[ys.Count - 1]) < 1e-3) continue; xs.Add(p[0]); ys.Add(p[1]); }
                    kb.Add(w.sa); kf.Add(w.sa + shift); shift += w.hf.W1 - (w.sb - w.sa); kb.Add(w.sb); kf.Add(w.sb + shift); prev = w.sb;
                }
                AddBase(prev, r0.Length + 1);
                kb.Add(r0.Length); kf.Add(r0.Length + shift);
                r = Track.FromPoints(xs.ToArray(), ys.ToArray(), xs.Select(_ => d.Width).ToArray(), r0.Closed, Ds, d.Name, 0);
                double scl = r.Length / (r0.Length + shift); for (int i = 0; i < kf.Count; i++) kf[i] *= scl;
                for (int k = 0; k < fits.Count; k++)
                {
                    var hf = fits[k].hf; double w0 = kf[1 + 2 * k];
                    hf.A0 = w0 + hf.A0 * scl; hf.A1 = w0 + hf.A1 * scl; hf.U0 = w0 + hf.U0 * scl; hf.U1 = w0 + hf.U1 * scl; hf.W0 = w0; hf.W1 = kf[2 + 2 * k];
                }
            }
            else { kb.Add(r0.Length); kf.Add(r0.Length); }
            var KB = kb.ToArray(); var KF = kf.ToArray();
            // design (base path) station -> built course station
            Func<double, double> Map = s => Interp.Lin(r0.Wrap(s), KB, KF);
            b.Station = Map; b.Reference = r; int n = r.N; double h = r.Length / n;
            var el = Enumerable.Repeat(0.5 * d.Width, n).ToArray(); var er = Enumerable.Repeat(-0.5 * d.Width, n).ToArray();
            Func<double, int> Idx = s => ((int)Math.Round(r.Wrap(s) / h)) % n;
            // stations where the course is narrowed by a feature (slalom / lane change / chicane gates, hairpins): the edge there is
            // not a cone line, so no edge cones are placed (only the feature's own cones)
            var featureZone = new bool[n];
            // pinch: over +/- 1 m around station s the course is limited to [lo, hi] (lateral, + left), blended in over 2.5 m
            void Pinch(double s, double lo, double hi)
            {
                for (double ds = -3.5; ds <= 3.5; ds += h)
                {
                    int i = Idx(s + ds); double a = Math.Abs(ds) <= 1.0 ? 1 : 0.5 * (1 + Math.Cos(Math.PI * (Math.Abs(ds) - 1.0) / 2.5)); featureZone[i] = true;
                    el[i] = hi * a + el[i] * (1 - a); er[i] = lo * a + er[i] * (1 - a);
                }
            }
            void Cone(double s, double lat) { int i = Idx(s); double ps = r.Psi[i]; b.Cones.Add(new[] { r.X[i] - lat * Math.Sin(ps), r.Y[i] + lat * Math.Cos(ps) }); }
            foreach (var f in d.Features)
            {
                int side = f.Side >= 0 ? 1 : -1; double fs = Map(f.Start), fl = Map(f.Start + f.Length) - fs; if (fl < 0) fl += r.Length;
                switch (f.Type)
                {
                    case FeatureType.Slalom:
                    case FeatureType.OffsetSlalom:
                        {
                            double sp = Math.Max(3, f.Spacing); int nc = Math.Max(2, (int)Math.Floor(fl / sp) + 1); double s0 = fs + 0.5 * (fl - (nc - 1) * sp);
                            for (int k = 0; k < nc; k++)
                            {
                                int sd = (k % 2 == 0 ? 1 : -1) * side; double c = f.Type == FeatureType.OffsetSlalom ? sd * 0.5 * f.Offset : 0; double s = s0 + k * sp;
                                // passing on the left of the cone (sd = +1): the course there is from the cone to the left edge
                                if (sd > 0) Pinch(s, c + cr, 0.5 * d.Width + Math.Max(0, c)); else Pinch(s, -0.5 * d.Width + Math.Min(0, c), c - cr);
                                Cone(s, c);
                            }
                            break;
                        }
                    case FeatureType.LaneChange:
                        {
                            double sh = Math.Max(0.5, f.Offset), lane = Math.Max(1.8, d.Width - sh);
                            // entry gate on one side, exit gate on the other, lateral shift between the lane centres
                            double a0 = -side * 0.5 * sh, a1 = side * 0.5 * sh;
                            for (double ds = 0; ds <= 3; ds += 3) { Pinch(fs + ds, a0 - 0.5 * lane, a0 + 0.5 * lane); Pinch(fs + fl - ds, a1 - 0.5 * lane, a1 + 0.5 * lane); }
                            Cone(fs, a0 - 0.5 * lane); Cone(fs, a0 + 0.5 * lane); Cone(fs + fl, a1 - 0.5 * lane); Cone(fs + fl, a1 + 0.5 * lane);
                            break;
                        }
                    case FeatureType.Chicane:
                        {
                            double mid = fs + 0.5 * fl, a = side * Math.Max(0.5, f.Offset);
                            Pinch(mid, a > 0 ? a - 0.5 * d.Width : -0.5 * d.Width, a > 0 ? 0.5 * d.Width : a + 0.5 * d.Width); Cone(mid, a > 0 ? a - 0.5 * d.Width : a + 0.5 * d.Width);
                            break;
                        }
                    case FeatureType.ReducingRadius:
                        {
                            // a slalom whose gaps (and so the radius of each bend of the weave) get smaller and smaller
                            var g = ReducingGaps(f, d.Event, fl); double tot = g.Sum(), s = fs + 0.5 * (fl - tot);
                            for (int k = 0; k <= g.Length; k++)
                            {
                                int sd = (k % 2 == 0 ? 1 : -1) * side; double c = sd * 0.5 * Math.Max(0, f.Offset);
                                if (sd > 0) Pinch(s, c + cr, 0.5 * d.Width + Math.Max(0, c)); else Pinch(s, -0.5 * d.Width + Math.Min(0, c), c - cr);
                                Cone(s, c); if (k < g.Length) s += g[k];
                            }
                            break;
                        }
                    default: break; // passing zones are geometry of the path (checked by the rules); hairpins below
                }
            }
            // hairpins: a U with the outside edge on the 180 deg arc at the outside radius and along the two parallel lanes, the
            // inside on the apex cone and the cone divider between the lanes
            foreach (var hf in b.Hairpins.Where(q => q.Ok))
            {
                double hw = 0.5 * (hf.Ro - cr), dx = Math.Cos(hf.Dir), dy = Math.Sin(hf.Dir);
                for (int i = 0; i < n; i++)
                {
                    double s = r.S[i]; if (s < hf.U0 - 1e-6 || s > hf.U1 + 1e-6) continue; featureZone[i] = true;
                    if (s < hf.A0 || s > hf.A1) { el[i] = hw; er[i] = -hw; continue; }
                    double dist = Math.Sqrt(Math.Pow(r.X[i] - hf.Cx, 2) + Math.Pow(r.Y[i] - hf.Cy, 2));
                    if (hf.Side < 0) { el[i] = hf.Ro - dist; er[i] = -(dist - cr); } else { el[i] = dist - cr; er[i] = -(hf.Ro - dist); }
                }
                b.Cones.Add(new[] { hf.Cx, hf.Cy });
                for (int k = 0; k <= 12; k++) { double ph = hf.Phi0 + hf.Side * Math.PI * k / 12.0; b.Cones.Add(new[] { hf.Cx + (hf.Ro + cr) * Math.Cos(ph), hf.Cy + (hf.Ro + cr) * Math.Sin(ph) }); }
                // divider back from the apex cone and the outside of both lanes, every ~1.5 m
                int nl = Math.Max(1, (int)Math.Round(hf.Lane / 1.5));
                double ex = Math.Cos(hf.Phi0 + hf.Side * Math.PI), ey = Math.Sin(hf.Phi0 + hf.Side * Math.PI), sx = Math.Cos(hf.Phi0), sy = Math.Sin(hf.Phi0);
                for (int k = 1; k <= nl; k++)
                {
                    double tt = hf.Lane * k / nl, bx = hf.Cx - tt * dx, by = hf.Cy - tt * dy;
                    b.Cones.Add(new[] { bx, by });
                    b.Cones.Add(new[] { bx + (hf.Ro + cr) * sx, by + (hf.Ro + cr) * sy }); b.Cones.Add(new[] { bx + (hf.Ro + cr) * ex, by + (hf.Ro + cr) * ey });
                }
            }
            // edge cones every ~5 m along both boundaries (display) and the boundary polylines
            b.LeftX = new double[n + 1]; b.LeftY = new double[n + 1]; b.RightX = new double[n + 1]; b.RightY = new double[n + 1];
            for (int i = 0; i <= n; i++)
            {
                int k = i % n; double ps = r.Psi[k];
                b.LeftX[i] = r.X[k] - el[k] * Math.Sin(ps); b.LeftY[i] = r.Y[k] + el[k] * Math.Cos(ps); b.RightX[i] = r.X[k] - er[k] * Math.Sin(ps); b.RightY[i] = r.Y[k] + er[k] * Math.Cos(ps);
            }
            var t = Track.FromPoints(r.X, r.Y, el.Zip(er, (a, c) => a - c).ToArray(), true, 1.0, d.Name, 0, el, er);
            t.Cones = b.Cones.ToList(); t.ConeRadius = cr;
            int every = Math.Max(1, (int)Math.Round(5 / h));
            for (int i = 0; i < n; i += every)
            {
                if (featureZone[i]) continue;
                t.Cones.Add(new[] { b.LeftX[i], b.LeftY[i] }); t.Cones.Add(new[] { b.RightX[i], b.RightY[i] });
            }
            b.Track = t;
            foreach (var f in d.Features)
            {
                var hf = b.Hairpins.FirstOrDefault(q => q.Feature == f && q.Ok);
                if (hf != null) { b.Labels.Add((f, hf.Cx, hf.Cy)); continue; }
                int i = Idx(Map(f.Start + 0.5 * f.Length)); b.Labels.Add((f, r.X[i], r.Y[i]));
            }
            Check(d, b);
            return b;
        }

        /// <summary>Checks the geometry against the FSAE course specification of the event.</summary>
        static void Check(TrackDesign d, BuiltTrack b)
        {
            var sp = TrackRules.For(d.Event); var r = b.Reference; int n = r.N; double h = r.Length / n;
            void C(string name, string val, string lim, bool ok) => b.Checks.Add((name, val, lim, ok));
            C("Rule set", sp.Rule, "", true);
            C("Course width", $"{d.Width:F2} m", $">= {sp.MinWidth:F1} m", d.Width >= sp.MinWidth - 1e-9);
            if (Stats.Finite(sp.Length)) C("Length", $"{r.Length:F0} m", $"about {sp.Length:F0} m per run", Math.Abs(r.Length - sp.Length) < 0.35 * sp.Length);
            else C("Lap length", $"{r.Length:F0} m", "about 22 km in total", true);
            // hairpins (built as 180 deg turns around an apex cone): their outside diameter; their windows are left out of the turn checks
            var inHair = new bool[n];
            foreach (var hp in b.Hairpins)
            {
                string at = $"Hairpin at {hp.Feature.Start + 0.5 * hp.Feature.Length:F0} m" + (string.IsNullOrEmpty(hp.Feature.Note) ? "" : $" ({hp.Feature.Note})");
                if (!hp.Ok) { C(at, "not built", hp.Message, false); continue; }
                C(at, $"180 deg {(hp.Side < 0 ? "right" : "left")}, outside dia {2 * hp.Ro:F1} m, apex cone + {hp.Lane:F1} m divider; leads {hp.Lead1Deg:F0} / {hp.Lead2Deg:F0} deg at R {hp.R1:F2} m",
                    $">= {sp.HairpinOd:F0} m outside diameter", 2 * hp.Ro >= sp.HairpinOd - 1e-6);
                for (int i = 0; i < n; i++) if (r.S[i] >= hp.W0 - 1e-6 && r.S[i] <= hp.W1 + 1e-6) inHair[i] = true;
            }
            // tightest turn elsewhere: outside diameter = 2 (R + W/2), with R from the curvature over 6 m
            var kk = new double[n]; int w6 = Math.Max(1, (int)(3 / h));
            for (int i = 0; i < n; i++) { double a = 0; for (int j = -w6; j <= w6; j++) a += r.K[((i + j) % n + n) % n]; kk[i] = a / (2 * w6 + 1); }
            double kmax = Enumerable.Range(0, n).Where(i => !inHair[i]).Select(i => Math.Abs(kk[i])).DefaultIfEmpty(0).Max(), od = kmax > 1e-6 ? 2 * (1 / kmax + 0.5 * d.Width) : double.PositiveInfinity;
            C(b.Hairpins.Any(q => q.Ok) ? "Tightest turn outside the hairpins (outside dia)" : "Tightest turn (outside diameter)", $"{od:F1} m", $">= {sp.HairpinOd:F0} m (hairpin)", od >= sp.HairpinOd - 0.3);
            // straights: runs with |k| < 1/150 1/m
            // a straight is broken by a turn or by a slalom / lane change / chicane on it
            var busy = new bool[n];
            foreach (var f in d.Features.Where(q => q.Type == FeatureType.Slalom || q.Type == FeatureType.OffsetSlalom || q.Type == FeatureType.LaneChange || q.Type == FeatureType.Chicane))
            {
                double f0 = b.Station(f.Start), f1 = b.Station(f.Start + f.Length); if (f1 < f0) f1 += r.Length;
                for (double s = f0; s <= f1; s += h) busy[((int)Math.Round(r.Wrap(s) / h)) % n] = true;
            }
            for (int i = 0; i < n; i++) busy[i] |= inHair[i];
            double run = 0, longest = 0; for (int i = 0; i < 2 * n; i++) { if (Math.Abs(kk[i % n]) < 1.0 / 150 && !busy[i % n]) { run += h; longest = Math.Max(longest, Math.Min(run, r.Length)); } else run = 0; }
            C("Longest straight", $"{longest:F0} m", $"<= {sp.StraightHairpins:F0} m (hairpins at both ends), <= {sp.StraightWide:F0} m (wide turns)", longest <= sp.StraightHairpins + 0.5);
            // constant turns: sustained curvature segments, diameter range
            var turns = new List<double>(); int ii = 0;
            while (ii < n) { if (Math.Abs(kk[ii]) > 1.0 / 60 && !inHair[ii]) { int j = ii; double sum = 0; while (j < n && Math.Abs(kk[j]) > 1.0 / 60 && !inHair[j]) { sum += Math.Abs(kk[j]); j++; } double ang = sum * h; if (ang > 60 * Geo.Deg) turns.Add(2 * (j - ii) * h / ang); ii = j; } else ii++; }
            int outOfRange = turns.Count(dd => dd > 2 * (0.5 * sp.HairpinOd) + 1 && (dd < sp.TurnDiaLo || dd > sp.TurnDiaHi));
            C("Constant turns (> 60 deg)", turns.Count > 0 ? string.Join(", ", turns.Select(dd => dd.ToString("F0"))) + " m dia" : "none", $"{sp.TurnDiaLo:F0}-{sp.TurnDiaHi:F0} m diameter (tighter = hairpin)", outOfRange == 0);
            foreach (var f in d.Features.Where(q => q.Type == FeatureType.Slalom || q.Type == FeatureType.OffsetSlalom))
                C($"{f.Type} at {f.Start:F0} m", $"{f.Spacing:F2} m spacing", $"{sp.SlalomLo:F2}-{sp.SlalomHi:F2} m", f.Spacing >= sp.SlalomLo - 1e-6 && f.Spacing <= sp.SlalomHi + 1e-6);
            foreach (var f in d.Features.Where(q => q.Type == FeatureType.ReducingRadius))
            {
                var g = ReducingGaps(f, d.Event, f.Length); double off = Math.Max(0, f.Offset);
                C($"Reducing-radius slalom at {f.Start:F0} m", $"{g.Length + 1} cones, gaps {string.Join(" > ", g.Select(q => q.ToString("F1", CultureInfo.InvariantCulture)))} m; bends R ~{WeaveRadius(g[0], off, d.ConeRadius):F0} > {WeaveRadius(g[g.Length - 1], off, d.ConeRadius):F0} m",
                    $"gaps {sp.SlalomLo:F2}-{sp.SlalomHi:F2} m (slalom spacing)", g.Min() >= sp.SlalomLo - 1e-6 && g.Max() <= sp.SlalomHi + 1e-6);
            }
            // features that run into each other: gates closer than the car's length make a course no car drives without cones
            var fs = d.Features.Where(q => q.Type != FeatureType.Passing).OrderBy(q => q.Start).ToList(); var tight = new List<string>();
            for (int i = 1; i < fs.Count; i++) { double gap = fs[i].Start - (fs[i - 1].Start + fs[i - 1].Length); if (gap < 6) tight.Add($"{fs[i - 1].Type} > {fs[i].Type} at {fs[i].Start:F0} m ({gap:F1} m)"); }
            C("Room between features", tight.Count == 0 ? "ok" : string.Join("; ", tight), ">= 6 m between one feature's last gate and the next", tight.Count == 0);
            C("Average speed", "run a lap", $"{sp.AvgLo:F0}-{sp.AvgHi:F0} km/h", true);
        }

        /// <summary>Least room (m) between one cone feature's last gate or cone and the next one's first.</summary>
        public const double MinFeatureGap = 8;
        /// <summary>
        /// Where the drawing puts two cone features end to end (a lane change straight into a slalom), shortens one of them so there
        /// are MinFeatureGap metres between them: the car needs that room to move across, and gates closer than the car's length make
        /// a course no car can drive without cones. Hairpins are geometry and keep their place; the feature before one gives way.
        /// </summary>
        public static void SpaceFeatures(TrackDesign d)
        {
            var list = d.Features.Where(f => f.Type != FeatureType.Passing).OrderBy(f => f.Start).ToList();
            for (int i = 1; i < list.Count; i++)
            {
                var p = list[i - 1]; var f = list[i]; double gap = f.Start - (p.Start + p.Length); if (gap >= MinFeatureGap) continue;
                double need = MinFeatureGap - gap;
                if (f.Type == FeatureType.Hairpin || f.Length - need < 15) { if (p.Type != FeatureType.Hairpin) p.Length = Math.Max(15, p.Length - need); }
                else { f.Start = Math.Round(f.Start + need, 1); f.Length -= need; }
            }
        }

        /// <summary>Distance along the reference path of the point nearest (x, y).</summary>
        public static double StationOf(Track r, double x, double y)
        {
            double best = double.MaxValue, s = 0; for (int i = 0; i < r.N; i++) { double dd = Math.Pow(r.X[i] - x, 2) + Math.Pow(r.Y[i] - y, 2); if (dd < best) { best = dd; s = r.S[i]; } }
            return s;
        }

        // ------------------------------------------------------------------ presets
        public static TrackDesign Blank()
        {
            var d = new TrackDesign { Name = "Theoretical course", Event = CourseEvent.Autocross, Width = 3.5, Notes = "Built from elements: edit the path segments (straights and arcs, + left / - right) and the cone features." };
            d.Segments.AddRange(new[]
            {
                new PathSegment { Type = PathElement.Straight, Length = 60 }, new PathSegment { Type = PathElement.Arc, Radius = 3.0, Angle = -180 },
                new PathSegment { Type = PathElement.Straight, Length = 40 }, new PathSegment { Type = PathElement.Arc, Radius = 15, Angle = 90 },
                new PathSegment { Type = PathElement.Straight, Length = 50 }, new PathSegment { Type = PathElement.Arc, Radius = 12, Angle = -90 },
                new PathSegment { Type = PathElement.Straight, Length = 30 }, new PathSegment { Type = PathElement.Arc, Radius = 12, Angle = -90 },
                new PathSegment { Type = PathElement.Straight, Length = 90 }, new PathSegment { Type = PathElement.Arc, Radius = 18, Angle = -180, Radius2 = 9 },
            });
            d.Features.Add(new TrackFeature { Type = FeatureType.Slalom, Start = 5, Length = 50, Spacing = 10, Note = "slalom" });
            d.Features.Add(new TrackFeature { Type = FeatureType.OffsetSlalom, Start = 235, Length = 60, Spacing = 10, Offset = 1.0, Note = "offset slalom" });
            return d;
        }

        /// <summary>
        /// FSAE-A 2026, The Bend Motorsport Park: AutoX / Endurance layout reconstructed from the organiser's 2026 Dynamic Event
        /// Layout drawing (page 1). Path digitised along the paved road (clockwise from the timing line) and scaled with the
        /// drawing's dimension lines (0.606 m per 80-dpi pixel); features placed at the dimensioned positions. Cone positions,
        /// slalom spacing and offsets are not given on the drawing, so rule-compliant defaults are used and can be edited. The four
        /// hairpins are full 180 deg right-handers with a 4.5 m outside radius (9 m outside diameter) around an apex cone, swinging out
        /// to the side each semicircle is drawn on.
        /// </summary>
        public static TrackDesign Bend2026()
        {
            var d = new TrackDesign { Name = "FSAE-A 2026 The Bend (AutoX/Endurance)", Event = CourseEvent.Endurance, Width = 4.5,
                Notes = "Reconstructed from the 2026 Dynamic Event Layout (The Bend, north end of the main circuit). The drawing gives the feature types and lengths and the 9 m hairpins, built as full 180 deg turns with a 4.5 m outside radius around an apex cone; where the road itself does not turn 180 deg the course swings out to the side the hairpin is drawn on and back (lead turns). Exact cone positions, slalom spacing, offsets and course width are not given and are rule-compliant defaults (edit them). Autocross uses a shortened version of this layout." };
            int[] P = { 463,595, 462,560, 461,520, 461,480, 462,440, 464,400, 466,360, 467,320, 469,295, 474,280, 484,270, 500,266, 530,266, 570,266, 610,266, 640,265, 660,255, 690,232, 715,214, 730,203,
                742,182, 755,155, 768,128, 782,105, 800,88, 820,80, 842,84, 862,96, 877,112, 886,130, 893,160, 900,195, 906,230, 910,265, 913,300, 913,330, 910,365, 905,400, 900,430, 893,455,
                885,478, 875,505, 862,540, 848,575, 835,610, 822,645, 810,675, 798,700, 785,714, 765,720, 735,720, 700,719, 665,718, 635,716, 618,708, 610,690, 608,665, 608,640, 604,620, 592,608,
                570,603, 540,601, 510,600, 485,599, 470,598 };
            const double k = 0.606; Func<double, double> X = px => (px - 463) * k; Func<double, double> Y = py => -(py - 595) * k;
            for (int i = 0; i < P.Length; i += 2) d.Points.Add(new[] { X(P[i]), Y(P[i + 1]) });
            var r = Reference(d);
            // a hairpin is centred on its symbol on the drawing (the feature window runs half its length either side)
            void F(FeatureType t, int px, int py, double len, double spacing = 12, double off = 1.0, int side = 1, string note = "")
                => d.Features.Add(new TrackFeature { Type = t, Start = Math.Round(StationOf(r, X(px), Y(py)) - (t == FeatureType.Hairpin ? 0.5 * len : 0), 1), Length = len, Spacing = spacing, Offset = off, Side = side, Radius = 4.5, Note = note });
            F(FeatureType.LaneChange, 461, 570, 40, 0, 2.0, 1, "40 m changing lanes");
            F(FeatureType.OffsetSlalom, 462, 500, 50, 12, 1.0, 1, "50 m offset slalom");
            F(FeatureType.Passing, 463, 418, 65, 0, 0, 1, "65 m straight / passing");
            F(FeatureType.Hairpin, 476, 276, 24, 0, 0, -1, "9 m hairpin (180 deg)");
            F(FeatureType.Slalom, 520, 268, 70, 12, 0, 1, "70 m slalom");
            F(FeatureType.LaneChange, 645, 265, 65, 0, 2.0, -1, "65 m changing lanes");
            F(FeatureType.Slalom, 730, 205, 50, 12, 0, 1, "50 m slalom");
            F(FeatureType.Hairpin, 818, 82, 24, 0, 0, -1, "9 m hairpin (180 deg)");
            F(FeatureType.ReducingRadius, 885, 125, 75, 15, 0, 1, "75 m reducing radius"); d.Features[d.Features.Count - 1].SpacingEnd = 9;
            F(FeatureType.OffsetSlalom, 910, 245, 50, 12, 1.0, 1, "50 m offset slalom");
            F(FeatureType.Passing, 915, 325, 65, 0, 0, 1, "65 m straight / passing");
            F(FeatureType.Hairpin, 890, 462, 24, 0, 0, -1, "9 m hairpin (180 deg)");
            F(FeatureType.OffsetSlalom, 880, 490, 80, 12, 1.0, 1, "80 m offset slalom");
            F(FeatureType.LaneChange, 835, 610, 50, 0, 2.0, 1, "50 m changing lanes");
            F(FeatureType.Hairpin, 785, 714, 24, 0, 0, -1, "9 m hairpin (180 deg)");
            F(FeatureType.ReducingRadius, 760, 720, 80, 15, 0, 1, "80 m reducing radius"); d.Features[d.Features.Count - 1].SpacingEnd = 9;
            F(FeatureType.Slalom, 608, 690, 40, 12, 0, 1, "40 m slalom");
            F(FeatureType.OffsetSlalom, 585, 605, 65, 12, 1.0, 1, "65 m offset slalom");
            SpaceFeatures(d);
            return d;
        }
    }
}
