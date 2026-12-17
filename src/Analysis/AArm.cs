// EastDynamics - aerodynamic + structural wishbone (A-arm) optimiser.
// Structure follows McDonald, Joyce & Hamilton, "Designing Composite Suspension Arms for a Formula SAE Vehicle",
// SAE 11MSEC-0007: legs treated as two-force members, included-angle effect, laminate allowables (tension at last-ply /
// ultimate, compression at first-ply failure), safety factor 2.0 on the composite and 3.0 on bonded fittings,
// bond area from the adhesive lap-shear strength (West System 15.9 MPa). Instead of the paper's 2 g / half-weight static
// estimate, the leg loads come from the 15-DOF lap (member-load solver), optionally floored by the paper's static case.
// Aerodynamics: cross-flow principle for yawed members (drag ~ q Cd t sin^3 theta + axial friction), Hoerner section
// drag for streamline / aerofoil sections, circular-cylinder Cd(Re), incidence penalty from the local flow angle,
// local velocity factor for wheel / body wakes. Kinematics-neutral variables: the inboard pickups slide along the
// wishbone hinge axis (the hinge line and ball joint are unchanged, so all kinematics are identical) which changes leg
// sweep (drag) and included angle (load). Objective: lap time  dT = dT/dCdA * dCdA + dT/dm * dm.
using System;
using System.Collections.Generic;
using System.Linq;
using System.Threading;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.Model;
using EastLap.IO;

namespace EastLap.Analysis
{
    public enum SectionType { RoundTube, StreamlineTube, CfrpAerofoilSandwich, CfrpTube }

    public sealed class ArmMaterial
    {
        public string Name; public double E_GPa, TensileMPa, CompressiveMPa, Density, MinGaugeMm = 0.5; public bool Composite; public string Note = "";
        public static List<ArmMaterial> Presets() => new List<ArmMaterial>
        {
            new ArmMaterial { Name = "4130 steel (normalised)", E_GPa = 205, TensileMPa = 460, CompressiveMPa = 460, Density = 7850, MinGaugeMm = 0.7, Note = "Yield strength used as allowable." },
            new ArmMaterial { Name = "7075-T6 aluminium", E_GPa = 71.7, TensileMPa = 503, CompressiveMPa = 503, Density = 2810, MinGaugeMm = 0.8 },
            new ArmMaterial { Name = "CFRP tube (roll-wrapped, mostly 0 deg)", E_GPa = 90, TensileMPa = 900, CompressiveMPa = 550, Density = 1550, MinGaugeMm = 0.75, Composite = true, Note = "Representative; use supplier data." },
            new ArmMaterial { Name = "[+-45, 0_3]s carbon, wet lay-up Vf~40% (paper)", E_GPa = 52, TensileMPa = 520, CompressiveMPa = 300, Density = 1450, MinGaugeMm = 1.6, Composite = true,
                              Note = "Laminate chosen in SAE 11MSEC-0007; representative CLT values for Vf=40 %. Tension at last-ply (ultimate), compression at first-ply failure - replace with your coupon tests." },
            new ArmMaterial { Name = "[+-45 Kevlar, 0_3 carbon]s, wet lay-up (paper)", E_GPa = 48, TensileMPa = 480, CompressiveMPa = 260, Density = 1400, MinGaugeMm = 1.6, Composite = true, Note = "Representative; see paper tables 3-4." },
        };
    }

    public sealed class ArmSection
    {
        public SectionType Type = SectionType.RoundTube;
        public double ChordMm = 15.875, ThicknessRatio = 1.0, WallMm = 0.889, SectionAngleDeg = 0; // angle of the chord about the leg axis from the arm plane
        public string Material = "4130 steel (normalised)";
        public double CoreDensity = 50; // kg/m3, aluminium honeycomb (paper) for sandwich sections
        /// <summary>Kinematics-neutral slides of the fore / aft chassis pickups along the hinge axis (mm, + toward the aft pickup).</summary>
        public double SlideForeMm, SlideAftMm;
        public ArmSection Clone() => (ArmSection)MemberwiseClone();

        public bool IsRound => Type == SectionType.RoundTube || Type == SectionType.CfrpTube;
        public double ThicknessMm => IsRound ? ChordMm : ChordMm * ThicknessRatio;

        /// <summary>Thin-wall properties: structural area (mm2), min/max second moments (mm4), perimeter (mm), enclosed area (mm2).</summary>
        public void Properties(out double area, out double iMin, out double iMax, out double perim, out double enclosed)
        {
            if (IsRound)
            {
                double D = ChordMm, d = Math.Max(0, D - 2 * WallMm);
                area = Math.PI / 4 * (D * D - d * d); iMin = iMax = Math.PI / 64 * (Math.Pow(D, 4) - Math.Pow(d, 4)); perim = Math.PI * D; enclosed = Math.PI / 4 * d * d; return;
            }
            // NACA 4-digit symmetric thickness distribution (closed trailing edge), thin wall of thickness WallMm
            int n = 200; double c = ChordMm, tau = ThicknessRatio; var xs = new double[n + 1]; var ys = new double[n + 1];
            for (int i = 0; i <= n; i++) { double b = Math.PI * i / n; double x = 0.5 * (1 - Math.Cos(b)); xs[i] = x * c; ys[i] = 5 * tau * c * (0.2969 * Math.Sqrt(x) - 0.1260 * x - 0.3516 * x * x + 0.2843 * x * x * x - 0.1036 * x * x * x * x); }
            double P = 0, Sx = 0, Ixx = 0, Iyy = 0, Aenc = 0;
            for (int i = 0; i < n; i++)
            {
                double dx = xs[i + 1] - xs[i], dy = ys[i + 1] - ys[i], ds = Math.Sqrt(dx * dx + dy * dy); double xm = 0.5 * (xs[i] + xs[i + 1]), ym = 0.5 * (ys[i] + ys[i + 1]);
                P += 2 * ds; Sx += 2 * xm * ds; Ixx += 2 * ym * ym * ds; Aenc += 2 * ym * dx;
            }
            double xc = Sx / P;
            for (int i = 0; i < n; i++) { double dx = xs[i + 1] - xs[i], dy = ys[i + 1] - ys[i], ds = Math.Sqrt(dx * dx + dy * dy); double xm = 0.5 * (xs[i] + xs[i + 1]); Iyy += 2 * (xm - xc) * (xm - xc) * ds; }
            double t = WallMm; area = P * t; iMin = Math.Min(Ixx, Iyy) * t; iMax = Math.Max(Ixx, Iyy) * t; perim = P; enclosed = Math.Max(0, Aenc - P * t);
        }
    }

    public sealed class ArmFlow
    {
        public double SpeedMs = 18, VelocityFactor = 0.9, UpwashDeg = 0, Rho = 1.2, Nu = 1.5e-5;
    }

    public sealed class ArmDesignRules
    {
        public double SfComposite = 2.0, SfFitting = 3.0, SfMetal = 1.5, BondShearMPa = 15.9, EffectiveLengthFactor = 1.0;
        public double FittingLengthMm = 25, FittingMassG = 30, MinIncludedAngleDeg = 20, LoadFactor = 1.0, StaticFloorN = 0; // paper static case: 4500 N
        public double MaxSlideMm = 40;
    }

    /// <summary>One wishbone of an axle (both sides use the same design): hardpoints, recorded ball-joint load histories.</summary>
    public sealed class ArmCase
    {
        public string Name; public string Axle; public bool Upper;
        public Vec3 InFore, InAft, Bj; // left side, mm
        public List<Vec3> BjLoads = new List<Vec3>(); // force of the arm on the upright (N), both sides mapped to the left-side frame
        public double SlideFore, SlideAft; // mm along the hinge axis (+ = toward the aft pickup)
        public ArmSection Section = new ArmSection();
        public Vec3 Axis => (InAft - InFore).Normalized();
        public Vec3 Fore => InFore + Axis * SlideFore;
        public Vec3 Aft => InAft + Axis * SlideAft;
        public ArmCase Clone() { var c = (ArmCase)MemberwiseClone(); c.Section = Section.Clone(); return c; }
    }

    public sealed class LegResult
    {
        public string Leg; public double LengthMm, FreeLengthMm, SweepDeg, IncidenceDeg, MaxTension, MaxCompression, SfTension, SfCompression, EulerN, MassKg, CdA, BondAreaMm2, Re, Cd;
    }

    public sealed class ArmResult
    {
        public ArmCase Arm; public LegResult[] Legs; public double MassKg, CdA, IncludedAngleDeg, MinSf, SfTarget, MinSfRatio, DeltaTime, Penalty; public bool Feasible; public List<string> Notes = new List<string>();
    }

    public static class AArmModel
    {
        public static ArmMaterial Mat(string name, List<ArmMaterial> mats) => mats.FirstOrDefault(m => m.Name == name) ?? mats[0];

        /// <summary>Builds the four wishbone cases from the vehicle and a 15-DOF run (link loads).</summary>
        public static List<ArmCase> FromRun(VehicleModel m, LinkLoadResult ll)
        {
            var list = new List<ArmCase>();
            for (int a = 0; a < 2; a++)
                for (int up = 1; up >= 0; up--)
                {
                    var ct = m.T.C[2 * a]; var w0 = ct.Weights(0, 0);
                    var arm = new ArmCase { Axle = a == 0 ? "front" : "rear", Upper = up == 1, Name = (a == 0 ? "Front " : "Rear ") + (up == 1 ? "upper" : "lower") + " wishbone" };
                    arm.InFore = up == 1 ? ct.CUF : ct.CLF; arm.InAft = up == 1 ? ct.CUA : ct.CLA; arm.Bj = CornerTable.E(up == 1 ? ct.UBJ : ct.LBJ, w0);
                    if (ll != null)
                        for (int side = 0; side < 2; side++)
                        {
                            int ci = 2 * a + side; var c = m.T.C[ci]; string cn = Simulator.Corners[ci];
                            var f1 = ll.Ch.TryGetValue($"{cn}_{(up == 1 ? "uwb_f" : "lwb_f")}", out var x1) ? x1 : null; var f2 = ll.Ch.TryGetValue($"{cn}_{(up == 1 ? "uwb_a" : "lwb_a")}", out var x2) ? x2 : null;
                            if (f1 == null || f2 == null) continue;
                            var wc = c.Weights(0, 0); var bj = CornerTable.E(up == 1 ? c.UBJ : c.LBJ, wc);
                            var e1 = ((up == 1 ? c.CUF : c.CLF) - bj).Normalized(); var e2 = ((up == 1 ? c.CUA : c.CLA) - bj).Normalized();
                            for (int j = 0; j < f1.Length; j++)
                            {
                                var F = e1 * f1[j] + e2 * f2[j]; // force of the legs on the upright
                                if (side == 1) F = new Vec3(F.X, -F.Y, F.Z); // mirror the right side into the left frame
                                arm.BjLoads.Add(F);
                            }
                        }
                    list.Add(arm);
                }
            return list;
        }

        static double CylinderCd(double re)
        {
            if (re < 1) return 10; if (re < 1e3) return 1.0 + 10 / Math.Pow(re, 0.66);
            if (re < 2e5) return 1.2; if (re < 5e5) return 1.2 - 0.9 * (re - 2e5) / 3e5; return 0.3 + 0.1 * Math.Min(1, (re - 5e5) / 2.5e6);
        }

        static double StreamlineCdChord(double re, double tau, double alphaRad)
        {
            re = Math.Max(1e3, re);
            double cf = re < 5e5 ? 1.328 / Math.Sqrt(re) : 0.074 / Math.Pow(re, 0.2) - 1700 / re;
            double lowRe = 1 + 0.5 * Math.Max(0, Math.Log10(2e5 / re)); // laminar-separation penalty at FSAE Reynolds numbers
            double cd0 = 2 * cf * (1 + 2 * tau + 60 * Math.Pow(tau, 4)) * lowRe;
            double a = Math.Abs(alphaRad); double attached = cd0 + 0.6 * a * a; double plate = 1.98 * Math.Sin(a) * Math.Sin(a);
            return a < 10 * Geo.Deg ? attached : Math.Max(attached, plate);
        }

        /// <summary>Evaluates one wishbone design (both sides).</summary>
        public static ArmResult Evaluate(ArmCase arm, ArmFlow flow, ArmDesignRules rules, List<ArmMaterial> mats, double dTdCdA = 0, double dTdm = 0, ArmResult baseline = null)
        {
            var res = new ArmResult { Arm = arm, Legs = new LegResult[2] };
            var mat = Mat(arm.Section.Material, mats); var sec = arm.Section;
            sec.Properties(out double area, out double iMin, out double iMax, out double perim, out double enclosed);
            var bj = arm.Bj; var pins = new[] { arm.Fore, arm.Aft };
            var e = new[] { (pins[0] - bj).Normalized(), (pins[1] - bj).Normalized() };
            res.IncludedAngleDeg = Math.Acos(Stats.Clamp(Vec3.Dot(e[0], e[1]), -1, 1)) * Geo.Rad;
            // leg forces from the ball-joint loads (in-plane least squares; the loads lie in the arm plane)
            double[,] G = { { Vec3.Dot(e[0], e[0]), Vec3.Dot(e[0], e[1]) }, { Vec3.Dot(e[1], e[0]), Vec3.Dot(e[1], e[1]) } };
            var Gi = LinAlg.Inverse(G);
            double tmax0 = 0, cmax0 = 0, tmax1 = 0, cmax1 = 0;
            foreach (var F in arm.BjLoads)
            {
                double b0 = Vec3.Dot(e[0], F), b1 = Vec3.Dot(e[1], F);
                double r0 = Gi[0, 0] * b0 + Gi[0, 1] * b1, r1 = Gi[1, 0] * b0 + Gi[1, 1] * b1;
                if (r0 > tmax0) tmax0 = r0; if (-r0 > cmax0) cmax0 = -r0; if (r1 > tmax1) tmax1 = r1; if (-r1 > cmax1) cmax1 = -r1;
            }
            // optional static floor (paper: 4.5 kN ball-joint load swept through 0..180 deg in the arm plane)
            if (rules.StaticFloorN > 0)
            {
                var n = Vec3.Cross(e[0], e[1]).Normalized(); var xin = new Vec3(1, 0, 0); var u = (xin - n * Vec3.Dot(xin, n)).Normalized(); var v = Vec3.Cross(n, u);
                for (int g = 0; g <= 360; g += 5)
                {
                    var F = (u * Math.Cos(g * Geo.Deg) + v * Math.Sin(g * Geo.Deg)) * rules.StaticFloorN;
                    double b0 = Vec3.Dot(e[0], F), b1 = Vec3.Dot(e[1], F); double r0 = Gi[0, 0] * b0 + Gi[0, 1] * b1, r1 = Gi[1, 0] * b0 + Gi[1, 1] * b1;
                    tmax0 = Math.Max(tmax0, r0); cmax0 = Math.Max(cmax0, -r0); tmax1 = Math.Max(tmax1, r1); cmax1 = Math.Max(cmax1, -r1);
                }
            }
            double[] tmax = { tmax0 * rules.LoadFactor, tmax1 * rules.LoadFactor }, cmax = { cmax0 * rules.LoadFactor, cmax1 * rules.LoadFactor };
            var armNormal = Vec3.Cross(e[0], e[1]).Normalized();
            double vloc = flow.SpeedMs * flow.VelocityFactor; double up = flow.UpwashDeg * Geo.Deg;
            var fdir = new Vec3(-Math.Cos(up), 0, Math.Sin(up)); // local flow direction relative to the car
            double minSf = double.MaxValue, minRatio = double.MaxValue; bool feasible = true;
            for (int k = 0; k < 2; k++)
            {
                var L = new LegResult { Leg = k == 0 ? "Fore leg" : "Aft leg" };
                double len = (pins[k] - bj).Norm; L.LengthMm = len; L.FreeLengthMm = Math.Max(10, len - 2 * rules.FittingLengthMm);
                double cosT = Math.Abs(Vec3.Dot(e[k], new Vec3(1, 0, 0))); double sinT = Math.Sqrt(Math.Max(0, 1 - cosT * cosT));
                L.SweepDeg = Math.Acos(Stats.Clamp(cosT, -1, 1)) * Geo.Rad; // angle between the leg and the flow axis (90 = fully cross-flow)
                // normal-plane flow and section incidence
                var vn = fdir - e[k] * Vec3.Dot(fdir, e[k]); double vnMag = vn.Norm; vn = vnMag > 1e-9 ? vn / vnMag : new Vec3(0, 0, 1);
                var inPlane = Vec3.Cross(armNormal, e[k]).Normalized(); // chord direction for a section built in the arm plane
                var chordDir = Geo.Rodrigues(inPlane, e[k], sec.SectionAngleDeg * Geo.Deg).Normalized();
                double ca = Math.Abs(Vec3.Dot(chordDir, vn)); double inc = Math.Acos(Stats.Clamp(ca, 0, 1));
                L.IncidenceDeg = sec.IsRound ? 0 : inc * Geo.Rad;
                double vn2 = vloc * vnMag; // normal velocity magnitude (vnMag includes the sin of the flow-to-leg angle)
                double cdN, refLen;
                if (sec.IsRound) { L.Re = vn2 * sec.ChordMm / 1000 / flow.Nu; cdN = CylinderCd(L.Re); refLen = sec.ChordMm / 1000; }
                else { L.Re = vn2 * sec.ChordMm / 1000 / flow.Nu; cdN = StreamlineCdChord(L.Re, sec.ThicknessRatio, inc); refLen = sec.ChordMm / 1000; }
                L.Cd = cdN;
                double lf = L.FreeLengthMm / 1000;
                // drag along the freestream from the normal-flow force (cross-flow principle) and axial skin friction, divided by the free-stream q
                double qn_over_q = (vloc * vloc * vnMag * vnMag) / (flow.SpeedMs * flow.SpeedMs);
                double normalComp = vnMag > 1e-9 ? Math.Abs(Vec3.Dot(vn, fdir)) : 0;
                double ta = vloc * Math.Abs(Vec3.Dot(fdir, e[k])); double reAx = Math.Max(1e3, ta * lf / flow.Nu); double cfAx = 1.328 / Math.Sqrt(reAx);
                double axial = (ta * ta) / (flow.SpeedMs * flow.SpeedMs) * cfAx * perim / 1000 * lf * Math.Abs(Vec3.Dot(fdir, e[k]));
                L.CdA = qn_over_q * cdN * refLen * lf * normalComp + axial;
                // structure
                double sfT = mat.Composite ? rules.SfComposite : rules.SfMetal;
                L.MaxTension = tmax[k]; L.MaxCompression = cmax[k];
                double tensCap = mat.TensileMPa * area; double crush = mat.CompressiveMPa * area;
                double KL = rules.EffectiveLengthFactor * L.LengthMm; L.EulerN = Math.PI * Math.PI * mat.E_GPa * 1000 * iMin / (KL * KL);
                double compCap = Math.Min(crush, L.EulerN);
                L.SfTension = tmax[k] > 1 ? tensCap / tmax[k] : 99; L.SfCompression = cmax[k] > 1 ? compCap / cmax[k] : 99;
                minSf = Math.Min(minSf, Math.Min(L.SfTension, L.SfCompression)); minRatio = Math.Min(minRatio, Math.Min(L.SfTension, L.SfCompression) / sfT); res.SfTarget = sfT;
                if (L.SfTension < sfT || L.SfCompression < sfT) feasible = false;
                L.BondAreaMm2 = mat.Composite ? rules.SfFitting * Math.Max(tmax[k], cmax[k]) / rules.BondShearMPa : 0;
                L.MassKg = (area * 1e-6 * mat.Density + (sec.Type == SectionType.CfrpAerofoilSandwich ? enclosed * 1e-6 * sec.CoreDensity : 0)) * lf + (mat.Composite ? 2 * rules.FittingMassG / 1000 : 0);
                res.Legs[k] = L;
            }
            if (sec.WallMm < mat.MinGaugeMm - 1e-9) { feasible = false; res.Notes.Add($"Wall {sec.WallMm:F2} mm below minimum gauge {mat.MinGaugeMm:F2} mm."); }
            if (res.IncludedAngleDeg < rules.MinIncludedAngleDeg) { feasible = false; res.Notes.Add($"Included angle {res.IncludedAngleDeg:F1} deg below {rules.MinIncludedAngleDeg:F0} deg."); }
            if (!sec.IsRound && sec.WallMm * 2 >= sec.ThicknessMm) { feasible = false; res.Notes.Add("Wall thicker than half the section."); }
            res.MassKg = 2 * (res.Legs[0].MassKg + res.Legs[1].MassKg); // both sides of the axle
            res.CdA = 2 * (res.Legs[0].CdA + res.Legs[1].CdA);
            res.MinSf = minSf; res.MinSfRatio = minRatio; res.Feasible = feasible;
            double dm = baseline != null ? res.MassKg - baseline.MassKg : 0, dc = baseline != null ? res.CdA - baseline.CdA : 0;
            res.DeltaTime = dTdCdA * dc + dTdm * dm;
            res.Penalty = feasible ? 0 : 1 + Math.Max(0, 1 - minRatio) * 10;
            if (res.IncludedAngleDeg > 50) res.Notes.Add("Included angle above 50 deg: the paper finds marginal load benefit beyond this.");
            return res;
        }

        public sealed class ArmOptSettings
        {
            public bool FreeChord = true, FreeThickness = true, FreeWall = true, FreeAngle = true, FreeSlides = true;
            public double ChordMin = 12, ChordMax = 60, TauMin = 0.25, TauMax = 0.6, WallMin = 0.5, WallMax = 3.0, AngleMin = -20, AngleMax = 20;
            public int Generations = 80, Population = 8, Seed = 1; // population = Population x number of variables (scipy convention)
        }

        /// <summary>Optimises one wishbone for minimum lap time (mass + drag), subject to the strength and geometry rules.</summary>
        /// <param name="baseArm">start design (section type and material fixed)</param>
        /// <param name="reference">current design that lap-time changes are measured against (defaults to the start design)</param>
        public static ArmResult Optimise(ArmCase baseArm, ArmFlow flow, ArmDesignRules rules, List<ArmMaterial> mats, double dTdCdA, double dTdm, ArmOptSettings o,
                                         out List<ArmResult> population, Action<double> progress = null, CancellationToken ct = default(CancellationToken), ArmCase reference = null)
        {
            var baseline = Evaluate(reference ?? baseArm, flow, rules, mats);
            var names = new List<string>(); var lo = new List<double>(); var hi = new List<double>(); var x0 = new List<double>();
            var s = baseArm.Section; bool round = s.IsRound;
            void Add(string n, double l, double h, double v) { names.Add(n); lo.Add(l); hi.Add(h); x0.Add(Stats.Clamp(v, l, h)); }
            if (o.FreeChord) Add("chord", o.ChordMin, o.ChordMax, s.ChordMm);
            if (o.FreeThickness && !round) Add("tau", o.TauMin, o.TauMax, s.ThicknessRatio);
            if (o.FreeWall) Add("wall", Math.Max(o.WallMin, Mat(s.Material, mats).MinGaugeMm), o.WallMax, s.WallMm);
            if (o.FreeAngle && !round) Add("angle", o.AngleMin, o.AngleMax, s.SectionAngleDeg);
            if (o.FreeSlides) { Add("slideF", -rules.MaxSlideMm, rules.MaxSlideMm, baseArm.SlideFore); Add("slideA", -rules.MaxSlideMm, rules.MaxSlideMm, baseArm.SlideAft); }
            var pop = new List<ArmResult>();
            Func<double[], ArmCase> build = z =>
            {
                var a = baseArm.Clone();
                for (int i = 0; i < z.Length; i++)
                    switch (names[i])
                    {
                        case "chord": a.Section.ChordMm = z[i]; break; case "tau": a.Section.ThicknessRatio = z[i]; break; case "wall": a.Section.WallMm = z[i]; break;
                        case "angle": a.Section.SectionAngleDeg = z[i]; break; case "slideF": a.SlideFore = z[i]; break; case "slideA": a.SlideAft = z[i]; break;
                    }
                return a;
            };
            if (names.Count == 0) { population = pop; var r0 = Evaluate(baseArm, flow, rules, mats, dTdCdA, dTdm, baseline); return r0; }
            object sync = new object();
            Func<double[], double> f = z =>
            {
                var r = Evaluate(build(z), flow, rules, mats, dTdCdA, dTdm, baseline);
                lock (sync) { if (pop.Count < 4000) pop.Add(r); }
                // feasible designs ranked by lap time; infeasible pushed above every feasible design
                return r.Feasible ? r.DeltaTime : 1e3 * r.Penalty + Math.Abs(r.DeltaTime);
            };
            var best = DifferentialEvolution.Minimize(f, lo.ToArray(), hi.ToArray(), o.Generations, o.Population, o.Seed, 0.5, 1.0, 0.8, 1e-9, true, x0.ToArray(),
                                                      g => progress?.Invoke((double)g.Generation / Math.Max(1, g.Generations)), ct);
            var bx = best.X;
            var scale = lo.Select((l, i) => 0.05 * (hi[i] - l)).ToArray();
            var nmr = NelderMead.Minimize(f, bx, scale, lo.ToArray(), hi.ToArray(), 300, 1e-9, null, ct);
            if (nmr.F <= best.F) bx = nmr.X;
            population = pop;
            var result = Evaluate(build(bx), flow, rules, mats, dTdCdA, dTdm, baseline);
            result.Notes.Insert(0, $"Reference: {baseline.MassKg * 1000:F0} g, CdA {baseline.CdA * 1e4:F2} cm2 (both sides). Optimised: {result.MassKg * 1000:F0} g, CdA {result.CdA * 1e4:F2} cm2, dT {result.DeltaTime * 1000:F1} ms/lap, min SF {result.MinSf:F2} (target {result.SfTarget:F1}).");
            return result;
        }

        /// <summary>Paper figure 4: leg forces vs load angle for this arm's included-angle geometry and a ball-joint load.</summary>
        public static (double[] gamma, double[] r1, double[] r2) GammaSweep(ArmCase arm, double P)
        {
            AngleSplit(arm, out double a, out double b);
            var g = Interp.Linspace(0, 180, 181); var r1 = new double[g.Length]; var r2 = new double[g.Length];
            for (int i = 0; i < g.Length; i++) { var t = LinkLoads.PaperLegForces(a, b, g[i], P); r1[i] = t.r1; r2[i] = t.r2; }
            return (g, r1, r2);
        }

        /// <summary>Paper figure 5: peak leg force (any load angle) vs included angle, symmetric split.</summary>
        public static (double[] inc, double[] peak) IncludedAngleSweep(double P)
        {
            var inc = Interp.Linspace(5, 70, 66); var pk = new double[inc.Length];
            for (int i = 0; i < inc.Length; i++)
            {
                double m = 0; for (int g = 0; g <= 180; g++) { var t = LinkLoads.PaperLegForces(inc[i] / 2, inc[i] / 2, g, P); m = Math.Max(m, Math.Max(Math.Abs(t.r1), Math.Abs(t.r2))); }
                pk[i] = m;
            }
            return (inc, pk);
        }

        /// <summary>Plan-view split of the included angle into fore (alpha) / aft (beta) leg angles from the lateral direction.</summary>
        public static void AngleSplit(ArmCase arm, out double alphaDeg, out double betaDeg)
        {
            var e1 = (arm.Fore - arm.Bj); var e2 = (arm.Aft - arm.Bj);
            alphaDeg = Math.Atan2(e1.X, Math.Abs(e1.Y)) * Geo.Rad; betaDeg = Math.Atan2(-e2.X, Math.Abs(e2.Y)) * Geo.Rad;
        }

        /// <summary>Peak in-plane ball-joint resultant over the lap.</summary>
        public static double PeakBjLoad(ArmCase arm) => arm.BjLoads.Count == 0 ? 0 : arm.BjLoads.Max(f => f.Norm);
    }

    /// <summary>Lap-time sensitivities to drag area and mass from the full model (envelope rebuild + QSS on the racing line).</summary>
    public static class LapSensitivity
    {
        public static (double dTdCdA, double dTdm, double baseT) Compute(Vehicle v, SimSettings s, Track path, double dCdA = 0.02, double dm = 5, CancellationToken ct = default(CancellationToken))
        {
            double T(Vehicle vv)
            {
                var tb = VehicleTables.Build(vv); var m = new VehicleModel(vv, tb, s);
                var env = EnvelopeBuilder.Build(m, s, null, ct);
                return QssProfile.LapTime(path, QssProfile.Speed(path, env));
            }
            var v0 = Json.Clone(v); double t0 = T(v0);
            var v1 = Json.Clone(v); { var n0 = v1.Aero.Nominal(); v1.Aero.CdAScale *= (n0.CdA + dCdA) / Math.Max(1e-6, n0.CdA); } double t1 = T(v1);
            var v2 = Json.Clone(v); v2.ChassisMass += dm; double t2 = T(v2);
            return ((t1 - t0) / dCdA, (t2 - t0) / dm, t0);
        }
    }
}
