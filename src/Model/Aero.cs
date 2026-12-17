// EastDynamics - aero packages built from CFD cases (AeroSim PDF summaries or typed in) and the ride-height aero
// map used live by the 15-DOF model. Each package holds cases at different front / rear ride heights (and yaw); a
// ridge-regularised polynomial in the ride-height deviations is fitted to the front downforce, rear downforce and drag
// areas, with only the terms the data can support (1 case -> constant, 2 -> linear in the varied height, ...).
using System;
using System.Collections.Generic;
using System.Linq;
using EastLap.Core;

namespace EastLap.Model
{
    public enum AeroMode { Fixed, RideHeightMap }

    public sealed class AeroPart { public string Name = ""; public double DragN, DownforceN; }

    public sealed class AeroCase
    {
        public string Name = "", Source = "", Description = "", CaseId = "", PartChanged = "", Date = "", Designer = "";
        public bool Enabled = true;
        /// <summary>CFD conditions: speed (m/s), front / rear ride heights (mm), yaw, roll, steer (deg), corner radius (m, 0 = straight).</summary>
        public double Speed = 15, FrontRH, RearRH, Yaw, Roll, Steer, Radius;
        /// <summary>Total forces (N, drag and downforce positive) and the axle split.</summary>
        public double DragN, DownforceN, FrontDownforceN, RearDownforceN;
        /// <summary>Areas (m^2) and front downforce share derived from the forces and the CFD density.</summary>
        public double ClA, CdA, FrontShare;
        /// <summary>Values as printed in the report (kept for traceability).</summary>
        public double ReportedCl = double.NaN, ReportedCd = double.NaN, ReportedCza = double.NaN, ReportedCxa = double.NaN, ReportedLd = double.NaN, ReportedBal = double.NaN;
        public List<AeroPart> Parts = new List<AeroPart>();
        public double LoverD => CdA > 1e-9 ? ClA / CdA : double.NaN;
        public string Label => string.IsNullOrWhiteSpace(Name) ? CaseId : Name;

        /// <summary>Recomputes the areas from the forces at the case speed and density.</summary>
        public void Derive(double rho)
        {
            double q = 0.5 * rho * Speed * Speed; if (q <= 0) return;
            ClA = DownforceN / q; CdA = DragN / q;
            if (Math.Abs(FrontDownforceN) + Math.Abs(RearDownforceN) > 1e-9 && Math.Abs(DownforceN) > 1e-9) FrontShare = FrontDownforceN / DownforceN;
            else if (!double.IsNaN(ReportedBal)) FrontShare = ReportedBal / 100.0;
        }
    }

    public sealed class AeroPackage
    {
        public string Name = "";
        /// <summary>Manual values used when the package has no cases (or in Fixed mode without cases).</summary>
        public double ClA, CdA, FrontShare = 0.45;
        /// <summary>Air density the CFD used (AeroSim reports at 1.225 kg/m^3).</summary>
        public double CfdRho = 1.225;
        public List<AeroCase> Cases = new List<AeroCase>();
        public string Notes = "";
        public IEnumerable<AeroCase> Active => (Cases ?? new List<AeroCase>()).Where(c => c.Enabled);
    }

    public struct AeroCoeffs { public double ClA, CdA, FrontShare; public double ClAFront => ClA * FrontShare; public double ClARear => ClA * (1 - FrontShare); }

    /// <summary>Fitted aero map of one package.</summary>
    public sealed class AeroMap
    {
        public double F0, R0; // reference ride heights (mm) the deviations are taken from
        public double FMin, FMax, RMin, RMax, YawMax;
        public bool UseF, UseR, UseF2, UseR2, UseFR, UseYaw;
        public double[] CFront, CRear, CDrag; public int Cases; public double RmsClA, RmsCdA;
        public List<string> Notes = new List<string>();

        double[] Features(double f, double r, double yaw)
        {
            double df = Stats.Clamp(f, FMin - 5, FMax + 5) - F0, dr = Stats.Clamp(r, RMin - 5, RMax + 5) - R0, y = Math.Min(Math.Abs(yaw), YawMax + 1);
            var x = new List<double> { 1 };
            if (UseF) x.Add(df); if (UseR) x.Add(dr); if (UseF2) x.Add(df * df); if (UseR2) x.Add(dr * dr); if (UseFR) x.Add(df * dr); if (UseYaw) x.Add(y);
            return x.ToArray();
        }
        static double Dot(double[] a, double[] b) { double s = 0; for (int i = 0; i < a.Length; i++) s += a[i] * b[i]; return s; }

        public AeroCoeffs Eval(double frontRhMm, double rearRhMm, double yawDeg = 0)
        {
            var x = Features(frontRhMm, rearRhMm, yawDeg);
            double f = Dot(CFront, x), r = Dot(CRear, x), d = Dot(CDrag, x), cl = f + r;
            return new AeroCoeffs { ClA = cl, CdA = Math.Max(0, d), FrontShare = Math.Abs(cl) > 1e-9 ? f / cl : 0.5 };
        }
        /// <summary>Local sensitivities at the given heights: d(ClA)/d(front RH), d(ClA)/d(rear RH), d(front share)/d(front RH) (per mm).</summary>
        public (double dClAdF, double dClAdR, double dCdAdF, double dCdAdR, double dBaldF, double dBaldR) Slopes(double f, double r)
        {
            var c = Eval(f, r); var cf = Eval(f + 1, r); var cr = Eval(f, r + 1);
            return (cf.ClA - c.ClA, cr.ClA - c.ClA, cf.CdA - c.CdA, cr.CdA - c.CdA, cf.FrontShare - c.FrontShare, cr.FrontShare - c.FrontShare);
        }

        public static AeroMap Fit(AeroPackage p, double refFront, double refRear)
        {
            var cs = p.Active.Where(c => Stats.Finite(c.ClA) && Stats.Finite(c.CdA)).ToList(); var m = new AeroMap { Cases = cs.Count };
            if (cs.Count == 0) return null;
            m.F0 = refFront; m.R0 = refRear;
            m.FMin = cs.Min(c => c.FrontRH); m.FMax = cs.Max(c => c.FrontRH); m.RMin = cs.Min(c => c.RearRH); m.RMax = cs.Max(c => c.RearRH); m.YawMax = cs.Max(c => Math.Abs(c.Yaw));
            // default static ride heights: the first (baseline) case
            if (double.IsNaN(m.F0) || m.F0 <= 0) m.F0 = cs[0].FrontRH; if (double.IsNaN(m.R0) || m.R0 <= 0) m.R0 = cs[0].RearRH;
            int nF = cs.Select(c => Math.Round(c.FrontRH, 1)).Distinct().Count(), nR = cs.Select(c => Math.Round(c.RearRH, 1)).Distinct().Count(), nY = cs.Select(c => Math.Round(Math.Abs(c.Yaw), 1)).Distinct().Count();
            int n = cs.Count;
            m.UseF = nF >= 2 && m.FMax - m.FMin > 0.5; m.UseR = nR >= 2 && m.RMax - m.RMin > 0.5;
            m.UseYaw = nY >= 2 && m.YawMax > 0.2;
            int terms = 1 + (m.UseF ? 1 : 0) + (m.UseR ? 1 : 0) + (m.UseYaw ? 1 : 0);
            m.UseF2 = m.UseF && nF >= 3 && n >= terms + 2; if (m.UseF2) terms++;
            m.UseR2 = m.UseR && nR >= 3 && n >= terms + 2; if (m.UseR2) terms++;
            m.UseFR = m.UseF && m.UseR && n >= terms + 2; if (m.UseFR) terms++;
            // if the heights only vary together (one sweep line) keep the better-spread one to avoid an ill-posed fit
            if (m.UseF && m.UseR)
            {
                double mf = cs.Average(c => c.FrontRH), mr = cs.Average(c => c.RearRH), sff = cs.Sum(c => (c.FrontRH - mf) * (c.FrontRH - mf)), srr = cs.Sum(c => (c.RearRH - mr) * (c.RearRH - mr)), sfr = cs.Sum(c => (c.FrontRH - mf) * (c.RearRH - mr));
                if (Math.Abs(sfr) / Math.Sqrt(Math.Max(1e-12, sff * srr)) > 0.98)
                {
                    if (sff >= srr) m.UseR = false; else m.UseF = false; m.UseFR = false; m.UseR2 &= m.UseR; m.UseF2 &= m.UseF;
                    m.Notes.Add("Front and rear ride heights change together in these cases, so the map follows the better-spread one (add cases that move them independently for a full map).");
                }
            }
            var X = cs.Select(c => m.Features(c.FrontRH, c.RearRH, c.Yaw)).ToList(); int k = X[0].Length;
            double[] Solve(Func<AeroCase, double> y)
            {
                // ridge regression (tiny lambda on non-constant terms) via normal equations
                var A = new double[k, k]; var b = new double[k];
                for (int i = 0; i < n; i++) for (int a = 0; a < k; a++) { b[a] += X[i][a] * y(cs[i]); for (int c = 0; c < k; c++) A[a, c] += X[i][a] * X[i][c]; }
                for (int a = 1; a < k; a++) A[a, a] += 1e-6 * (1 + A[a, a]);
                return Lin.Solve(A, b) ?? new[] { cs.Average(y) }.Concat(Enumerable.Repeat(0.0, k - 1)).ToArray();
            }
            m.CFront = Solve(c => c.ClA * c.FrontShare); m.CRear = Solve(c => c.ClA * (1 - c.FrontShare)); m.CDrag = Solve(c => c.CdA);
            m.RmsClA = Math.Sqrt(cs.Average(c => Math.Pow(m.Eval(c.FrontRH, c.RearRH, c.Yaw).ClA - c.ClA, 2)));
            m.RmsCdA = Math.Sqrt(cs.Average(c => Math.Pow(m.Eval(c.FrontRH, c.RearRH, c.Yaw).CdA - c.CdA, 2)));
            m.Notes.Add(n == 1 ? "One case: constant coefficients (add cases at other ride heights to get a ride-height map)." :
                $"{n} cases; fitted terms: constant{(m.UseF ? ", front RH" : "")}{(m.UseR ? ", rear RH" : "")}{(m.UseF2 ? ", front RH²" : "")}{(m.UseR2 ? ", rear RH²" : "")}{(m.UseFR ? ", front×rear" : "")}{(m.UseYaw ? ", |yaw|" : "")}.");
            if (!m.UseF && !m.UseR && n > 1) m.Notes.Add("All cases share the same ride heights, so the map is the average of the cases.");
            return m;
        }
    }

    public static class Lin
    {
        /// <summary>Gaussian elimination with partial pivoting; null when singular.</summary>
        public static double[] Solve(double[,] A0, double[] b0)
        {
            int n = b0.Length; var A = (double[,])A0.Clone(); var b = (double[])b0.Clone();
            for (int c = 0; c < n; c++)
            {
                int p = c; for (int r = c + 1; r < n; r++) if (Math.Abs(A[r, c]) > Math.Abs(A[p, c])) p = r;
                if (Math.Abs(A[p, c]) < 1e-14) return null;
                if (p != c) { for (int j = 0; j < n; j++) { var t = A[c, j]; A[c, j] = A[p, j]; A[p, j] = t; } var tb = b[c]; b[c] = b[p]; b[p] = tb; }
                for (int r = c + 1; r < n; r++) { double f = A[r, c] / A[c, c]; if (f == 0) continue; for (int j = c; j < n; j++) A[r, j] -= f * A[c, j]; b[r] -= f * b[c]; }
            }
            var x = new double[n];
            for (int r = n - 1; r >= 0; r--) { double s = b[r]; for (int j = r + 1; j < n; j++) s -= A[r, j] * x[j]; x[r] = s / A[r, r]; }
            return x;
        }
    }
}
