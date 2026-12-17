// EastDynamics - run specifications for the multibody engine (JSON, see native/chrono/README.md).
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;
using EastLap.Dynamics;
using EastLap.Model;

namespace EastLap.Chrono
{
    /// <summary>Kerb shapes for strike runs and lap kerbs.</summary>
    public enum KerbProfile { Trapezoid, Sawtooth, Sine, Step }

    public sealed class KerbSpec
    {
        public double HeightMm = 30, Length = 2.0, Width = 0.6, Ramp = 0.1, Pitch = 0.25; public KerbProfile Profile = KerbProfile.Sawtooth;
        /// <summary>Placed in the world (lap kerbs): start point, direction and lateral band; NaN = placed by the run.</summary>
        public double X0 = double.NaN, Y0 = double.NaN, PsiDeg = 0, N0 = double.NaN, N1 = double.NaN;
        /// <summary>Kerb height (mm) at a distance a (m) along the kerb, as the multibody terrain has it.</summary>
        public double HeightAt(double a)
        {
            if (a < 0 || a > Length) return 0;
            switch (Profile)
            {
                case KerbProfile.Sawtooth: { double f = (a % Pitch) / Pitch; return HeightMm * (f < 0.5 ? 2 * f : 2 * (1 - f)); }
                case KerbProfile.Sine: return HeightMm * 0.5 * (1 - Math.Cos(2 * Math.PI * a / Pitch));
                case KerbProfile.Step: return HeightMm;
                default: { double r = Math.Max(1e-3, Math.Min(Ramp, 0.5 * Length)); return a < r ? HeightMm * a / r : a > Length - r ? HeightMm * (Length - a) / r : HeightMm; }
            }
        }
        public string Json()
        {
            var sb = new StringBuilder("{");
            ChronoSpecs.Num(sb, "height_mm", HeightMm); ChronoSpecs.Num(sb, "length", Length); ChronoSpecs.Num(sb, "width", Width); ChronoSpecs.Num(sb, "ramp", Ramp); ChronoSpecs.Num(sb, "pitch", Pitch);
            if (!double.IsNaN(X0)) { ChronoSpecs.Num(sb, "x0", X0); ChronoSpecs.Num(sb, "y0", Y0); ChronoSpecs.Num(sb, "psi_deg", PsiDeg); }
            if (!double.IsNaN(N0)) { ChronoSpecs.Num(sb, "n0", N0); ChronoSpecs.Num(sb, "n1", N1); }
            sb.Append("\"profile\":\"").Append(Profile.ToString().ToLowerInvariant()).Append("\"}");
            return sb.ToString();
        }
    }

    public static class ChronoSpecs
    {
        static readonly CultureInfo C = CultureInfo.InvariantCulture;
        internal static void Num(StringBuilder sb, string k, double v) => sb.Append('"').Append(k).Append("\":").Append(double.IsNaN(v) || double.IsInfinity(v) ? "0" : v.ToString("R", C)).Append(',');
        static void Arr(StringBuilder sb, string k, IEnumerable<double> a, double scale = 1)
        {
            sb.Append('"').Append(k).Append("\":["); bool first = true;
            foreach (var v in a) { if (!first) sb.Append(','); first = false; sb.Append((v * scale).ToString("G9", C)); }
            sb.Append("],");
        }
        static string Close(StringBuilder sb) { if (sb[sb.Length - 1] == ',') sb.Length--; sb.Append('}'); return sb.ToString(); }
        static StringBuilder Start(string type, SimSettings s, double grip = 1)
        {
            var sb = new StringBuilder(); sb.Append("{\"type\":\"").Append(type).Append("\",");
            var mb = s?.Multibody ?? new MultibodySettings();
            Num(sb, "dt", mb.Dt); Num(sb, "sample_hz", mb.SampleHz); Num(sb, "grip", grip);
            return sb;
        }

        public static string Settle(SimSettings s, double time = 2.0) { var sb = Start("settle", s); Num(sb, "time", time); return Close(sb); }

        /// <summary>K&amp;C rig sweeps. tests: heave, roll, steer, lateral, longitudinal, aligning, traction.</summary>
        public static string KandC(SimSettings s, IEnumerable<string> tests = null, int points = 21, double heaveMm = 40, double rollDeg = 2.5, double forceN = 1000, double momentNm = 100, double rackMm = double.NaN, double settle = 0.3)
        {
            var sb = Start("kc", s); Num(sb, "points", points); Num(sb, "heave_mm", heaveMm); Num(sb, "roll_deg", rollDeg); Num(sb, "force_N", forceN); Num(sb, "moment_Nm", momentNm); Num(sb, "settle_s", settle);
            if (!double.IsNaN(rackMm)) Num(sb, "rack_mm", rackMm);
            if (tests != null) sb.Append("\"tests\":[").Append(string.Join(",", tests.Select(t => "\"" + t + "\""))).Append("],");
            return Close(sb);
        }

        /// <summary>Open-loop steering: step_steer, sine_steer (optionally sine with dwell) or freq_sweep, at a held speed.</summary>
        public static string Steer(string type, SimSettings s, double speedKmh, double rackMm, double duration, double freqHz = 0.5, double f0 = 0.2, double f1 = 4, bool dwell = false, double ramp = 0.15, int cycles = 1)
        {
            var sb = Start(type, s); Num(sb, "speed_kmh", speedKmh); Num(sb, "rack_mm", rackMm); Num(sb, "duration", duration); Num(sb, "ramp_s", ramp);
            Num(sb, "freq_hz", freqHz); Num(sb, "f0_hz", f0); Num(sb, "f1_hz", f1); Num(sb, "cycles", cycles); sb.Append("\"dwell\":").Append(dwell ? "true" : "false").Append(',');
            return Close(sb);
        }

        public static string ConstantRadius(SimSettings s, double radius, double v0Kmh, double v1Kmh, double laps, bool left = true, int roadClass = 0, int seed = 1)
        {
            var sb = Start("constant_radius", s); Num(sb, "radius", radius); Num(sb, "speed_kmh", v0Kmh); Num(sb, "speed_end_kmh", v1Kmh); Num(sb, "laps", laps);
            sb.Append("\"direction\":\"").Append(left ? "left" : "right").Append("\",");
            if (roadClass > 0) sb.Append("\"road\":{\"class\":\"").Append("ABCD"[Math.Min(3, roadClass - 1)]).Append("\",\"seed\":").Append(seed).Append("},");
            return Close(sb);
        }

        /// <summary>Straight line: mode accel (full throttle from v0), brake (full brake from v0), coast, or hold (driver).</summary>
        public static string Straight(SimSettings s, string mode, double v0Kmh, double distance)
        { var sb = Start("straight", s); sb.Append("\"mode\":\"").Append(mode).Append("\","); Num(sb, "speed_kmh", v0Kmh); Num(sb, "distance", distance); return Close(sb); }

        /// <summary>Kerb strike at a held speed: side left / right / both, lateral offset of the kerb band (m).</summary>
        public static string Kerb(SimSettings s, double speedKmh, KerbSpec kerb, string side = "left", double offset = 0, double distance = 30)
        {
            var sb = Start("kerb", s); Num(sb, "speed_kmh", speedKmh); Num(sb, "offset", offset); Num(sb, "distance", distance);
            sb.Append("\"side\":\"").Append(side).Append("\",\"kerb\":").Append(kerb.Json()).Append(',');
            return Close(sb);
        }

        /// <summary>Rough road at a held speed: the 15-DOF model's own profile (same seed and class) so the engines see the same road.</summary>
        public static string Road(SimSettings s, double speedKmh, double distance, int roadClass, int seed, RoadProfile profile = null)
        {
            var sb = Start("road", s); Num(sb, "speed_kmh", speedKmh); Num(sb, "distance", distance);
            profile = profile ?? new RoadProfile(roadClass, distance + 80, seed);
            Arr(sb, "zl", profile.Left, 1000); Arr(sb, "zr", profile.Right, 1000); Num(sb, "dx", profile.Dx);
            return Close(sb);
        }

        /// <summary>A lap: the 15-DOF lap's line and speed plan, the same path-following driver; kerbs and grip patches optional.</summary>
        public static string Lap(SimSettings s, Track line, double[] vRef, double[] aRef, IEnumerable<KerbSpec> kerbs = null, double leadM = 25, double maxTime = 400)
        {
            var sb = Start("lap", s);
            sb.Append("\"track\":{"); Arr(sb, "s", line.S); Arr(sb, "x", line.X); Arr(sb, "y", line.Y); Arr(sb, "psi", line.Psi); Arr(sb, "k", line.K);
            Num(sb, "length", line.Length); sb.Append("\"closed\":").Append(line.Closed ? "true" : "false").Append("},");
            Arr(sb, "vref", vRef); Arr(sb, "aref", aRef ?? LapSim.Accel(line, vRef));
            Num(sb, "lead_m", leadM); Num(sb, "max_time", maxTime);
            sb.Append("\"driver\":{"); Num(sb, "preview_time", s.DriverPreviewTime); Num(sb, "lateral_gain", s.DriverLateralGain); Num(sb, "heading_gain", s.DriverHeadingGain);
            Num(sb, "speed_gain", s.DriverSpeedGain); Num(sb, "yaw_rate_gain", s.DriverYawRateGain); sb.Length--; sb.Append("},");
            if (kerbs != null && kerbs.Any()) sb.Append("\"terrain\":{\"kerbs\":[").Append(string.Join(",", kerbs.Select(k => k.Json()))).Append("]},");
            return Close(sb);
        }

        /// <summary>Kerbs on the inside of every corner tighter than rMax, at the apex, from the line's curvature (world placement).</summary>
        public static List<KerbSpec> ApexKerbs(Track line, double rMax = 25, KerbSpec shape = null, double offsetFromLine = 0.15)
        {
            var list = new List<KerbSpec>(); shape = shape ?? new KerbSpec();
            int n = line.N;
            for (int i = 0; i < n; i++)
            {
                double k = line.K[i]; if (Math.Abs(k) < 1 / rMax) continue;
                int a = (i - 1 + n) % n, b = (i + 1) % n;
                if (Math.Abs(k) < Math.Abs(line.K[a]) || Math.Abs(k) < Math.Abs(line.K[b])) continue;  // local maximum of curvature
                double sgn = Math.Sign(k), psi = line.Psi[i];
                var kb = new KerbSpec { HeightMm = shape.HeightMm, Length = shape.Length, Width = shape.Width, Ramp = shape.Ramp, Pitch = shape.Pitch, Profile = shape.Profile };
                double back = 0.5 * kb.Length;
                kb.X0 = line.X[i] - back * Math.Cos(psi); kb.Y0 = line.Y[i] - back * Math.Sin(psi); kb.PsiDeg = psi * 180 / Math.PI;
                // inside of the turn: left for k > 0; the band starts near the inside wheel track
                double inner = 0.58 - offsetFromLine;
                if (sgn > 0) { kb.N0 = inner; kb.N1 = inner + kb.Width; } else { kb.N1 = -inner; kb.N0 = -inner - kb.Width; }
                list.Add(kb);
            }
            return list;
        }
    }
}
