// EastDynamics - project container, simulation settings, embedded resources and the blank project. EastDynamics carries no car of
// its own: a new project has no vehicle until a car file (.eastlap) is opened or one is imported; only the tracks are built in.
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Reflection;
using EastLap.Core;
using EastLap.IO;
using EastLap.PointMass;

namespace EastLap.Model
{
    /// <summary>Room the NMPC has on the 15-DOF lap: the cone corridor around the track line, the whole course between the boundaries,
    /// or a band around the minimum-curvature line.</summary>
    public enum LineMode { Corridor, OptimiseInWidth, MinCurvature }

    /// <summary>Settings of the multibody engine (EastDynamicsChrono).</summary>
    public sealed class MultibodySettings
    {
        /// <summary>Time step (s). 0.5 ms keeps the stiff tyre, rack and bushing modes well resolved.</summary>
        public double Dt = 5e-4;
        /// <summary>Tyre-road contact: "envelope" (the road filtered over the contact patch, best on kerbs), "four" or "single".</summary>
        public string Collision = "envelope";
        /// <summary>Longitudinal slip relaxation length (m); 0 = algebraic slip ratio as in the 15-DOF model.</summary>
        public double KappaRelaxation = 0;
        /// <summary>Sample rate of the recorded channels (Hz).</summary>
        public double SampleHz = 100;
    }

    /// <summary>Manoeuvres of the Multibody car page (saved with the project).</summary>
    public sealed class MultibodyManoeuvres
    {
        public double SpeedKmh = 50, RackMm = 6, StepDuration = 3.5, SineFreqHz = 0.5, SweepF0Hz = 0.2, SweepF1Hz = 4, SweepDuration = 22;
        public double SkidpadRadius = 8.5, SkidpadStartKmh = 25, SkidpadEndKmh = 60, SkidpadLaps = 3;
        public double StraightStartKmh = 80, AccelDistance = 75;
        /// <summary>Run the 15-DOF model through the same manoeuvre and overlay the two engines.</summary>
        public bool Compare15Dof = true;
    }

    /// <summary>Virtual K&amp;C rig settings.</summary>
    public sealed class KandCSettings
    {
        public int Points = 21;
        public double HeaveMm = 40, RollDeg = 2.5, RackMm = 0, ForceN = 1000, MomentNm = 100;
        public bool Heave = true, Roll = true, Steer = true, Lateral = true, Longitudinal = true, Aligning = true, Traction = true;
        public IEnumerable<string> Tests()
        {
            if (Heave) yield return "heave"; if (Roll) yield return "roll"; if (Steer) yield return "steer"; if (Lateral) yield return "lateral";
            if (Longitudinal) yield return "longitudinal"; if (Aligning) yield return "aligning"; if (Traction) yield return "traction";
        }
    }

    /// <summary>Kerb strike, rough road and kerbed-lap settings.</summary>
    public sealed class KerbRoadSettings
    {
        public Chrono.KerbProfile Profile = Chrono.KerbProfile.Sawtooth;
        public double KerbHeightMm = 30, KerbLength = 2.0, KerbWidth = 0.6, KerbRamp = 0.1, KerbPitch = 0.25;
        public double KerbSpeedKmh = 40, KerbOffset = 0, KerbRunDistance = 30;
        public string KerbSide = "left";
        public int RoadClass = 2, RoadSeed = 1;
        public double RoadSpeedKmh = 60, RoadDistance = 200;
        /// <summary>Kerbs at the apex of every corner tighter than this radius on the kerbed lap.</summary>
        public double ApexRadius = 25, ApexOffset = 0.15;
        public Chrono.KerbSpec Kerb() => new Chrono.KerbSpec { HeightMm = KerbHeightMm, Length = KerbLength, Width = KerbWidth, Ramp = KerbRamp, Pitch = KerbPitch, Profile = Profile };
    }

    /// <summary>Fixed-step integration method of the 15-DOF model.</summary>
    public enum IntegratorKind { RungeKutta4, RungeKutta2, Euler, AdamsBashforth2, AdamsMoulton2 }

    public sealed class SimSettings
    {
        /// <summary>Integration method of the 15-DOF transient runs (fixed step TimeStep): 4th-order Runge-Kutta (default), Heun's 2nd
        /// order, Euler, 2-step Adams-Bashforth, or Adams-Bashforth-Moulton predictor-corrector (2nd order).</summary>
        public IntegratorKind Integrator = IntegratorKind.RungeKutta4;
        /// <summary>Multibody (Project Chrono) engine settings.</summary>
        public MultibodySettings Multibody = new MultibodySettings();
        /// <summary>Corridor (default): the car stays within +/- CorridorHalfWidth of the track file's line, so it cannot cut where cones would be
        /// (the built-in Calder Park line is a driven line). OptimiseInWidth: the NMPC may use the course between the boundaries.
        /// MinCurvature: the NMPC stays within +/- NmpcBand of the minimum-curvature line.</summary>
        public LineMode Line = LineMode.Corridor;
        public double CorridorHalfWidth = 0.15;
        public string TrackName = "Calder Park (built in)";
        public string TrackCsv = "";
        /// <summary>Constant track width (m) used when the track file has no width column.</summary>
        public double TrackWidth = 3.5;
        /// <summary>Car half-width margin (m) kept from the track edge by the trajectory optimiser when EdgeMarginFromCar is off.</summary>
        public double EdgeMargin = 0.75;
        /// <summary>Work the edge margin out from the car: half its width (half track + tyre half width) + the cone radius (when the
        /// boundaries are cone lines) + ConeClearance. Off: EdgeMargin as given.</summary>
        public bool EdgeMarginFromCar = true;
        /// <summary>Clearance (m) between the car's tyres and the cones that the line planner keeps.</summary>
        public double ConeClearance = 0.10;
        /// <summary>Track pre-processing: resampling step (m), smoothing passes of the coordinates (3), closed circuit (0 auto,
        /// 1 closed, 2 open), and the sector split distances (m, comma separated; blank = 3 equal sectors).</summary>
        public double TrackDs = 1.0; public int TrackSmoothing = 3, TrackClosed = 0; public string TrackSectors = "";
        public double TimeStep = 0.001;
        public bool FlyingLap = true;
        /// <summary>NMPC on the 15-DOF model for the lap: on / off (off = the path-following driver alone), prediction horizon (s),
        /// prediction step (s), move blocks over the horizon, optimiser iterations per solve, and the band (m) around the
        /// minimum-curvature line (MinCurvature mode).</summary>
        public bool NmpcEnabled = true;
        public double NmpcHorizonTime = 1.5, NmpcPredictionDt = 0.005, NmpcBand = 0.25; public int NmpcMoveBlocks = 5, NmpcSolverIterations = 4;
        public double EnvelopeVMin = 4, EnvelopeVMax = 32; public int EnvelopeSpeeds = 8;
        public double EllipseExponent = 2.0;
        // driver
        public double DriverPreviewTime = 0.35, DriverLateralGain = 1.0, DriverHeadingGain = 1.0, DriverSpeedGain = 2.0, DriverYawRateGain = 0.05;
        public bool TractionControl = true, Abs = true; public double TcSlip = 0.12;
        /// <summary>TC / ABS slip limit shrinks with slip angle along the tyre's friction ellipse (keeps lateral grip under power / braking).</summary>
        public bool TcFrictionEllipse = true;
        /// <summary>Fraction of the car's g-g envelope the driver uses (1 = an ideal limit driver). Used to correlate with real lap times.</summary>
        public double DriverGripUse = 1.0;
        public int TransientIterations = 6; public double MaxLineDeviation = 0.8;
        // events
        public double SkidpadRadius = 9.125, AccelDistance = 75, EnduranceDistance = 22000, EnduranceSpeedLimit = 0;
        // road roughness (ISO 8608 class index: 0 smooth, 1 = A, 2 = B, 3 = C)
        public int RoadClass = 0; public int RoadSeed = 7;
        /// <summary>Ambient and race conditions (air, wind, track grip, power scaling, energy budget, replay of a logged lap).</summary>
        public Conditions Cond = new Conditions();
        // ---- automation (Analysis/RunScript.cs, IO/ParamFile.cs, Analysis/OutputWriter.cs)
        /// <summary>The run script of the 15-DOF transient runs: user parameters, output channels, states and their differential
        /// equations, events (when a condition becomes true: set a control, stop, write a message) and a write condition.</summary>
        public string Script = "";
        /// <summary>Channels imported from a log or CSV into the runs' controls and wind (replace, add to or multiply the native value).</summary>
        public List<ImportChannel> Imports = new List<ImportChannel>();
        /// <summary>Start the open-loop events from the final state of a run in the results library (empty = the usual start).</summary>
        public string StartFromRunId = "";
        [IO.JsonIgnore] public double[] StartState;
        /// <summary>Output files written after every run: the channels to write (empty = all), the rate (Hz, 0 = as recorded), the
        /// format, a condition (an expression of the channels; rows where it is false are left out) and where.</summary>
        public bool WriteOutputFiles = false; public List<string> OutputChannels = new List<string>(); public double OutputHz = 0; public OutputFormat OutputFileFormat = OutputFormat.Csv; public string OutputCondition = "";
        /// <summary>Write an echo file (every parameter the run used, its inputs and final state) next to every run.</summary>
        public bool WriteEchoFiles = true;
    }

    public enum OutputFormat { Csv, Binary }
    public enum ImportMode { Replace, Add, Multiply }
    public enum ImportTarget { SteeringWheelDeg, SteeringTorque, Throttle, Brake, WindKmh }
    /// <summary>A channel from a file (CSV columns or a MoTeC log) fed into a run: its target, how it combines with the native value,
    /// whether it is indexed by time or distance, and its data (kept in the project, so runs do not need the file).</summary>
    public sealed class ImportChannel
    {
        public bool Enabled = true; public ImportTarget Target = ImportTarget.SteeringWheelDeg; public ImportMode Mode = ImportMode.Replace;
        public bool ByDistance = false; public string Source = "", Channel = ""; public double Gain = 1, Offset = 0;
        public double[] X = new double[0], Y = new double[0];
    }

    /// <summary>Ambient conditions (air density from temperature, pressure and humidity; wind; track grip) and race conditions
    /// (power scale / push-to-pass, power scaling by speed, energy budget per lap). Off = the aero setup's density, 100 % grip, still air.</summary>
    public sealed class Conditions
    {
        public bool Enabled;
        public double AirTempC = 25, PressureKPa = 101.325, HumidityPct = 50;
        /// <summary>Wind speed (km/h) and the direction it comes FROM in the track-map frame (deg, 0 = from +x, 90 = from +y).</summary>
        public double WindKmh = 0, WindFromDeg = 0;
        public double TrackGripPct = 100;
        /// <summary>Power available as a % of the powertrain limit (> 100 = push-to-pass).</summary>
        public double PowerScalePct = 100;
        /// <summary>Power scaling by speed: full (PowerScalePct) up to V1, then linear to PowerAtV2Pct of it at V2 and above (V2 &lt;= V1 = off).</summary>
        public double PowerV1Kmh = 0, PowerV2Kmh = 0, PowerAtV2Pct = 100;
        /// <summary>Energy budget per lap (kWh, 0 = none): laps report how far over or under they are.</summary>
        public double EnergyBudgetKwh = 0;
        /// <summary>Replay: drive the 15-DOF car at a logged lap's speed (results library run id; empty = the planned speed).</summary>
        public string ReplayRunId = "";
        /// <summary>3-D road: grade (%, + = uphill in the direction of travel) and banking (deg, + = left side up) where no track geometry
        /// is used (open-loop events), road friction multiplier (similarity method), and whether laps use the track's elevation and
        /// bank columns. These apply even with the ambient conditions off.</summary>
        public double RoadGradePct = 0, RoadBankDeg = 0, RoadMu = 1; public bool UseTrackElevation = true;
        /// <summary>Road friction map along the track: s (m) and, as a 2-D map, the lateral offset n (m).</summary>
        public ParamSource FrictionMap = new ParamSource();
        /// <summary>Wind speed (km/h) and direction (deg, where it comes from) as configurable functions of time t (s) or distance s (m).</summary>
        public ParamSource WindSpeedSource = new ParamSource(), WindDirSource = new ParamSource();
        public bool RoadActive => Math.Abs(RoadGradePct) > 1e-9 || Math.Abs(RoadBankDeg) > 1e-9 || Math.Abs(RoadMu - 1) > 1e-9 || FrictionMap.Active || WindSpeedSource.Active || WindDirSource.Active;

        /// <summary>Moist-air density (kg/m³): dry-air and water-vapour partial pressures (Tetens saturation pressure).</summary>
        public static double Density(double tempC, double pressureKPa, double humidityPct)
        {
            double T = tempC + 273.15, psat = 0.61078 * Math.Exp(17.27 * tempC / (tempC + 237.3)); // kPa
            double pv = Math.Max(0, Math.Min(100, humidityPct)) / 100 * psat, pd = pressureKPa - pv;
            return (pd * 1000) / (287.058 * T) + (pv * 1000) / (461.495 * T);
        }
        public double Density() => Density(AirTempC, PressureKPa, HumidityPct);
        /// <summary>Power factor at a speed (1 = the powertrain limit).</summary>
        public double PowerFactor(double speedKmh)
        {
            double f = PowerScalePct / 100;
            if (PowerV2Kmh > PowerV1Kmh && speedKmh > PowerV1Kmh) { double t = Math.Min(1, (speedKmh - PowerV1Kmh) / (PowerV2Kmh - PowerV1Kmh)); f *= 1 + t * (PowerAtV2Pct / 100 - 1); }
            return Math.Max(0, f);
        }
        /// <summary>Wind velocity in the track frame (m/s, the direction the air moves).</summary>
        public (double x, double y) Wind() { double w = WindKmh / 3.6, a = WindFromDeg * Math.PI / 180; return (-w * Math.Cos(a), -w * Math.Sin(a)); }
        public string Describe() => !Enabled ? "Standard (off)" : $"{AirTempC:F0} °C, {PressureKPa:F1} kPa, {HumidityPct:F0} % RH -> {Density():F3} kg/m³; grip {TrackGripPct:F0} %" + (WindKmh > 0 ? $"; wind {WindKmh:F0} km/h from {WindFromDeg:F0}°" : "") + (Math.Abs(PowerScalePct - 100) > 1e-6 ? $"; power {PowerScalePct:F0} %" : "") + (PowerV2Kmh > PowerV1Kmh ? $"; power {PowerAtV2Pct:F0} % by {PowerV2Kmh:F0} km/h" : "") + (EnergyBudgetKwh > 0 ? $"; budget {EnergyBudgetKwh:F3} kWh/lap" : "");
    }

    public sealed class Project
    {
        public int SchemaVersion = 1;
        public string Name = "New project";
        public Vehicle Vehicle = new Vehicle();
        public SimSettings Sim = new SimSettings();
        public PmState PointEstimator = new PmState();
        public List<Vehicle> Variants = new List<Vehicle>();
        public string Notes = "";
        /// <summary>Track builder design (reference path + cone features); null until the builder is used.</summary>
        public Dynamics.TrackDesign TrackDesign;
        /// <summary>Endurance energy event settings (laps, start SoC, cutoff, SoC correction, lift and coast).</summary>
        public Dynamics.EnduranceSettings Energy = new Dynamics.EnduranceSettings();
        /// <summary>Parts library: every part of the car saved as numbered versions, and vehicles as references to part versions.</summary>
        public PartLibrary Library = new PartLibrary();
        // analysis settings saved with the project
        public Analysis.RideSettings Ride = new Analysis.RideSettings();
        public Analysis.RideTargets RideTargets = new Analysis.RideTargets();
        public Analysis.MmmSettings Mmm = new Analysis.MmmSettings();
        public List<Analysis.DesignState> DesignStates = Analysis.DesignState.Templates();
        public Analysis.ArmFlow ArmFlowFront = new Analysis.ArmFlow(), ArmFlowRear = new Analysis.ArmFlow { VelocityFactor = 0.6 };
        public Analysis.ArmDesignRules ArmRules = new Analysis.ArmDesignRules();
        public Dictionary<string, Analysis.ArmSection> ArmSections = new Dictionary<string, Analysis.ArmSection>();
        public Analysis.KinOptSettings KinOpt = new Analysis.KinOptSettings();
        public Analysis.RideAnalysis.DamperOptSettings DamperOpt = new Analysis.RideAnalysis.DamperOptSettings();
        public Analysis.SweepSettings Sweep = new Analysis.SweepSettings();
        /// <summary>One-at-a-time sensitivity parameters (key, step).</summary>
        public List<Analysis.SensitivityParam> SensParams = Analysis.SensitivityParam.Defaults();
        // multibody studies (EastDynamicsChrono)
        public MultibodyManoeuvres Manoeuvres = new MultibodyManoeuvres();
        public KandCSettings KandC = new KandCSettings();
        public KerbRoadSettings KerbRoad = new KerbRoadSettings();

        public string ToJson() => Json.Serialize(this);
        public static Project FromJson(string s)
        {
            var p = Json.Deserialize<Project>(s);
            // everything comes from the file: a missing vehicle stays blank and an empty points estimator stays empty
            if (p.Vehicle == null) p.Vehicle = new Vehicle();
            if (p.PointEstimator == null) p.PointEstimator = PmState.Default();
            if (p.PointEstimator.Field == null) p.PointEstimator.Field = new List<FieldRow>(); if (p.PointEstimator.Cars == null) p.PointEstimator.Cars = new List<PmCar>();
            if (p.Sim == null) p.Sim = new SimSettings(); if (p.Ride == null) p.Ride = new Analysis.RideSettings(); if (p.RideTargets == null) p.RideTargets = new Analysis.RideTargets();
            if (p.Mmm == null) p.Mmm = new Analysis.MmmSettings(); if (p.DesignStates == null || p.DesignStates.Count == 0) p.DesignStates = Analysis.DesignState.Templates();
            if (p.ArmFlowFront == null) p.ArmFlowFront = new Analysis.ArmFlow(); if (p.ArmFlowRear == null) p.ArmFlowRear = new Analysis.ArmFlow { VelocityFactor = 0.6 };
            if (p.ArmRules == null) p.ArmRules = new Analysis.ArmDesignRules(); if (p.ArmSections == null) p.ArmSections = new Dictionary<string, Analysis.ArmSection>();
            if (p.Sweep == null) p.Sweep = new Analysis.SweepSettings(); if (p.SensParams == null || p.SensParams.Count == 0) p.SensParams = Analysis.SensitivityParam.Defaults(); if (p.Variants == null) p.Variants = new List<Vehicle>();
            if (p.KinOpt == null) p.KinOpt = new Analysis.KinOptSettings(); if (p.DamperOpt == null) p.DamperOpt = new Analysis.RideAnalysis.DamperOptSettings();
            foreach (var v in new[] { p.Vehicle }.Concat(p.Variants)) NormaliseTyres(v);
            if (p.Energy == null) p.Energy = new Dynamics.EnduranceSettings();
            if (p.Manoeuvres == null) p.Manoeuvres = new MultibodyManoeuvres(); if (p.KandC == null) p.KandC = new KandCSettings(); if (p.KerbRoad == null) p.KerbRoad = new KerbRoadSettings();
            if (p.Sim.Multibody == null) p.Sim.Multibody = new MultibodySettings();
            foreach (var v in new[] { p.Vehicle }.Concat(p.Variants)) if (v != null && v.Compliance == null) v.Compliance = new ComplianceSetup();
            foreach (var v in new[] { p.Vehicle }.Concat(p.Variants)) if (v?.Steering != null && v.Steering.Column == null) v.Steering.Column = new SteeringColumn();
            if (p.Library == null) p.Library = new PartLibrary();
            Parts.Ensure(p);
            return p;
        }

        /// <summary>Older projects: null tyre sub-objects, and a rear .tir that differs from the front keeps its own model.</summary>
        public static void NormaliseTyres(Vehicle v)
        {
            if (v?.Tyres == null) return; var t = v.Tyres;
            if (t.FrontScaling == null) t.FrontScaling = new TyreScaling(); if (t.RearScaling == null) t.RearScaling = new TyreScaling();
            if (t.FrontEdits == null) t.FrontEdits = new Dictionary<string, double>(); if (t.RearEdits == null) t.RearEdits = new Dictionary<string, double>();
            if (!t.RearOwnModel && !string.IsNullOrEmpty(t.RearTirText) && t.RearTirText != t.FrontTirText) t.RearOwnModel = true;
            if (t.TyreEllipseExponent < 1) t.TyreEllipseExponent = 2;
        }
    }

    public static class Res
    {
        public static string Text(string name)
        {
            var asm = Assembly.GetExecutingAssembly();
            var full = asm.GetManifestResourceNames().FirstOrDefault(n => n.EndsWith(name, StringComparison.OrdinalIgnoreCase));
            if (full == null) return null;
            using (var s = asm.GetManifestResourceStream(full)) using (var r = new StreamReader(s)) return r.ReadToEnd();
        }
        public static Stream Stream(string name)
        {
            var asm = Assembly.GetExecutingAssembly();
            var full = asm.GetManifestResourceNames().FirstOrDefault(n => n.EndsWith(name, StringComparison.OrdinalIgnoreCase));
            return full == null ? null : asm.GetManifestResourceStream(full);
        }
        public static IEnumerable<string> Names() => Assembly.GetExecutingAssembly().GetManifestResourceNames();
    }

    /// <summary>What EastDynamics starts with. No car is built in (the vehicle, tyres, aero and points-estimator field all come from
    /// the project file); the Calder Park track is built in, and the FSAE-A 2026 The Bend course is made by the track builder.</summary>
    public static partial class Examples
    {
        public static string DefaultTrack() => Res.Text("CalderPark.csv");

        /// <summary>A new project: no vehicle (File > Open project loads a car file), the built-in tracks, an empty points estimator.</summary>
        public static Project BlankProject()
        {
            var p = new Project { Name = "New project", Vehicle = new Vehicle() };
            p.Sim.TrackCsv = DefaultTrack();
            p.PointEstimator = PmState.Default();
            Parts.Ensure(p);
            return p;
        }
    }
}
