using System;
// EastDynamics - the model unit and help text of every setup field (shown by the property grids, written as comments into
// parameter files, and used to convert values given in other units when a parameter file is read).
using System.Collections.Generic;

namespace EastLap.Model
{
    public static class FieldMeta
    {
        public static readonly Dictionary<string, string> Units = new Dictionary<string, string>
        {
            {"Wheel","mm"},{"Joint1","mm"},{"Joint2","mm"},{"PinionOffset","mm"},{"PinionY","mm"},
            {"WheelDiameter","mm"},{"BevelBoxSize","mm"},{"BevelRatio","output turns per input turn"},
            {"MaxPedalForce","N"},{"PedalRatio","-"},{"BalanceBarFront","fraction"},{"MasterCylinderFrontMm","mm"},{"MasterCylinderRearMm","mm"},{"ProportioningKneeBar","bar (0 = no valve)"},{"ProportioningSlope","-"},
            {"DiscMassFront","kg"},{"DiscMassRear","kg"},{"DiscSpecificHeat","J/kg K"},{"CoolingFront","W/K"},{"CoolingRear","W/K"},{"CoolingPerSpeed","W/K per m/s"},{"AmbientC","deg C"},{"InitialDiscC","deg C"},
            {"ViscousCoupling","N m s/rad"},{"SpoolCoupling","N m s/rad"},{"TvKp","N m s/rad"},{"TvKi","N m/rad"},{"TvMaxDelta","N m"},{"TvUndersteerDegPerG","deg/g"},{"TvMuLimit","g"},{"TvFrontShare","fraction"},
            {"AssistGain","-"},{"SteeringWheelInertia","kg m2"},{"ElementFriction","N"},{"FrictionVelocity","m/s"},{"ReboundStopRate","N/mm"},{"SteerPerFy","deg/kN"},{"ToePerFx","deg/kN"},{"SteerPerMz","deg/kNm"},{"CamberPerFy","deg/kN"},
            {"ChassisTorsion","N m/deg (0 = rigid)"},{"ChassisTorsionDamping","N m s/deg"},{"TwistFrontInertiaShare","fraction (-1 = from the CG)"},{"RoadGradePct","%"},{"RoadBankDeg","deg"},{"RoadMu","-"},
            {"OutputHz","Hz (0 = every sample)"},
            {"TrackWidth","m"},{"EdgeMargin","m"},{"ConeClearance","m"},{"TrackDs","m"},{"CorridorHalfWidth","m"},{"WindingTempC","deg C"},{"WindingAlpha","1/K"},{"PhaseInductance","H"},{"MaxPhaseCurrent","A rms (0 = off)"},{"MaxMotorPower","W shaft (0 = off)"},{"MaxDcCurrent","A per inverter (0 = off)"},
            {"MotorTorqueLimit","N m"},{"RegenTorque","N m per motor"},{"RegenMinRpm","rpm"},{"EnvelopeSoc","fraction"},{"StartSoc","fraction"},{"CutoffCellV","V per cell"},{"LiftDistance","m (0 = off)"},{"LiftMinSpeed","m/s"},{"TimeStep","s"},{"NmpcHorizonTime","s"},{"NmpcPredictionDt","s"},{"NmpcBand","m"},{"EnvelopeVMin","m/s"},{"EnvelopeVMax","m/s"},{"DriverPreviewTime","s"},{"SkidpadRadius","m"},{"AccelDistance","m"},{"EnduranceDistance","m"},{"EnduranceSpeedLimit","m/s (0 = none)"},
            {"MaxLineDeviation","m"},{"TcSlip","-"},{"DriverGripUse","fraction (1 = ideal)"},{"RefSlipAngleDeg","deg (0 = auto)"},{"RefSlipRatio","- (0 = auto)"},{"Speed","m/s"},{"VelocityAmp","m/s"},{"HighSpeedAmp","m/s"},{"FMin","Hz"},{"FMax","Hz"},{"KneeMs","m/s"},
            {"HeaveK","N/mm"},{"RollK","N/mm"},{"CornerK","N/mm"},{"ArbWheelRate","N/mm at the wheel"},{"BumpStopTravel","mm"},{"DroopLimit","mm"},{"BumpStopRate","N/mm"},{"HeavePreloadOffset","mm"},{"RollPreloadOffset","mm"},{"RideHeightOffset","mm (+ = higher)"},
            {"LowSpeedBump","N/(m/s)"},{"HighSpeedBump","N/(m/s)"},{"KneeBump","m/s"},{"LowSpeedRebound","N/(m/s)"},{"HighSpeedRebound","N/(m/s)"},{"KneeRebound","m/s"},
            {"ClA","m2"},{"CdA","m2"},{"Rho","kg/m3"},{"SkidR","m"},{"EnduranceM","m"},{"AccelDist","m"},{"MassPerKwh","kg/kWh"},{"DrsCdAReduction","m2"},{"PowerLimitKw","kW"},{"RegenLimitKw","kW"},{"RotorInertia","kg m2"},{"RpmLimit","rpm"},{"Ratio","-"},
            {"MaxLinePressureBar","bar"},{"RackMmPerRev","mm/rev"},{"ColumnStiffness","N m/rad"},{"ColumnDamping","N m s/rad"},{"KingpinInertia","kg m2"},{"PinionInertia","kg m2"},{"RackFriction","N s/m"},{"LockOvertravelPct","% of rack travel"},{"LockToLockDeg","deg"},{"MaxRackTravel","mm"},{"RelaxationLength","m"},{"WheelInertia","kg m2"},{"VerticalStiffnessOverride","N/mm (0 = TIR)"},
            {"BetaMax","deg"},{"SteerMax","deg"},{"SettleTime","s"},{"Dt","s"},{"SpeedMs","m/s"},{"UpwashDeg","deg"},{"Nu","m2/s"},{"BondShearMPa","MPa"},{"FittingLengthMm","mm"},{"FittingMassG","g"},
            {"MinIncludedAngleDeg","deg"},{"StaticFloorN","N"},{"MaxSlideMm","mm"},{"ChordMm","mm"},{"WallMm","mm"},{"SectionAngleDeg","deg"},{"CoreDensity","kg/m3"},
            {"HeaveMin","mm"},{"HeaveMax","mm"},{"RollMin","deg"},{"RollMax","deg"},{"RackMin","mm"},{"RackMax","mm"},{"AckermannRack","mm"},{"HeaveTravelLimit","mm"},{"RollTravelLimit","mm"},{"CrossCouplingLimit","mm"},
            {"FrontRideHz","Hz"},{"RearRideHz","Hz"},{"RollGradientDegPerG","deg/g"},
            {"LsdPreload","N m"},{"LsdLockDrive","- (0 = open)"},{"LsdLockCoast","- (0 = open)"},{"KappaRelaxation","m (0 = algebraic)"},{"SampleHz","Hz"},
            {"PickupRadial","N/mm (0 = rigid)"},{"PickupAxial","N/mm (0 = rigid)"},{"BallJoint","N/mm (0 = rigid)"},{"RockerPivot","N/mm (0 = rigid)"},{"RackMount","N/mm (0 = rigid)"},
            {"ToeLink","N/mm (0 = rigid)"},{"RodAxial","N/mm (0 = rigid)"},{"BushingDamping","s"},
            {"SpeedKmh","km/h"},{"RackMm","mm (0 = full rack travel on the rig)"},{"StepDuration","s"},{"SineFreqHz","Hz"},{"SweepF0Hz","Hz"},{"SweepF1Hz","Hz"},{"SweepDuration","s"},
            {"SkidpadStartKmh","km/h"},{"SkidpadEndKmh","km/h"},{"SkidpadLaps","laps"},{"StraightStartKmh","km/h"},{"HeaveMm","mm"},{"RollDeg","deg"},{"ForceN","N per wheel"},{"MomentNm","N m per wheel"},
            {"KerbHeightMm","mm"},{"KerbLength","m"},{"KerbWidth","m"},{"KerbRamp","m"},{"KerbPitch","m"},{"KerbSpeedKmh","km/h"},{"KerbOffset","m"},{"KerbRunDistance","m"},
            {"RoadSpeedKmh","km/h"},{"RoadDistance","m"},{"ApexRadius","m"},{"ApexOffset","m"},
        };

        /// <summary>The model unit of a setting: from the table, else from the name's ending (ChassisMass kg, SpeedKmh km/h, ...); null if none.</summary>
        public static string UnitOf(string field)
        {
            if (string.IsNullOrEmpty(field)) return null; if (Units.TryGetValue(field, out var u)) return u;
            (string end, string unit)[] rules = { ("Kmh", "km/h"), ("Mm", "mm"), ("Deg", "deg"), ("Bar", "bar"), ("Hz", "Hz"), ("Pct", "%"), ("Mass", "kg"), ("MassKg", "kg"), ("Ixx", "kg m2"), ("Iyy", "kg m2"), ("Izz", "kg m2"), ("Inertia", "kg m2"), ("Kw", "kW"), ("Nm", "N m") };
            foreach (var (end, unit) in rules) if (field.EndsWith(end, StringComparison.Ordinal) && field.Length > end.Length) return unit;
            return null;
        }

        public static readonly Dictionary<string, string> Help = new Dictionary<string, string>
        {
            {"Column","The physical steering column drawn in the 3-D views: steering wheel, up to two joints (universal joint or bevel box) and the pinion on the rack. Import it from a SusProg3D .spm (File > Import > Suspension hardpoints and steering column) or enter the points. Display only: the steering ratio is the rack travel per turn."},
            {"Wheel","Centre of the steering wheel on the column axis (vehicle frame: x forward from the rear axle, y left, z up from the ground)."},
            {"Joint1Type","What is at the first point below the steering wheel: None (not used), a universal joint or a bevel box."},
            {"Joint1","First joint below the steering wheel (used when its type is not None)."},
            {"Joint2Type","What is at the second point: None (not used), a universal joint, or a bevel box (turns the column, e.g. down to the pinion)."},
            {"Joint2","Second joint (SusProg3D's Joint2): with a bevel box, where the column turns towards the pinion."},
            {"PinionOffset","Pinion axis ahead of (+) or behind (-) the rack axis, at the rack's height (SusProg3D's Pinion Offset with Pinion Position Front / Rear)."},
            {"PinionY","Pinion position along the rack from its centre (+ = left)."},
            {"WheelDiameter","Steering wheel diameter, as drawn."},
            {"BevelBoxSize","Size of the bevel box block, as drawn."},
            {"BevelRatio","Bevel gear ratio (output turns per input turn) for how fast the shaft below the box turns in the animation. The overall steering ratio stays the rack travel per steering-wheel turn."},
            {"Hydraulics","Brake input is the pedal force through the pedal ratio and balance bar to two master cylinders (and a proportioning valve); off = line pressure and bias."},
            {"MaxPedalForce","Pedal force at full brake input."},{"BalanceBarFront","Front share of the push-rod force at the balance bar."},
            {"ProportioningKneeBar","Rear line pressure above which the proportioning valve passes only Slope of the rise (0 = no valve)."},
            {"Thermal","Lumped disc temperature from the braking power against the cooling; the pad friction follows PadMuFactor(T)."},
            {"PadMuFactor","Pad friction multiplier against disc temperature T (deg C): brake fade."},
            {"Diff","Open or limited slip (the LSD settings), viscous coupling or locked (spool)."},
            {"TorqueVectoring","Shifts drive torque left-right (and front-rear with 4 motors) with a PI controller on yaw rate against a reference from speed and steer."},
            {"TvUndersteerDegPerG","Understeer gradient of the reference yaw rate."},{"TvMuLimit","The reference yaw rate is capped at this lateral acceleration."},
            {"AssistGain","Power-assist torque as a multiple of the column torque."},{"SteeringWheelInertia","Used when steering by torque (the wheel is free)."},
            {"ElementFriction","Coulomb friction of each spring / damper element: hysteresis on the K&C rig."},{"ReboundStopRate","Droop stop rate at the wheel below the droop limit."},
            {"SteerPerFy","Compliance steer per kN of tyre lateral force (+ = toward the force)."},{"ToePerFx","Toe change per kN of longitudinal force (+ = toe-in under traction)."},
            {"SteerPerMz","Steer per kN m of aligning moment."},{"CamberPerFy","Camber change per kN of lateral force (+ = toward positive camber)."},
            {"ChassisTorsion","Torsional stiffness of the frame between the axles (frame twist DOF); 0 = rigid."},
            {"RoadGradePct","Grade for runs without track geometry (+ uphill)."},{"RoadBankDeg","Banking for runs without track geometry (+ left side up)."},{"RoadMu","Road friction multiplier (similarity method)."},
            {"RideHeightOffset","Ride height change from the design position (the hardpoints as drawn), made on the spring platforms: the car settles this much higher (+) or lower, with both wheels that far into droop (or bump) of their kinematic curves. Set by Setup Optimisation's Apply."},
            {"LsdPreload","Limited-slip differential preload torque (Open-Car-Dynamics model): the locking torque is tanh(wheel speed difference) x max(lock x input torque, preload). 0 with zero lock factors = open differential."},
            {"LsdLockDrive","LSD locking factor on power: locking torque per unit of input torque (0 = open, 1 = spool-like)."},{"LsdLockCoast","LSD locking factor on overrun and regen."},
            {"Collision","Multibody tyre-road contact: envelope (the road filtered over the contact patch, best on kerbs and rough roads), four (four points) or single (one point under the wheel centre)."},
            {"KappaRelaxation","Multibody: longitudinal slip relaxation length. 0 uses the algebraic slip ratio, as the 15-DOF model does."},
            {"SampleHz","Multibody: rate at which the channels are recorded."},
            {"Compare15Dof","Also run the 15-DOF model through the same manoeuvre and overlay the two engines."},{"SpeedKmh","Held speed of the open-loop steering manoeuvres."},
            {"RackMm","Rack travel of the steering input (steering manoeuvres) or of the rig steer sweep (0 = the full rack travel)."},{"StepDuration","Time after the steer input; the steady state is taken over the last second."},
            {"SweepDuration","Length of the chirp from SweepF0Hz to SweepF1Hz."},{"SkidpadLaps","Laps of the constant-radius test while the speed ramps from the start to the end speed."},
            {"Points","Points per rig sweep (odd numbers include zero)."},{"Traction","Drive torque sweep at the contact patch, for anti-squat (wheels free on the pads)."},
            {"Aligning","Aligning moment sweep at each contact patch, for the steering compliance under Mz."},
            {"Profile","Kerb shape: trapezoid (flat top with ramps), sawtooth (repeated ramps, the FSAE / F1 style), sine (rumble strip) or step."},
            {"KerbPitch","Repeat length of the sawtooth or sine kerb."},{"KerbRamp","Ramp length of the trapezoid kerb."},{"KerbSide","Which wheels hit the kerb: left, right or both."},
            {"KerbOffset","Lateral offset of the kerb band from the car's path centre."},
            {"ApexRadius","The kerbed lap puts a kerb on the inside of every corner tighter than this radius."},{"ApexOffset","How far inside the wheel track the apex kerb starts (m); larger = the car takes less kerb."},
            {"PickupRadial","Multibody: radial stiffness of each wishbone chassis pickup (bushing or rod end with its tab). 0 = rigid joint."},
            {"PickupAxial","Multibody: axial stiffness of each wishbone chassis pickup. 0 = rigid."},
            {"BallJoint","Multibody: stiffness of the outboard ball joints at the upright. 0 = rigid. Kept rigid on an arm that also carries the rod when the pickups and the rod are compliant too (noted in the model description)."},
            {"RockerPivot","Multibody: rocker pivot bushing stiffness, taken in series with the push / pull rod. 0 = rigid."},
            {"RackMount","Multibody: steering rack mounting stiffness along the rack. 0 = rigid."},
            {"ToeLink","Multibody: axial stiffness of the toe links and tie rods with their rod ends. 0 = rigid."},
            {"RodAxial","Multibody: axial stiffness of the push / pull rods with their rod ends and inserts. 0 = rigid."},
            {"BushingDamping","Multibody: bushing damping as a fraction of the stiffness. Keeps stiff joints numerically calm; raise it if a very compliant build rings."},
            {"EdgeMargin","Distance kept between the car centre and the track edge by the line planner and the NMPC when 'edge margin from car' is off."},
            {"EdgeMarginFromCar","Work the edge margin out from the car: half its width over the tyres + the cone radius (cone boundaries) + the cone clearance. Off: use the fixed edge margin."},
            {"ConeClearance","Clearance kept between the tyres and the cones by the line planner (with 'edge margin from car')."},
            {"TrackDs","Resampling step of the track line (m)."},{"TrackSmoothing","Smoothing passes over the track coordinates (tracks without cone boundaries)."},
            {"TrackClosed","0 = closed when the ends are within 15 m, 1 = closed circuit, 2 = open (point to point)."},{"TrackSectors","Sector split distances (m, comma separated); blank = three equal sectors."},
            {"Line","Corridor: stay within +/- the corridor half-width of the track file's line, so the car cannot cut where the cones are (use for driven lines such as the built-in Calder Park). OptimiseInWidth: the NMPC may use the course between the boundaries. MinCurvature: the NMPC stays near the minimum-curvature line."},
            {"CorridorHalfWidth","Cone corridor half-width: how far the 15-DOF line may move off the track line (m)."},
            {"RackDof","Steering rack as the 15th degree of freedom: the driver sets the steering wheel, the rack moves through the column compliance against the tyres' kingpin moments. Off = rigid steering (14 DOF)."},{"ColumnStiffness","Torsional stiffness between the steering wheel and the pinion (column, joints and the driver's grip), at the steering wheel."},{"ColumnDamping","Torsional damping between the steering wheel and the pinion, at the steering wheel."},{"KingpinInertia","Each front wheel assembly (wheel, tyre, upright, brake) about its steering axis."},{"PinionInertia","Pinion and lower column, below the column compliance."},{"RackFriction","Viscous friction of the rack in its housing."},{"LockOvertravelPct","How far past the rack stop the driver winds the steering wheel against the column compliance, so the rack reaches full lock under load."},{"NmpcEnabled","Drive the 15-DOF lap with the NMPC (off: the path-following driver alone, much faster)."},{"NmpcHorizonTime","NMPC prediction horizon of the 15-DOF model (s)."},{"NmpcPredictionDt","Integration step of the 15-DOF model inside the NMPC prediction (s)."},{"NmpcMoveBlocks","Move-blocked steering and throttle / brake corrections over the horizon."},{"NmpcSolverIterations","Optimiser iterations per NMPC solve."},{"NmpcBand","Band (m) the NMPC may use around the minimum-curvature line."},
            {"EllipseExponent","Exponent of the g-g envelope (2 = ellipse, thesis eq. 3.31)."},{"TransientIterations","Maximum 15-DOF replay passes with local speed relief where the car leaves the line."},
            {"MaxLineDeviation","Lateral deviation from the planned line that counts as leaving the line in the 15-DOF lap (with the NMPC: half of this outside its band)."},
            {"RoadClass","ISO 8608 road class for the transient runs: 0 smooth, 1 A, 2 B, 3 C."},
            {"VelocityAmp","Describing-function amplitude for the damper linearisation (low-speed / body modes)."},{"HighSpeedAmp","Describing-function amplitude for wheel-hop damping."},
            {"ReboundBumpRatio","Rebound / bump slope ratio used for recommended curves."},{"GripScale","Track grip / TTC correlation factor applied to the PAC2002 forces (fit it to your own track or moment-method data)."},
            {"MuXOverMuY","Longitudinal / lateral friction ratio used when the TIR has no longitudinal fit."},{"DriverGripUse","Fraction of the car's g-g envelope the driver uses when the racing line and speed plan are built. 1 = ideal limit driver (optimal control); real drivers on a cone course are typically 0.85-0.95. Calibrate it with Lap time > Correlate."},
            {"TcFrictionEllipse","Traction control and ABS limit the slip ratio along each tyre's friction ellipse: the allowed slip shrinks as the slip angle grows, so the tyre keeps lateral grip under power or braking."},
            {"TyreEllipseExponent","Friction-ellipse exponent n in (Fx/Dx)^n + (Fy/Dy)^n = 1. 2 = ellipse; larger = squarer (more combined grip); 1 = diamond."},
            {"RearOwnModel","When off the rear axle uses the front tyre model (files, coefficient edits and scaling)."},
            {"WindingTempC","Winding temperature for the phase resistance: R = R20 (1 + alpha (T - 20)). 100 deg C matches the datasheet losses."},
            {"PolePairs","Pole pairs for the field-weakening dq model (0 = no field weakening)."},{"PhaseInductance","Phase inductance (datasheet LPh) for field weakening."},
            {"ModulationLimit","Vmax = m Vdc / sqrt(3)."},{"FwHoldWhenCoasting","Keep the d-axis current on above base speed when no torque is commanded (copper loss while coasting)."},
            {"MaxPhaseCurrent","Motor / inverter phase current limit of the torque envelope (TI085 peak 61 A rms)."},{"MaxMotorPower","Motor shaft power limit of the envelope (TI085 peak 35.3 kW)."},
            {"MaxDcCurrent","Inverter HV input current limit per inverter (DTI F-SIC-A 55 A). Because it is a current, the power it allows falls with pack voltage."},
            {"S6Rpm","Datasheet S6 rated torque curve, speeds."},{"S6Nm","Datasheet S6 rated torque curve, torques."},{"MotorTorqueLimit","Inverter torque setting; the torque curve is min(S6, this)."},
            {"MotorDragInSolve","Apply the motor iron + rotor (+ spin) loss as a drag torque in the lap solve; the pack then does not pay the iron loss a second time."},
            {"SpinLossRpm","No-load gearbox / bearing loss lookup, speeds."},{"SpinLossW","No-load gearbox / bearing loss lookup, watts."},
            {"RegenTorque","Regenerative braking torque per motor (electromagnetic, N m); 0 = hydraulic only."},{"RegenMinRpm","Regen cuts out below this motor speed."},
            {"EnvelopeInSolve","Limit the motor torque in the lap solve by the envelope at the envelope SoC (voltage, phase current, shaft power, DC current)."},{"EnvelopeSoc","SoC at which the lap-solve torque envelope is computed."},
            {"Laps","Endurance laps of this track (22 km / lap length)."},{"StartSoc","Pack SoC at the start of the event."},{"CutoffCellV","Terminal voltage cutoff per cell (inverter undervoltage or BMS minimum)."},
            {"SocCorrection","Slow the lap where the motors cannot give the solved torque at the point's SoC (lower voltage = lower envelope)."},
            {"LiftDistance","Lift and coast this far before each braking zone of the solved lap (0 = off)."},{"LiftMinSpeed","Only lift before braking points at or above this speed."},{"PeakSlipRatio","Slip ratio at peak Fx for the fallback longitudinal model."},
            {"StaticFloorN","Optional static ball-joint design load swept through all in-plane directions (paper: 4500 N)."},{"VelocityFactor","Local flow speed / vehicle speed at the arm (wheel and body wakes)."},
            {"LoadFactor","Multiplier on the lap member loads (dynamic / kerb allowance)."},{"EffectiveLengthFactor","Euler buckling effective-length factor K (1 = pinned rod ends)."},
        };
    }
}
