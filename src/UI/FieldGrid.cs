// EastDynamics - exposes public fields of the model / settings classes to the WinForms PropertyGrid, so every
// setting is editable without hand-written forms. Units and help text come from a small dictionary.
using System;
using System.Collections.Generic;
using System.ComponentModel;
using System.Linq;
using System.Reflection;
using System.Text.RegularExpressions;
using System.Windows.Forms;

namespace EastLap.UI
{
    public sealed class FieldProvider : TypeDescriptionProvider
    {
        readonly Type type;
        public FieldProvider(Type t) : base(TypeDescriptor.GetProvider(t)) { type = t; }
        public override ICustomTypeDescriptor GetTypeDescriptor(Type objectType, object instance) => new FieldTypeDescriptor(base.GetTypeDescriptor(objectType, instance), objectType);

        static readonly HashSet<Type> registered = new HashSet<Type>();
        public static bool Register(params Type[] types)
        {
            bool any = false;
            foreach (var t in types) { if (t == null || registered.Contains(t)) continue; registered.Add(t); TypeDescriptor.AddProvider(new FieldProvider(t), t); any = true; }
            return any;
        }

        public static readonly Dictionary<string, string> Units = Model.FieldMeta.Units;
        public static readonly Dictionary<string, string> Help = Model.FieldMeta.Help;
        static readonly Dictionary<string, string> Words = new Dictionary<string, string> { { "cl", "Cl" }, { "cd", "Cd" }, { "nmpc", "NMPC" }, { "dof", "DOF" }, { "pct", "%" }, { "lltd", "LLTD" }, { "arb", "ARB" }, { "mr", "MR" }, { "de", "DE" }, { "tc", "TC" }, { "abs", "ABS" }, { "drs", "DRS" }, { "cg", "CG" }, { "co", "Co" }, { "nmm", "N/mm" }, { "nm", "N m" }, { "kg", "kg" }, { "hz", "Hz" }, { "ms", "m/s" }, { "mm", "mm" }, { "mpa", "MPa" }, { "kw", "kW" } };
        /// <summary>Readable names for fields whose own names are terse ("Type.Field"); units are still appended.</summary>
        public static readonly Dictionary<string, string> Names = new Dictionary<string, string>
        {
            {"PowertrainSetup.Layout","Driven wheels"},{"PowertrainSetup.Type","Motor arrangement"},{"PowertrainSetup.Motors","Number of motors"},
            {"PowertrainSetup.PowerBiasRear","Power share to the rear axle"},{"PowertrainSetup.Ratio","Gear ratio"},{"PowertrainSetup.Efficiency","Driveline efficiency"},
            {"PowertrainSetup.LsdPreload","LSD preload"},{"PowertrainSetup.LsdLockDrive","LSD locking on power"},{"PowertrainSetup.LsdLockCoast","LSD locking on overrun"},
            {"PowertrainSetup.TorqueRpm","Torque curve speeds"},{"PowertrainSetup.TorqueNm","Torque curve torques"},{"PowertrainSetup.RpmLimit","Motor speed limit"},
            {"PowertrainSetup.TorqueFromS6","Build the torque curve from S6"},{"PowertrainSetup.S6Rpm","S6 curve speeds"},{"PowertrainSetup.S6Nm","S6 curve torques"},
            {"PowertrainSetup.MotorTorqueLimit","Inverter torque setting"},{"PowertrainSetup.RotorInertia","Rotor inertia"},{"PowertrainSetup.Kv","Voltage constant Kv"},
            {"PowertrainSetup.Kt","Torque constant Kt"},{"PowertrainSetup.WindingR","Phase resistance at 20 C"},{"PowertrainSetup.WindingTempC","Winding temperature"},
            {"PowertrainSetup.WindingAlpha","Resistance temperature coefficient"},{"PowertrainSetup.PolePairs","Pole pairs"},{"PowertrainSetup.PhaseInductance","Phase inductance"},
            {"PowertrainSetup.RotLossRpm","Iron loss curve speeds"},{"PowertrainSetup.RotLossW","Iron loss curve powers"},{"PowertrainSetup.MotorDragInSolve","Motor drag in the lap"},
            {"PowertrainSetup.SpinLossRpm","Spin loss curve speeds"},{"PowertrainSetup.SpinLossW","Spin loss curve powers"},
            {"PowertrainSetup.PowerLimitKw","Accumulator power limit"},{"PowertrainSetup.MaxPhaseCurrent","Max phase current"},{"PowertrainSetup.MaxMotorPower","Max motor shaft power"},
            {"PowertrainSetup.MaxDcCurrent","Max DC current per inverter"},{"PowertrainSetup.ModulationLimit","Modulation limit"},{"PowertrainSetup.FwHoldWhenCoasting","Hold field weakening when coasting"},
            {"PowertrainSetup.EnvelopeInSolve","Motor envelope in the lap"},{"PowertrainSetup.EnvelopeSoc","State of charge for the envelope"},{"PowertrainSetup.InverterLoss","Inverter loss"},
            {"PowertrainSetup.RegenLimitKw","Regen power limit"},{"PowertrainSetup.RegenTorque","Regen torque per motor"},{"PowertrainSetup.RegenMinRpm","Regen cut-out speed"},
            {"PowertrainSetup.CellR","Cell resistance"},{"PowertrainSetup.CellAh","Cell capacity"},{"PowertrainSetup.Ns","Cells in series"},{"PowertrainSetup.Np","Cells in parallel"},
            {"PowertrainSetup.SocX","Open-circuit voltage curve SoC"},{"PowertrainSetup.SocV","Open-circuit voltage curve cell volts"},
            {"BrakeSetup.BiasFront","Front bias (value mode)"},{"BrakeSetup.Bias","Front bias"},{"BrakeSetup.MaxLinePressureBar","Max line pressure"},
            {"BrakeSetup.DiscFront","Front effective disc radius"},{"BrakeSetup.DiscRear","Rear effective disc radius"},{"BrakeSetup.PadHeightFront","Front pad height"},{"BrakeSetup.PadHeightRear","Rear pad height"},
            {"BrakeSetup.PadMuFront","Front pad friction"},{"BrakeSetup.PadMuRear","Rear pad friction"},{"BrakeSetup.PistonAreaFront","Front piston area per calliper"},{"BrakeSetup.PistonAreaRear","Rear piston area per calliper"},
            {"BrakeSetup.Faces","Friction faces per disc"},
            {"PmOptions.Rr","Rolling resistance coefficient"},{"PmOptions.SkidR","Skidpad radius"},{"PmOptions.EnduranceM","Endurance distance"},
            {"PmOptions.EnergyScale","Endurance energy scale factor"},{"PmOptions.MassPerKwh","Accumulator mass per kWh (when capacity changes)"},
            {"PmOptions.EfMin","Minimum efficiency factor (efficiency scoring)"},{"PmOptions.Rho","Air density"},{"PmOptions.AccelDist","Acceleration event distance"},
            {"PmOptions.Regen","Share of braking energy regenerated"},{"PmOptions.Drag","Aero drag in the event times"},{"PmOptions.DragEnergy","Aero drag in the endurance energy"},
            {"PmOptions.DrsAccel","Drag reduction system open in acceleration"},{"PmOptions.AutoStanding","Standing start in autocross"},{"PmOptions.DfOn","Downforce adds grip"},
            {"PmOptions.PowerEta","Driveline efficiency applied to the power limit"},{"PmOptions.Gg","Grip envelope shape (ellipse or diamond)"},
            {"PmOptions.ColdMode","Cold tyres on the skidpad (none, cold, sqrt or average)"},{"PmOptions.AxleMode","Axle grip limit (sum: both axles together, min: each axle on its own)"},
            {"PmOptions.EtaMode","Driveline efficiency in the energy (div: divide by it, none: leave it out)"},
            {"SteeringSetup.RackMmPerRev","Rack travel per steering-wheel turn"},{"SteeringSetup.LockToLockDeg","Lock to lock"},{"SteeringSetup.MaxRackTravel","Max rack travel"},
            {"SteeringSetup.RackGain","Rack gain (DaveLap)"},{"SteeringSetup.CSf","Front cornering stiffness (DaveLap)"},{"SteeringSetup.CSr","Rear cornering stiffness (DaveLap)"},
            {"SteeringSetup.RackDof","Rack as a degree of freedom"},{"SteeringSetup.ColumnStiffness","Column stiffness"},{"SteeringSetup.ColumnDamping","Column damping"},
            {"MultibodyManoeuvres.Compare15Dof","Run the 15-DOF model alongside"},{"MultibodyManoeuvres.SpeedKmh","Held speed"},{"MultibodyManoeuvres.RackMm","Rack input"},
            {"MultibodyManoeuvres.StepDuration","Time after the step"},{"MultibodyManoeuvres.SineFreqHz","Sine frequency"},{"MultibodyManoeuvres.SweepF0Hz","Sweep start frequency"},
            {"MultibodyManoeuvres.SweepF1Hz","Sweep end frequency"},{"MultibodyManoeuvres.SweepDuration","Sweep duration"},{"MultibodyManoeuvres.SkidpadRadius","Radius"},
            {"MultibodyManoeuvres.SkidpadStartKmh","Start speed"},{"MultibodyManoeuvres.SkidpadEndKmh","End speed"},{"MultibodyManoeuvres.SkidpadLaps","Laps"},
            {"MultibodyManoeuvres.StraightStartKmh","Braking start speed"},{"MultibodyManoeuvres.AccelDistance","Acceleration distance"},
            {"KandCSettings.Points","Points per sweep"},{"KandCSettings.HeaveMm","Heave travel"},{"KandCSettings.RollDeg","Roll angle"},{"KandCSettings.RackMm","Rack travel"},
            {"KandCSettings.ForceN","Force per wheel"},{"KandCSettings.MomentNm","Aligning moment per wheel"},
            {"KerbRoadSettings.Profile","Shape"},{"KerbRoadSettings.KerbHeightMm","Height"},{"KerbRoadSettings.KerbLength","Length"},{"KerbRoadSettings.KerbWidth","Width"},
            {"KerbRoadSettings.KerbRamp","Ramp length (trapezoid)"},{"KerbRoadSettings.KerbPitch","Pitch (sawtooth, sine)"},{"KerbRoadSettings.KerbSpeedKmh","Speed"},
            {"KerbRoadSettings.KerbOffset","Lateral offset"},{"KerbRoadSettings.KerbRunDistance","Distance driven"},{"KerbRoadSettings.KerbSide","Side"},
            {"KerbRoadSettings.RoadClass","ISO 8608 class"},{"KerbRoadSettings.RoadSeed","Random seed"},{"KerbRoadSettings.RoadSpeedKmh","Speed"},{"KerbRoadSettings.RoadDistance","Distance"},
            {"KerbRoadSettings.ApexRadius","Kerb corners tighter than"},{"KerbRoadSettings.ApexOffset","Kerb inset from the wheel track"},
            {"ComplianceSetup.PickupRadial","Pickup radial stiffness"},{"ComplianceSetup.PickupAxial","Pickup axial stiffness"},{"ComplianceSetup.BallJoint","Ball joint stiffness"},
            {"ComplianceSetup.ToeLink","Toe link / tie rod stiffness"},{"ComplianceSetup.RodAxial","Push / pull rod stiffness"},{"ComplianceSetup.RockerPivot","Rocker pivot stiffness"},
            {"ComplianceSetup.RackMount","Rack mount stiffness"},{"ComplianceSetup.BushingDamping","Bushing damping"},
            {"MultibodySettings.Dt","Time step"},{"MultibodySettings.SampleHz","Recording rate"},{"MultibodySettings.Collision","Tyre contact"},{"MultibodySettings.KappaRelaxation","Slip relaxation length"},
            {"SteeringSetup.Column","Steering column (3-D views)"},{"SteeringColumn.Enabled","Show the steering column"},{"SteeringColumn.Wheel","Steering wheel centre"},
            {"SteeringColumn.Joint1Type","Joint 1 type"},{"SteeringColumn.Joint1","Joint 1"},{"SteeringColumn.Joint2Type","Joint 2 type"},{"SteeringColumn.Joint2","Joint 2"},
            {"SteeringColumn.PinionOffset","Pinion ahead of the rack"},{"SteeringColumn.PinionY","Pinion along the rack"},{"SteeringColumn.WheelDiameter","Steering wheel diameter"},
            {"SteeringColumn.BevelBoxSize","Bevel box size"},{"SteeringColumn.BevelRatio","Bevel box ratio"},
            {"SteeringSetup.KingpinInertia","Kingpin inertia"},{"SteeringSetup.PinionInertia","Pinion inertia"},{"SteeringSetup.RackFriction","Rack friction"},{"SteeringSetup.LockOvertravelPct","Lock over-travel"},
        };
        /// <summary>Groups in the property grid ("Type.Field" -> category); a type with any grouped field is shown by category.</summary>
        public static readonly Dictionary<string, string> Categories = BuildCategories();
        static Dictionary<string, string> BuildCategories()
        {
            var d = new Dictionary<string, string>();
            void G(string type, string cat, params string[] fields) { foreach (var f in fields) d[type + "." + f] = cat; }
            G("PowertrainSetup", "Driveline & differential", "Layout", "Type", "Motors", "PowerBiasRear", "Ratio", "Efficiency", "LsdPreload", "LsdLockDrive", "LsdLockCoast");
            G("PowertrainSetup", "Motor", "TorqueRpm", "TorqueNm", "RpmLimit", "TorqueFromS6", "S6Rpm", "S6Nm", "MotorTorqueLimit", "RotorInertia", "Kv", "Kt", "WindingR", "Phases",
              "WindingTempC", "WindingAlpha", "PolePairs", "PhaseInductance", "RotLossRpm", "RotLossW", "MotorDragInSolve", "SpinLossRpm", "SpinLossW");
            G("PowertrainSetup", "Power limits & motor envelope", "PowerLimitKw", "MaxPhaseCurrent", "MaxMotorPower", "MaxDcCurrent", "ModulationLimit", "FwHoldWhenCoasting", "EnvelopeInSolve", "EnvelopeSoc", "InverterLoss");
            G("PowertrainSetup", "Regenerative braking", "RegenLimitKw", "RegenTorque", "RegenMinRpm");
            G("PowertrainSetup", "Accumulator", "CellR", "CellAh", "Ns", "Np", "SocX", "SocV");
            G("BrakeSetup", "Bias & pressure", "Bias", "BiasFront", "MaxLinePressureBar");
            G("BrakeSetup", "Hydraulics (pedal to line pressure)", "Hydraulics", "MaxPedalForce", "PedalRatio", "BalanceBarFront", "MasterCylinderFrontMm", "MasterCylinderRearMm", "ProportioningKneeBar", "ProportioningSlope");
            G("BrakeSetup", "Disc temperature & fade", "Thermal", "DiscMassFront", "DiscMassRear", "DiscSpecificHeat", "CoolingFront", "CoolingRear", "CoolingPerSpeed", "AmbientC", "InitialDiscC", "PadMuFactor");
            G("PowertrainSetup", "Differential type", "Diff", "ViscousCoupling", "SpoolCoupling");
            G("PowertrainSetup", "Torque vectoring (yaw-rate control)", "TorqueVectoring", "TvKp", "TvKi", "TvMaxDelta", "TvUndersteerDegPerG", "TvMuLimit", "TvFrontShare");
            G("SteeringSetup", "Power assist & steering wheel", "AssistGain", "AssistSource", "SteeringWheelInertia");
            G("BrakeSetup", "Front calliper & disc", "DiscFront", "PadHeightFront", "PadMuFront", "PistonAreaFront", "Faces");
            G("BrakeSetup", "Rear calliper & disc", "DiscRear", "PadHeightRear", "PadMuRear", "PistonAreaRear");
            G("SteeringSetup", "Rack & ratio", "RackMmPerRev", "LockToLockDeg", "MaxRackTravel", "LockOvertravelPct");
            G("SteeringSetup", "Rack & column dynamics", "RackDof", "ColumnStiffness", "ColumnDamping", "RackFriction", "PinionInertia", "KingpinInertia");
            G("SteeringSetup", "Tyre stiffness for the DaveLap import", "RackGain", "CSf", "CSr");
            G("SteeringSetup", "Steering column and bevel box (3-D views)", "Column");
            G("MultibodyManoeuvres", "Steering tests", "SpeedKmh", "RackMm", "StepDuration", "SineFreqHz", "SweepF0Hz", "SweepF1Hz", "SweepDuration");
            G("MultibodyManoeuvres", "Skidpad", "SkidpadRadius", "SkidpadStartKmh", "SkidpadEndKmh", "SkidpadLaps");
            G("MultibodyManoeuvres", "Straight line", "StraightStartKmh", "AccelDistance");
            G("MultibodyManoeuvres", "Comparison", "Compare15Dof");
            G("KandCSettings", "Sweeps", "Points", "HeaveMm", "RollDeg", "RackMm", "ForceN", "MomentNm");
            G("KandCSettings", "Tests to run", "Heave", "Roll", "Steer", "Lateral", "Longitudinal", "Aligning", "Traction");
            G("KerbRoadSettings", "Kerb", "Profile", "KerbHeightMm", "KerbLength", "KerbWidth", "KerbRamp", "KerbPitch");
            G("KerbRoadSettings", "Kerb strike", "KerbSpeedKmh", "KerbSide", "KerbOffset", "KerbRunDistance");
            G("KerbRoadSettings", "Rough road", "RoadClass", "RoadSeed", "RoadSpeedKmh", "RoadDistance");
            G("KerbRoadSettings", "Lap with apex kerbs", "ApexRadius", "ApexOffset");
            G("ComplianceSetup", "Suspension joints", "PickupRadial", "PickupAxial", "BallJoint", "ToeLink", "RodAxial", "RockerPivot");
            G("ComplianceSetup", "Steering", "RackMount");
            G("ComplianceSetup", "Numerics", "BushingDamping");
            G("MultibodySettings", "Integration", "Dt", "SampleHz");
            G("MultibodySettings", "Tyre contact", "Collision", "KappaRelaxation");
            return d;
        }
        public static bool HasCategories(Type t) => t != null && Categories.Keys.Any(k => k.StartsWith(t.Name + "."));

        public static string Nice(string n)
        {
            var s = Regex.Replace(n, "(?<=[a-z0-9])([A-Z])", " $1"); s = Regex.Replace(s, "(?<=[A-Z])([A-Z][a-z])", " $1");
            var parts = s.Split(' ').Select((w, i) => Words.TryGetValue(w.ToLowerInvariant(), out var r) && (i > 0 || r.ToUpperInvariant() == r) ? r : i == 0 ? (w.Length > 0 ? char.ToUpper(w[0]) + w.Substring(1).ToLowerInvariant() : w) : w.ToLowerInvariant());
            return string.Join(" ", parts).Replace("Cl a", "ClA").Replace("Cd a", "CdA").Replace("cl a", "ClA").Replace("cd a", "CdA");
        }
        /// <summary>Computed outputs shown but not editable.</summary>
        public static readonly HashSet<string> ReadOnly = new HashSet<string> { "FrontSprungAxleKg", "RearSprungAxleKg", "TyreRateNmm", "FrontHeaveWheelRateNmm", "RearHeaveWheelRateNmm", "RollStiffnessNmDeg", "FrontRollStiffnessNmDeg", "RearRollStiffnessNmDeg",
            "FrontHeaveMrTarget", "RearHeaveMrTarget", "FrontRollMrTarget", "RearRollMrTarget", "BrakingPitchDegPerG", "AccelPitchDegPerG", "Notes" };
    }

    sealed class FieldTypeDescriptor : CustomTypeDescriptor
    {
        readonly Type t;
        public FieldTypeDescriptor(ICustomTypeDescriptor parent, Type t) : base(parent) { this.t = t; }
        public override PropertyDescriptorCollection GetProperties() => GetProperties(null);
        public override PropertyDescriptorCollection GetProperties(Attribute[] attributes)
        {
            var list = new List<PropertyDescriptor>();
            foreach (PropertyDescriptor pd in base.GetProperties(attributes)) if (pd.IsBrowsable) list.Add(pd);
            foreach (var f in t.GetFields(BindingFlags.Public | BindingFlags.Instance))
            {
                if (f.IsInitOnly) continue;
                var ft = f.FieldType;
                bool simple = ft.IsPrimitive || ft == typeof(string) || ft.IsEnum || ft == typeof(double[]) || ft == typeof(Core.Vec3) || ft == typeof(Model.ParamSource);
                bool nested = !simple && ft.IsClass && ft.Namespace != null && ft.Namespace.StartsWith("EastLap");
                if (!simple && !nested) continue;
                list.Add(new FieldDescriptor(f, nested));
            }
            return new PropertyDescriptorCollection(list.ToArray());
        }
    }

    sealed class FieldDescriptor : PropertyDescriptor
    {
        readonly FieldInfo f; readonly bool nested; readonly string nice, remark; readonly Core.UnitDef baseUnit; readonly string rawUnit;
        public FieldDescriptor(FieldInfo f, bool nested) : base(f.Name, Attrs(f, nested))
        {
            this.f = f; this.nested = nested;
            rawUnit = FieldProvider.Units.TryGetValue(f.Name, out var u) ? u : "";
            var n = FieldProvider.Names.TryGetValue(f.DeclaringType.Name + "." + f.Name, out var named) ? named : FieldProvider.Nice(f.Name);
            if (rawUnit != "") foreach (var w in new[] { " mm", " deg", " m/s", " kg", " Hz", " N/mm", " MPa", " kW", " g", " ms" }) if (n.EndsWith(w)) { n = n.Substring(0, n.Length - w.Length); break; }
            nice = n; var parsed = Core.Units.Parse(rawUnit); baseUnit = f.FieldType == typeof(double) ? parsed.unit : null; remark = parsed.remark;
        }
        /// <summary>Model unit of a numeric field (null = not convertible).</summary>
        public Core.UnitDef BaseUnit => baseUnit;
        public string FieldName => f.Name;
        string DisplayUnit => baseUnit == null ? null : Core.Units.DisplayFor(f.Name, baseUnit.Name);
        public override string DisplayName => rawUnit == "" ? nice : baseUnit == null ? $"{nice} [{rawUnit}]" : $"{nice} [{DisplayUnit}{remark}]";
        static Attribute[] Attrs(FieldInfo f, bool nested)
        {
            var a = new List<Attribute>();
            if (FieldProvider.Help.TryGetValue(f.Name, out var h)) a.Add(new DescriptionAttribute(h));
            else if (f.FieldType == typeof(Model.ParamSource) && SourceEditor.InfoFor(f.Name) is Model.SourcedInputs.Info si) a.Add(new DescriptionAttribute(si.Help + " Click ... to edit."));
            if (f.FieldType == typeof(Model.ParamSource)) { a.Add(new EditorAttribute(typeof(SourceEditor), typeof(System.Drawing.Design.UITypeEditor))); a.Add(new TypeConverterAttribute(typeof(SourceConverter))); nested = false; }
            if (nested) { a.Add(new TypeConverterAttribute(f.FieldType == typeof(Model.SteeringColumn) ? typeof(ColumnConverter) : typeof(NestedConverter))); FieldProvider.Register(f.FieldType); }
            if (f.FieldType == typeof(Core.Vec3)) a.Add(new TypeConverterAttribute(typeof(Vec3Converter)));
            if (f.FieldType == typeof(double)) a.Add(new TypeConverterAttribute(typeof(NiceDoubleConverter)));
            if (f.FieldType == typeof(double[])) a.Add(new TypeConverterAttribute(typeof(NiceArrayConverter)));
            if (FieldProvider.ReadOnly.Contains(f.Name)) a.Add(new CategoryAttribute("Computed (read only)"));
            else if (FieldProvider.Categories.TryGetValue(f.DeclaringType.Name + "." + f.Name, out var cat)) a.Add(new CategoryAttribute(cat));
            return a.ToArray();
        }
        public override Type ComponentType => f.DeclaringType;
        public override bool IsReadOnly => FieldProvider.ReadOnly.Contains(f.Name);
        public override Type PropertyType => f.FieldType;
        public override bool CanResetValue(object component) => false;
        public override object GetValue(object component)
        {
            if (component == null) return null; var v = f.GetValue(component);
            if (baseUnit != null && v is double d) { var du = DisplayUnit; if (du != baseUnit.Name) return Core.Units.Convert(d, baseUnit.Name, du); }
            return v;
        }
        public override void ResetValue(object component) { }
        public override void SetValue(object component, object value)
        {
            if (baseUnit != null && value is double d) { var du = DisplayUnit; if (du != baseUnit.Name) value = Core.Units.Convert(d, du, baseUnit.Name); }
            f.SetValue(component, value); OnValueChanged(component, EventArgs.Empty);
        }
        public override bool ShouldSerializeValue(object component) => true;
    }

    sealed class NiceDoubleConverter : DoubleConverter
    {
        public override object ConvertTo(ITypeDescriptorContext c, System.Globalization.CultureInfo ci, object v, Type d)
        {
            if (d == typeof(string) && v is double x) return double.IsNaN(x) ? "-" : x.ToString("G6", System.Globalization.CultureInfo.InvariantCulture);
            return base.ConvertTo(c, ci, v, d);
        }
        public override object ConvertFrom(ITypeDescriptorContext c, System.Globalization.CultureInfo ci, object v)
        {
            if (v is string s) { var t = s.Trim(); if (t == "-" || t == "") return double.NaN; return Core.Fmt.Parse(t.Replace(',', '.')); }
            return base.ConvertFrom(c, ci, v);
        }
    }

    /// <summary>Shows a double the way NiceDoubleConverter does (6 significant digits) but keeps the standard parsing, so a blank
    /// entry is rejected instead of becoming NaN (for required values such as the chassis mass).</summary>
    sealed class ShortDoubleConverter : DoubleConverter
    {
        public override object ConvertTo(ITypeDescriptorContext c, System.Globalization.CultureInfo ci, object v, Type d)
            => d == typeof(string) && v is double x ? x.ToString("G6", System.Globalization.CultureInfo.InvariantCulture) : base.ConvertTo(c, ci, v, d);
    }

    /// <summary>A number list reads as its length and range ("12 values, 0 to 4.2") instead of "Double[] Array"; it still expands.</summary>
    sealed class NiceArrayConverter : ArrayConverter
    {
        public override object ConvertTo(ITypeDescriptorContext c, System.Globalization.CultureInfo ci, object v, Type d)
        {
            if (d == typeof(string) && v is double[] a)
            {
                if (a.Length == 0) return "none";
                string F(double x) => x.ToString("G4", System.Globalization.CultureInfo.InvariantCulture);
                return a.Length == 1 ? "1 value, " + F(a[0]) : $"{a.Length} values, {F(a.Min())} to {F(a.Max())}";
            }
            return base.ConvertTo(c, ci, v, d);
        }
    }

    sealed class Vec3Converter : TypeConverter
    {
        public override bool CanConvertFrom(ITypeDescriptorContext c, Type s) => s == typeof(string) || base.CanConvertFrom(c, s);
        public override bool CanConvertTo(ITypeDescriptorContext c, Type d) => d == typeof(string) || base.CanConvertTo(c, d);
        public override object ConvertFrom(ITypeDescriptorContext c, System.Globalization.CultureInfo ci, object v)
        {
            if (v is string s) { var p = s.Split(new[] { ',', ';', ' ' }, StringSplitOptions.RemoveEmptyEntries).Select(q => Core.Fmt.Parse(q)).ToArray(); if (p.Length == 3) return new Core.Vec3(p[0], p[1], p[2]); }
            return base.ConvertFrom(c, ci, v);
        }
        public override object ConvertTo(ITypeDescriptorContext c, System.Globalization.CultureInfo ci, object v, Type d)
        {
            if (d == typeof(string) && v is Core.Vec3 x) return $"{Core.Fmt.F(x.X, 2)}, {Core.Fmt.F(x.Y, 2)}, {Core.Fmt.F(x.Z, 2)}";
            return base.ConvertTo(c, ci, v, d);
        }
    }

    /// <summary>A nested group (dampers, curves ...): expands to its fields and shows a one-line summary instead of the
    /// .NET type name.</summary>
    sealed class NestedConverter : ExpandableObjectConverter
    {
        public override object ConvertTo(ITypeDescriptorContext c, System.Globalization.CultureInfo ci, object v, Type d)
        {
            if (d != typeof(string)) return base.ConvertTo(c, ci, v, d);
            if (v == null) return "";
            if (v is Model.DamperCurve dc)
                return dc.TableV != null && dc.TableV.Length >= 2 ? $"Measured table, {dc.TableV.Length} points"
                    : $"Bump {dc.LowSpeedBump:G4} / {dc.HighSpeedBump:G4}, rebound {dc.LowSpeedRebound:G4} / {dc.HighSpeedRebound:G4} N/(m/s)";
            var ts = v.ToString(); return ts == v.GetType().FullName ? "(expand)" : ts;
        }
    }

    /// <summary>Shows the steering column as a one-line summary (and expands to its points).</summary>
    sealed class ColumnConverter : ExpandableObjectConverter
    {
        public override object ConvertTo(ITypeDescriptorContext c, System.Globalization.CultureInfo ci, object v, Type d)
        {
            if (d == typeof(string) && v is Model.SteeringColumn col)
            {
                if (!col.Enabled) return "Off (expand to enter, or import from a SusProg3D .spm)";
                var joints = new[] { col.Joint1Type, col.Joint2Type }.Where(j => j != Model.ColumnJoint.None).Select(j => j == Model.ColumnJoint.BevelBox ? "bevel box" : "universal joint");
                return "Steering wheel" + string.Concat(joints.Select(j => ", " + j)) + ", pinion";
            }
            return base.ConvertTo(c, ci, v, d);
        }
    }

    /// <summary>Shows a ParamSource field as its summary ("Value", "Map, 6 points", "= 100 + 2*x").</summary>
    sealed class SourceConverter : TypeConverter
    {
        public override bool CanConvertTo(ITypeDescriptorContext c, Type d) => d == typeof(string) || base.CanConvertTo(c, d);
        public override object ConvertTo(ITypeDescriptorContext c, System.Globalization.CultureInfo ci, object v, Type d) => d == typeof(string) && v is Model.ParamSource p ? (p.Mode == Model.SourceMode.Value ? "Fixed value" : p.Summary()) : base.ConvertTo(c, ci, v, d);
    }

    public static class Props
    {
        /// <summary>Right-click a numeric field: choose the unit it is shown and typed in (per field), or the default for the quantity.</summary>
        public static void UnitMenu(PropertyGrid g)
        {
            var menu = new ContextMenuStrip(); g.ContextMenuStrip = menu;
            menu.Opening += (s, e) =>
            {
                menu.Items.Clear();
                var pd = g.SelectedGridItem?.PropertyDescriptor as FieldDescriptor;
                if (pd?.BaseUnit == null) { menu.Items.Add(new ToolStripMenuItem("Units: this field has no convertible unit") { Enabled = false }); menu.Items.Add("Unit settings...", null, (a, b) => UnitDialog(g.FindForm(), () => g.Refresh())); return; }
                var q = pd.BaseUnit.Quantity; var cur = Core.Units.DisplayFor(pd.FieldName, pd.BaseUnit.Name);
                menu.Items.Add(new ToolStripMenuItem($"Show {FieldProvider.Nice(pd.FieldName)} in") { Enabled = false });
                foreach (var u in Core.Units.Of(q))
                {
                    var name = u.Name;
                    menu.Items.Add(new ToolStripMenuItem("   " + name, null, (a, b) => { Core.Units.FieldPref[pd.FieldName] = name; SaveUnits(); g.Refresh(); }) { Checked = name == cur });
                }
                menu.Items.Add(new ToolStripSeparator());
                menu.Items.Add($"Use this for every {q.ToLowerInvariant()} field", null, (a, b) => { Core.Units.QuantityPref[q] = cur; Core.Units.FieldPref.Remove(pd.FieldName); SaveUnits(); g.Refresh(); });
                menu.Items.Add("Unit settings...", null, (a, b) => UnitDialog(g.FindForm(), () => g.Refresh()));
            };
            Core.Units.Changed += () => { try { if (!g.IsDisposed) g.Refresh(); } catch { } };
        }
        public static void SaveUnits() { Theme.WriteSetting("units", Core.Units.Save()); Core.Units.RaiseChanged(); }
        public static void LoadUnits() { Core.Units.Load(Theme.ReadSetting("units", "")); }
        /// <summary>Default display unit per quantity, presets, and clearing per-field choices.</summary>
        public static void UnitDialog(IWin32Window owner, Action changed = null)
        {
            var f = new Form { Text = "Units", Width = Theme.Px(460), Height = Theme.Px(560), StartPosition = FormStartPosition.CenterParent, FormBorderStyle = FormBorderStyle.SizableToolWindow };
            var grid = Theme.Grid(); grid.Dock = DockStyle.Fill; grid.AllowUserToAddRows = false;
            grid.Columns.Add(Theme.Col("q", "Quantity", 150, true));
            var col = new DataGridViewComboBoxColumn { Name = "u", HeaderText = "Shown in", Width = Theme.Px(150), FlatStyle = FlatStyle.Flat }; grid.Columns.Add(col);
            var qs = new[] { "Length", "Mass", "Force", "Stiffness", "Damping", "Speed", "Pressure", "Power", "Angle", "Torque", "Inertia", "Area", "Density", "Energy", "Temperature", "Rotation", "Acceleration" };
            foreach (var q in qs)
            {
                int r = grid.Rows.Add(q); var cell = (DataGridViewComboBoxCell)grid.Rows[r].Cells[1]; cell.Items.Add("(model unit)");
                foreach (var u in Core.Units.Of(q)) cell.Items.Add(u.Name);
                cell.Value = Core.Units.QuantityPref.TryGetValue(q, out var cur) ? cur : "(model unit)";
            }
            var presets = Theme.Row(Theme.Lbl("Presets"), Theme.Btn("Model units", (s, e) => Apply("Model")), Theme.Btn("Motorsport", (s, e) => Apply("Motorsport")), Theme.Btn("SI", (s, e) => Apply("SI")), Theme.Btn("Imperial", (s, e) => Apply("Imperial")));
            void Apply(string preset) { Core.Units.Preset(preset); foreach (DataGridViewRow r in grid.Rows) r.Cells[1].Value = Core.Units.QuantityPref.TryGetValue((string)r.Cells[0].Value, out var u) ? u : "(model unit)"; }
            var note = UiBits.Hint($"Fields with their own unit (right-click a field to choose): {Core.Units.FieldPref.Count}. The model always stores its own units; only the display and typing change.");
            var ok = Theme.Btn("OK", (s, e) => { f.DialogResult = DialogResult.OK; }, true); var clear = Theme.Btn("Clear per-field units", (s, e) => { Core.Units.FieldPref.Clear(); note.Text = "Per-field units cleared."; });
            var bot = Theme.Row(ok, clear); bot.Dock = DockStyle.Bottom; presets.Dock = DockStyle.Top; note.Dock = DockStyle.Bottom;
            f.Controls.Add(grid); f.Controls.Add(presets); f.Controls.Add(note); f.Controls.Add(bot); f.AcceptButton = ok; UiBits.Dialog(f);
            if (f.ShowDialog(owner) == DialogResult.OK)
            {
                grid.EndEdit(); Core.Units.QuantityPref.Clear();
                foreach (DataGridViewRow r in grid.Rows) { var u = Convert.ToString(r.Cells[1].Value); if (!string.IsNullOrEmpty(u) && u != "(model unit)") Core.Units.QuantityPref[(string)r.Cells[0].Value] = u; }
                SaveUnits(); changed?.Invoke();
            }
        }

        public static PropertyGrid Grid(object o, Action changed = null)
        {
            if (o != null) FieldProvider.Register(o.GetType());
            var g = new PropertyGrid { Dock = DockStyle.Fill, ToolbarVisible = false, HelpVisible = true, PropertySort = PropertySort.NoSort, Font = Theme.UiFont, LineColor = Theme.GridLine };
            if (o != null && FieldProvider.HasCategories(o.GetType())) g.PropertySort = PropertySort.Categorized;
            Theme.StylePropertyGrid(g); g.SelectedObject = o; if (changed != null) g.PropertyValueChanged += (s, e) => changed();
            UnitMenu(g);
            g.SelectedObjectsChanged += (s, e) => { var x = g.SelectedObject; if (x != null && FieldProvider.Register(x.GetType())) { g.SelectedObject = null; g.SelectedObject = x; } };
            return g;
        }
    }
}
