// EastDynamics - parts library: the car is an assembly of parts (chassis, front / rear kinematics, suspension, tyres,
// aero, powertrain, brakes, track). Every part is saved on its own as immutable numbered versions; a vehicle version only
// references part versions. Saving a changed part adds a version (and a new vehicle version that uses it); Save As starts a
// new name at v1; locking a part's latest version freezes that name; notes edit a version without making a new one.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using EastLap.Core;
using EastLap.IO;

namespace EastLap.Model
{
    public enum PartKind { Chassis, KinematicsFront, KinematicsRear, Suspension, Tyres, Aero, Powertrain, Brakes, Track }

    public sealed class PartVersion
    {
        public PartKind Kind; public string Name = ""; public int Version = 1;
        /// <summary>The part's data (JSON of its slice of the car).</summary>
        public string Data = "";
        public string Notes = "", Saved = "", Tags = ""; public bool Locked;
        public string Label => $"{Name} v{Version}";
    }
    public sealed class PartRef
    {
        public string Name = ""; public int Version = 1;
        public PartRef() { }
        public PartRef(string n, int v) { Name = n; Version = v; }
        public bool Same(PartRef o) => o != null && o.Name == Name && o.Version == Version;
        public override string ToString() => $"{Name} v{Version}";
    }
    public sealed class VehicleVersion
    {
        public string Name = ""; public int Version = 1; public string Notes = "", Saved = ""; public bool Locked;
        public Dictionary<string, PartRef> Parts = new Dictionary<string, PartRef>();
        public string Label => $"{Name} v{Version}";
        public PartRef Ref(PartKind k) => Parts.TryGetValue(k.ToString(), out var r) ? r : null;
    }
    public sealed class PartLibrary
    {
        public List<PartVersion> Parts = new List<PartVersion>();
        public List<VehicleVersion> Vehicles = new List<VehicleVersion>();
        /// <summary>The saved part version each part of the live car is based on (absent = never saved).</summary>
        public Dictionary<string, PartRef> Current = new Dictionary<string, PartRef>();
        public PartRef CurrentVehicle;
    }

    // -------------------------------------------------------------- the data of each part
    public sealed class ChassisData
    {
        public double ChassisMass, RackMass, ChassisIxx, ChassisIyy, ChassisIzz; public Vec3 ChassisCoG;
        public List<LumpMass> Lumps = new List<LumpMass>();
        public Dictionary<string, MassPair> FrontMasses = new Dictionary<string, MassPair>(), RearMasses = new Dictionary<string, MassPair>();
    }
    public sealed class KinematicsData
    {
        public AxleLayout Layout = new AxleLayout(); public Dictionary<string, PointPair> Points = new Dictionary<string, PointPair>();
        /// <summary>Front only: steering rack (the toe link moves with it).</summary>
        public SteeringSetup Steering;
    }
    public sealed class SuspensionData { public AxleSprings Front = new AxleSprings(), Rear = new AxleSprings(); }
    public sealed class AeroData { public AeroSetup Aero = new AeroSetup(); public Vec3 CoP; }
    public sealed class TrackData { public string TrackName = "", TrackCsv = ""; public Dynamics.TrackDesign Design; public double TrackWidth; }

    /// <summary>A part file (.eastparts): part versions and vehicles to move between projects.</summary>
    public sealed class PartBundle { public string App = "EastDynamics"; public List<PartVersion> Parts = new List<PartVersion>(); public List<VehicleVersion> Vehicles = new List<VehicleVersion>(); }
    public sealed class PartIssue { public PartKind Kind; public bool Error; public string Message; }

    public static class Parts
    {
        public static readonly PartKind[] All = (PartKind[])Enum.GetValues(typeof(PartKind));
        public static string Label(PartKind k)
        {
            switch (k)
            {
                case PartKind.KinematicsFront: return "Front kinematics";
                case PartKind.KinematicsRear: return "Rear kinematics";
                case PartKind.Aero: return "Aerodynamics";
                case PartKind.Brakes: return "Brakes";
                default: return k.ToString();
            }
        }
        public static string Describe(PartKind k)
        {
            switch (k)
            {
                case PartKind.Chassis: return "Chassis mass, CoG and inertia, lumped masses (driver, accumulator ...), corner masses.";
                case PartKind.KinematicsFront: return "Front suspension layout and pickup points, and the steering rack.";
                case PartKind.KinematicsRear: return "Rear suspension layout and pickup points.";
                case PartKind.Suspension: return "Springs (value, map or expression), dampers, anti-roll bars and bump stops, front and rear.";
                case PartKind.Tyres: return "Tyre models (lateral / longitudinal TIR), combined slip, scaling and coefficient edits.";
                case PartKind.Aero: return "Aero coefficients or CFD packages and the ride-height map, value / map / expression overrides, CoP.";
                case PartKind.Powertrain: return "Motors, torque curve, gearing, losses, accumulator and the EV chain.";
                case PartKind.Brakes: return "Brake bias (value, map of speed or expression), line pressure, callipers and discs.";
                case PartKind.Track: return "The track (centre line, width, cone boundaries) and its course design.";
            }
            return "";
        }
        /// <summary>Page key that edits the part.</summary>
        public static string PageKey(PartKind k)
        {
            switch (k)
            {
                case PartKind.Chassis: return "masses";
                case PartKind.KinematicsFront: case PartKind.KinematicsRear: return "hardpoints";
                case PartKind.Suspension: return "springs";
                case PartKind.Tyres: return "tyres";
                case PartKind.Aero: return "aero";
                case PartKind.Powertrain: return "powertrain";
                case PartKind.Brakes: return "brakes";
                case PartKind.Track: return "track";
            }
            return "overview";
        }

        // ---------------------------------------------------------- slice of the car <-> part data
        public static object Extract(Project p, PartKind k)
        {
            var v = p.Vehicle;
            switch (k)
            {
                case PartKind.Chassis:
                    return new ChassisData { ChassisMass = v.ChassisMass, RackMass = v.RackMass, ChassisIxx = v.ChassisIxx, ChassisIyy = v.ChassisIyy, ChassisIzz = v.ChassisIzz, ChassisCoG = v.ChassisCoG,
                        Lumps = v.Lumps ?? new List<LumpMass>(), FrontMasses = v.Front.Masses, RearMasses = v.Rear.Masses };
                case PartKind.KinematicsFront: return new KinematicsData { Layout = v.Front.Layout, Points = v.Front.Points, Steering = v.Steering };
                case PartKind.KinematicsRear: return new KinematicsData { Layout = v.Rear.Layout, Points = v.Rear.Points };
                case PartKind.Suspension: return new SuspensionData { Front = v.FrontSprings, Rear = v.RearSprings };
                case PartKind.Tyres: return v.Tyres;
                case PartKind.Aero: return new AeroData { Aero = v.Aero, CoP = v.CoP };
                case PartKind.Powertrain: return v.Powertrain;
                case PartKind.Brakes: return v.Brakes;
                case PartKind.Track: return new TrackData { TrackName = p.Sim.TrackName, TrackCsv = p.Sim.TrackCsv, Design = p.TrackDesign, TrackWidth = p.Sim.TrackWidth };
            }
            return null;
        }
        public static string Data(Project p, PartKind k) => Json.Write(Json.ToTree(Extract(p, k)), false);

        public static void Apply(Project p, PartKind k, string data)
        {
            var v = p.Vehicle; var tree = Json.Parse(data);
            switch (k)
            {
                case PartKind.Chassis:
                    {
                        var c = Json.FromTree<ChassisData>(tree);
                        v.ChassisMass = c.ChassisMass; v.RackMass = c.RackMass; v.ChassisIxx = c.ChassisIxx; v.ChassisIyy = c.ChassisIyy; v.ChassisIzz = c.ChassisIzz; v.ChassisCoG = c.ChassisCoG;
                        v.Lumps = c.Lumps ?? new List<LumpMass>(); v.Front.Masses = c.FrontMasses ?? new Dictionary<string, MassPair>(); v.Rear.Masses = c.RearMasses ?? new Dictionary<string, MassPair>();
                        break;
                    }
                case PartKind.KinematicsFront: { var c = Json.FromTree<KinematicsData>(tree); v.Front.Layout = c.Layout; v.Front.Points = c.Points; if (c.Steering != null) v.Steering = c.Steering; break; }
                case PartKind.KinematicsRear: { var c = Json.FromTree<KinematicsData>(tree); v.Rear.Layout = c.Layout; v.Rear.Points = c.Points; break; }
                case PartKind.Suspension: { var c = Json.FromTree<SuspensionData>(tree); v.FrontSprings = c.Front; v.RearSprings = c.Rear; break; }
                case PartKind.Tyres: v.Tyres = Json.FromTree<TyreSetup>(tree); break;
                case PartKind.Aero: { var c = Json.FromTree<AeroData>(tree); v.Aero = c.Aero; v.CoP = c.CoP; break; }
                case PartKind.Powertrain: v.Powertrain = Json.FromTree<PowertrainSetup>(tree); break;
                case PartKind.Brakes: v.Brakes = Json.FromTree<BrakeSetup>(tree); break;
                case PartKind.Track:
                    {
                        var c = Json.FromTree<TrackData>(tree); p.Sim.TrackName = c.TrackName; p.Sim.TrackCsv = c.TrackCsv; p.TrackDesign = c.Design;
                        if (c.TrackWidth > 0) p.Sim.TrackWidth = c.TrackWidth;
                        break;
                    }
            }
        }

        // ---------------------------------------------------------- library operations
        static string Now() => DateTime.Now.ToString("yyyy-MM-dd HH:mm", CultureInfo.InvariantCulture);
        public static PartLibrary Lib(Project p) => p.Library ?? (p.Library = new PartLibrary());
        public static PartRef Ref(Project p, PartKind k) => Lib(p).Current.TryGetValue(k.ToString(), out var r) ? r : null;
        public static PartVersion Find(Project p, PartKind k, string name, int ver) => Lib(p).Parts.FirstOrDefault(q => q.Kind == k && q.Name == name && q.Version == ver);
        public static PartVersion Current(Project p, PartKind k) { var r = Ref(p, k); return r == null ? null : Find(p, k, r.Name, r.Version); }
        public static IEnumerable<string> Names(Project p, PartKind k) => Lib(p).Parts.Where(q => q.Kind == k).Select(q => q.Name).Distinct();
        public static List<PartVersion> History(Project p, PartKind k, string name) => Lib(p).Parts.Where(q => q.Kind == k && q.Name == name).OrderByDescending(q => q.Version).ToList();
        public static int Latest(Project p, PartKind k, string name) => Lib(p).Parts.Where(q => q.Kind == k && q.Name == name).Select(q => q.Version).DefaultIfEmpty(0).Max();
        /// <summary>The live part differs from the version it is based on (or was never saved).</summary>
        public static bool Dirty(Project p, PartKind k) { var c = Current(p, k); return c == null || c.Data != Data(p, k); }
        /// <summary>Save is blocked: the name's latest version is locked (locking the current version freezes the name).</summary>
        public static bool LineageLocked(Project p, PartKind k, string name) { var h = History(p, k, name); return h.Count > 0 && h[0].Locked; }
        public static bool VehicleDirty(Project p)
        {
            var lib = Lib(p); var vv = CurrentVehicleVersion(p);
            if (vv == null) return true;
            return All.Any(k => Dirty(p, k) || !(vv.Ref(k)?.Same(Ref(p, k)) ?? Ref(p, k) == null));
        }
        public static VehicleVersion CurrentVehicleVersion(Project p) { var r = Lib(p).CurrentVehicle; return r == null ? null : Lib(p).Vehicles.FirstOrDefault(q => q.Name == r.Name && q.Version == r.Version); }
        public static List<VehicleVersion> VehicleHistory(Project p, string name) => Lib(p).Vehicles.Where(q => q.Name == name).OrderByDescending(q => q.Version).ToList();

        /// <summary>Saves the live part as a new version of its name (refused when locked or unchanged); then a vehicle version that uses it.</summary>
        public static bool Save(Project p, PartKind k, out string msg, bool cascade = true)
        {
            var r = Ref(p, k);
            if (r == null) return SaveAs(p, k, DefaultName(p, k), out msg, cascade);
            if (!Dirty(p, k)) { msg = $"{Label(k)} '{r.Name}' has no changes to save (v{r.Version})."; return false; }
            if (LineageLocked(p, k, r.Name)) { msg = $"{Label(k)} '{r.Name}' is locked: unlock its latest version or use Save As."; return false; }
            int ver = Latest(p, k, r.Name) + 1;
            Lib(p).Parts.Add(new PartVersion { Kind = k, Name = r.Name, Version = ver, Data = Data(p, k), Saved = Now() });
            Lib(p).Current[k.ToString()] = new PartRef(r.Name, ver);
            msg = $"Saved {Label(k)} '{r.Name}' v{ver}.";
            if (cascade) { CascadeVehicle(p, $"{Label(k)} {r.Name} v{ver}"); msg += VehicleNote(p); }
            return true;
        }
        public static bool SaveAs(Project p, PartKind k, string name, out string msg, bool cascade = true)
        {
            name = (name ?? "").Trim();
            if (name.Length == 0) { msg = "Give the part a name."; return false; }
            if (Names(p, k).Contains(name)) { msg = $"A {Label(k).ToLowerInvariant()} called '{name}' already exists: choose another name (or Save to add a version)."; return false; }
            Lib(p).Parts.Add(new PartVersion { Kind = k, Name = name, Version = 1, Data = Data(p, k), Saved = Now() });
            Lib(p).Current[k.ToString()] = new PartRef(name, 1);
            msg = $"Saved {Label(k)} '{name}' v1.";
            if (cascade) { CascadeVehicle(p, $"{Label(k)} {name} v1"); msg += VehicleNote(p); }
            return true;
        }
        static string VehicleNote(Project p) { var r = Lib(p).CurrentVehicle; return r == null ? "" : $" Vehicle '{r.Name}' is now v{r.Version}."; }
        public static string DefaultName(Project p, PartKind k)
        {
            string b = k == PartKind.Track ? (p.Sim.TrackName ?? "Track") : (p.Vehicle.Name ?? "Car");
            if (!Names(p, k).Contains(b)) return b;
            for (int i = 2; ; i++) if (!Names(p, k).Contains($"{b} ({i})")) return $"{b} ({i})";
        }
        /// <summary>Loads a saved part version into the live car (replacing that part).</summary>
        public static void Select(Project p, PartKind k, string name, int ver)
        {
            var pv = Find(p, k, name, ver) ?? throw new InvalidOperationException($"{Label(k)} '{name}' v{ver} is not in the library.");
            Apply(p, k, pv.Data); Lib(p).Current[k.ToString()] = new PartRef(name, ver);
        }
        public static void SetNotes(Project p, PartKind k, string notes) { var c = Current(p, k); if (c != null) c.Notes = notes ?? ""; }
        public static bool ToggleLock(Project p, PartKind k) { var c = Current(p, k); if (c == null) return false; c.Locked = !c.Locked; return c.Locked; }
        public static bool Delete(Project p, PartVersion pv, out string msg)
        {
            var lib = Lib(p);
            if (lib.Current.TryGetValue(pv.Kind.ToString(), out var r) && r.Name == pv.Name && r.Version == pv.Version) { msg = "It is fitted to the live car: select another version first."; return false; }
            var users = lib.Vehicles.Where(v => v.Ref(pv.Kind)?.Name == pv.Name && v.Ref(pv.Kind)?.Version == pv.Version).ToList();
            if (users.Count > 0) { msg = $"It is used by {string.Join(", ", users.Take(4).Select(u => u.Label))}{(users.Count > 4 ? " ..." : "")}: a part a vehicle uses cannot be deleted."; return false; }
            if (pv.Locked) { msg = "It is locked."; return false; }
            lib.Parts.Remove(pv); msg = $"Deleted {Label(pv.Kind)} {pv.Label}."; return true;
        }
        public static bool Rename(Project p, PartKind k, string from, string to, out string msg)
        {
            to = (to ?? "").Trim(); if (to.Length == 0 || Names(p, k).Contains(to)) { msg = "That name is empty or already used."; return false; }
            var lib = Lib(p); if (lib.Parts.Any(q => q.Kind == k && q.Name == from && q.Locked)) { msg = "A locked part cannot be renamed."; return false; }
            foreach (var q in lib.Parts.Where(q => q.Kind == k && q.Name == from)) q.Name = to;
            foreach (var v in lib.Vehicles) { var r = v.Ref(k); if (r != null && r.Name == from) r.Name = to; }
            if (lib.Current.TryGetValue(k.ToString(), out var c) && c.Name == from) c.Name = to;
            msg = $"Renamed '{from}' to '{to}' (every version)."; return true;
        }

        // ---------------------------------------------------------- vehicles
        static VehicleVersion NewVehicleVersion(Project p, string name, int ver, string notes)
        {
            var vv = new VehicleVersion { Name = name, Version = ver, Notes = notes ?? "", Saved = Now() };
            foreach (var k in All) { var r = Ref(p, k); if (r != null) vv.Parts[k.ToString()] = new PartRef(r.Name, r.Version); }
            return vv;
        }
        /// <summary>After a part save: a new version of the current vehicle that uses the saved part (other parts as last saved).</summary>
        static void CascadeVehicle(Project p, string what)
        {
            var lib = Lib(p); var cur = lib.CurrentVehicle; string name = cur?.Name ?? p.Vehicle.Name ?? "Car";
            if (lib.Vehicles.Any(v => v.Name == name && v.Locked && v.Version == VehicleHistory(p, name).First().Version)) return; // locked vehicle: the part is saved, the vehicle is not
            int ver = VehicleHistory(p, name).Select(v => v.Version).DefaultIfEmpty(0).Max() + 1;
            var vv = NewVehicleVersion(p, name, ver, what); lib.Vehicles.Add(vv); lib.CurrentVehicle = new PartRef(name, ver);
        }
        /// <summary>Saves every changed part (new versions; locked ones are reported) and a vehicle version using them.</summary>
        public static bool SaveVehicle(Project p, string notes, out string msg, string asName = null)
        {
            var lib = Lib(p); var skipped = new List<string>(); var saved = new List<string>();
            foreach (var k in All)
            {
                if (!Dirty(p, k)) continue;
                var r = Ref(p, k);
                if (r != null && LineageLocked(p, k, r.Name)) { skipped.Add($"{Label(k)} '{r.Name}' (locked)"); continue; }
                if (Save(p, k, out _, false)) saved.Add(Label(k));
            }
            string name = asName ?? lib.CurrentVehicle?.Name ?? p.Vehicle.Name ?? "Car";
            if (asName != null && lib.Vehicles.Any(v => v.Name == asName)) { msg = $"A vehicle called '{asName}' already exists."; return false; }
            var hist = VehicleHistory(p, name);
            if (asName == null && hist.Count > 0 && hist[0].Locked) { msg = $"Vehicle '{name}' is locked: unlock it or use Save As." + (saved.Count > 0 ? $" Parts saved: {string.Join(", ", saved)}." : ""); return false; }
            var cur = CurrentVehicleVersion(p);
            if (asName == null && cur != null && cur.Name == name && saved.Count == 0 && All.All(k => cur.Ref(k)?.Same(Ref(p, k)) ?? Ref(p, k) == null))
            { msg = $"Vehicle '{name}' v{cur.Version} has no changes to save." + (skipped.Count > 0 ? $" Not saved: {string.Join(", ", skipped)}." : ""); return false; }
            int ver = hist.Select(v => v.Version).DefaultIfEmpty(0).Max() + 1;
            var vv = NewVehicleVersion(p, name, ver, notes ?? (saved.Count > 0 ? "Saved " + string.Join(", ", saved) : "")); lib.Vehicles.Add(vv); lib.CurrentVehicle = new PartRef(name, ver);
            if (asName != null) p.Vehicle.Name = asName;
            msg = $"Saved vehicle '{name}' v{ver}" + (saved.Count > 0 ? $" with new versions of {string.Join(", ", saved)}" : "") + "." + (skipped.Count > 0 ? $" Not saved: {string.Join(", ", skipped)} - use Save As on those parts." : "");
            return true;
        }
        public static void SelectVehicle(Project p, string name, int ver)
        {
            var lib = Lib(p); var vv = lib.Vehicles.FirstOrDefault(v => v.Name == name && v.Version == ver) ?? throw new InvalidOperationException($"Vehicle '{name}' v{ver} is not in the library.");
            foreach (var k in All) { var r = vv.Ref(k); if (r != null && Find(p, k, r.Name, r.Version) != null) Select(p, k, r.Name, r.Version); }
            lib.CurrentVehicle = new PartRef(name, ver); p.Vehicle.Name = name;
        }

        /// <summary>First use: every part of the live car becomes v1 under the car's name, plus the saved whole-car setups as vehicles.</summary>
        static Type DataType(PartKind k)
        {
            switch (k)
            {
                case PartKind.Chassis: return typeof(ChassisData);
                case PartKind.KinematicsFront: case PartKind.KinematicsRear: return typeof(KinematicsData);
                case PartKind.Suspension: return typeof(SuspensionData);
                case PartKind.Tyres: return typeof(TyreSetup);
                case PartKind.Aero: return typeof(AeroData);
                case PartKind.Powertrain: return typeof(PowertrainSetup);
                case PartKind.Brakes: return typeof(BrakeSetup);
                case PartKind.Track: return typeof(TrackData);
            }
            return null;
        }
        /// <summary>Saved part data written by an older version lacks fields added since (e.g. the steering rack inputs): rewrite it with
        /// those fields at their defaults, which is what loading it gives, so unchanged parts do not show as modified.</summary>
        static void UpgradeData(PartLibrary lib)
        {
            foreach (var pv in lib.Parts)
            {
                var t = DataType(pv.Kind); if (t == null || string.IsNullOrEmpty(pv.Data)) continue;
                try { var d2 = Json.Write(Json.ToTree(Json.FromTree(t, Json.Parse(pv.Data), null)), false); if (d2 != pv.Data) pv.Data = d2; } catch { }
            }
        }

        public static void Ensure(Project p)
        {
            if (p.TrackDesign == null) p.TrackDesign = Dynamics.TrackBuilder.Bend2026(); // the track builder makes it on first look; make it part of v1
            var lib = Lib(p); if (lib.Parts.Count > 0) { UpgradeData(lib); return; }
            if (p.Vehicle.IsBlank()) return;   // no vehicle yet: the library starts when one is opened or imported
            string car = string.IsNullOrWhiteSpace(p.Vehicle.Name) ? "Car" : p.Vehicle.Name;
            var live = Json.Clone(p.Vehicle);
            foreach (var k in All) SaveAs(p, k, k == PartKind.Track ? (string.IsNullOrWhiteSpace(p.Sim.TrackName) ? "Track" : p.Sim.TrackName) : car, out _, false);
            lib.Vehicles.Add(NewVehicleVersion(p, car, 1, "Created from the project")); lib.CurrentVehicle = new PartRef(car, 1);
            // saved setups (whole-car variants) become vehicles that reuse identical part data
            foreach (var var in p.Variants ?? new List<Vehicle>())
            {
                if (var == null || string.IsNullOrWhiteSpace(var.Name) || lib.Vehicles.Any(v => v.Name == var.Name)) continue;
                var keepVehicle = p.Vehicle; p.Vehicle = var;
                try
                {
                    var vv = new VehicleVersion { Name = var.Name, Version = 1, Notes = "From saved setup", Saved = Now() };
                    foreach (var k in All)
                    {
                        if (k == PartKind.Track) { vv.Parts[k.ToString()] = Ref(p, k); continue; }
                        var data = Data(p, k); var same = lib.Parts.FirstOrDefault(q => q.Kind == k && q.Data == data);
                        if (same != null) { vv.Parts[k.ToString()] = new PartRef(same.Name, same.Version); continue; }
                        string nm = Names(p, k).Contains(var.Name) ? var.Name + " setup" : var.Name;
                        lib.Parts.Add(new PartVersion { Kind = k, Name = nm, Version = 1, Data = data, Saved = Now(), Notes = "From saved setup" });
                        vv.Parts[k.ToString()] = new PartRef(nm, 1);
                    }
                    lib.Vehicles.Add(vv);
                }
                finally { p.Vehicle = keepVehicle; }
            }
            p.Vehicle = live;
        }

        /// <summary>Part file contents: the chosen part versions plus every part version the chosen vehicles use.</summary>
        public static PartBundle Bundle(Project p, IEnumerable<PartVersion> parts, IEnumerable<VehicleVersion> vehicles)
        {
            var b = new PartBundle();
            foreach (var pv in parts) if (!b.Parts.Contains(pv)) b.Parts.Add(pv);
            foreach (var v in vehicles) { b.Vehicles.Add(v); foreach (var k in All) { var r = v.Ref(k); var pv = r == null ? null : Find(p, k, r.Name, r.Version); if (pv != null && !b.Parts.Contains(pv)) b.Parts.Add(pv); } }
            return b;
        }
        /// <summary>Adds a bundle to the library: identical data is reused, an existing name gets the next version, a new name starts where the file had it.</summary>
        public static List<string> Import(Project p, PartBundle b)
        {
            var lib = Lib(p); var notes = new List<string>(); var map = new Dictionary<string, PartRef>();
            foreach (var pv in b.Parts ?? new List<PartVersion>())
            {
                string key = $"{pv.Kind}|{pv.Name}|{pv.Version}";
                var same = lib.Parts.FirstOrDefault(q => q.Kind == pv.Kind && q.Data == pv.Data);
                if (same != null) { map[key] = new PartRef(same.Name, same.Version); notes.Add($"{Label(pv.Kind)} {pv.Label}: already in the library as {same.Label}."); continue; }
                int ver = Names(p, pv.Kind).Contains(pv.Name) ? Latest(p, pv.Kind, pv.Name) + 1 : Math.Max(1, pv.Version);
                var add = new PartVersion { Kind = pv.Kind, Name = pv.Name, Version = ver, Data = pv.Data, Notes = (pv.Notes ?? "") + (ver != pv.Version ? $" (imported as v{ver}, was v{pv.Version})" : " (imported)"), Saved = pv.Saved, Tags = pv.Tags };
                lib.Parts.Add(add); map[key] = new PartRef(add.Name, add.Version); notes.Add($"{Label(pv.Kind)}: added {add.Label}.");
            }
            foreach (var v in b.Vehicles ?? new List<VehicleVersion>())
            {
                int ver = lib.Vehicles.Any(x => x.Name == v.Name) ? lib.Vehicles.Where(x => x.Name == v.Name).Max(x => x.Version) + 1 : Math.Max(1, v.Version);
                var add = new VehicleVersion { Name = v.Name, Version = ver, Notes = (v.Notes ?? "") + " (imported)", Saved = v.Saved };
                foreach (var kv in v.Parts) { var key = $"{kv.Key}|{kv.Value.Name}|{kv.Value.Version}"; add.Parts[kv.Key] = map.TryGetValue(key, out var r) ? r : new PartRef(kv.Value.Name, kv.Value.Version); }
                lib.Vehicles.Add(add); notes.Add($"Vehicle: added {add.Label}.");
            }
            return notes;
        }

        // ---------------------------------------------------------- won't-run checks
        public static List<PartIssue> Check(Project p)
        {
            var list = new List<PartIssue>(); var v = p.Vehicle;
            if (v.IsBlank()) return list;   // nothing to check until a vehicle is loaded
            void E(PartKind k, string m) => list.Add(new PartIssue { Kind = k, Error = true, Message = m });
            void W(PartKind k, string m) => list.Add(new PartIssue { Kind = k, Error = false, Message = m });
            // tyres: none is built in, so a vehicle without a .tir cannot run
            if (!EastLap.Tyres.TyreFactory.HasModel(v.Tyres, true)) E(PartKind.Tyres, EastLap.Tyres.TyreFactory.NoTyre(true));
            if (v.Tyres != null && v.Tyres.RearOwnModel && !EastLap.Tyres.TyreFactory.HasModel(v.Tyres, false)) E(PartKind.Tyres, EastLap.Tyres.TyreFactory.NoTyre(false));
            // the steering column (drawn only): its points should be set and the pinion should sit on a steered axle
            var col = v.Steering?.Column;
            if (col != null && col.Enabled)
            {
                if (col.Wheel.Norm < 1) W(PartKind.KinematicsFront, "Steering column: the steering wheel point is at the origin (enter it, or import it from a SusProg3D file).");
                if (SteeringGeometry.SteeredAxle(v) == null) W(PartKind.KinematicsFront, "Steering column: no axle is steered, so the pinion has no rack to sit on.");
                if (col.Joint2Type == ColumnJoint.BevelBox && col.Joint1Type == ColumnJoint.BevelBox) W(PartKind.KinematicsFront, "Steering column: two bevel boxes; check the joint types.");
            }
            // chassis
            if (!(v.ChassisMass > 0)) E(PartKind.Chassis, "Chassis mass must be positive.");
            if (!(v.ChassisIxx > 0 && v.ChassisIyy > 0 && v.ChassisIzz > 0)) E(PartKind.Chassis, "Chassis inertias Ixx, Iyy, Izz must be positive (kg m²).");
            if (v.ChassisCoG.Z < 50 || v.ChassisCoG.Z > 800) W(PartKind.Chassis, $"Chassis CoG height {v.ChassisCoG.Z:F0} mm looks wrong (check that z is up from the ground in mm).");
            foreach (var l in v.Lumps ?? new List<LumpMass>()) if (l.Enabled && l.Mass < 0) E(PartKind.Chassis, $"Mass '{l.Name}' is negative.");
            double total = v.CombinedChassis().mass; if (total < 120 || total > 450) W(PartKind.Chassis, $"Sprung mass {total:F0} kg is outside the usual FSAE range (120-450 kg): check the units (kg).");
            // kinematics
            VehicleDerived d = null;
            try { d = VehicleDerived.Compute(v); }
            catch (Exception ex) { E(PartKind.KinematicsFront, "The suspension geometry could not be resolved: " + ex.Message); }
            if (d != null)
                foreach (var iss in d.Issues)
                {
                    var k = iss.StartsWith("rear", StringComparison.OrdinalIgnoreCase) ? PartKind.KinematicsRear : iss.StartsWith("front", StringComparison.OrdinalIgnoreCase) ? PartKind.KinematicsFront : PartKind.Chassis;
                    if (iss.Contains("missing hardpoint") || iss.Contains("must be ahead")) E(k, iss); else W(k, iss);
                }
            if (v.Steering.MaxRackTravel <= 0) E(PartKind.KinematicsFront, "Rack travel must be positive (mm).");
            // suspension
            foreach (var (ax, sp) in new[] { ("Front", v.FrontSprings), ("Rear", v.RearSprings) })
            {
                var lay = (ax == "Front" ? v.Front : v.Rear).Layout; bool corner = lay.Springs == SpringLayout.Corner;
                if (corner ? !(sp.CornerK > 0) : !(sp.HeaveK > 0 && sp.RollK > 0)) E(PartKind.Suspension, $"{ax} spring rate{(corner ? "" : "s")} must be positive (N/mm).");
                foreach (var (nm, src) in new[] { ("heave", sp.HeaveRate), ("roll", sp.RollRate), ("corner", sp.CornerRate) })
                {
                    if (src == null || src.Mode == SourceMode.Value) continue;
                    var err = src.Error(SourcedInputs.Spring.Vars); if (err != null) E(PartKind.Suspension, $"{ax} {nm} spring: {err}.");
                    else if (src.Mode == SourceMode.Map1D && src.Y.Any(y => y < 0)) E(PartKind.Suspension, $"{ax} {nm} spring map has a negative rate.");
                }
                foreach (var (nm, off) in new[] { ("heave", sp.HeavePreloadOffset), ("roll", sp.RollPreloadOffset) })
                    if (Math.Abs(off) > 100) E(PartKind.Suspension, $"{ax} {nm} preload offset is {off:F0} mm. Values above 100 mm are unlikely; check that it is entered in millimetres.");
                if (!(sp.BumpStopTravel > 0)) W(PartKind.Suspension, $"{ax} bump stop travel should be positive (mm of bump).");
                if (!(sp.DroopLimit < 0)) W(PartKind.Suspension, $"{ax} droop limit should be negative (mm).");
                foreach (var (nm, dc) in new[] { ("heave", sp.HeaveDamper), ("roll", sp.RollDamper), ("corner", sp.CornerDamper) })
                {
                    if (dc == null) continue;
                    if (dc.TableV != null && dc.TableV.Length >= 2) { for (int i = 1; i < dc.TableV.Length; i++) if (!(dc.TableV[i] > dc.TableV[i - 1])) { E(PartKind.Suspension, $"{ax} {nm} damper table: velocities must increase (row {i + 1})."); break; } }
                    else if (dc.LowSpeedBump < 0 || dc.LowSpeedRebound < 0 || dc.HighSpeedBump < 0 || dc.HighSpeedRebound < 0) E(PartKind.Suspension, $"{ax} {nm} damper coefficients must not be negative.");
                }
            }
            // tyres
            if (string.IsNullOrWhiteSpace(v.Tyres.FrontTirText) && string.IsNullOrWhiteSpace(v.Tyres.FrontTirName)) W(PartKind.Tyres, "No front TIR file: the built-in default tyre is used.");
            if (!(v.Tyres.GripScale > 0)) E(PartKind.Tyres, "Grip scale must be positive.");
            // aero
            var a = v.Aero;
            if (a.Rho < 0.7 || a.Rho > 1.5) W(PartKind.Aero, $"Air density {a.Rho:F3} kg/m³ is unusual (1.1-1.3 at sea level).");
            if (a.CdA < 0) E(PartKind.Aero, "CdA must not be negative.");
            foreach (var (nm, src) in new[] { ("ClA", a.ClASource), ("CdA", a.CdASource), ("Front share", a.BalanceSource) })
            { if (src == null || src.Mode == SourceMode.Value) continue; var err = src.Error(SourcedInputs.AeroClA.Vars); if (err != null) E(PartKind.Aero, $"{nm}: {err}."); }
            if (!string.IsNullOrEmpty(a.ActivePackage) && a.Package == null) E(PartKind.Aero, $"Active aero package '{a.ActivePackage}' is missing.");
            // powertrain
            var pt = v.Powertrain;
            if (!(pt.Ratio > 0)) E(PartKind.Powertrain, "Gear ratio must be positive.");
            if (!(pt.Efficiency > 0 && pt.Efficiency <= 1)) E(PartKind.Powertrain, "Drivetrain efficiency must be between 0 and 1.");
            if (pt.TorqueRpm == null || pt.TorqueRpm.Length < 2 || pt.TorqueNm == null || pt.TorqueNm.Length != pt.TorqueRpm.Length) E(PartKind.Powertrain, "The torque curve needs matching rpm and torque columns.");
            else for (int i = 1; i < pt.TorqueRpm.Length; i++) if (!(pt.TorqueRpm[i] > pt.TorqueRpm[i - 1])) { E(PartKind.Powertrain, $"Torque curve rpm must increase (row {i + 1})."); break; }
            if (pt.Ns <= 0 || pt.Np <= 0 || !(pt.CellAh > 0)) E(PartKind.Powertrain, "Accumulator cells in series / parallel and cell capacity must be positive.");
            if (pt.PowerLimitKw <= 0) W(PartKind.Powertrain, "Power limit is zero: the car cannot drive.");
            // brakes
            var b = v.Brakes;
            if (!(b.BiasFront >= 0 && b.BiasFront <= 1)) E(PartKind.Brakes, "Brake bias must be between 0 and 1 (fraction front).");
            // frame twist: its roll mode must be resolvable by the 15-DOF time step (explicit RK4 is stable to about 2.8 / (omega dt))
            if (v.ChassisTorsion > 0)
            {
                double ixx = Math.Max(1, v.ChassisIxx), f = v.TwistFrontInertiaShare >= 0 ? v.TwistFrontInertiaShare : 0.45, ieq = f * (1 - f) * ixx, w = Math.Sqrt(v.ChassisTorsion * 180 / Math.PI / ieq);
                double dt = p.Sim?.TimeStep ?? 0.001;
                if (w * dt > 1.5) E(PartKind.Chassis, $"Chassis torsional stiffness {v.ChassisTorsion:F0} N m/deg gives a twist mode at {w / (2 * Math.PI):F0} Hz, too fast for the {dt * 1000:F2} ms time step: use 0 (rigid) or a smaller time step.");
            }
            foreach (var src in new[] { v.Brakes.PadMuFactor, v.Tyres.RelaxationSource, v.Steering.AssistSource, v.Aero.SideForceSource, v.Aero.YawMomentSource, v.Aero.RollMomentSource, v.FrontSprings.BumpStopForce, v.RearSprings.BumpStopForce })
                if (src != null && src.Mode != SourceMode.Value) { var err = src.Error(new[] { "x", "T", "Fz", "v", "yaw" }); if (err != null) E(PartKind.Suspension, "A configurable function: " + err); }
            if (b.Bias != null && b.Bias.Mode != SourceMode.Value) { var err = b.Bias.Error(SourcedInputs.BrakeBias.Vars); if (err != null) E(PartKind.Brakes, "Bias: " + err + "."); }
            if (!(b.MaxLinePressureBar > 0)) E(PartKind.Brakes, "Maximum line pressure must be positive (bar).");
            if (!(b.DiscFront > b.PadHeightFront && b.DiscRear > b.PadHeightRear)) E(PartKind.Brakes, "Disc diameter must be larger than the pad height.");
            if (!(b.PadMuFront > 0 && b.PadMuRear > 0 && b.PistonAreaFront > 0 && b.PistonAreaRear > 0)) E(PartKind.Brakes, "Pad friction and piston areas must be positive.");
            // steering linkage: over centre inside the rack travel
            try
            {
                double rt = Math.Max(0, v.Steering.MaxRackTravel), oc = SteeringGeometry.OverCentre(v, rt + 0.01, out var wh);
                if (Stats.Finite(oc)) E(PartKind.Brakes, $"The {wh} wheel's tie rod goes over centre (in line with its steering arm) at {oc:F1} mm of rack, inside the rack travel of {rt:F2} mm: reduce Max rack travel below {Math.Floor((oc - 1) * 4) / 4:F2} mm or move the tie-rod points.");
            }
            catch { }
            // track
            try { var t = Dynamics.Track.FromCsv(p.Sim.TrackCsv, p.Sim, p.Sim.TrackName); if (t.Length < 50) E(PartKind.Track, $"The track is only {t.Length:F0} m long."); }
            catch (Exception ex) { E(PartKind.Track, "The track could not be read: " + ex.Message); }
            return list;
        }
    }
}
