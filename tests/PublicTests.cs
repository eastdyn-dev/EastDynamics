// EastDynamics public tests: everything that can be checked without a team's car data. The blank project, the steering
// column geometry and its SusProg3D import, the GitHub release reader and the download checksum, the example car (examples/), and that the app ships no
// car or tyre data. CI runs "public" on every push and "guard" on the built app.
using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Reflection;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.IO;
using EastLap.Model;

public static class PublicTests
{
    static int fails;
    static void Ok(bool c, string what) { Console.WriteLine((c ? "  ok   " : "  FAIL ") + what); if (!c) fails++; }

    public static int Run(string[] args)
    {
        fails = 0;
        Console.WriteLine("Blank project");
        Blank();
        Console.WriteLine("Steering column");
        Column();
        Console.WriteLine("Updates from GitHub Releases");
        Updates();
        Console.WriteLine("Points estimator parameter names");
        PointsNames();
        Console.WriteLine("Points estimator tracks");
        PointsTracks();
        Console.WriteLine("Competition points (FSAE 2027 rules D.9 to D.13)");
        PointsRules();
        Console.WriteLine("Example car (examples/QEV7.eastlap)");
        ExampleCar();
        Console.WriteLine("Assetto Corsa export of the example car");
        AssettoCorsa();
        Console.WriteLine(fails == 0 ? "PUBLIC TESTS PASS" : $"PUBLIC TESTS: {fails} FAILED");
        return fails == 0 ? 0 : 1;
    }

    static void Blank()
    {
        var p = EastLap.Model.Examples.BlankProject();
        Ok(p.Vehicle.IsBlank(), "a new project has no vehicle");
        Ok(Parts.Check(p).Count == 0, "no vehicle checks without a vehicle");
        Ok(p.Library.Parts.Count == 0 && p.Library.Vehicles.Count == 0, "the parts library starts empty");
        Ok(!string.IsNullOrWhiteSpace(p.Sim.TrackCsv) && Track.FromCsv(p.Sim.TrackCsv, p.Sim, p.Sim.TrackName).Length > 100, "the built-in track is there (" + p.Sim.TrackName + ")");
        Ok(p.TrackDesign != null, "the track builder's preset is there");
        Ok(p.PointEstimator.Cars.Count == 0 && p.PointEstimator.Field.Count == 0, "the points estimator starts empty");
        var q = Project.FromJson(p.ToJson());
        Ok(q.Vehicle.IsBlank() && q.PointEstimator.Field.Count == 0, "a blank project stays blank through save and open");
        try { new VehicleModel(p.Vehicle, VehicleTables.Build(p.Vehicle), p.Sim); Ok(false, "a model of no vehicle should fail"); }
        catch (Exception ex) { Ok(true, "a model of no vehicle fails: " + ex.Message); }
        var t = new TyreSetup(); Ok(!EastLap.Tyres.TyreFactory.HasModel(t, true), "no tyre is built in");
        try { EastLap.Tyres.TyreFactory.Build(t, true, null); Ok(false, "building a tyre without a .tir should fail"); }
        catch (Exception ex) { Ok(ex.Message.StartsWith("No tyre model"), "no .tir gives a clear error: " + ex.Message); }
    }

    /// <summary>The example car in examples/ (QUT Motorsport's QEV7 with a made-up tyre): it opens, passes the vehicle checks, builds a
    /// model and tyres, carries only the made-up tyre, and its numbers stay where they were when it was added.</summary>
    static void ExampleCar()
    {
        string path = Path.Combine("examples", "QEV7.eastlap"), tirPath = Path.Combine("examples", "tyres", "Example_16x7.5-10_made_up.tir");
        if (!File.Exists(path)) { Ok(false, "examples/QEV7.eastlap is there (run the tests from the repository root)"); return; }
        string text = File.ReadAllText(path);
        foreach (var word in new[] { "Round_8", "Hoosier", "PAC02_UM2", "QEV4Evo" }) Ok(!text.Contains(word), $"the example car holds no \"{word}\" (team tyre data)");
        var p = Project.FromJson(text);
        Ok(!p.Vehicle.IsBlank() && p.Vehicle.Name == "QEV7", "it opens with a vehicle (" + p.Vehicle.Name + ")");
        var issues = Parts.Check(p).Where(i => i.Error).Select(i => i.Kind + ": " + i.Message).ToList();
        Ok(issues.Count == 0, "no vehicle check errors" + (issues.Count > 0 ? ": " + string.Join("; ", issues) : ""));
        Ok(p.Library.Vehicles.Count == 1 && p.Library.Parts.Count == Parts.All.Length, $"the parts library has the car and one version of each part ({p.Library.Parts.Count})");
        var t = p.Vehicle.Tyres;
        Ok(t.FrontTirText == t.RearTirText && t.FrontTirText.Replace("\r", "") == File.ReadAllText(tirPath).Replace("\r", "") && t.FrontTirName == Path.GetFileName(tirPath) && t.FrontFxTirText == "" && t.RearFxTirText == "",
            "front and rear use the made-up tyre in examples/tyres, with no separate Fx file");
        var tyre = EastLap.Tyres.TyreFactory.Build(t, true, null);
        Ok(tyre != null, "the tyre builds as a PAC2002 model");
        if (tyre != null)
        {
            double best = 0; for (double d = 0; d <= 15; d += 0.1) best = Math.Max(best, Math.Abs(tyre.Fy0(d * Math.PI / 180, 0, 1000)));
            Ok(best > 2100 && best < 2700, $"its peak Fy at 1000 N is that of an FSAE slick on a flat belt ({best:F0} N)");
        }
        var c = EastLap.Analysis.CarCharacteristics.Compute(p.Vehicle, p.Sim);
        Ok(Math.Abs(c.MassKg - 294.1) < 0.5 && Math.Abs(c.FrontWeight - 0.400) < 0.005 && Math.Abs(c.WheelbaseMm - 1535) < 1, $"mass {c.MassKg:F1} kg, {c.FrontWeight * 100:F1} % front, wheelbase {c.WheelbaseMm:F0} mm");
        VehicleModel model = null;
        try { model = new VehicleModel(p.Vehicle, VehicleTables.Build(p.Vehicle), p.Sim); Ok(true, "a 15-DOF model of it builds"); }
        catch (Exception ex) { Ok(false, "a 15-DOF model of it builds: " + ex.Message); }
        if (model != null)
        {
            // the getting-started lap: the transient lap must finish (a lap that runs out of retry passes reports only the plan time)
            var track = Track.FromCsv(string.IsNullOrWhiteSpace(p.Sim.TrackCsv) ? EastLap.Model.Examples.DefaultTrack() : p.Sim.TrackCsv, p.Sim, p.Sim.TrackName);
            var lap = LapSim.Run(model, track, p.Sim, new LapOptions { Name = p.Vehicle.Name });
            double tt = lap.TransientLapTime;
            Ok(Stats.Finite(tt) && tt > lap.PlanLapTime && tt < 1.03 * lap.PlanLapTime,
               $"its lap on {p.Sim.TrackName} finishes on the 15-DOF model ({Fmt.F(tt, 2)} s in {lap.Iterations} passes, plan {Fmt.F(lap.PlanLapTime, 2)} s)");
        }
        Ok(p.Vehicle.Steering.Column != null && p.Vehicle.Steering.Column.Enabled, "it has its steering column (from the team's SusProg3D file)");
        Ok(p.Sim.Line == LineMode.Corridor && p.Sim.CorridorHalfWidth <= 0.2, "its lap follows the walked line of The Bend (a wider line drives through the cones)");
    }

    /// <summary>The Assetto Corsa export of the example car: the files a car needs, the model's rates and masses carried over, the
    /// tyre fit close to the PAC2002 curve with the grip scale, and .kn5 files that read back to their end.</summary>
    static void AssettoCorsa()
    {
        string path = Path.Combine("examples", "QEV7.eastlap");
        if (!File.Exists(path)) { Ok(false, "examples/QEV7.eastlap is there"); return; }
        var p = Project.FromJson(File.ReadAllText(path));
        AcExport e = null;
        try { e = AcExport.Build(p, "QEV7", "qev7"); Ok(true, "the export builds"); }
        catch (Exception ex) { Ok(false, "the export builds: " + ex.Message); return; }
        foreach (var f in new[] { "car.ini", "suspensions.ini", "tyres.ini", "aero.ini", "engine.ini", "drivetrain.ini", "brakes.ini", "electronics.ini", "power.lut", "lods.ini", "colliders.ini" })
            Ok(e.Files.ContainsKey(f), "it writes data/" + f);
        Ok(e.Extra.ContainsKey("qev7.kn5") && e.Extra.ContainsKey("collider.kn5") && e.Extra.ContainsKey("ui/ui_car.json"), "it writes the placeholder model, its collider and the launcher's json");
        // every value line is KEY=VALUE, and numbers use a decimal point
        var bad = e.Files.Where(kv => kv.Key.EndsWith(".ini")).SelectMany(kv => kv.Value.Split('\n').Select(l => l.Trim()).Where(l => l.Length > 0 && !l.StartsWith("[") && !System.Text.RegularExpressions.Regex.IsMatch(l, @"^[A-Z0-9_]+=")).Select(l => kv.Key + ": " + l)).ToList();
        bad.AddRange(e.Files.SelectMany(kv => kv.Value.Split('\n').Where(l => System.Text.RegularExpressions.Regex.IsMatch(l, @"=-?\d+,\d+$")).Select(l => kv.Key + ": " + l)));
        Ok(bad.Count == 0, "every line is a section or KEY=VALUE with invariant numbers" + (bad.Count > 0 ? ": " + bad.First() : ""));
        foreach (var c in e.Checks.Where(c => c.unit != "deg" && !c.name.StartsWith("Motor speed")))
            Ok(Math.Abs(c.ac - c.ed) <= 0.005 * Math.Max(1, Math.Abs(c.ed)), $"{c.name}: {Fmt.F(c.ed, 3)} -> {Fmt.F(c.ac, 3)} {c.unit}");
        var model = new VehicleModel(p.Vehicle, VehicleTables.Build(p.Vehicle), p.Sim);
        foreach (var (fit, i) in new[] { (e.FrontTyre, 1), (e.RearTyre, 3) })
        {
            double fz = model.Fz0[i], worst = 0, peak = 0;
            for (double a = 0.5; a <= 20; a += 0.5) { model.Tyre[i].VehicleForces(false, 0, a * Math.PI / 180, 0, fz, out _, out var fy, out _); peak = Math.Max(peak, Math.Abs(fy)); }
            for (double a = 0.5; a <= 20; a += 0.5) { model.Tyre[i].VehicleForces(false, 0, a * Math.PI / 180, 0, fz, out _, out var fy, out _); worst = Math.Max(worst, Math.Abs(fit.Fy(a * Math.PI / 180, fz) - Math.Abs(fy)) / peak); }
            Ok(worst < 0.06, $"{(i == 1 ? "front" : "rear")} tyre: Assetto Corsa's curve stays within 6 % of the model's peak at the static load ({worst * 100:F1} %, grip scale {p.Vehicle.Tyres.GripScale} included)");
        }
        foreach (var k in new[] { "qev7.kn5", "collider.kn5" }) Ok(Kn5ReadsToEnd(e.Extra[k], out var nodes) && (k != "qev7.kn5" || new[] { "WHEEL_LF", "WHEEL_RF", "WHEEL_LR", "WHEEL_RR" }.All(nodes.Contains)), k + " reads back to its last byte" + (k == "qev7.kn5" ? " and has the four WHEEL_ nodes" : ""));
    }

    /// <summary>Walks a version 5 .kn5 (textures, materials, node tree) and says whether it ends exactly at the end of the file.</summary>
    static bool Kn5ReadsToEnd(byte[] b, out HashSet<string> names)
    {
        names = new HashSet<string>(); var nm = names;
        try
        {
            int o = 0; int I() { int v = BitConverter.ToInt32(b, o); o += 4; return v; }
            string S() { int n = I(); var s = System.Text.Encoding.UTF8.GetString(b, o, n); o += n; return s; }
            if (System.Text.Encoding.ASCII.GetString(b, 0, 6) != "sc6969") return false; o = 6; if (I() != 5) return false;
            int nt = I(); for (int k = 0; k < nt; k++) { I(); S(); int size = I(); o += size; }
            int nmat = I(); for (int k = 0; k < nmat; k++) { S(); S(); o += 6; int np = I(); for (int q = 0; q < np; q++) { S(); o += 40; } int ns = I(); for (int q = 0; q < ns; q++) { S(); I(); S(); } }
            void Node()
            {
                int t = I(); nm.Add(S()); int nc = I(); o += 1;
                if (t == 1) o += 64;
                else { o += 3; int nv = I(); o += nv * 44; int ni = I(); for (int q = 0; q < ni; q++) { if (BitConverter.ToUInt16(b, o) >= nv) throw new Exception("index"); o += 2; } o += 4 + 4 + 8 + 16 + 1; }
                for (int k = 0; k < nc; k++) Node();
            }
            Node(); return o == b.Length;
        }
        catch { return false; }
    }

    static void PointsTracks()
    {
        // the built-in track has curvature and ds columns: used as it is
        var cal = EastLap.PointMass.PmTrackTools.For("", 3, 0); var calDirect = EastLap.PointMass.PmTrack.Parse(EastLap.Model.Examples.DefaultTrack());
        Ok(cal.L == calDirect.L && cal.K.Length == calDirect.K.Length && cal.K.Zip(calDirect.K, (x, y) => x == y).All(q => q), $"the built-in track is read as before ({cal.L:F0} m)");
        // a walked line with only x, y, z, width (no curvature column): a 60 m radius circle
        var sb = new System.Text.StringBuilder("x,y,z,width\n"); double R = 60; int n = 400;
        for (int i = 0; i < n; i++) { double a = 2 * Math.PI * i / n; sb.AppendLine(string.Format(System.Globalization.CultureInfo.InvariantCulture, "{0:F3},{1:F3},0.000,4.50", R * Math.Cos(a), R * Math.Sin(a))); }
        EastLap.PointMass.PmTrack tr = null; string err = null;
        try { tr = EastLap.PointMass.PmTrackTools.For(sb.ToString(), 4.5, 0); } catch (Exception ex) { err = ex.Message; }
        Ok(tr != null, "a walked line with x, y, z, width works in the points estimator" + (err != null ? ": " + err : ""));
        if (tr == null) return;
        double kMean = tr.K.Select(Math.Abs).Average();
        Ok(Math.Abs(tr.L - 2 * Math.PI * R) < 0.01 * 2 * Math.PI * R && Math.Abs(kMean - 1 / R) < 0.03 / R, $"its length and curvature come from the line ({tr.L:F0} m, radius {1 / kMean:F1} m)");
        var car = new EastLap.PointMass.PmCar(); var ev = EastLap.PointMass.PmModel.Events(car, tr, new EastLap.PointMass.PmOptions());
        Ok(ev.Auto > 0 && !double.IsNaN(ev.Auto) && !double.IsInfinity(ev.Auto), $"a lap of it runs ({ev.Auto:F2} s)");
    }

    static void PointsNames()
    {
        var keys = EastLap.PointMass.PmData.Keys;
        Ok(keys.All(k => EastLap.PointMass.PmData.Info[k].label.Length > 3 && EastLap.PointMass.PmData.Info[k].label != k), "every parameter has a full name");
        Ok(keys.Select(k => EastLap.PointMass.PmData.Info[k].label).Distinct().Count() == keys.Length, "the names are all different");
        var st = new EastLap.PointMass.PmState();
        var a = new EastLap.PointMass.PmCar { Name = "Ours" }; var b = new EastLap.PointMass.PmCar { Name = "Team B", Reference = true };
        for (int i = 0; i < keys.Length; i++) { a[keys[i]] = 1 + i; b[keys[i]] = 100 + i; }
        st.Cars.Add(a); st.Cars.Add(b); st.Field.Add(new EastLap.PointMass.FieldRow { Name = "Team B", Acc = 4, Skid = 5, Auto = 80, End = 1500, E = 5 });
        var sheets = EastLap.PointMass.PmStudies.ToSheets(st);
        var head = sheets[0].ToRows()[0];
        Ok(keys.All(k => !head.Contains(k)) && keys.All(k => head.Contains(EastLap.PointMass.PmData.Header(k))), "the Excel Cars sheet uses the full names: " + string.Join(", ", head.Skip(2).Take(4)));
        var back = new EastLap.PointMass.PmState(); var msg = EastLap.PointMass.PmStudies.FromSheets(back, sheets, true);
        var a2 = back.Cars.FirstOrDefault(c => c.Name == "Ours"); var b2 = back.Cars.FirstOrDefault(c => c.Name == "Team B");
        Ok(a2 != null && b2 != null && b2.Reference && keys.All(k => a2[k] == a[k] && b2[k] == b[k]) && back.Field.Count == 1 && back.Field[0].Auto == 80, "export then import gives the same cars and field (" + msg + ")");
        // a workbook made before 4.3.1 used the short keys as headers
        var old = new Sheet("Cars"); old.SetRow(0, new object[] { "Name", "Reference" }.Concat(keys.Cast<object>()).ToArray()); old.SetRow(1, new object[] { "Old", 0.0 }.Concat(keys.Select((k, i) => (object)(10.0 + i))).ToArray());
        var st3 = new EastLap.PointMass.PmState(); EastLap.PointMass.PmStudies.FromSheets(st3, new List<Sheet> { old }, false);
        var o = st3.Cars.FirstOrDefault(c => c.Name == "Old");
        Ok(o != null && keys.Select((k, i) => o[k] == 10.0 + i).All(x => x), "an older workbook with short headers still imports");
        var oldField = new Sheet("Field"); oldField.SetRow(0, "Team", "Accel s", "Skidpad s", "Autocross s", "Endurance s", "Energy kWh", "Simulate (1/0)"); oldField.SetRow(1, "T1", 4.1, 5.2, 79.0, 1450.0, 4.4, 0.0);
        var st4 = new EastLap.PointMass.PmState(); EastLap.PointMass.PmStudies.FromSheets(st4, new List<Sheet> { oldField }, false);
        Ok(st4.Field.Count == 1 && st4.Field[0].Acc == 4.1 && st4.Field[0].E == 4.4, "an older Field sheet still imports");
        var fh = sheets[1].ToRows()[0]; Ok(fh.Contains("Acceleration [s]") && fh.Contains("Endurance energy [kWh]"), "the Field sheet headers are spelled out: " + string.Join(", ", fh.Skip(1).Take(5)));
    }

    static void PointsRules()
    {
        Func<double, double, bool> near = (a, b) => Math.Abs(a - b) < 1e-6;
        // the fastest team gets the full points; a time at Tmax gets only the minimum
        Ok(near(EastLap.PointMass.Scoring.Acceleration(4.0, 4.0), 100) && near(EastLap.PointMass.Scoring.Acceleration(6.0, 4.0), 4.5), "acceleration: 100 at Tmin, 4.5 at Tmax = 150 % of Tmin");
        Ok(near(EastLap.PointMass.Scoring.Skidpad(5.0, 5.0), 75) && near(EastLap.PointMass.Scoring.Skidpad(6.25, 5.0), 3.5), "skidpad: 75 at Tmin, 3.5 at Tmax = 125 % of Tmin");
        Ok(near(EastLap.PointMass.Scoring.Autocross(80, 80), 125) && near(EastLap.PointMass.Scoring.Autocross(116, 80), 6.5), "autocross: 125 at Tmin, 6.5 at Tmax = 145 % of Tmin");
        Ok(near(EastLap.PointMass.Scoring.EnduranceTime(1500, 1500), 250) && near(EastLap.PointMass.Scoring.EnduranceTime(2175, 1500), 0), "endurance time: 250 at Tmin, 0 at Tmax = 145 % of Tmin");
        // a slow but valid run keeps the minimum points (D.9.4.3, D.10.4.3, D.11.4.3); no run scores nothing
        Ok(near(EastLap.PointMass.Scoring.Acceleration(9, 4), 4.5) && near(EastLap.PointMass.Scoring.Skidpad(9, 5), 3.5) && near(EastLap.PointMass.Scoring.Autocross(200, 80), 6.5), "a run slower than Tmax keeps the minimum points");
        Ok(EastLap.PointMass.Scoring.Acceleration(0, 4) == 0 && EastLap.PointMass.Scoring.Autocross(double.NaN, 80) == 0, "no valid run scores nothing");
        // a hand calculation in the middle: autocross 90 s against 80 s, (1.45 * 80 / 90 - 1) / 0.45 * 118.5 + 6.5
        Ok(near(EastLap.PointMass.Scoring.Autocross(90, 80), 118.5 * (1.45 * 80 / 90 - 1) / 0.45 + 6.5), "autocross mid-field matches the D.11.4.2 formula");
        Ok(near(EastLap.PointMass.Scoring.Skidpad(5.5, 5), 71.5 * (Math.Pow(1.25 * 5 / 5.5, 2) - 1) / (1.25 * 1.25 - 1) + 3.5), "skidpad mid-field matches the D.10.4.2 formula (squared ratio)");
        // a field: a DNF in every event is left out of Tmin and scores nothing; a finisher gets the 25 laps points
        var rows = new List<EastLap.PointMass.ScoreRow>
        {
            new EastLap.PointMass.ScoreRow { Name = "A", Acc = 4, Skid = 5, Auto = 80, End = 1500, E = 5 },
            new EastLap.PointMass.ScoreRow { Name = "B", Acc = 4.4, Skid = 5.5, Auto = 90, End = 1600, E = 4 },
            new EastLap.PointMass.ScoreRow { Name = "DNF" },
            new EastLap.PointMass.ScoreRow { Name = "Half", Acc = 5, Skid = 6, Auto = 100, End = 700, E = 2, EndFraction = 0.5 },
        };
        EastLap.PointMass.Scoring.Score(rows, 0.263);
        Ok(near(rows[0].PAcc, 100) && near(rows[0].PEnd, 275), "the fastest finisher gets 100 acceleration and 250 + 25 endurance points");
        Ok(rows[2].Total == 0, "a team with no runs scores nothing");
        Ok(near(rows[3].PEnd, 12.5) && rows[3].PEff == 0, "half the endurance gives 12.5 laps points and no efficiency points");
        Ok(near(rows[0].PEnd, 275), "a partial endurance time does not set Tmin");
        // a field team's share of endurance (points estimator Field tab) reaches the scoring
        var st = new EastLap.PointMass.PmState();
        st.Field.Add(new EastLap.PointMass.FieldRow { Name = "A", Acc = 4, Skid = 5, Auto = 80, End = 1500, E = 5 });
        st.Field.Add(new EastLap.PointMass.FieldRow { Name = "DNF", Acc = 4.5, Skid = 5.5, Auto = 90, EndShare = 0.5 });
        var comp = EastLap.PointMass.PmStudies.CompetitionRows(st, null, c => null); EastLap.PointMass.Scoring.Score(comp, 0.263);
        Ok(near(comp[1].PEnd, 12.5) && near(comp[0].PEnd, 275), "a field DNF with half the endurance done gets 12.5 laps points");
        var back = new EastLap.PointMass.PmState(); EastLap.PointMass.PmStudies.FromSheets(back, EastLap.PointMass.PmStudies.ToSheets(st), true);
        Ok(back.Field.Count == 2 && near(back.Field[1].EndShare, 0.5), "the endurance share goes through the Excel export and import");
    }

    /// <summary>A vehicle with only a steered front rack (the inner tie-rod ends), enough for the column.</summary>
    static Vehicle RackOnly()
    {
        var v = new Vehicle();
        v.Front.Layout.Toe = ToeLink.Steering;
        v.Front.Points["toe_i"] = new PointPair(new Vec3(1430, 90, 184));
        v.Front.Points["wheelc"] = new PointPair(new Vec3(1535, 600, 205));
        return v;
    }

    static void Column()
    {
        var v = RackOnly();
        Ok(SteeringColumnGeometry.Resolve(v) == null, "no column until it is entered");
        var c = v.Steering.Column; c.Enabled = true; c.Wheel = new Vec3(1200, 0, 545); c.Joint2Type = ColumnJoint.BevelBox; c.Joint2 = new Vec3(1446, 0, 545); c.PinionOffset = 16;
        var n = SteeringColumnGeometry.Resolve(v);
        Ok(n != null && n.Path.Count == 3 && n.HasBevel, "steering wheel, bevel box, pinion");
        Ok(n != null && (n.Pinion - new Vec3(1446, 0, 184)).Norm < 1e-9, "the pinion sits 16 mm ahead of the rack axis at its height");
        var s0 = SteeringColumnGeometry.Segments(n, 0); var s90 = SteeringColumnGeometry.Segments(n, 90);
        Ok(s0.Count(q => q.k == SteeringColumnGeometry.Kind.BevelBox) == 16, "the bevel box: 12 edges and a mark on each gear face");
        // the steering wheel's top mark is the last wheel segment: at +90 deg (a left turn) it points to the driver's left (+y)
        var top0 = s0.Where(q => q.k == SteeringColumnGeometry.Kind.Wheel).Last(); var top90 = s90.Where(q => q.k == SteeringColumnGeometry.Kind.Wheel).Last();
        Ok(top0.b.Z > top0.a.Z + 1 && top90.b.Y > top90.a.Y + 1, "the steering wheel turns anticlockwise (to the driver) for a left turn");
        Ok(SteeringColumnGeometry.WheelDegForRack(10, 90, -1) == -40, "steering wheel angle from rack travel and the rack's direction");

        // the same column from a SusProg3D file (front axle; x from the wheel centre, z from the ground)
        var spm = string.Join("\n", "Axle Position: Front", "WheelCenterX: 0", "WheelCenterY: 600", "WheelCenterZ: 205",
            "TRXc: -105", "TRYc: 90", "TRZc: 184", "TRXw: -70", "TRYw: 480", "TRZw: 200",
            "Pinion Position: Front", "Pinion Offset: 16", "Y Pinion: 0",
            "Steering Wheel Position X: -335", "Steering Wheel Position Y: 0", "Steering Wheel Position Z: 545",
            "Joint2 X: -89", "Joint2 Y: 0", "Joint2 Z: 545");
        var f = SpmFile.Parse(spm, "test.spm");
        var col = SpmImport.Column(f, RackOnly(), 1535, 1, out var note);
        Ok(col != null && col.Enabled && col.Joint2Type == ColumnJoint.BevelBox, "SusProg3D import: a 90 deg turn at Joint2 is a bevel box (" + note + ")");
        Ok(col != null && Math.Abs(col.Wheel.X - 1200) < 1e-9 && Math.Abs(col.Joint2.X - 1446) < 1e-9 && col.PinionOffset == 16, "SusProg3D import: points moved to the vehicle frame");
        var g = SpmImport.Groups(f, RackOnly(), "front").FirstOrDefault(q => q.Key == "column");
        Ok(g != null, "SusProg3D import offers the column as a group");
    }

    static void Updates()
    {
        var dir = Path.Combine(Path.GetTempPath(), "edtest-" + Guid.NewGuid().ToString("N").Substring(0, 8)); Directory.CreateDirectory(dir);
        try
        {
            var setup = Path.Combine(dir, "EastDynamics-9.1.0-Setup.exe"); File.WriteAllBytes(setup, Enumerable.Range(0, 5000).Select(i => (byte)(i * 7)).ToArray());
            string sha = Updater.Sha256File(setup);
            var sums = Path.Combine(dir, "SHA256SUMS.txt"); File.WriteAllText(sums, sha + "  EastDynamics-9.1.0-Setup.exe\n" + new string('0', 64) + "  other.zip\n");
            Ok(UpdateManifest.Sums(File.ReadAllText(sums), "EastDynamics-9.1.0-Setup.exe") == sha, "SHA256SUMS listing read");
            string J(string s) => Json.Write(s, false);
            string Release(bool digest, string body) =>
                "{\"tag_name\":\"v9.1.0\",\"html_url\":\"https://github.com/o/r/releases/tag/v9.1.0\",\"published_at\":\"2027-01-02T03:04:05Z\",\"body\":" + J(body) + ",\"assets\":[" +
                "{\"name\":\"EastDynamics-9.1.0-Setup.exe\",\"size\":5000,\"browser_download_url\":" + J(new Uri(setup).AbsoluteUri) + (digest ? ",\"digest\":\"sha256:" + sha + "\"" : "") + "}," +
                "{\"name\":\"SHA256SUMS.txt\",\"size\":100,\"browser_download_url\":" + J(new Uri(sums).AbsoluteUri) + "}]}";
            var rel = Path.Combine(dir, "latest.json");
            File.WriteAllText(rel, Release(false, "Faster laps.\r\n\r\nMinimum: 9.0.0"));
            var r = Updater.Check(new Uri(rel).AbsoluteUri, "8.5.0");
            Ok(r.State == UpdateState.Available && r.Manifest.Version == "9.1.0" && r.Manifest.Sha256 == sha && r.Manifest.Published == "2027-01-02", "a newer release is offered, with the checksum from SHA256SUMS.txt");
            Ok(r.Mandatory, "a release that sets a minimum above the installed version is required");
            Ok(Updater.Check(new Uri(rel).AbsoluteUri, "9.1.0").State == UpdateState.UpToDate, "the same version is up to date");
            Ok(Updater.Check(new Uri(rel).AbsoluteUri, "9.2.0").State == UpdateState.UpToDate, "a newer installed version is not downgraded");
            File.WriteAllText(rel, Release(true, "Notes")); var r2 = Updater.Check(new Uri(rel).AbsoluteUri, "9.0.5");
            Ok(r2.State == UpdateState.Available && r2.Manifest.Sha256 == sha && !r2.Mandatory, "GitHub's own asset digest is used when present");
            var got = Updater.Download(r2.Manifest); Ok(File.Exists(got) && Updater.Sha256File(got) == sha, "the download is checked against the release's checksum");
            File.WriteAllBytes(setup, new byte[] { 1, 2, 3 }); bool refused = false;
            try { Updater.Download(r2.Manifest); } catch (InvalidDataException) { refused = true; }
            Ok(refused, "a changed installer is refused");
            File.WriteAllText(rel, "{\"message\":\"Not Found\"}"); var r3 = Updater.Check(new Uri(rel).AbsoluteUri, "1.0.0");
            Ok(r3.State == UpdateState.Error, "no release yet is reported, not offered: " + r3.Error);
            Ok(Updater.Resolve("someone/EastDynamics") == "https://api.github.com/repos/someone/EastDynamics/releases/latest", "an owner/repo setting becomes its API address");
            Ok(Updater.DefaultUrl.StartsWith("https://api.github.com/repos/") && !Updater.Repo.StartsWith("OWNER/"), "the default update address names the project's repository (" + Updater.Repo + ")");
        }
        finally { try { Directory.Delete(dir, true); } catch { } }
    }

    /// <summary>guard &lt;EastDynamics.exe&gt;: the app carries no car, tyre or points-field data, only the logos, the icon and the tracks.</summary>
    public static int Guard(string[] args)
    {
        fails = 0;
        var exe = args.Length > 1 ? args[1] : "build/EastDynamics.exe";
        foreach (var path in new[] { exe, Path.Combine(Path.GetDirectoryName(Path.GetFullPath(exe)), "EastDynamicsCli.exe") })
        {
            if (!File.Exists(path)) { Ok(false, path + " not found"); continue; }
            var names = Assembly.LoadFile(Path.GetFullPath(path)).GetManifestResourceNames().Select(n => n.Replace("EastLap.Resources.", "")).ToArray();
            var allowed = new[] { "CalderPark.csv", "app.ico", "logo_lockup.png", "logo_wordmark.png" };
            var extra = names.Where(n => !allowed.Contains(n)).ToArray();
            Ok(extra.Length == 0, $"{Path.GetFileName(path)} embeds only the logos, the icon and the track: {string.Join(", ", names)}" + (extra.Length > 0 ? "  (unexpected: " + string.Join(", ", extra) + ")" : ""));
            var bytes = File.ReadAllBytes(path); string ascii = System.Text.Encoding.ASCII.GetString(bytes), utf16 = System.Text.Encoding.Unicode.GetString(bytes);
            foreach (var word in new[] { "Round_8", "Hoosier", "PAC02_UM2", "QEV4Evo" }) Ok(!ascii.Contains(word) && !utf16.Contains(word), $"{Path.GetFileName(path)} holds no \"{word}\" (tyre or car data)");
        }
        Console.WriteLine(fails == 0 ? "GUARD PASS" : $"GUARD: {fails} FAILED");
        return fails == 0 ? 0 : 1;
    }

    /// <summary>examples &lt;dir&gt;: the installer's Examples folder: the tracks, and the example car (QEV7, shared by QUT Motorsport)
    /// with its made-up tyre from the repository's examples folder. The app itself still carries no car, tyre or aero data.</summary>
    public static int Examples(string[] a)
    {
        var dir = a.Length > 1 ? a[1] : "dist/Examples"; Directory.CreateDirectory(dir);
        var design = TrackBuilder.Bend2026(); var bend = TrackBuilder.Build(design);
        File.WriteAllText(Path.Combine(dir, "FSAE-A 2026 The Bend (cone boundaries).csv"), bend.Track.ToCsv().Replace("\n", "\r\n"));
        File.WriteAllText(Path.Combine(dir, "FSAE-A 2026 The Bend (track design).json"), Json.Serialize(design));
        File.WriteAllText(Path.Combine(dir, "Calder Park.csv"), EastLap.Model.Examples.DefaultTrack());
        var t = Track.FromCsv(File.ReadAllText(Path.Combine(dir, "FSAE-A 2026 The Bend (cone boundaries).csv")), 4.5, 1.0, "The Bend");
        int copied = 0;
        if (Directory.Exists("examples"))
        {
            foreach (var f in Directory.GetFiles("examples", "*.eastlap")) { File.Copy(f, Path.Combine(dir, Path.GetFileName(f)), true); copied++; }
            if (Directory.Exists(Path.Combine("examples", "tyres")))
            {
                Directory.CreateDirectory(Path.Combine(dir, "Tyres"));
                foreach (var f in Directory.GetFiles(Path.Combine("examples", "tyres"), "*.tir")) { File.Copy(f, Path.Combine(dir, "Tyres", Path.GetFileName(f)), true); copied++; }
            }
        }
        Console.WriteLine($"examples written: The Bend {t.Length:F0} m, Calder Park, and {copied} example car and tyre files");
        return 0;
    }
}
