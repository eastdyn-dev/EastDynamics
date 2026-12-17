// EastDynamics - DaveLap3D file compatibility: Vehicle .xml (XmlSerializer layout) and .vehicledef.xml
// (urn:davelap3d:vehicle-definition:1). Import fits the definition to the double-wishbone template; export
// regenerates the same body/constraint topology as the HTML Vehicle builder (Vehicle.DefineCarKinematics order).
using System;
using System.Collections.Generic;
using System.Globalization;
using System.Linq;
using System.Text;
using System.Xml.Linq;
using EastLap.Core;
using EastLap.Kinematics;
using EastLap.Model;

namespace EastLap.IO
{
    public static class DaveLap
    {
        static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
        static string N(double d) => VecExpr.Num(d);

        // ------------------------------------------------------------------ vehicle .xml
        static readonly string[] Scalars = { "M", "driven_wheels", "factor_drive", "factor_aero", "r_tyre", "mu_x", "sens_x", "Nx", "mu_y", "sens_y", "Ny", "Cl", "Cd", "Cr", "A", "rho", "bias", "d_disc_front", "d_disc_rear", "h_pad_front", "h_pad_rear", "mu_pad_front", "mu_pad_rear", "a_pist_front", "a_pist_rear" };
        static readonly string[] AfterDrive = { "DriveRatio", "DriveEfficiency", "RPMLimit" };
        static readonly string[] Tail = { "CSf", "CSr", "FzLiftThreshold", "WheelBaseM", "RackGain", "MaxRackTravel", "FrontTrackM" };

        static (double[] k, double[] v) Dict(XElement e)
        {
            if (e == null) return (new double[0], new double[0]);
            var items = e.Elements().Where(x => x.Name.LocalName == "item").ToList();
            var k = items.Select(it => Fmt.Parse(it.Elements().First(x => x.Name.LocalName == "key").Value)).ToArray();
            var v = items.Select(it => Fmt.Parse(it.Elements().First(x => x.Name.LocalName == "value").Value)).ToArray();
            return (k, v);
        }
        static XElement Kid(XElement e, string n) => e?.Elements().FirstOrDefault(x => x.Name.LocalName == n);

        public static void ReadVehicleXml(string xml, Vehicle v)
        {
            var root = XDocument.Parse(xml).Root;
            if (root.Name.LocalName != "Vehicle") throw new FormatException("Not a DaveLap Vehicle file.");
            v.Name = Kid(root, "Name")?.Value?.Trim() ?? v.Name;
            Func<string, double> g = k => { var e = Kid(root, k); return e == null ? double.NaN : Fmt.Parse(e.Value); };
            foreach (var k in Scalars.Concat(AfterDrive).Concat(Tail)) { double x = g(k); if (Stats.Finite(x)) v.DaveLapExtra[k] = x; }
            double A = g("A"); if (!Stats.Finite(A)) A = 1;
            if (Stats.Finite(g("Cl"))) v.Aero.ClA = -g("Cl") * A;
            if (Stats.Finite(g("Cd"))) v.Aero.CdA = -g("Cd") * A;
            if (Stats.Finite(g("rho"))) v.Aero.Rho = g("rho");
            if (Stats.Finite(g("factor_aero"))) v.Aero.FrontShare = 1 - g("factor_aero");
            // the file's own aero coefficients: use them (any CFD package stays in the list, inactive)
            if (Stats.Finite(g("Cl")) || Stats.Finite(g("Cd"))) v.Aero.ActivePackage = "";
            if (Stats.Finite(g("bias"))) v.Brakes.BiasFront = g("bias");
            if (Stats.Finite(g("d_disc_front"))) v.Brakes.DiscFront = g("d_disc_front");
            if (Stats.Finite(g("d_disc_rear"))) v.Brakes.DiscRear = g("d_disc_rear");
            if (Stats.Finite(g("h_pad_front"))) v.Brakes.PadHeightFront = g("h_pad_front");
            if (Stats.Finite(g("h_pad_rear"))) v.Brakes.PadHeightRear = g("h_pad_rear");
            if (Stats.Finite(g("mu_pad_front"))) v.Brakes.PadMuFront = g("mu_pad_front");
            if (Stats.Finite(g("mu_pad_rear"))) v.Brakes.PadMuRear = g("mu_pad_rear");
            if (Stats.Finite(g("a_pist_front"))) v.Brakes.PistonAreaFront = g("a_pist_front");
            if (Stats.Finite(g("a_pist_rear"))) v.Brakes.PistonAreaRear = g("a_pist_rear");
            if (Stats.Finite(g("Cr"))) v.Tyres.RollingResistance = Math.Abs(g("Cr"));
            var mt = Dict(Kid(root, "MotorTorque")); if (mt.k.Length >= 2) { v.Powertrain.TorqueRpm = mt.k; v.Powertrain.TorqueNm = mt.v; }
            var s6 = Dict(Kid(root, "MotorS6Torque")); if (s6.k.Length >= 2) { v.Powertrain.S6Rpm = s6.k; v.Powertrain.S6Nm = s6.v; }
            if (Kid(root, "MotorTorqueFromS6") != null) v.Powertrain.TorqueFromS6 = Kid(root, "MotorTorqueFromS6").Value.Trim() == "true";
            if (Stats.Finite(g("MotorTorqueLimit"))) v.Powertrain.MotorTorqueLimit = g("MotorTorqueLimit");
            if (Stats.Finite(g("PowerBiasRear"))) v.Powertrain.PowerBiasRear = g("PowerBiasRear");
            if (Stats.Finite(g("DriveRatio"))) v.Powertrain.Ratio = g("DriveRatio");
            if (Stats.Finite(g("DriveEfficiency"))) v.Powertrain.Efficiency = g("DriveEfficiency");
            if (Stats.Finite(g("RPMLimit"))) v.Powertrain.RpmLimit = g("RPMLimit");
            if (Stats.Finite(g("driven_wheels")) && g("driven_wheels") >= 4) { v.Powertrain.Layout = DriveLayout.AllWheelDrive; v.Powertrain.Motors = 4; }
            var pt = Kid(root, "powertrain");
            if (pt != null)
            {
                Func<string, double> p = k => { var e = Kid(pt, k); return e == null ? double.NaN : Fmt.Parse(e.Value); };
                var P = v.Powertrain;
                if (Stats.Finite(p("kv"))) P.Kv = p("kv"); if (Stats.Finite(p("kt"))) P.Kt = p("kt");
                if (Stats.Finite(p("winding_r_phase_phase"))) P.WindingR = p("winding_r_phase_phase"); if (Stats.Finite(p("n_phases"))) P.Phases = (int)p("n_phases");
                if (Stats.Finite(p("inverter_loss_percentage"))) P.InverterLoss = p("inverter_loss_percentage"); if (Stats.Finite(p("n_motors"))) P.Motors = (int)p("n_motors");
                Func<string, bool?> b = k => { var e = Kid(pt, k); return e == null ? (bool?)null : e.Value.Trim() == "true"; };
                if (Stats.Finite(p("winding_temperature"))) P.WindingTempC = p("winding_temperature"); if (Stats.Finite(p("winding_alpha"))) P.WindingAlpha = p("winding_alpha");
                if (Stats.Finite(p("regen_torque"))) P.RegenTorque = p("regen_torque"); if (Stats.Finite(p("regen_min_rpm"))) P.RegenMinRpm = p("regen_min_rpm");
                if (Stats.Finite(p("pole_pairs"))) P.PolePairs = (int)p("pole_pairs"); if (Stats.Finite(p("phase_inductance"))) P.PhaseInductance = p("phase_inductance");
                if (Stats.Finite(p("modulation_limit"))) P.ModulationLimit = p("modulation_limit"); if (b("fw_hold_when_coasting").HasValue) P.FwHoldWhenCoasting = b("fw_hold_when_coasting").Value;
                if (Stats.Finite(p("max_phase_current"))) P.MaxPhaseCurrent = p("max_phase_current"); if (Stats.Finite(p("max_power"))) P.MaxMotorPower = p("max_power");
                if (Stats.Finite(p("max_dc_current"))) P.MaxDcCurrent = p("max_dc_current");
                // DaveLap3D envelope_soc 0 = the initial SoC of the run
                if (Stats.Finite(p("envelope_soc"))) { P.EnvelopeSoc = p("envelope_soc") > 0 ? p("envelope_soc") : 0.98; if (p("envelope_soc") <= 0) v.DaveLapExtra["envelope_soc_initial"] = 1; else v.DaveLapExtra.Remove("envelope_soc_initial"); }
                if (b("drag_in_solve").HasValue) P.MotorDragInSolve = b("drag_in_solve").Value;
                var sl = Dict(Kid(pt, "spin_loss_lookup")); if (sl.k.Length >= 2) { P.SpinLossRpm = sl.k; P.SpinLossW = sl.v; }
                if (Stats.Finite(p("cell_r"))) P.CellR = p("cell_r"); if (Stats.Finite(p("n_p"))) P.Np = (int)p("n_p"); if (Stats.Finite(p("n_s"))) P.Ns = (int)p("n_s"); if (Stats.Finite(p("cell_ah"))) P.CellAh = p("cell_ah");
                var rl = Dict(Kid(pt, "motor_rotloss_lookup")); if (rl.k.Length >= 2) { P.RotLossRpm = rl.k; P.RotLossW = rl.v; }
                var soc = Dict(Kid(pt, "cell_v_soc_lookup"));
                if (soc.k.Length >= 2) { var idx = Enumerable.Range(0, soc.k.Length).OrderBy(i => soc.k[i]).ToArray(); P.SocX = idx.Select(i => soc.k[i]).ToArray(); P.SocV = idx.Select(i => soc.v[i]).ToArray(); }
            }
            if (Stats.Finite(g("RackGain"))) v.Steering.RackGain = g("RackGain");
            if (Stats.Finite(g("MaxRackTravel"))) v.Steering.MaxRackTravel = Math.Min(g("MaxRackTravel"), 60);
            if (Stats.Finite(g("CSf"))) v.Steering.CSf = g("CSf"); if (Stats.Finite(g("CSr"))) v.Steering.CSr = g("CSr");
        }

        static string DictXml(double[] k, double[] v, string ind)
        {
            var sb = new StringBuilder(); string i1 = ind + "  ", i2 = i1 + "  ", i3 = i2 + "  ";
            for (int i = 0; i < k.Length; i++)
                sb.Append($"{i1}<item>\r\n{i2}<key>\r\n{i3}<double>{N(k[i])}</double>\r\n{i2}</key>\r\n{i2}<value>\r\n{i3}<double>{N(v[i])}</double>\r\n{i2}</value>\r\n{i1}</item>\r\n");
            return sb.ToString();
        }

        public static string WriteVehicleXml(Vehicle v)
        {
            var d = VehicleDerived.Compute(v);
            var x = new Dictionary<string, double>(v.DaveLapExtra);
            double A = x.ContainsKey("A") && x["A"] > 0 ? x["A"] : 1.0;
            Func<double, double> g12 = q => double.Parse(q.ToString("G12", Inv), Inv); // derived values: no float noise in the file
            x["M"] = g12(d.TotalMass); x["driven_wheels"] = v.Powertrain.Layout == DriveLayout.AllWheelDrive ? 4 : 2; x["factor_drive"] = g12(d.RearWeightFraction); x["factor_aero"] = g12(d.AeroRearFraction);
            { var an = v.Aero.Nominal(1 - d.AeroRearFraction); x["Cl"] = -an.ClA / A; x["Cd"] = -an.CdA / A; } x["A"] = A; x["rho"] = v.Aero.Rho; x["Cr"] = -Math.Abs(v.Tyres.RollingResistance);
            x["bias"] = v.Brakes.BiasFront; x["d_disc_front"] = v.Brakes.DiscFront; x["d_disc_rear"] = v.Brakes.DiscRear; x["h_pad_front"] = v.Brakes.PadHeightFront; x["h_pad_rear"] = v.Brakes.PadHeightRear;
            x["mu_pad_front"] = v.Brakes.PadMuFront; x["mu_pad_rear"] = v.Brakes.PadMuRear; x["a_pist_front"] = v.Brakes.PistonAreaFront; x["a_pist_rear"] = v.Brakes.PistonAreaRear;
            x["DriveRatio"] = v.Powertrain.Ratio; x["DriveEfficiency"] = v.Powertrain.Efficiency; x["RPMLimit"] = v.Powertrain.RpmLimit;
            x["CSf"] = v.Steering.CSf; x["CSr"] = v.Steering.CSr; x["RackGain"] = v.Steering.RackGain; x["MaxRackTravel"] = v.Steering.MaxRackTravel;
            x["WheelBaseM"] = g12(d.WheelbaseMm / 1000); x["FrontTrackM"] = g12(d.FrontTrackMm / 1000);
            if (!x.ContainsKey("r_tyre")) x["r_tyre"] = v.Front.P("wheelc", true).Z / 1000;
            foreach (var k in new[] { "mu_x", "mu_y" }) if (!x.ContainsKey(k)) x[k] = 1.4;
            foreach (var k in new[] { "sens_x", "sens_y" }) if (!x.ContainsKey(k)) x[k] = 0;
            foreach (var k in new[] { "Nx", "Ny" }) if (!x.ContainsKey(k)) x[k] = 200;
            if (!x.ContainsKey("FzLiftThreshold")) x["FzLiftThreshold"] = 5;
            var sb = new StringBuilder("<?xml version=\"1.0\" encoding=\"utf-8\"?>\r\n<Vehicle xmlns:xsi=\"http://www.w3.org/2001/XMLSchema-instance\" xmlns:xsd=\"http://www.w3.org/2001/XMLSchema\">\r\n");
            sb.Append($"  <Name>{Esc(v.Name)}</Name>\r\n");
            foreach (var k in Scalars) sb.Append($"  <{k}>{N(x.TryGetValue(k, out var a) ? a : 0)}</{k}>\r\n");
            var P = v.Powertrain;
            sb.Append("  <MotorTorque>\r\n" + DictXml(P.TorqueRpm, P.TorqueNm, "  ") + "  </MotorTorque>\r\n");
            sb.Append($"  <MotorTorqueFromS6>{(P.TorqueFromS6 ? "true" : "false")}</MotorTorqueFromS6>\r\n");
            sb.Append("  <MotorS6Torque>\r\n" + DictXml(P.S6Rpm, P.S6Nm, "  ") + "  </MotorS6Torque>\r\n");
            sb.Append($"  <MotorTorqueLimit>{N(P.MotorTorqueLimit)}</MotorTorqueLimit>\r\n");
            foreach (var k in AfterDrive) sb.Append($"  <{k}>{N(x[k])}</{k}>\r\n");
            sb.Append("  <powertrain>\r\n");
            sb.Append($"    <kv>{N(P.Kv)}</kv>\r\n    <kt>{N(P.Kt)}</kt>\r\n    <winding_r_phase_phase>{N(P.WindingR)}</winding_r_phase_phase>\r\n    <winding_temperature>{N(P.WindingTempC)}</winding_temperature>\r\n    <winding_alpha>{N(P.WindingAlpha)}</winding_alpha>\r\n    <n_phases>{P.Phases}</n_phases>\r\n");
            sb.Append("    <motor_rotloss_lookup>\r\n" + DictXml(P.RotLossRpm, P.RotLossW, "    ") + "    </motor_rotloss_lookup>\r\n");
            sb.Append($"    <inverter_loss_percentage>{N(P.InverterLoss)}</inverter_loss_percentage>\r\n    <n_motors>{P.Motors}</n_motors>\r\n");
            sb.Append($"    <regen_torque>{N(P.RegenTorque)}</regen_torque>\r\n    <regen_min_rpm>{N(P.RegenMinRpm)}</regen_min_rpm>\r\n    <pole_pairs>{P.PolePairs}</pole_pairs>\r\n    <phase_inductance>{N(P.PhaseInductance)}</phase_inductance>\r\n");
            sb.Append($"    <modulation_limit>{N(P.ModulationLimit)}</modulation_limit>\r\n    <fw_hold_when_coasting>{(P.FwHoldWhenCoasting ? "true" : "false")}</fw_hold_when_coasting>\r\n");
            sb.Append($"    <max_phase_current>{N(P.MaxPhaseCurrent)}</max_phase_current>\r\n    <max_power>{N(P.MaxMotorPower)}</max_power>\r\n    <max_dc_current>{N(P.MaxDcCurrent)}</max_dc_current>\r\n");
            bool socInitial = v.DaveLapExtra.ContainsKey("envelope_soc_initial") && Math.Abs(P.EnvelopeSoc - 0.98) < 1e-12; // DaveLap3D: 0 = the run's initial SoC
            sb.Append($"    <envelope_soc>{(socInitial ? "0" : N(P.EnvelopeSoc))}</envelope_soc>\r\n    <drag_in_solve>{(P.MotorDragInSolve ? "true" : "false")}</drag_in_solve>\r\n");
            sb.Append("    <spin_loss_lookup>\r\n" + DictXml(P.SpinLossRpm ?? new double[0], P.SpinLossW ?? new double[0], "    ") + "    </spin_loss_lookup>\r\n");
            sb.Append($"    <cell_r>{N(P.CellR)}</cell_r>\r\n    <n_p>{P.Np}</n_p>\r\n    <n_s>{P.Ns}</n_s>\r\n    <cell_ah>{N(P.CellAh)}</cell_ah>\r\n");
            var desc = Enumerable.Range(0, P.SocX.Length).OrderByDescending(i => P.SocX[i]).ToArray();
            sb.Append("    <cell_v_soc_lookup>\r\n" + DictXml(desc.Select(i => P.SocX[i]).ToArray(), desc.Select(i => P.SocV[i]).ToArray(), "    ") + "    </cell_v_soc_lookup>\r\n");
            sb.Append("  </powertrain>\r\n");
            sb.Append($"  <PowerBiasRear>{N(P.PowerBiasRear)}</PowerBiasRear>\r\n");
            foreach (var k in Tail) sb.Append($"  <{k}>{N(x[k])}</{k}>\r\n");
            sb.Append("</Vehicle>");
            return sb.ToString();
        }

        // ------------------------------------------------------------------ .vehicledef.xml import
        public static void ReadDefinitionXml(string xml, Vehicle v, List<string> notes)
        {
            var root = XDocument.Parse(xml).Root;
            if (root.Name.LocalName != "VehicleDefinition") throw new FormatException("Not a DaveLap VehicleDefinition file.");
            var exprs = new Dictionary<string, string>();
            foreach (var n in Kid(root, "Nodes").Elements()) exprs[(string)n.Attribute("name")] = (string)n.Attribute("expr");
            var pos = new Dictionary<string, Vec3>();
            Func<string, Vec3?> look = null; var resolving = new HashSet<string>();
            look = name =>
            {
                if (pos.TryGetValue(name, out var p)) return p;
                if (!exprs.TryGetValue(name, out var e) || !resolving.Add(name)) return null;
                Vec3 r; if (!VecExpr.TryEval(e, look, out r)) return null;
                pos[name] = r; resolving.Remove(name); return r;
            };
            foreach (var k in exprs.Keys.ToList()) look(k);
            var bodies = Kid(root, "Bodies").Elements().Select(b => new
            {
                Name = (string)b.Attribute("name"), Mass = Fmt.Parse((string)b.Attribute("mass"), 0), Origin = (string)b.Attribute("origin") ?? "",
                Nodes = Kid(b, "Nodes")?.Elements().Select(x => (string)x.Attribute("name")).ToList() ?? new List<string>()
            }).ToList();
            var springs = Kid(root, "Springs")?.Elements().ToList() ?? new List<XElement>();
            if (!string.IsNullOrEmpty((string)root.Attribute("name"))) v.Name = (string)root.Attribute("name");
            if (pos.ContainsKey("cog")) v.ChassisCoG = pos["cog"]; if (pos.ContainsKey("cop")) v.CoP = pos["cop"];
            var ch = bodies.FirstOrDefault(b => b.Name == "chassis"); if (ch != null) { v.ChassisMass = ch.Mass; v.Lumps.Clear(); }
            var rack = bodies.FirstOrDefault(b => b.Name == "steering_rack"); if (rack != null) v.RackMass = rack.Mass;
            foreach (var axle in new[] { "front", "rear" })
            {
                var ax = v.Axle(axle); var L = ax.Layout;
                string pre = axle + "_left_";
                L.Rod = pos.ContainsKey(pre + "pullrodwheelend") ? RodType.Pullrod : RodType.Pushrod;
                L.Toe = pos.ContainsKey(pre + "inboardsteeringjoint") ? ToeLink.Steering : ToeLink.TieRod;
                L.Springs = pos.ContainsKey(pre + "springrocker") ? SpringLayout.Corner : SpringLayout.HeaveRoll;
                string rodW = pre + L.RodWord + "wheelend";
                var holder = bodies.FirstOrDefault(b => b.Nodes.Contains(rodW) && (b.Name.EndsWith("wishbone") || b.Name.EndsWith("upright")));
                L.RodOn = holder == null ? RodMount.UpperWishbone : holder.Name.EndsWith("lowerwishbone") ? RodMount.LowerWishbone : holder.Name.EndsWith("upright") ? RodMount.Upright : RodMount.UpperWishbone;
                ax.Points.Clear();
                foreach (var role in Template.Roles)
                {
                    if (!role.Active(L)) continue;
                    string nl = $"{axle}_left_{role.Node(L)}", nr = $"{axle}_right_{role.Node(L)}";
                    if (!pos.ContainsKey(nl) && !pos.ContainsKey(nr)) { notes?.Add($"{axle}: node {nl} not found"); continue; }
                    var pl = pos.ContainsKey(nl) ? pos[nl] : pos[nr].MirrorY(); var pr = pos.ContainsKey(nr) ? pos[nr] : pl.MirrorY();
                    bool mir = Vec3.Dist(pr, pl.MirrorY()) < 1e-6;
                    ax.Points[role.Key] = new PointPair { L = pl, R = pr, Mirror = mir };
                }
                ax.Masses.Clear();
                foreach (var mr in Template.MassRoles)
                {
                    var bl = bodies.FirstOrDefault(b => b.Name == $"{axle}_left_{mr.Body(L)}"); var br = bodies.FirstOrDefault(b => b.Name == $"{axle}_right_{mr.Body(L)}");
                    if (bl == null && br == null) continue;
                    var mp = new MassPair { L = bl?.Mass ?? br.Mass, R = br?.Mass ?? bl.Mass };
                    mp.Mirror = Math.Abs(mp.L - mp.R) < 1e-9;
                    // keep non-default reference points
                    string defL = DefaultOriginExpr(axle, "left", mr.Key, L), defR = DefaultOriginExpr(axle, "right", mr.Key, L);
                    if (bl != null && !SameOrigin(bl.Origin, defL, look)) { mp.OriginL = bl.Origin; mp.OriginMirror = false; }
                    if (br != null && !SameOrigin(br.Origin, defR, look)) { mp.OriginR = br.Origin; mp.OriginMirror = false; }
                    if (string.IsNullOrEmpty(mp.OriginL) && string.IsNullOrEmpty(mp.OriginR)) mp.OriginMirror = true;
                    ax.Masses[mr.Key] = mp;
                }
                var sp = v.Springs(axle);
                foreach (var s in springs)
                {
                    string nm = (string)s.Attribute("name") ?? ""; double k = Fmt.Parse((string)s.Attribute("k"), double.NaN);
                    if (!Stats.Finite(k)) continue;
                    if (nm == axle + "_heave") sp.HeaveK = k; else if (nm == axle + "_roll") sp.RollK = k;
                    else if (nm.StartsWith(axle + "_") && nm.EndsWith("_spring")) sp.CornerK = k;
                }
            }
            var cpf = Kid(Kid(root, "Constraints"), "ContactPatchFixity");
            if (cpf != null) { double pb = Fmt.Parse((string)cpf.Attribute("powerBiasRear"), 1); v.Powertrain.PowerBiasRear = pb; if (pb > 0.999) v.Powertrain.Layout = DriveLayout.RearWheelDrive; else if (pb < 0.001) v.Powertrain.Layout = DriveLayout.FrontWheelDrive; else v.Powertrain.Layout = DriveLayout.AllWheelDrive; }
            // motors: corners with real motor mass carry drive
            if (v.Front.Masses.TryGetValue("motor", out var fm) && fm.L < 0.05 && v.Powertrain.Layout != DriveLayout.FrontWheelDrive) v.Powertrain.Layout = v.Powertrain.PowerBiasRear >= 0.999 ? DriveLayout.RearWheelDrive : v.Powertrain.Layout;
        }

        static string DefaultOriginExpr(string axle, string side, string key, AxleLayout L)
            => System.Text.RegularExpressions.Regex.Replace(Template.DefaultOrigin[key], @"\{(\w+)\}", m => $"{axle}_{side}_{Template.Role(m.Groups[1].Value).Node(L)}");
        static bool SameOrigin(string a, string b, Func<string, Vec3?> look)
        {
            if (string.IsNullOrWhiteSpace(a)) return true;
            if (a.Replace(" ", "") == b.Replace(" ", "")) return true;
            Vec3 va, vb; return VecExpr.TryEval(a, look, out va) && VecExpr.TryEval(b, look, out vb) && Vec3.Dist(va, vb) < 1e-6;
        }

        // ------------------------------------------------------------------ .vehicledef.xml export (template topology)
        static string At(string k, string v) => $" {k}=\"{Esc(v)}\"";
        static string Esc(string s) => (s ?? "").Replace("&", "&amp;").Replace("<", "&lt;").Replace(">", "&gt;").Replace("\"", "&quot;");

        public static string WriteDefinitionXml(Vehicle v, double stabK = 1e5)
        {
            var d = VehicleDerived.Compute(v);
            var sb = new StringBuilder();
            string lit(Vec3 p) => VecExpr.Literal(p);
            var steer = v.Front.Layout.Toe == ToeLink.Steering ? "front" : v.Rear.Layout.Toe == ToeLink.Steering ? "rear" : null;
            sb.Append("<?xml version=\"1.0\" encoding=\"utf-8\"?>\n\n<VehicleDefinition xmlns=\"urn:davelap3d:vehicle-definition:1\"" + At("version", "1") + At("name", v.Name) + At("lengthUnits", "mm") + At("massUnits", "kg") + At("centerOfMoment", lit(new Vec3(v.CombinedChassis().cog.X, v.CombinedChassis().cog.Y, 0))) + ">\n\n");
            sb.Append($"  <Provenance{At("sourceAssembly", "")}{At("exportedBy", AppInfo.Name)}{At("exportedUtc", DateTime.UtcNow.ToString("o"))}{At("toolVersion", AppInfo.Version)} />\n\n");
            sb.Append("  <Nodes>\n");
            void node(string n, string e) => sb.Append("    <Node" + At("name", n) + At("expr", e) + " />\n");
            node("cog", lit(v.CombinedChassis().cog)); node("cop", lit(v.CoP));
            var corners = new List<(string axle, string side)>();
            foreach (var a in Template.Axles) foreach (var s in Template.Sides) corners.Add((a, s));
            foreach (var (a, s) in corners)
            {
                var ax = v.Axle(a);
                foreach (var rk in Template.NodeOrder)
                {
                    var role = Template.Role(rk); if (!role.Active(ax.Layout) || !ax.Has(rk)) continue;
                    node(ax.NodeName(s, rk), lit(ax.P(rk, s == "left")));
                }
            }
            string rackMid = steer != null ? $"0.5 * ({steer}_right_inboardsteeringjoint + {steer}_left_inboardsteeringjoint)" : null;
            if (steer != null) node("steering_rack_center", rackMid);
            sb.Append("  </Nodes>\n\n  <Bodies>\n");
            void body(string name, double mass, string type, string origin, IEnumerable<string> nodes, string xLocal = "(1, 0, 0)", string yLocal = "(0, 1, 0)")
            {
                sb.Append("    <Body" + At("name", name) + At("mass", N(mass)) + At("type", type) + "\n          " + At("origin", origin).Substring(1) + "\n          " + At("xLocal", xLocal).Substring(1) + "\n          " + At("yLocal", yLocal).Substring(1) + ">\n      <Nodes>\n");
                foreach (var n in nodes) sb.Append("        <Node" + At("name", n) + " />\n");
                sb.Append("      </Nodes>\n    </Body>\n");
            }
            var chassisNodes = new List<string> { "cog", "cop" };
            foreach (var (a, s) in corners)
            {
                var ax = v.Axle(a); Func<string, string> n = rk => ax.NodeName(s, rk);
                if (ax.Layout.Toe != ToeLink.Steering) chassisNodes.Add(n("toe_i"));
                chassisNodes.AddRange(new[] { n("lwb_f"), n("lwb_r"), n("uwb_f"), n("uwb_r"), n("rk_f"), n("rk_r") });
                if (ax.Layout.Springs == SpringLayout.Corner) chassisNodes.Add(n("spr_c"));
            }
            if (steer != null) chassisNodes.Add("steering_rack_center");
            body("chassis", v.CombinedChassis().mass, "CHASSIS", "cog", chassisNodes);
            if (steer != null) body("steering_rack", v.RackMass, "STEERINGRACK", rackMid, new[] { $"{steer}_right_inboardsteeringjoint", "steering_rack_center", $"{steer}_left_inboardsteeringjoint" });
            var cons = new StringBuilder(); var springs = new StringBuilder();
            const string pad = "\n              ";
            void con(string kind, string name, params (string k, string v)[] f) { cons.Append("    <" + kind + At("name", name)); foreach (var (k, val) in f) cons.Append(pad + At(k, val).Substring(1)); cons.Append(" />\n"); }
            void sph(string name, string ba, string na, string bb, string nb) => con("SphericalJoint", name, ("bodyA", ba), ("nodeA", na), ("bodyB", bb), ("nodeB", nb));
            foreach (var (a, s) in corners)
            {
                var ax = v.Axle(a); var L = ax.Layout; string c = $"{a}_{s}"; Func<string, string> n = rk => ax.NodeName(s, rk);
                Func<string, double> m = k => ax.Masses.TryGetValue(k, out var mp) ? (s == "left" ? mp.L : mp.Right) : 0;
                Func<string, string> O = k =>
                {
                    ax.Masses.TryGetValue(k, out var mp); string t = mp == null ? "" : (s == "left" || mp.OriginMirror ? mp.OriginL : mp.OriginR);
                    if (!string.IsNullOrWhiteSpace(t)) { var p = d.PartOrigin(ax, s, k); return lit(p); }
                    return DefaultOriginExpr(a, s, k, L);
                };
                string B(string k) => k == "toe" ? $"{c}_{L.ToeWord}" : k == "rod" ? $"{c}_{L.RodWord}" : $"{c}_{Template.MassRoles.First(r => r.Key == k).Body(L)}";
                string rodTarget = L.RodOn == RodMount.LowerWishbone ? "lwb" : L.RodOn == RodMount.Upright ? "upright" : "uwb";
                Func<string, List<string>, List<string>> withRod = (key, list) => { if (rodTarget == key) list.Add(n("rod_w")); return list; };
                var rockerNodes = new List<string> { n("rk_f"), n("rk_r"), n("rod_r") };
                if (L.Springs == SpringLayout.Corner) rockerNodes.Add(n("spr_r")); else { rockerNodes.Add(n("heave")); rockerNodes.Add(n("roll")); }
                // wheel-group local axes as DaveLap3D's builder writes them: x along the rotor-pad line pointing forwards, y along the bearing axis pointing left
                bool padAhead = ax.P("pad", s == "left").X >= ax.P("rotor", s == "left").X, outLeft = ax.P("brg_o", s == "left").Y >= ax.P("brg_i", s == "left").Y;
                string xl = padAhead ? $"{n("pad")} - {n("rotor")}" : $"{n("rotor")} - {n("pad")}", yl = outLeft ? $"{n("brg_o")} - {n("brg_i")}" : $"{n("brg_i")} - {n("brg_o")}";
                if (!ax.Has("pad") || !ax.Has("rotor") || !ax.Has("brg_o") || !ax.Has("brg_i")) { xl = "(1, 0, 0)"; yl = "(0, 1, 0)"; }
                body(B("hub"), m("hub"), "WHEELHUB", O("hub"), new[] { n("contact"), n("rotor"), n("brg_o"), n("brg_i"), n("motor") }, xl, yl);
                body(B("rotor"), m("rotor"), "ROTOR", O("rotor"), new[] { n("rotor"), n("pad") }, xl, yl);
                body(B("cal"), m("cal"), "CALLIPER", O("cal"), new[] { n("pad"), n("cal_b") }, xl, yl);
                body(B("motor"), Math.Max(m("motor"), 0.001), "MOTOR", O("motor"), new[] { n("motor"), n("mot_b") }, xl, yl);
                body(B("uwb"), m("uwb"), "WISHBONE", O("uwb"), withRod("uwb", new List<string> { n("uwb_f"), n("uwb_o"), n("uwb_r") }));
                body(B("lwb"), m("lwb"), "WISHBONE", O("lwb"), withRod("lwb", new List<string> { n("lwb_f"), n("lwb_o"), n("lwb_r") }));
                body(B("toe"), m("toe"), "ROD", O("toe"), new[] { n("toe_i"), n("toe_o") });
                body(B("rod"), m("rod"), "ROD", O("rod"), new[] { n("rod_r"), n("rod_w") });
                body(B("upright"), m("upright"), "UPRIGHT", O("upright"), withRod("upright", new List<string> { n("brg_o"), n("brg_i"), n("cal_b"), n("mot_b"), n("uwb_o"), n("lwb_o"), n("toe_o") }), xl, yl);
                body(B("rocker"), m("rocker"), "ROCKER", O("rocker"), rockerNodes);
                string toe = L.ToeWord, rod = L.RodWord, tgtWord = L.RodOn == RodMount.LowerWishbone ? "lowerwishbone" : L.RodOn == RodMount.Upright ? "upright" : "upperwishbone";
                con("BrakeMotorPair", $"{c}_brakemotorpair", ("shaft", B("hub")), ("shaftNodeA", n("rotor")), ("shaftNodeB", n("motor")), ("brakeRotor", B("rotor")), ("brakeRotorNode", n("rotor")), ("motor", B("motor")), ("motorNode", n("motor")), ("directionOfTravel", "(1, 0, 0)"), ("isForceShaftSide", "false"));
                con("SelfAligningBearingPair", $"{c}_bearingpair", ("shaft", B("hub")), ("shaftNodeA", n("brg_o")), ("shaftNodeB", n("brg_i")), ("bearingA", B("upright")), ("bearingNodeA", n("brg_o")), ("bearingB", B("upright")), ("bearingNodeB", n("brg_i")), ("isShaftStepInside", "true"), ("isForceShaftSide", "false"));
                con("BrakePad", $"{c}_rotorcalliper", ("rotor", B("rotor")), ("rotorNode", n("pad")), ("rotorCenter", n("rotor")), ("pad", B("cal")), ("padNode", n("pad")), ("shaftAxis", $"{n("brg_i")} - {n("brg_o")}"));
                con("FixedJoint", $"{c}_calliperupright", ("bodyA", B("cal")), ("nodeA", n("cal_b")), ("bodyB", B("upright")), ("nodeB", n("cal_b")));
                con("FixedJoint", $"{c}_motorupright", ("bodyA", B("motor")), ("nodeA", n("mot_b")), ("bodyB", B("upright")), ("nodeB", n("mot_b")));
                sph($"{c}_upperwishboneupright", B("uwb"), n("uwb_o"), B("upright"), n("uwb_o"));
                sph($"{c}_lowerwishboneupright", B("lwb"), n("lwb_o"), B("upright"), n("lwb_o"));
                sph($"{c}_{toe}upright", B("toe"), n("toe_o"), B("upright"), n("toe_o"));
                sph($"{c}_upperwishbonechassisfront", B("uwb"), n("uwb_f"), "chassis", n("uwb_f"));
                sph($"{c}_upperwishbonechassisrear", B("uwb"), n("uwb_r"), "chassis", n("uwb_r"));
                sph($"{c}_lowerwishbonechassisfront", B("lwb"), n("lwb_f"), "chassis", n("lwb_f"));
                sph($"{c}_lowerwishbonechassisrear", B("lwb"), n("lwb_r"), "chassis", n("lwb_r"));
                if (L.Toe == ToeLink.Steering) sph($"{c}_steeringrack", B("toe"), n("toe_i"), a == steer ? "steering_rack" : "chassis", n("toe_i"));
                else sph($"{c}_tierodchassis", B("toe"), n("toe_i"), "chassis", n("toe_i"));
                con("AxialRotationStabilizer", $"{c}_{toe}stabilizer", ("body", B("toe")), ("nodeA", n("toe_i")), ("nodeB", n("toe_o")), ("stiffness", N(stabK)));
                con("AxialRotationStabilizer", $"{c}_{rod}stabilizer", ("body", B("rod")), ("nodeA", n("rod_r")), ("nodeB", n("rod_w")), ("stiffness", N(stabK)));
                sph($"{c}_{rod}rocker", B("rod"), n("rod_r"), B("rocker"), n("rod_r"));
                sph($"{c}_{rod}{tgtWord}", B("rod"), n("rod_w"), B(rodTarget), n("rod_w"));
                con("SelfAligningBearingPair", $"{c}_rockerbearingpair", ("shaft", B("rocker")), ("shaftNodeA", n("rk_f")), ("shaftNodeB", n("rk_r")), ("bearingA", "chassis"), ("bearingNodeA", n("rk_f")), ("bearingB", "chassis"), ("bearingNodeB", n("rk_r")), ("isShaftStepInside", "true"), ("isForceShaftSide", "true"));
            }
            double powerRear = v.Powertrain.Layout == DriveLayout.RearWheelDrive ? 1 : v.Powertrain.Layout == DriveLayout.FrontWheelDrive ? 0 : v.Powertrain.PowerBiasRear;
            cons.Append("    <ContactPatchFixity" + At("name", "ground"));
            foreach (var (k, val) in new[] { ("frontLeft", "front_left_wheelandhub"), ("frontLeftNode", "front_left_contactpatch"), ("frontRight", "front_right_wheelandhub"), ("frontRightNode", "front_right_contactpatch"), ("rearLeft", "rear_left_wheelandhub"), ("rearLeftNode", "rear_left_contactpatch"), ("rearRight", "rear_right_wheelandhub"), ("rearRightNode", "rear_right_contactpatch"), ("powerBiasRear", N(powerRear)), ("brakeBiasRear", N(1 - v.Brakes.BiasFront)) })
                cons.Append(pad + At(k, val).Substring(1));
            cons.Append(">\n      <Stiffness m00=\"1000\" m01=\"0\" m02=\"0\" m10=\"0\" m11=\"1000\" m12=\"0\" m20=\"0\" m21=\"0\" m22=\"1000\" />\n    </ContactPatchFixity>\n");
            if (steer != null) con("SteeringRack", "steeringrack", ("bodyA", "steering_rack"), ("nodeA", "steering_rack_center"), ("bodyB", "chassis"), ("nodeB", "steering_rack_center"), ("axis", $"{steer}_left_inboardsteeringjoint - {steer}_right_inboardsteeringjoint"));
            foreach (var a in Template.Axles)
            {
                var ax = v.Axle(a); var sp = v.Springs(a);
                if (ax.Layout.Springs == SpringLayout.Corner)
                    foreach (var s in Template.Sides)
                        springs.Append("    <SpringBtoB" + At("name", $"{a}_{s}_spring") + "\n                " + At("bodyA", $"{a}_{s}_rocker").Substring(1) + "\n                " + At("nodeA", ax.NodeName(s, "spr_r")).Substring(1) + "\n                " + At("bodyB", "chassis").Substring(1) + "\n                " + At("nodeB", ax.NodeName(s, "spr_c")).Substring(1) + "\n                " + At("k", N(sp.CornerK)).Substring(1) + " />\n");
                else
                    foreach (var w in new[] { "roll", "heave" })
                        springs.Append("    <SpringBtoB" + At("name", $"{a}_{w}") + "\n                " + At("bodyA", $"{a}_right_rocker").Substring(1) + "\n                " + At("nodeA", ax.NodeName("right", w)).Substring(1) + "\n                " + At("bodyB", $"{a}_left_rocker").Substring(1) + "\n                " + At("nodeB", ax.NodeName("left", w)).Substring(1) + "\n                " + At("k", N(w == "roll" ? sp.RollK : sp.HeaveK)).Substring(1) + " />\n");
            }
            sb.Append("  </Bodies>\n\n  <Constraints>\n").Append(cons).Append("  </Constraints>\n\n  <Springs>\n").Append(springs).Append("  </Springs>\n\n");
            sb.Append("  <Wiring" + At("chassisBody", "chassis") + "\n          " + At("copNode", "cop").Substring(1) + (steer != null ? "\n          " + At("rackConstraint", "steeringrack").Substring(1) : "") + ">\n    <Wheels>\n");
            foreach (var (corner, a, s) in new[] { ("RearLeft", "rear", "left"), ("RearRight", "rear", "right"), ("FrontLeft", "front", "left"), ("FrontRight", "front", "right") })
                sb.Append("      <Wheel" + At("corner", corner) + At("body", $"{a}_{s}_wheelandhub") + At("node", $"{a}_{s}_contactpatch") + " />\n");
            sb.Append("    </Wheels>\n  </Wiring>\n\n</VehicleDefinition>\n");
            return sb.ToString();
        }
    }

    public static class AppInfo
    {
        public const string Name = "EastDynamics"; public const string Version = "4.3.1";
        /// <summary>Folder for settings / results under a special folder; the first time, the data of the previous name (EastLapSim Studio) moves over.</summary>
        public static string DataDir(Environment.SpecialFolder root)
        {
            string baseDir = Environment.GetFolderPath(root), dir = System.IO.Path.Combine(baseDir, Name), old = System.IO.Path.Combine(baseDir, "EastLapSim Studio");
            try { if (!System.IO.Directory.Exists(dir) && System.IO.Directory.Exists(old)) System.IO.Directory.Move(old, dir); } catch { }
            return dir;
        }
    }
}
