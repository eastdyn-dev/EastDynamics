// EastDynamics - part loads over a run: the summary channels (members, ball joints, bearings, brake pad, calliper and motor
// mounts, rocker bearings, springs, rack, chassis pickups, stabiliser moments, residuals), each part's worst case over the
// run, and the files: DaveLap3D's force, equilibrium and results files (open them with DaveLap3D's Results Viewer next to
// the exported .vehicledef.xml) and a per-part FEA load history (body frame, one row per point).
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using EastLap.Core;
using EastLap.Dynamics;
using EastLap.Model;

namespace EastLap.Forces
{
    public static class PartLoadAnalysis
    {
        static readonly CultureInfo C = CultureInfo.InvariantCulture;
        /// <summary>Force F resolved along two directions (least squares in their plane).</summary>
        public static (double a, double b) Legs(Vec3 F, Vec3 ea, Vec3 eb)
        {
            double aa = Vec3.Dot(ea, ea), ab = Vec3.Dot(ea, eb), bb = Vec3.Dot(eb, eb), fa = Vec3.Dot(F, ea), fb = Vec3.Dot(F, eb), det = aa * bb - ab * ab;
            return Math.Abs(det) < 1e-12 ? (0, 0) : ((fa * bb - fb * ab) / det, (fb * aa - fa * ab) / det);
        }
        static string F6(double v) => double.IsNaN(v) || double.IsInfinity(v) ? "" : Math.Round(v, 6).ToString("R", C);

        /// <summary>The run's points to solve (every step-th sample).</summary>
        public static int[] Points(SimResult run, int step) { step = Math.Max(1, step); var l = new List<int>(); for (int i = 0; i < run.Length; i += step) l.Add(i); return l.ToArray(); }

        public static bool Usable(SimResult run, PartLoadModel m) => run != null && run.Length > 4 && new PartLoadModel.RunCache(run, m).Usable;

        /// <summary>Solves every step-th point of the run on all cores.</summary>
        public static PlPoint[] SolveAll(PartLoadModel m, SimResult run, int[] idx, Action<string, double> p, CancellationToken ct)
        {
            var rc = new PartLoadModel.RunCache(run, m); var pts = new PlPoint[idx.Length]; int done = 0;
            Parallel.For(0, idx.Length, new ParallelOptions { CancellationToken = ct }, k =>
            {
                pts[k] = m.Solve(m.InputFrom(run, idx[k], rc));
                int d = Interlocked.Increment(ref done); if (p != null && d % 200 == 0) p("Part loads", (double)d / idx.Length);
            });
            return pts;
        }

        /// <summary>The channels the solver reads (and the plots of a part-load result use), per corner where they end in _XX.</summary>
        public static readonly string[] InputChannels = { "time", "distance", "speed", "speed_kmh", "x", "y", "heading", "rack", "ax", "ay", "roll_rate", "pitch_rate", "yaw_rate", "yaw_accel", "heave", "roll", "pitch", "drag", "downforce", "aero_balance_front", "rack_force", "steering_wheel", "throttle", "brake",
            "front_heave_force", "front_roll_force", "rear_heave_force", "rear_roll_force", "front_left_spring_force", "front_right_spring_force", "rear_left_spring_force", "rear_right_spring_force" };
        public static readonly string[] CornerInputChannels = { "travel_", "FxBody_", "FyBody_", "Fz_", "Mz_", "Fx_", "Fy_", "drive_torque_", "brake_torque_", "wheel_speed_", "jacking_", "slip_angle_", "slip_ratio_" };

        /// <summary>The solver's input channels of the run, every step-th sample: a part-load result carries them, so the part
        /// viewer and the exports can solve any of its points again.</summary>
        public static SimResult Decimate(SimResult run, int step)
        {
            var idx = Points(run, step); var r = new SimResult { Name = run.Name, RunId = run.RunId };
            foreach (var k in InputChannels.Concat(PartLoadModel.CornerNames.SelectMany(c => CornerInputChannels.Select(p => p + c))))
            {
                var a = run[k]; if (a == null) continue; r.Ch[k] = idx.Select(i => a[i]).ToArray(); r.Units[k] = run.Units.TryGetValue(k, out var u) ? u : "";
            }
            r.Ch["point"] = idx.Select(i => (double)i).ToArray(); r.Units["point"] = "-";
            return r;
        }

        public static SimResult Analyse(PartLoadModel m, SimResult runIn, int step, Action<string, double> p, CancellationToken ct)
        {
            if (!Usable(runIn, m)) throw new InvalidOperationException("the run has no 15-DOF wheel channels (travel, tyre forces); run a 15-DOF lap or manoeuvre first");
            var run = Decimate(runIn, step); var idx = Points(run, 1); var pts = SolveAll(m, run, idx, p, ct); int n = idx.Length;
            var r = run; r.Name = runIn.Name + " part loads";
            void Ch(string k, string unit, Func<int, double> f) { var a = new double[n]; for (int i = 0; i < n; i++) a[i] = f(i); r.Ch[k] = a; r.Units[k] = unit; }
            var P = m.V; var jn = m.Joints.ToDictionary(j => j.Name);
            (Vec3 F, Vec3 M) R(int i, string name) => jn.TryGetValue(name, out var j) ? m.Reaction(pts[i], j) : (Vec3.Zero, Vec3.Zero);
            for (int c = 0; c < 4; c++)
            {
                if (m.Hub(c) < 0) continue;
                int a = c / 2; bool left = c % 2 == 0; var ax = a == 0 ? P.Front : P.Rear; string side = left ? "left" : "right", cn = PartLoadModel.CornerNames[c], pre = $"{ax.Axle}_{side}";
                Func<string, string> nd = role => ax.NodeName(side, role); var L = ax.Layout;
                double Leg(int i, string joint, string pick, string bj) { var f = R(i, joint).F; var d = (pts[i].Pos[nd(pick)] - pts[i].Pos[nd(bj)]).Normalized(); return Vec3.Dot(f, d); }
                // wishbone legs in the two-force convention (as validated against DaveLap3D): the arm's total pickup reaction resolved
                // along its two legs; the share along the pickup axis between the two pickups is not set by statics
                (double fore, double aft) Arm(int i, string jf, string jr, string pf, string pr, string bj)
                {
                    var F = R(i, pre + jf).F + R(i, pre + jr).F; var p0 = pts[i].Pos[nd(bj)];
                    return Legs(F, (pts[i].Pos[nd(pf)] - p0).Normalized(), (pts[i].Pos[nd(pr)] - p0).Normalized());
                }
                Ch("load_uwb_fore_" + cn, "N", i => Arm(i, "_upperwishbonechassisfront", "_upperwishbonechassisrear", "uwb_f", "uwb_r", "uwb_o").fore);
                Ch("load_uwb_aft_" + cn, "N", i => Arm(i, "_upperwishbonechassisfront", "_upperwishbonechassisrear", "uwb_f", "uwb_r", "uwb_o").aft);
                Ch("load_lwb_fore_" + cn, "N", i => Arm(i, "_lowerwishbonechassisfront", "_lowerwishbonechassisrear", "lwb_f", "lwb_r", "lwb_o").fore);
                Ch("load_lwb_aft_" + cn, "N", i => Arm(i, "_lowerwishbonechassisfront", "_lowerwishbonechassisrear", "lwb_f", "lwb_r", "lwb_o").aft);
                string toeJ = jn.ContainsKey(pre + "_steeringrack") ? pre + "_steeringrack" : pre + "_tierodchassis";
                Ch("load_toe_link_" + cn, "N", i => Leg(i, toeJ, "toe_i", "toe_o"));
                Ch("load_rod_" + cn, "N", i => Leg(i, $"{pre}_{L.RodWord}rocker", "rod_r", "rod_w"));
                Ch("load_upper_ball_joint_" + cn, "N", i => R(i, pre + "_upperwishboneupright").F.Norm);
                Ch("load_lower_ball_joint_" + cn, "N", i => R(i, pre + "_lowerwishboneupright").F.Norm);
                Ch("load_toe_link_ball_joint_" + cn, "N", i => R(i, $"{pre}_{L.ToeWord}upright").F.Norm);
                // hub bearings: radial and thrust (+ = towards the outboard bearing, on the hub)
                Vec3 Axis(int i) => (pts[i].Pos[nd("brg_o")] - pts[i].Pos[nd("brg_i")]).Normalized();
                Ch("bearing_outboard_radial_" + cn, "N", i => { var f = R(i, pre + "_bearingoutboard").F; var ax1 = Axis(i); return (f - ax1 * Vec3.Dot(f, ax1)).Norm; });
                Ch("bearing_inboard_radial_" + cn, "N", i => R(i, pre + "_bearinginboard").F.Norm);
                Ch("bearing_thrust_" + cn, "N", i => Vec3.Dot(R(i, pre + "_bearingoutboard").F, Axis(i)));
                if (jn.ContainsKey(pre + "_rotorcalliper"))
                {
                    Ch("pad_force_" + cn, "N", i => R(i, pre + "_rotorcalliper").F.Norm);
                    Ch("pad_torque_" + cn, "Nm", i =>
                    {
                        var f = R(i, pre + "_rotorcalliper").F; var arm = pts[i].Pos[nd("pad")] - pts[i].Pos[nd("rotor")]; var al = Axis(i); if (al.Y < 0) al = -al;
                        return -Vec3.Dot(Vec3.Cross(arm, f), al) / 1000; // + = opposing forward rolling
                    });
                    Ch("calliper_mount_force_" + cn, "N", i => R(i, pre + "_calliperupright").F.Norm);
                    Ch("calliper_mount_moment_" + cn, "Nm", i => R(i, pre + "_calliperupright").M.Norm / 1000);
                }
                if (jn.ContainsKey(pre + "_motorupright"))
                {
                    Ch("motor_mount_force_" + cn, "N", i => R(i, pre + "_motorupright").F.Norm);
                    Ch("motor_mount_moment_" + cn, "Nm", i => R(i, pre + "_motorupright").M.Norm / 1000);
                }
                Vec3 RkAxis(int i) => (pts[i].Pos[nd("rk_f")] - pts[i].Pos[nd("rk_r")]).Normalized();
                Ch("rocker_bearing_front_" + cn, "N", i => { var f = R(i, pre + "_rockerbearingfront").F; var k = RkAxis(i); return (f - k * Vec3.Dot(f, k)).Norm; });
                Ch("rocker_bearing_rear_" + cn, "N", i => R(i, pre + "_rockerbearingrear").F.Norm);
                Ch("rocker_thrust_" + cn, "N", i => Vec3.Dot(R(i, pre + "_rockerbearingfront").F, RkAxis(i)));
                // the loads on the chassis at each pickup (the opposite of the reaction on the part), global frame
                foreach (var (role, joint) in new[] { ("uwb_f", "_upperwishbonechassisfront"), ("uwb_r", "_upperwishbonechassisrear"), ("lwb_f", "_lowerwishbonechassisfront"), ("lwb_r", "_lowerwishbonechassisrear"), ("rk_f", "_rockerbearingfront"), ("rk_r", "_rockerbearingrear"), ("toe_i", "_tierodchassis") })
                {
                    if (!jn.ContainsKey(pre + joint)) continue;
                    string k = $"chassis_{role}_";
                    Ch(k + "Fx_" + cn, "N", i => -R(i, pre + joint).F.X); Ch(k + "Fy_" + cn, "N", i => -R(i, pre + joint).F.Y); Ch(k + "Fz_" + cn, "N", i => -R(i, pre + joint).F.Z);
                }
                var cornerBodies = m.Bodies.Where(b => b.Corner == c).Select(b => b.Index).ToArray();
                Ch("residual_F_" + cn, "N", i => cornerBodies.Max(b => pts[i].ResF[b].Norm));
                Ch("residual_M_" + cn, "Nm", i => cornerBodies.Max(b => pts[i].ResM[b].Norm) / 1000);
            }
            for (int k = 0; k < m.Springs.Count; k++)
            {
                int kk = k; Ch(m.Springs[k].Name + "_force", "N", i => pts[i].SpringF[kk]);
                if (m.SpringsFromEquilibrium) Ch(m.Springs[k].Name + "_force_run", "N", i => pts[i].SpringRun[kk]);
            }
            if (m.Rack >= 0)
            {
                var rj = jn["steeringrack"]; var ctA = m.M.T.C[2 * m.SteeredAxle].RackAxis;
                Ch("rack_actuation_force", "N", i => Vec3.Dot(m.Reaction(pts[i], rj).F, ctA));
                Ch("rack_mount_force", "N", i => { var f = m.Reaction(pts[i], rj).F; return (f - ctA * Vec3.Dot(f, ctA)).Norm; });
                Ch("rack_mount_moment", "Nm", i => m.Reaction(pts[i], rj).M.Norm / 1000);
                var rf = run["rack_force"]; if (rf != null) Ch("rack_force", "N", i => rf[idx[i]]);
            }
            Ch("stabiliser_moment_max", "Nm", i => pts[i].MaxStab / 1000);
            Ch("vehicle_residual_Fx", "N", i => pts[i].VehicleF.X); Ch("vehicle_residual_Fy", "N", i => pts[i].VehicleF.Y); Ch("vehicle_residual_Fz", "N", i => pts[i].VehicleF.Z);
            Ch("vehicle_residual_Mx", "Nm", i => pts[i].VehicleM.X / 1000); Ch("vehicle_residual_My", "Nm", i => pts[i].VehicleM.Y / 1000); Ch("vehicle_residual_Mz", "Nm", i => pts[i].VehicleM.Z / 1000);
            // worst cases per part and the residual summary
            double worstF = 0, worstM = 0, worstRel = 0; var table = new StringBuilder("Worst load per part over the run (node, |F|, |M|, at point):\n");
            for (int b = 0; b < m.Bodies.Count; b++)
            {
                var body = m.Bodies[b]; if (body.Ground) continue;
                double fmax = 0, mmax = 0, resB = 0; int fi = 0, fn = 0, mi = 0, mnd = 0;
                for (int i = 0; i < n; i++)
                {
                    var pt = pts[i];
                    for (int k = 0; k < body.Nodes.Count; k++)
                    {
                        double f = pt.NF[b][k].Norm, mm = pt.NM[b][k].Norm;
                        if (f > fmax) { fmax = f; fi = i; fn = k; } if (mm > mmax) { mmax = mm; mi = i; mnd = k; }
                    }
                    resB = Math.Max(resB, pt.ResF[b].Norm); worstF = Math.Max(worstF, pt.ResF[b].Norm); worstM = Math.Max(worstM, pt.ResM[b].Norm / 1000);
                }
                // the part's worst residual against the largest load it carries over the run
                if (fmax > 50) worstRel = Math.Max(worstRel, resB / fmax);
                r.Scalars["worst_F|" + body.Name] = fmax; r.Scalars["worst_F_point|" + body.Name] = fi; r.Scalars["worst_M|" + body.Name] = mmax / 1000;
                table.Append($"  {body.Name}: {body.Nodes[fn]} {fmax:F0} N at sample {fi}; {body.Nodes[mnd]} {mmax / 1000:F1} N m at sample {mi}\n");
            }
            r.Scalars["worst_residual_F"] = worstF; r.Scalars["worst_residual_M"] = worstM; r.Scalars["worst_relative_residual"] = worstRel;
            r.Scalars["points"] = n; r.Scalars["sample_step"] = Math.Max(1, step); r.Scalars["springs_from_equilibrium"] = m.SpringsFromEquilibrium ? 1 : 0;
            foreach (var key in r.Names.Where(k => k.StartsWith("load_")).ToList()) { var a = r[key]; r.Scalars["max_tension|" + key] = Math.Max(0, a.Max()); r.Scalars["max_compression|" + key] = Math.Max(0, -a.Min()); }
            r.Notes.Add($"Part loads of \"{runIn.Name}\": {m.Bodies.Count(b => !b.Ground)} parts, {m.Joints.Count} joints, every {Math.Max(1, step)} sample(s) ({n} points). DaveLap3D topology: bearing pairs, brake pad, fixed calliper and motor mounts, spherical joints, rod spin stabilisers, rack.");
            r.Notes.Add($"Equilibrium check: worst part residual {worstF:F1} N, {worstM:F2} N m ({100 * worstRel:F2} % of the largest load on that part): the run's own inconsistency (virtual-work jacking against the true linkage, numerical derivatives).");
            if (m.Problems.Count > 0) r.Notes.Add("Problems: " + string.Join("; ", m.Problems));
            r.Notes.Add(table.ToString().TrimEnd());
            r.Notes.Add("source_run=" + runIn.RunId);
            return r;
        }

        // ------------------------------------------------------------------ DaveLap3D files
        /// <summary>Writes &lt;name&gt;_Force.csv, &lt;name&gt;_Force_equilibrium.csv, &lt;name&gt;_Results.csv and the vehicle's
        /// .vehicledef.xml / .xml into dir (DaveLap3D's Results Viewer opens them together).</summary>
        public static List<string> ExportDaveLap(PartLoadModel m, SimResult run, string dir, string name, int step = 1, Action<string, double> p = null, CancellationToken ct = default(CancellationToken))
        {
            Directory.CreateDirectory(dir); var idx = Points(run, step); var pts = SolveAll(m, run, idx, p, ct); var files = new List<string>();
            string safe = string.Concat((name ?? "run").Select(ch => char.IsLetterOrDigit(ch) || ch == '_' || ch == '-' ? ch : '_'));
            // force file
            var hb = new List<string> { "Bodies:" }; var hn = new List<string> { "" }; var hl = new List<string> { "Point" };
            void Block(string bname, string[] labels) { hb.Add(bname); for (int i = 1; i < labels.Length; i++) hb.Add(""); hn.AddRange(Enumerable.Repeat("", labels.Length)); hl.AddRange(labels); }
            var nodeLab = new[] { "x", "y", "z", "dx", "dy", "dz", "Fx", "Fy", "Fz", "Mx", "My", "Mz" };
            foreach (var b in m.Bodies)
            {
                Block(b.Name, new[] { "Tx", "Ty", "Tz", "Rx", "Ry", "Rz", "BFx", "BFy", "BFz" });
                foreach (var nn in b.Nodes) { int at = hn.Count; Block("", nodeLab); hn[at] = nn; }
            }
            foreach (var sp in m.Springs)
            {
                Block(sp.Name, new[] { "L", "L0", "dL", "F" });
                foreach (var e in new[] { sp.NodeA, sp.NodeB }) { int at = hn.Count; Block("", new[] { "x", "y", "z", "u", "v", "w", "Fx", "Fy", "Fz" }); hn[at] = e; }
            }
            var sb = new StringBuilder(); sb.Append("Sim Name,").Append(name).Append("\r\n");
            sb.Append(string.Join(",", hb)).Append("\r\n").Append(string.Join(",", hn)).Append("\r\n").Append(string.Join(",", hl)).Append("\r\n");
            for (int i = 0; i < idx.Length; i++)
            {
                var pt = pts[i]; var row = new List<string> { i.ToString(C) };
                for (int b = 0; b < m.Bodies.Count; b++)
                {
                    var body = m.Bodies[b]; var rv = PartLoadModel.RotVec(pt.R[b]); var bf = m.ToLocal(pt, b, pt.BF[b]);
                    row.AddRange(new[] { pt.T[b].X, pt.T[b].Y, pt.T[b].Z, rv.X, rv.Y, rv.Z, bf.X, bf.Y, bf.Z }.Select(F6));
                    for (int k = 0; k < body.Nodes.Count; k++)
                    {
                        var pos = pt.Pos[body.Nodes[k]]; var d = pos - m.Design[body.Nodes[k]]; var (fl, ml) = m.Local(pt, b, k);
                        row.AddRange(new[] { pos.X, pos.Y, pos.Z, d.X, d.Y, d.Z, fl.X, fl.Y, fl.Z, ml.X, ml.Y, ml.Z }.Select(F6));
                    }
                }
                for (int k = 0; k < m.Springs.Count; k++)
                {
                    var sp = m.Springs[k]; var pa = pt.Pos[sp.NodeA]; var pb = pt.Pos[sp.NodeB]; double Lx = (pa - pb).Norm, F = pt.SpringF[k]; var u = (pb - pa).Normalized();
                    row.AddRange(new[] { Lx, sp.L0, Lx - sp.L0, F }.Select(F6));
                    row.AddRange(new[] { pa.X, pa.Y, pa.Z, u.X, u.Y, u.Z, -u.X * F, -u.Y * F, -u.Z * F }.Select(F6));
                    row.AddRange(new[] { pb.X, pb.Y, pb.Z, -u.X, -u.Y, -u.Z, u.X * F, u.Y * F, u.Z * F }.Select(F6));
                }
                sb.Append(string.Join(",", row)).Append("\r\n");
            }
            var ff = Path.Combine(dir, safe + "_Force.csv"); File.WriteAllText(ff, sb.ToString()); files.Add(ff);
            // equilibrium file
            var parts = m.Bodies.Where(b => !b.Ground).ToList();
            sb.Clear(); sb.Append("Point,WorstBodyForce,WorstBodyForceBody,WorstBodyMoment,WorstBodyMomentBody,VehicleFx,VehicleFy,VehicleFz,VehicleMx,VehicleMy,VehicleMz,MaxStabiliserMoment,MaxStabiliserName");
            foreach (var b in parts) sb.Append(',').Append(b.Name).Append(" |sumF|,").Append(b.Name).Append(" |sumM|"); sb.Append("\r\n");
            for (int i = 0; i < idx.Length; i++)
            {
                var pt = pts[i]; var wf = parts.OrderByDescending(b => pt.ResF[b.Index].Norm).First(); var wm = parts.OrderByDescending(b => pt.ResM[b.Index].Norm).First();
                var row = new List<string> { i.ToString(C), F6(pt.ResF[wf.Index].Norm), wf.Name, F6(pt.ResM[wm.Index].Norm), wm.Name, F6(pt.VehicleF.X), F6(pt.VehicleF.Y), F6(pt.VehicleF.Z), F6(pt.VehicleM.X), F6(pt.VehicleM.Y), F6(pt.VehicleM.Z), F6(pt.MaxStab), pt.MaxStabName };
                foreach (var b in parts) { row.Add(F6(pt.ResF[b.Index].Norm)); row.Add(F6(pt.ResM[b.Index].Norm)); }
                sb.Append(string.Join(",", row)).Append("\r\n");
            }
            var fe = Path.Combine(dir, safe + "_Force_equilibrium.csv"); File.WriteAllText(fe, sb.ToString()); files.Add(fe);
            // results file (one lap): the points the force file refers to
            sb.Clear(); var t = run["time"]; double lapT = t != null && t.Length > 0 ? t[t.Length - 1] - t[0] : double.NaN;
            sb.Append("Sim Name,").Append(name).Append("\r\nLap Time,").Append(F6(lapT)).Append("\r\n");
            var wheels = new[] { "front_left", "front_right", "rear_left", "rear_right" }.Select(w => w + "_wheelandhub").ToArray();
            var cols = new List<(string n, string u, double[] a)> { ("lap", "", null), ("elapsed_time", "s", run["time"]), ("distance", "m", run["distance"]), ("speed", "m/s", run["speed"]), ("x", "m", run["x"]), ("y", "m", run["y"]) };
            for (int c = 0; c < 4; c++) { string cn = PartLoadModel.CornerNames[c]; cols.Add((wheels[c] + " Jacking", "N", run["jacking_" + cn])); cols.Add((wheels[c] + " Fx", "N", run["Fx_" + cn])); cols.Add((wheels[c] + " Fy", "N", run["Fy_" + cn])); cols.Add((wheels[c] + " Fz", "N", run["Fz_" + cn])); }
            sb.Append(string.Join(",", cols.Select(q => q.n))).Append("\r\n").Append(string.Join(",", cols.Select(q => q.u))).Append("\r\n");
            foreach (var j in idx) sb.Append(string.Join(",", cols.Select(q => q.n == "lap" ? "1" : q.a == null ? "" : F6(q.a[j])))).Append("\r\n");
            var fr = Path.Combine(dir, safe + "_Results.csv"); File.WriteAllText(fr, sb.ToString()); files.Add(fr);
            try { var fd = Path.Combine(dir, m.V.Name + ".vehicledef.xml"); File.WriteAllText(fd, IO.DaveLap.WriteDefinitionXml(m.V)); files.Add(fd); var fx = Path.Combine(dir, m.V.Name + ".xml"); File.WriteAllText(fx, IO.DaveLap.WriteVehicleXml(m.V)); files.Add(fx); } catch { }
            return files;
        }

        // ------------------------------------------------------------------ FEA load history
        /// <summary>One part's load history in its own frame (DaveLap3D's layout): node coordinates, then one row per point with the
        /// body force at T and every node's force and moment (N, N mm); a node that moves on the body (the tyre contact point) also
        /// gets its position per point.</summary>
        public static string ExportFea(PartLoadModel m, SimResult run, int body, string path, int step = 1, PlPoint[] solved = null, int[] idxIn = null)
        {
            var idx = idxIn ?? Points(run, step); var pts = solved ?? SolveAll(m, run, idx, null, default(CancellationToken)); var b = m.Bodies[body];
            var B = b.B; Func<Vec3, Vec3> toB = v => B.Transpose() * v;
            var refP = b.Nodes.Select(nn => toB(m.Design[nn] - b.T0)).ToArray();
            var dev = new double[b.Nodes.Count];
            for (int i = 0; i < pts.Length; i++) for (int k = 0; k < b.Nodes.Count; k++) { var loc = (pts[i].R[body] * B).Transpose() * (pts[i].Pos[b.Nodes[k]] - pts[i].T[body]); dev[k] = Math.Max(dev[k], (loc - refP[k]).Norm); }
            var moves = dev.Select(d => d > 0.5).ToArray();
            var o = new StringBuilder(); void L(string s) => o.Append(s).Append("\r\n");
            string q(string s) => s.IndexOfAny(new[] { ',', '"' }) >= 0 ? "\"" + s.Replace("\"", "\"\"") + "\"" : s;
            L($"EastDynamics part load history,{q(b.Name)}"); L($"Sim Name,{q(run.Name)}"); L($"Body type,{b.Type}"); L($"Mass,{F6(b.Mass)},kg");
            L("Frame,\"Body local: x = xLocal; y = yLocal made orthogonal to x; z = x cross y; origin at the body reference point T. Same frame as the force file.\"");
            L($"x axis (global; reference geometry),{F6(B.M00)},{F6(B.M10)},{F6(B.M20)}"); L($"y axis (global; reference geometry),{F6(B.M01)},{F6(B.M11)},{F6(B.M21)}"); L($"z axis (global; reference geometry),{F6(B.M02)},{F6(B.M12)},{F6(B.M22)}");
            L($"Reference point T (global; reference geometry; mm),{F6(b.T0.X)},{F6(b.T0.Y)},{F6(b.T0.Z)}");
            L("Units,\"length mm; force N; moment N.mm; time s; distance m; speed m/s\"");
            L("Body force,\"BFx..BFz: the acceleration-field load (mass x acceleration; gravity included) the solver applies at T. With it the nodal loads close: BF + sum F = 0.\"");
            L(""); L("Node coordinates (body local; mm)"); L("Node,Name,x,y,z,Note"); L("0,BodyForce@T,0,0,0,body reference point");
            for (int k = 0; k < b.Nodes.Count; k++) L($"{k + 1},{q(b.Nodes[k])},{F6(refP[k].X)},{F6(refP[k].Y)},{F6(refP[k].Z)},{(moves[k] ? q($"reported position moves on the body (up to {dev[k]:F2} mm); per-point x y z below") : "")}");
            L(""); L("Load history (body local)");
            var h1 = new List<string> { "Point", "Lap", "Time", "Distance", "Speed", "BodyForce@T", "", "" }; var h2 = new List<string> { "", "", "s", "m", "m/s", "BFx", "BFy", "BFz" };
            for (int k = 0; k < b.Nodes.Count; k++) { var lab = moves[k] ? new[] { "Fx", "Fy", "Fz", "Mx", "My", "Mz", "x", "y", "z" } : new[] { "Fx", "Fy", "Fz", "Mx", "My", "Mz" }; h1.Add(q($"{k + 1} {b.Nodes[k]}")); for (int j = 1; j < lab.Length; j++) h1.Add(""); h2.AddRange(lab); }
            L(string.Join(",", h1)); L(string.Join(",", h2));
            var t = run["time"]; var s = run["distance"]; var u = run["speed"];
            for (int i = 0; i < pts.Length; i++)
            {
                var pt = pts[i]; int j = idx[i]; var bf = m.ToLocal(pt, body, pt.BF[body]);
                var row = new List<string> { j.ToString(C), "1", t != null ? F6(t[j]) : "", s != null ? F6(s[j]) : "", u != null ? F6(u[j]) : "", F6(bf.X), F6(bf.Y), F6(bf.Z) };
                for (int k = 0; k < b.Nodes.Count; k++)
                {
                    var (fl, ml) = m.Local(pt, body, k); row.AddRange(new[] { fl.X, fl.Y, fl.Z, ml.X, ml.Y, ml.Z }.Select(F6));
                    if (moves[k]) { var loc = (pt.R[body] * B).Transpose() * (pt.Pos[b.Nodes[k]] - pt.T[body]); row.AddRange(new[] { loc.X, loc.Y, loc.Z }.Select(F6)); }
                }
                L(string.Join(",", row));
            }
            File.WriteAllText(path, o.ToString()); return path;
        }

        /// <summary>Every part's FEA load history into dir (one file per part), solved once.</summary>
        public static List<string> ExportAllFea(PartLoadModel m, SimResult run, string dir, int step = 1, Action<string, double> p = null, CancellationToken ct = default(CancellationToken))
        {
            Directory.CreateDirectory(dir); var idx = Points(run, step); var pts = SolveAll(m, run, idx, p, ct); var files = new List<string>();
            foreach (var b in m.Bodies) if (!b.Ground) files.Add(ExportFea(m, run, b.Index, Path.Combine(dir, b.Name + "_loads.csv"), step, pts, idx));
            return files;
        }
    }
}
