// EastDynamics - the parts of the car as a multibody package lists them: the chassis body, the steering rack, every lumped
// mass and, per corner, the wheel and hub, brake rotor, calliper, motor, wishbones, toe link, push / pull rod, upright and
// rocker. Each part has one list of fields (mass, symmetry, centre of mass, own inertia, unsprung share) that drives both
// the model browser's property editor and the Modify Part dialog (as Adams Car's Modify Part: mass properties, centre of
// mass, inertia). All of them are data of the Chassis subsystem ("Chassis and masses"), so editing a part marks it modified.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Globalization;
using System.Linq;
using System.Windows.Forms;
using EastLap.Core;
using EastLap.Model;

namespace EastLap.UI
{
    public enum CarPartType { Body, Rack, Lump, Corner }

    /// <summary>One part of the car: the chassis body, the rack, a lumped mass (by index) or a corner part (axle, side, role).</summary>
    public sealed class CarPart
    {
        public CarPartType Type; public string Axle = "", Role = ""; public bool Left; public int Lump;
        public static CarPart Body() => new CarPart { Type = CarPartType.Body };
        public static CarPart Rack() => new CarPart { Type = CarPartType.Rack };
        public static CarPart LumpAt(int i) => new CarPart { Type = CarPartType.Lump, Lump = i };
        public static CarPart Corner(string axle, bool left, string role) => new CarPart { Type = CarPartType.Corner, Axle = axle, Left = left, Role = role };
        public override bool Equals(object o) => o is CarPart p && p.Type == Type && p.Axle == Axle && p.Left == Left && p.Role == Role && p.Lump == Lump;
        public override int GetHashCode() => ((int)Type * 397) ^ (Axle ?? "").GetHashCode() ^ ((Role ?? "").GetHashCode() * 31) ^ (Left ? 7 : 0) ^ (Lump * 101);
    }

    /// <summary>One editable (or read-only) property of a part.</summary>
    public sealed class PField
    {
        public string Group, Label, Unit = "", Help = ""; public bool IsBool, ReadOnly;
        /// <summary>The value as edited (numbers without units; "True" / "False" for flags).</summary>
        public Func<string> Get;
        /// <summary>Applies an edited value; returns an error message, or null.</summary>
        public Func<string, string> Set;
    }

    public static class PartEditor
    {
        static readonly CultureInfo Inv = CultureInfo.InvariantCulture;
        static string N(double v, string fmt) => v.ToString(fmt, Inv);
        static bool Num(string s, out double v) => double.TryParse((s ?? "").Trim(), NumberStyles.Float, Inv, out v) && !double.IsNaN(v) && !double.IsInfinity(v);

        // ------------------------------------------------------------------ the parts and their names
        /// <summary>Every part of the vehicle, in browser order.</summary>
        public static IEnumerable<CarPart> All(Vehicle v)
        {
            yield return CarPart.Body();
            if (SteeredAxle(v) != null) yield return CarPart.Rack();
            for (int i = 0; i < (v.Lumps?.Count ?? 0); i++) yield return CarPart.LumpAt(i);
            foreach (var axle in new[] { "front", "rear" })
                foreach (var left in new[] { true, false })
                    foreach (var mr in Template.MassRoles) yield return CarPart.Corner(axle, left, mr.Key);
        }
        public static IEnumerable<CarPart> Corners(string axle) { foreach (var mr in Template.MassRoles) foreach (var left in new[] { true, false }) yield return CarPart.Corner(axle, left, mr.Key); }
        static AxleDef SteeredAxle(Vehicle v) => v.Front.Layout.Toe == ToeLink.Steering ? v.Front : v.Rear.Layout.Toe == ToeLink.Steering ? v.Rear : null;
        static Template.MassRole Role(string key) => Template.MassRoles.FirstOrDefault(r => r.Key == key);
        static string RoleLabel(string key) => key == "rod" ? "Push / pull rod" : Role(key)?.Label ?? key;
        public static bool Exists(Vehicle v, CarPart p) => p.Type != CarPartType.Lump || (v.Lumps != null && p.Lump >= 0 && p.Lump < v.Lumps.Count);

        /// <summary>The part's full name ("Upper wishbone, front left").</summary>
        public static string Name(Vehicle v, CarPart p)
        {
            switch (p.Type)
            {
                case CarPartType.Body: return "Chassis body";
                case CarPartType.Rack: return "Steering rack";
                case CarPartType.Lump: return Exists(v, p) ? (v.Lumps[p.Lump].Name ?? "Mass") : "Lumped mass";
            }
            return $"{RoleLabel(p.Role)}, {p.Axle} {(p.Left ? "left" : "right")}";
        }
        /// <summary>The part's name in the tree ("Upper wishbone L").</summary>
        public static string Short(Vehicle v, CarPart p) => p.Type == CarPartType.Corner ? $"{TreeLabel(p.Role)} {(p.Left ? "L" : "R")}" : Name(v, p);
        static string TreeLabel(string key) => key == "hub" ? "Wheel and hub" : key == "motor" ? "Motor" : RoleLabel(key);
        public static string Icon(CarPart p) => p.Type == CarPartType.Body ? "chassis" : p.Type == CarPartType.Rack ? "steer" : p.Type == CarPartType.Lump ? "mass" : Icons.ForRole(p.Role);

        static AxleDef Ax(Vehicle v, CarPart p) => v.Axle(p.Axle);
        static MassPair Pair(Vehicle v, CarPart p, bool create)
        {
            var ax = Ax(v, p); if (ax.Masses.TryGetValue(p.Role, out var mp)) return mp;
            if (!create) return null; mp = new MassPair(); ax.Masses[p.Role] = mp; return mp;
        }

        public static double Mass(Vehicle v, CarPart p)
        {
            switch (p.Type)
            {
                case CarPartType.Body: return v.ChassisMass;
                case CarPartType.Rack: return v.RackMass;
                case CarPartType.Lump: return Exists(v, p) ? v.Lumps[p.Lump].Mass : 0;
            }
            var mp = Pair(v, p, false); return mp == null ? 0 : mp.Mass(p.Left);
        }
        /// <summary>The part's centre of mass (mm, car frame).</summary>
        public static Vec3 Cm(Vehicle v, VehicleDerived d, CarPart p)
        {
            switch (p.Type)
            {
                case CarPartType.Body: return v.ChassisCoG;
                case CarPartType.Rack: { var s = SteeredAxle(v); return s == null ? v.ChassisCoG : 0.5 * (s.P("toe_i", true) + s.P("toe_i", false)); }
                case CarPartType.Lump: return Exists(v, p) ? v.Lumps[p.Lump].Position : v.ChassisCoG;
            }
            try { return d.PartOrigin(Ax(v, p), p.Left ? "left" : "right", p.Role); } catch { return Vec3.Zero; }
        }
        /// <summary>The lines of the part's wireframe (pairs of hardpoints, mm): what a click in the 3-D view hits, and what is highlighted.</summary>
        public static List<(Vec3 a, Vec3 b)> Segments(Vehicle v, CarPart p)
        {
            var segs = new List<(Vec3, Vec3)>();
            if (p.Type == CarPartType.Rack) { var s = SteeredAxle(v); if (s != null && s.Has("toe_i")) segs.Add((s.P("toe_i", true), s.P("toe_i", false))); return segs; }
            if (p.Type != CarPartType.Corner) return segs;
            var ax = Ax(v, p); bool l = p.Left;
            void S(string a, string b) { if (ax.Has(a) && ax.Has(b)) segs.Add((ax.P(a, l), ax.P(b, l))); }
            switch (p.Role)
            {
                case "uwb": S("uwb_f", "uwb_o"); S("uwb_r", "uwb_o"); break;
                case "lwb": S("lwb_f", "lwb_o"); S("lwb_r", "lwb_o"); break;
                case "toe": S("toe_i", "toe_o"); break;
                case "rod": S("rod_w", "rod_r"); break;
                case "upright": S("uwb_o", "lwb_o"); S("brg_o", "brg_i"); S("toe_o", "brg_i"); break;
                case "rocker": S("rk_f", "rk_r"); S("rk_f", "rod_r"); S("rk_r", "rod_r"); S("rod_r", "spr_r"); break;
                case "hub": S("brg_o", "wheelc"); S("wheelc", "contact"); break;
                case "cal": S("pad", "cal_b"); break;
            }
            return segs;
        }

        // ------------------------------------------------------------------ the fields
        /// <summary>The part's properties, grouped (Mass properties, Centre of mass, Inertia, ...). Setters mark the vehicle changed.</summary>
        public static List<PField> Fields(MainForm f, CarPart p)
        {
            var S = f.S; var v = S.Vehicle; var list = new List<PField>();
            void Changed() => S.MarkVehicleChanged(false);
            PField Fn(string group, string label, string unit, string fmt, Func<double> get, Action<double> set, string help = "", double min = double.NegativeInfinity, double max = double.PositiveInfinity)
            {
                var fd = new PField { Group = group, Label = label, Unit = unit, Help = help, Get = () => N(get(), fmt) };
                if (set != null) fd.Set = t => { if (!Num(t, out var x)) return $"{label}: '{t}' is not a number."; if (x < min || x > max) return $"{label}: must be between {min.ToString(Inv)} and {max.ToString(Inv)}."; set(x); Changed(); return null; };
                else fd.ReadOnly = true;
                list.Add(fd); return fd;
            }
            void Ro(string group, string label, string unit, Func<string> get, string help = "") => list.Add(new PField { Group = group, Label = label, Unit = unit, Help = help, Get = get, ReadOnly = true });
            const string MP = "Mass properties", CM = "Centre of mass", IN = "Inertia (about the CM, vehicle axes)";
            const string inHelp = "The part's own inertia about its centre of mass along the vehicle axes (x forward, y left, z up). The 15-DOF model adds it to the sprung (and yaw) inertia by the part's sprung share; the multibody model adds the upright, calliper, motor, wishbone and rocker inertias to the upright, wishbone and rocker bodies, on top of the inertia of the mass spread over their hardpoints (wheel, rotor, toe-link and rod inertias are used by the 15-DOF model only). Products of inertia are not modelled.";
            switch (p.Type)
            {
                case CarPartType.Body:
                    Fn(MP, "Mass", "kg", "0.###", () => v.ChassisMass, x => v.ChassisMass = x, "The chassis lump (with the driver unless the driver is a lumped mass).", 0);
                    Fn(CM, "x", "mm", "0.#", () => v.ChassisCoG.X, x => v.ChassisCoG = new Vec3(x, v.ChassisCoG.Y, v.ChassisCoG.Z), "Forward from the rear axle line.");
                    Fn(CM, "y", "mm", "0.#", () => v.ChassisCoG.Y, x => v.ChassisCoG = new Vec3(v.ChassisCoG.X, x, v.ChassisCoG.Z), "Left of the centre line.");
                    Fn(CM, "z", "mm", "0.#", () => v.ChassisCoG.Z, x => v.ChassisCoG = new Vec3(v.ChassisCoG.X, v.ChassisCoG.Y, x), "Up from the ground.");
                    Fn(IN, "Ixx", "kg m²", "0.####", () => v.ChassisIxx, x => v.ChassisIxx = x, "Roll inertia of the chassis body about its own centre of mass.", 0);
                    Fn(IN, "Iyy", "kg m²", "0.####", () => v.ChassisIyy, x => v.ChassisIyy = x, "Pitch inertia of the chassis body about its own centre of mass.", 0);
                    Fn(IN, "Izz", "kg m²", "0.####", () => v.ChassisIzz, x => v.ChassisIzz = x, "Yaw inertia of the chassis body about its own centre of mass.", 0);
                    break;
                case CarPartType.Rack:
                    Fn(MP, "Mass", "kg", "0.###", () => v.RackMass, x => v.RackMass = x, "The steering rack and pinion (sprung).", 0);
                    Ro(CM, "Position", "mm", () => { var c = Cm(v, null, p); return $"{N(c.X, "0.#")}, {N(c.Y, "0.#")}, {N(c.Z, "0.#")}"; }, "Midway between the tie-rod inner ends.");
                    break;
                case CarPartType.Lump:
                    if (!Exists(v, p)) break;
                    var lm = v.Lumps[p.Lump];
                    list.Add(new PField { Group = MP, Label = "Name", Get = () => lm.Name ?? "", Set = t => { lm.Name = string.IsNullOrWhiteSpace(t) ? "Mass" : t.Trim(); Changed(); return null; } });
                    list.Add(new PField { Group = MP, Label = "Active", IsBool = true, Get = () => lm.Enabled ? "True" : "False", Set = t => { lm.Enabled = t == "True"; Changed(); return null; }, Help = "Include the mass in the vehicle." });
                    Fn(MP, "Mass", "kg", "0.###", () => lm.Mass, x => lm.Mass = x, "A lumped sprung mass (driver, accumulator, inverters ...).", 0);
                    Fn(CM, "x", "mm", "0.#", () => lm.Position.X, x => lm.Position = new Vec3(x, lm.Position.Y, lm.Position.Z), "Forward from the rear axle line.");
                    Fn(CM, "y", "mm", "0.#", () => lm.Position.Y, x => lm.Position = new Vec3(lm.Position.X, x, lm.Position.Z), "Left of the centre line.");
                    Fn(CM, "z", "mm", "0.#", () => lm.Position.Z, x => lm.Position = new Vec3(lm.Position.X, lm.Position.Y, x), "Up from the ground.");
                    Fn(IN, "Ixx", "kg m²", "0.####", () => lm.Ixx, x => lm.Ixx = x, "Own roll inertia about its centre of mass.", 0);
                    Fn(IN, "Iyy", "kg m²", "0.####", () => lm.Iyy, x => lm.Iyy = x, "Own pitch inertia about its centre of mass.", 0);
                    Fn(IN, "Izz", "kg m²", "0.####", () => lm.Izz, x => lm.Izz = x, "Own yaw inertia about its centre of mass.", 0);
                    break;
                case CarPartType.Corner:
                {
                    var ax = Ax(v, p); var mr = Role(p.Role); bool L = p.Left;
                    MassPair MPair() => Pair(v, p, true);
                    // with Symmetric on, both sides are the left side's values (editing either edits both)
                    bool Sym() => MPair().Mirror;
                    list.Add(new PField { Group = MP, Label = "Symmetric L / R", IsBool = true, Get = () => Sym() ? "True" : "False",
                        Help = "Left and right share mass, inertia and the mirrored centre of mass. Turning it off copies the current values to the right side, which can then be edited on its own.",
                        Set = t =>
                        {
                            var mp = MPair(); bool on = t == "True"; if (on == mp.Mirror) return null;
                            if (!on) { mp.R = mp.L; mp.IxxR = mp.IxxL; mp.IyyR = mp.IyyL; mp.IzzR = mp.IzzL; }
                            mp.Mirror = on; Changed(); return null;
                        } });
                    Fn(MP, "Mass", "kg", "0.###", () => MPair().Mass(L), x => { var mp = MPair(); if (L || mp.Mirror) mp.L = x; else mp.R = x; if (mp.Mirror) mp.R = mp.L; }, (L || Sym() ? "" : "Right side only. ") + "Mass of the part.", 0);
                    Fn(MP, "Unsprung share", "", "0.##", () => MPair().ShareOr(mr?.UnsprungShare ?? 0), x => { var mp = MPair(); mp.Share = Math.Abs(x - (mr?.UnsprungShare ?? 0)) < 1e-9 ? -1 : x; },
                        $"The share of the mass carried by the wheel (unsprung) in the 15-DOF model; the rest is sprung. Default for this part: {N(mr?.UnsprungShare ?? 0, "0.##")}.", 0, 1);
                    list.Add(new PField { Group = CM, Label = "Location", Get = () =>
                        {
                            var mp = MPair(); string t = L || mp.OriginMirror ? mp.OriginL : mp.OriginR;
                            return string.IsNullOrWhiteSpace(t) ? (Template.DefaultOrigin.TryGetValue(p.Role, out var dflt) ? dflt : "") : t;
                        },
                        Help = "An expression for where the part's mass sits: hardpoint names in braces ({uwb_o}), numbers, + - * / and [x, y, z] in mm. Blank restores the default. " + (L ? "The right side mirrors the left unless it has its own." : "Setting it here gives the right side its own location."),
                        Set = t =>
                        {
                            var mp = MPair(); t = (t ?? "").Trim(); if (Template.DefaultOrigin.TryGetValue(p.Role, out var dflt) && t == dflt) t = "";
                            if (L) mp.OriginL = t; else { mp.OriginR = t; mp.OriginMirror = t == ""; }
                            var d = VehicleDerived.Compute(v); d.Issues.Clear(); d.PartOrigin(ax, L ? "left" : "right", p.Role);
                            var bad = d.Issues.FirstOrDefault(); Changed(); return bad;
                        } });
                    Ro(CM, "x, y, z", "mm", () => { var c = Cm(v, VehicleDerived.Compute(v), p); return $"{N(c.X, "0.#")}, {N(c.Y, "0.#")}, {N(c.Z, "0.#")}"; });
                    foreach (var (axis, k) in new[] { ("Ixx", 0), ("Iyy", 1), ("Izz", 2) })
                    {
                        int kk = k;
                        Fn(IN, axis, "kg m²", "0.#####", () => { var i = MPair().Inertia(L); return kk == 0 ? i.X : kk == 1 ? i.Y : i.Z; },
                            x => { var mp = MPair(); bool side = L || mp.Mirror; var i = mp.Inertia(side); i = kk == 0 ? new Vec3(x, i.Y, i.Z) : kk == 1 ? new Vec3(i.X, x, i.Z) : new Vec3(i.X, i.Y, x); mp.SetInertia(side, i); }, inHelp, 0);
                    }
                    Ro("Body", "Carried by", "", () => mr == null ? "" : $"{mr.Body(ax.Layout)} ({p.Axle} {(L ? "left" : "right")})", "The multibody body that carries the part.");
                    break;
                }
            }
            return list;
        }

        /// <summary>The property-editor rows of a part (categories, then name / value, editable where the field is).</summary>
        public static List<PropTable.Item> Items(MainForm f, CarPart p, Func<string> onError = null)
        {
            var items = new List<PropTable.Item>(); string group = null; var v = f.S.Vehicle;
            items.Add(new PropTable.Item { Key = "Part", Category = true });
            items.Add(new PropTable.Item { Key = "Name", Value = Name(v, p) });
            items.Add(new PropTable.Item { Key = "Subsystem", Value = "Chassis and masses", Tip = "All masses are data of the Chassis subsystem: editing a part marks it modified (save it from the Chassis node)." });
            foreach (var fd in Fields(f, p))
            {
                if (fd.Group != group) { group = fd.Group; items.Add(new PropTable.Item { Key = fd.Group, Category = true }); }
                var cur = fd;
                items.Add(new PropTable.Item
                {
                    Key = fd.Label, Value = fd.IsBool ? "" : fd.Get() + (fd.Unit != "" ? " " + fd.Unit : ""), EditText = fd.Get(), IsBool = fd.IsBool, Checked = fd.IsBool && fd.Get() == "True",
                    Tip = fd.Help, Set = fd.ReadOnly || fd.Set == null ? null : (Func<string, string>)(t => cur.Set(t))
                });
            }
            return items;
        }

        /// <summary>Opens the Modify Part dialog.</summary>
        public static void Modify(MainForm f, CarPart p) { if (!Exists(f.S.Vehicle, p)) return; using (var d = new ModifyPartDialog(f, p)) d.ShowDialog(f); }
    }

    /// <summary>Modify Part (as Adams Car's): the part's mass properties, centre of mass and own inertia, with OK / Apply / Cancel.</summary>
    public sealed class ModifyPartDialog : Form
    {
        readonly MainForm F; readonly CarPart P; readonly List<(PField f, Control c)> rows = new List<(PField, Control)>(); readonly Label err = new Label();
        public ModifyPartDialog(MainForm f, CarPart p)
        {
            F = f; P = p; var v = f.S.Vehicle;
            Text = "Modify Part: " + PartEditor.Name(v, p); Font = Theme.UiFont; BackColor = Theme.Bg; ForeColor = Theme.Text;
            FormBorderStyle = FormBorderStyle.FixedDialog; MaximizeBox = MinimizeBox = false; ShowInTaskbar = false; StartPosition = FormStartPosition.CenterParent;
            int W = Theme.Px(520), pad = Theme.Px(10), y = pad; var tip = new ToolTip { AutoPopDelay = 20000 };
            Controls.Add(new PictureBox { Image = Icons.Get(PartEditor.Icon(p), Theme.Px(32)), SizeMode = PictureBoxSizeMode.AutoSize, Location = new Point(pad, y + Theme.Px(2)) });
            int tx = pad + Theme.Px(42);
            Controls.Add(new Label { Text = PartEditor.Name(v, p), Font = Theme.Title, ForeColor = Theme.Accent, AutoSize = true, Location = new Point(tx, y), UseMnemonic = false });
            Controls.Add(new Label { Text = $"Part of the Chassis subsystem (Chassis and masses). Mass {PartEditor.Mass(v, p).ToString("0.###", CultureInfo.InvariantCulture)} kg.", AutoSize = true, ForeColor = Theme.Muted, Location = new Point(tx, y + Theme.Px(19)), UseMnemonic = false });
            y += Theme.Px(46);
            var fields = PartEditor.Fields(f, p); int rowH = Theme.Px(25), lw = Theme.Px(170), cx = lw + Theme.Px(14);
            foreach (var grp in fields.GroupBy(q => q.Group))
            {
                var g = new GroupBox { Text = grp.Key, Location = new Point(pad, y), Width = W - 2 * pad, Height = Theme.Px(24) + grp.Count() * rowH, ForeColor = Theme.Accent, FlatStyle = FlatStyle.Standard };
                int i = 0;
                foreach (var fd in grp)
                {
                    int ry = Theme.Px(19) + i++ * rowH; Control c;
                    var l = new Label { Text = fd.Label, AutoSize = false, Width = lw, Height = Theme.Px(20), Location = new Point(Theme.Px(10), ry + Theme.Px(2)), TextAlign = ContentAlignment.MiddleLeft, ForeColor = Theme.Text, UseMnemonic = false };
                    if (fd.IsBool) c = new CheckBox { Checked = fd.Get() == "True", AutoSize = true, Location = new Point(cx, ry + Theme.Px(4)), Enabled = !fd.ReadOnly, Text = "" };
                    else
                    {
                        bool wide = fd.Label == "Location" || fd.Label == "Name" || fd.ReadOnly && fd.Unit == "mm" || fd.Label == "Carried by";
                        c = new TextBox { Text = fd.Get(), Width = wide ? Theme.Px(268) : Theme.Px(110), Location = new Point(cx, ry + Theme.Px(1)), BorderStyle = BorderStyle.Fixed3D,
                            ReadOnly = fd.ReadOnly, BackColor = fd.ReadOnly ? Theme.Bg : Theme.EditBg, TextAlign = wide ? HorizontalAlignment.Left : HorizontalAlignment.Right };
                    }
                    g.Controls.Add(l); g.Controls.Add(c);
                    if (fd.Unit != "") g.Controls.Add(new Label { Text = fd.Unit, AutoSize = true, ForeColor = Theme.Muted, Location = new Point(c.Right + Theme.Px(6), ry + Theme.Px(5)) });
                    if (!string.IsNullOrEmpty(fd.Help)) { tip.SetToolTip(l, fd.Help); tip.SetToolTip(c, fd.Help); }
                    rows.Add((fd, c));
                }
                Controls.Add(g); y += g.Height + Theme.Px(6);
            }
            if (p.Type == CarPartType.Corner)
            {
                var hint = new Label { Text = "Location names: the hardpoints of this corner in braces, e.g. {uwb_o} (upper ball joint), {brg_o} / {brg_i} (bearings), {rod_w}, {toe_o}. Hover a field for help.", AutoSize = false, Width = W - 2 * pad, ForeColor = Theme.Muted, Location = new Point(pad, y) };
                hint.Height = TextRenderer.MeasureText(hint.Text, hint.Font, new Size(hint.Width, 0), TextFormatFlags.WordBreak).Height + Theme.Px(2); Controls.Add(hint); y += hint.Height + Theme.Px(4);
            }
            err.AutoSize = false; err.Width = W - 2 * pad; err.Height = Theme.Px(18); err.ForeColor = Theme.Bad; err.Location = new Point(pad, y); Controls.Add(err); y += err.Height;
            Controls.Add(new Label { BorderStyle = BorderStyle.Fixed3D, Height = 2, Width = W - 2 * pad, Location = new Point(pad, y) }); y += Theme.Px(8);
            var ok = Theme.Btn("OK", (s, e) => { if (Apply()) { DialogResult = DialogResult.OK; Close(); } }, true, 80);
            var apply = Theme.Btn("Apply", (s, e) => Apply(), false, 80); var cancel = Theme.Btn("Cancel", (s, e) => Close(), false, 80);
            int bx = W - pad; foreach (var b in new[] { cancel, apply, ok }) { b.AutoSize = false; b.Size = new Size(Theme.Px(80), Theme.Px(24)); bx -= b.Width; b.Location = new Point(bx, y); Controls.Add(b); bx -= Theme.Px(6); }
            var table = Theme.LinkTo("Mass table...", () => { Close(); F.Go("masses"); }, "The Chassis and masses page: every part's mass in one table.");
            table.Location = new Point(pad, y + Theme.Px(5)); Controls.Add(table);
            y += Theme.Px(24) + pad; ClientSize = new Size(W, y);
            AcceptButton = ok; CancelButton = cancel; Theme.Apply(this);
            foreach (var (fd, c) in rows) if (c is TextBox tb) tb.BackColor = fd.ReadOnly ? Theme.Bg : Theme.EditBg;
        }
        /// <summary>Applies the changed fields (flags first, so a side made independent takes its own values); refreshes the read-outs.</summary>
        bool Apply()
        {
            var errors = new List<string>();
            foreach (var (fd, c) in rows.OrderBy(r => r.f.IsBool ? 0 : 1))
            {
                if (fd.ReadOnly || fd.Set == null) continue;
                string now = c is CheckBox cb ? (cb.Checked ? "True" : "False") : c.Text; if (now == fd.Get()) continue;
                var e = fd.Set(now); if (e != null) errors.Add(e);
            }
            foreach (var (fd, c) in rows) { var t = fd.Get(); if (c is TextBox tb && !tb.Focused || fd.ReadOnly) c.Text = c is CheckBox ? "" : t; if (c is CheckBox cb2) cb2.Checked = t == "True"; }
            err.Text = string.Join("  ", errors); return errors.Count == 0;
        }
    }
}
