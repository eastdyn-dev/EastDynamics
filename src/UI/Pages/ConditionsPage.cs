// EastDynamics - conditions: ambient (air temperature, pressure and humidity -> density, wind, track grip) and race
// conditions (power scale / push-to-pass, power scaling by speed, energy budget per lap, replay of a logged lap). They act
// on every 15-DOF simulation while switched on.
using System;
using System.ComponentModel;
using System.Drawing;
using System.Linq;
using System.Windows.Forms;
using EastLap.Analysis;
using EastLap.Core;
using EastLap.Model;

namespace EastLap.UI
{
    public sealed class ConditionsPage : UserControl, IPage
    {
        public string Title => "Environment";
        readonly MainForm F; AppState S => F.S; Conditions C => S.Sim.Cond ?? (S.Sim.Cond = new Conditions());
        readonly PropertyGrid grid = new PropertyGrid { Dock = DockStyle.Fill, ToolbarVisible = false, HelpVisible = true, PropertySort = PropertySort.Categorized };
        readonly CheckBox on = new CheckBox { Text = "Apply to all simulations", AutoSize = true, Font = Theme.Bold, Margin = new Padding(8, 8, 3, 3) };
        readonly Label summary = new Label { AutoSize = true, ForeColor = Theme.Muted, Margin = new Padding(8, 9, 3, 3) };
        readonly PlotControl power = new PlotControl { Dock = DockStyle.Fill, Title = "Power available vs speed", XLabel = "speed [km/h]", YLabel = "kW", ShowLegend = true };
        readonly PlotControl air = new PlotControl { Dock = DockStyle.Fill, Title = "Air density vs temperature", XLabel = "air temperature [°C]", YLabel = "kg/m³", ShowLegend = true };
        readonly ComboBox replay = Theme.Combo(new[] { "None (planned speed)" }, 0, 360);
        bool filling;

        sealed class View : ISourceOwner
        {
            readonly ConditionsPage p; public View(ConditionsPage p) { this.p = p; } Conditions C => p.C; object ISourceOwner.SourceOwner => C;
            [Category("1  Air"), DisplayName("Air temperature [°C]")] public double T { get => C.AirTempC; set => C.AirTempC = value; }
            [Category("1  Air"), DisplayName("Air pressure [kPa]"), Description("101.3 kPa at sea level; about 1.2 kPa less per 100 m of altitude.")] public double P { get => C.PressureKPa; set => C.PressureKPa = Math.Max(50, value); }
            [Category("1  Air"), DisplayName("Relative humidity [%]")] public double H { get => C.HumidityPct; set => C.HumidityPct = Math.Max(0, Math.Min(100, value)); }
            [Category("1  Air"), DisplayName("Air density, calculated [kg/m³]"), Description("From temperature, pressure and humidity (moist air). Replaces the aero setup's density when applied.")] public string Rho => C.Density().ToString("F4");
            [Category("2  Wind and track"), DisplayName("Wind speed [km/h]"), Description("Acts on the 15-DOF transient laps (the car's heading is known there); the speed plan uses still air.")] public double W { get => C.WindKmh; set => C.WindKmh = Math.Max(0, value); }
            [Category("2  Wind and track"), DisplayName("Wind direction, from [deg]"), Description("Direction the wind comes from in the track map: 0 = from +x (blowing towards -x), 90 = from +y.")] public double Wd { get => C.WindFromDeg; set => C.WindFromDeg = value; }
            [Category("2  Wind and track"), DisplayName("Track grip [%]"), Description("Scales the tyre forces (100 = the tyre model as fitted). Use it for a green, cold or damp track.")] public double G { get => C.TrackGripPct; set => C.TrackGripPct = Math.Max(5, value); }
            [Category("3  Power"), DisplayName("Power scale [%]"), Description("Power available as a % of the powertrain limit. Above 100 = push-to-pass.")] public double Ps { get => C.PowerScalePct; set => C.PowerScalePct = Math.Max(0, value); }
            [Category("3  Power"), DisplayName("Power scaling: V1 speed [km/h]"), Description("Full power up to V1, then linear to the V2 power at V2 and above. Off when V2 <= V1.")] public double V1 { get => C.PowerV1Kmh; set => C.PowerV1Kmh = Math.Max(0, value); }
            [Category("3  Power"), DisplayName("Power scaling: V2 speed [km/h]")] public double V2 { get => C.PowerV2Kmh; set => C.PowerV2Kmh = Math.Max(0, value); }
            [Category("3  Power"), DisplayName("Power scaling: V2 power [%]")] public double Pv2 { get => C.PowerAtV2Pct; set => C.PowerAtV2Pct = Math.Max(0, value); }
            [Category("5  Road (always applied)"), DisplayName("Road grade [%]"), Description("Grade where no track geometry is used (open-loop manoeuvres), + = uphill in the direction of travel.")] public double Grade { get => C.RoadGradePct; set => C.RoadGradePct = Math.Max(-40, Math.Min(40, value)); }
            [Category("5  Road (always applied)"), DisplayName("Road banking [deg]"), Description("Banking where no track geometry is used, + = left side up.")] public double Bank { get => C.RoadBankDeg; set => C.RoadBankDeg = Math.Max(-30, Math.Min(30, value)); }
            [Category("5  Road (always applied)"), DisplayName("Road friction multiplier"), Description("Scales the road's grip under every wheel (similarity method: the tyre curves stretch with it).")] public double Mu { get => C.RoadMu; set => C.RoadMu = Math.Max(0.05, Math.Min(2, value)); }
            [Category("5  Road (always applied)"), DisplayName("Use the track's elevation and bank"), Description("Laps follow the track's elevation (z) and bank columns when it has them.")] public bool Elev { get => C.UseTrackElevation; set => C.UseTrackElevation = value; }
            [Category("5  Road (always applied)"), DisplayName("Friction map along the track"), Description("Road friction multiplier against distance s (m), a 2-D map with the lateral offset n (m), or an expression of s and n (a wet patch, a dusty line)."),
             Editor(typeof(SourceEditor), typeof(System.Drawing.Design.UITypeEditor)), TypeConverter(typeof(SourceConverter))] public ParamSource FrictionMap { get => C.FrictionMap; set => C.FrictionMap = value ?? new ParamSource(); }
            [Category("2  Wind and track"), DisplayName("Wind speed over time / distance"), Description("Wind speed (km/h) as a function of time t (s) or distance s (m): gusts. Value mode = the wind speed above."),
             Editor(typeof(SourceEditor), typeof(System.Drawing.Design.UITypeEditor)), TypeConverter(typeof(SourceConverter))] public ParamSource WindSpeedSource { get => C.WindSpeedSource; set => C.WindSpeedSource = value ?? new ParamSource(); }
            [Category("2  Wind and track"), DisplayName("Wind direction over time / distance"), Description("Where the wind comes from (deg) as a function of time t (s) or distance s (m). Value mode = the direction above."),
             Editor(typeof(SourceEditor), typeof(System.Drawing.Design.UITypeEditor)), TypeConverter(typeof(SourceConverter))] public ParamSource WindDirSource { get => C.WindDirSource; set => C.WindDirSource = value ?? new ParamSource(); }
            [Category("4  Energy"), DisplayName("Energy budget per lap [kWh]"), Description("0 = none. Each lap reports how far over or under the budget it is.")] public double E { get => C.EnergyBudgetKwh; set => C.EnergyBudgetKwh = Math.Max(0, value); }
        }

        public ConditionsPage(MainForm f)
        {
            F = f; Dock = DockStyle.Fill; BackColor = Theme.Bg;
            Theme.StylePropertyGrid(grid); grid.PropertyValueChanged += (s, e) => Changed();
            on.CheckedChanged += (s, e) => { if (filling) return; C.Enabled = on.Checked; Changed(); };
            replay.SelectedIndexChanged += (s, e) => { if (filling) return; var m = replay.SelectedIndex <= 0 ? null : Runs().ElementAtOrDefault(replay.SelectedIndex - 1); C.ReplayRunId = m?.Id ?? ""; Changed(); };
            var top = Theme.Row(on, Theme.Btn("Reset to standard", (s, e) => { var en = C.Enabled; S.Sim.Cond = new Conditions { Enabled = en }; OnShown(); Changed(); }), summary); top.Dock = DockStyle.Top;
            var rp = Theme.Row(Theme.Lbl("Replay a logged lap", Theme.Bold), replay); rp.Dock = DockStyle.Bottom;
            new ToolTip().SetToolTip(replay, "The 15-DOF car drives this run's speed against distance (scaled to the track length), never faster than the car allows.");
            var plots = Theme.Split(Orientation.Horizontal, Theme.Px(330), power, air, false);
            var left = new Panel { Dock = DockStyle.Fill }; left.Controls.Add(grid); left.Controls.Add(rp);
            Controls.Add(Theme.Split(Orientation.Vertical, Theme.Px(560), left, plots, true)); Controls.Add(top);
            S.Listen(this, AppState.On.Project, () => { if (Visible) OnShown(); });
        }
        System.Collections.Generic.List<RunMeta> Runs() => S.Store.Runs.OrderByDescending(r => r.Created).Take(200).ToList();
        public void OnShown()
        {
            filling = true;
            try
            {
                on.Checked = C.Enabled; grid.SelectedObject = new View(this);
                replay.Items.Clear(); replay.Items.Add("None (planned speed)"); var runs = Runs();
                foreach (var m in runs) replay.Items.Add($"{m.Name}  ({m.Kind}, {m.Created}{(m.LapTime > 0 ? $", {m.LapTime:F2} s" : "")})");
                int i = runs.FindIndex(m => m.Id == C.ReplayRunId); replay.SelectedIndex = i < 0 ? 0 : i + 1;
            }
            finally { filling = false; }
            Draw();
        }
        void Changed() { S.MarkVehicleChanged(false); S.Dirty = true; grid.Refresh(); Draw(); }
        void Draw()
        {
            summary.Text = C.Describe();
            var pt = S.Vehicle.Powertrain; var v = Interp.Linspace(0, 140, 141);
            power.Clear(); power.Add("Powertrain limit", v, v.Select(_ => pt.PowerLimitKw).ToArray(), Theme.Muted, SeriesStyle.Line, 1.2f).Dashed = true;
            power.Add(C.Enabled ? "Available" : "Available (not applied)", v, v.Select(k => pt.PowerLimitKw * C.PowerFactor(k)).ToArray(), Theme.Contrast, SeriesStyle.Line, 2.2f); power.Invalidate();
            var t = Interp.Linspace(0, 45, 46); air.Clear();
            foreach (var (h, i) in new[] { (0.0, 0), (50.0, 1), (100.0, 2) }) air.Add($"{h:F0} % humidity, {C.PressureKPa:F1} kPa", t, t.Select(x => Conditions.Density(x, C.PressureKPa, h)).ToArray(), Theme.S(i), SeriesStyle.Line, 1.6f);
            air.Add("Now", new[] { C.AirTempC }, new[] { C.Density() }, Theme.Contrast, SeriesStyle.Points).MarkerSize = 9;
            air.RefH(S.Vehicle.Aero.Rho, $"aero setup {S.Vehicle.Aero.Rho:F3}"); air.Invalidate();
        }
    }
}
