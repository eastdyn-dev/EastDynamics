// EastDynamics - the tool bar and tree icons, drawn in code on a 16-unit grid (crisp at every display scale, nothing to
// ship): files, the subsystems (chassis, suspension, springs, tyres, aero, motor, brakes, track), the run controls, the
// postprocessor, the view presets and the media buttons. Muted, flat colours in the manner of the CAE packages' icon sets.
using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;

namespace EastLap.UI
{
    public static class Icons
    {
        static readonly Dictionary<string, Bitmap> cache = new Dictionary<string, Bitmap>();
        static Color C(int rgb) => Color.FromArgb((rgb >> 16) & 255, (rgb >> 8) & 255, rgb & 255);
        static readonly Color Ink = C(0x3C4650), Blue = C(0x2F6DB5), BlueL = C(0x8DB6E6), Steel = C(0x7D8B99), SteelL = C(0xC9D3DD), Green = C(0x2E9E3E), GreenL = C(0x9BD8A3),
            Red = C(0xD23B2E), Amber = C(0xE8A317), AmberL = C(0xF7D57A), Orange = C(0xE07A1F), Purple = C(0x7B52B8), White = Color.White, Paper = C(0xFDFDFD), Folder = C(0xE9B949), FolderD = C(0xB4862A);

        /// <summary>The icon at the display scale (16 px at 100 %), or at an explicit pixel size.</summary>
        public static Bitmap Get(string name, int px = 0)
        {
            if (px <= 0) px = Theme.Px(16);
            var key = name + "@" + px; if (cache.TryGetValue(key, out var b)) return b;
            b = new Bitmap(px, px, System.Drawing.Imaging.PixelFormat.Format32bppArgb);
            using (var g = Graphics.FromImage(b))
            {
                g.SmoothingMode = SmoothingMode.AntiAlias; g.PixelOffsetMode = PixelOffsetMode.HighQuality; g.ScaleTransform(px / 16f, px / 16f);
                try { Draw(g, name); } catch { }
            }
            cache[key] = b; return b;
        }

        static Pen P(Color c, float w = 1f) => new Pen(c, w) { LineJoin = LineJoin.Round, StartCap = LineCap.Round, EndCap = LineCap.Round };
        static SolidBrush B(Color c) => new SolidBrush(c);
        static void Box(Graphics g, Color fill, Color line, float x, float y, float w, float h) { using (var b = B(fill)) g.FillRectangle(b, x, y, w, h); using (var p = P(line)) g.DrawRectangle(p, x, y, w, h); }
        static void Disc(Graphics g, Color fill, Color line, float cx, float cy, float r, float lw = 1f) { using (var b = B(fill)) g.FillEllipse(b, cx - r, cy - r, 2 * r, 2 * r); if (line != Color.Empty) using (var p = P(line, lw)) g.DrawEllipse(p, cx - r, cy - r, 2 * r, 2 * r); }
        static void Poly(Graphics g, Color fill, Color line, params float[] xy)
        {
            var pts = new PointF[xy.Length / 2]; for (int i = 0; i < pts.Length; i++) pts[i] = new PointF(xy[2 * i], xy[2 * i + 1]);
            if (fill != Color.Empty) using (var b = B(fill)) g.FillPolygon(b, pts); if (line != Color.Empty) using (var p = P(line)) g.DrawPolygon(p, pts);
        }
        static void Lines(Graphics g, Color c, float w, params float[] xy)
        {
            var pts = new PointF[xy.Length / 2]; for (int i = 0; i < pts.Length; i++) pts[i] = new PointF(xy[2 * i], xy[2 * i + 1]);
            using (var p = P(c, w)) g.DrawLines(p, pts);
        }
        static void Page(Graphics g) { Poly(g, Paper, Steel, 3.5f, 1.5f, 10f, 1.5f, 13.5f, 5f, 13.5f, 14.5f, 3.5f, 14.5f); Poly(g, SteelL, Steel, 10f, 1.5f, 10f, 5f, 13.5f, 5f); }
        static void Floppy(Graphics g, float ox, float oy, float s, Color body)
        {
            var st = g.Save(); g.TranslateTransform(ox, oy); g.ScaleTransform(s, s);
            Poly(g, body, C(0x1E4C80), 1.5f, 1.5f, 12.5f, 1.5f, 14.5f, 3.5f, 14.5f, 14.5f, 1.5f, 14.5f);
            Box(g, White, C(0x1E4C80), 4f, 1.5f, 7.5f, 4.5f); Box(g, C(0x1E4C80), C(0x1E4C80), 8.6f, 2.4f, 1.6f, 2.7f);
            Box(g, C(0xDDE6F0), C(0x1E4C80), 3.5f, 8.5f, 9f, 6f); g.Restore(st);
        }
        static void Cube(Graphics g, int face)
        {
            // isometric cube; face 0 = all shaded (iso), 1 = front, 2 = side (left), 3 = top, 4 = rear
            Color hi = C(0x5B9BE0), lo = C(0xDCE6F2);
            Poly(g, face == 3 || face == 0 ? hi : lo, Ink, 8f, 1.5f, 14.5f, 4.5f, 8f, 7.5f, 1.5f, 4.5f);                  // top
            Poly(g, face == 2 || face == 0 ? C(face == 0 ? 0x3E7BC4 : 0x5B9BE0) : lo, Ink, 1.5f, 4.5f, 8f, 7.5f, 8f, 14.5f, 1.5f, 11.5f);  // left
            Poly(g, face == 1 || face == 4 || face == 0 ? C(face == 0 ? 0x2A5E9E : 0x5B9BE0) : lo, Ink, 8f, 7.5f, 14.5f, 4.5f, 14.5f, 11.5f, 8f, 14.5f); // right
            if (face == 4) Lines(g, Red, 1.2f, 10f, 9f, 13f, 12f);
        }

        static void Draw(Graphics g, string n)
        {
            switch (n)
            {
                // ---------------------------------------------------------------- files
                case "new": Page(g); break;
                case "open":
                    Poly(g, FolderD, FolderD, 1.5f, 3f, 6f, 3f, 7.5f, 4.5f, 13f, 4.5f, 13f, 13.5f, 1.5f, 13.5f);
                    Poly(g, Folder, FolderD, 3.5f, 7f, 15f, 7f, 13f, 13.5f, 1.5f, 13.5f); break;
                case "folder":
                    Poly(g, Folder, FolderD, 1.5f, 3f, 6f, 3f, 7.5f, 4.5f, 14.5f, 4.5f, 14.5f, 13.5f, 1.5f, 13.5f);
                    Lines(g, C(0xF6DB91), 1f, 2.5f, 6f, 13.5f, 6f); break;
                case "folderopen":
                    Poly(g, FolderD, FolderD, 1.5f, 3f, 6f, 3f, 7.5f, 4.5f, 13f, 4.5f, 13f, 13.5f, 1.5f, 13.5f);
                    Poly(g, AmberL, FolderD, 3.5f, 7f, 15f, 7f, 13f, 13.5f, 1.5f, 13.5f); break;
                case "save": Floppy(g, 0, 0, 1f, Blue); break;
                case "saveall": Floppy(g, 4.5f, 0, 0.72f, BlueL); Floppy(g, 0, 4.5f, 0.72f, Blue); break;
                case "savevehicle": Floppy(g, 0, 0, 1f, Blue); Disc(g, Green, C(0x1D6B28), 12.5f, 12.5f, 3.2f); Lines(g, White, 1.3f, 11f, 12.5f, 14f, 12.5f); Lines(g, White, 1.3f, 12.5f, 11f, 12.5f, 14f); break;
                case "export": Page(g); Lines(g, Green, 1.8f, 5f, 10f, 11f, 10f); Poly(g, Green, Green, 9f, 7.5f, 12.5f, 10f, 9f, 12.5f); break;
                case "import": Page(g); Lines(g, Blue, 1.8f, 11f, 10f, 5f, 10f); Poly(g, Blue, Blue, 7f, 7.5f, 3.5f, 10f, 7f, 12.5f); break;
                case "image":
                    Box(g, White, Ink, 1.5f, 2.5f, 13f, 11f); Poly(g, C(0x6BAF5B), Color.Empty, 2f, 13f, 6f, 7.5f, 9f, 11f, 11f, 9f, 14f, 13f); Disc(g, Amber, Color.Empty, 11f, 5.5f, 1.6f); break;
                case "excel":
                    Box(g, C(0x1D7044), C(0x14532F), 1.5f, 1.5f, 13f, 13f);
                    using (var f = new Font("Arial", 8f, FontStyle.Bold)) using (var b = B(White)) { var sf = new StringFormat { Alignment = StringAlignment.Center, LineAlignment = StringAlignment.Center }; g.DrawString("X", f, b, new RectangleF(0, 0.5f, 16, 16), sf); }
                    break;
                case "notes": Page(g); for (int i = 0; i < 4; i++) Lines(g, Steel, 1f, 5.5f, 7f + 2f * i, 11.5f, 7f + 2f * i); break;
                case "lock":
                    using (var p = P(Ink, 1.6f)) g.DrawArc(p, 4.5f, 1.5f, 7f, 8f, 180, 180); Lines(g, Ink, 1.6f, 4.5f, 5.5f, 4.5f, 7.5f); Lines(g, Ink, 1.6f, 11.5f, 5.5f, 11.5f, 7.5f);
                    Box(g, Amber, FolderD, 3f, 7.5f, 10f, 7f); Disc(g, Ink, Color.Empty, 8f, 10.5f, 1.1f); break;

                // ---------------------------------------------------------------- the vehicle and its subsystems
                case "vehicle": case "assembly":
                    Poly(g, Blue, C(0x1E4C80), 1f, 10.5f, 1.5f, 8f, 5f, 7.5f, 7f, 5f, 11f, 5f, 13f, 7.5f, 15f, 8.5f, 15f, 10.5f);
                    Poly(g, BlueL, Color.Empty, 7.5f, 5.8f, 10.6f, 5.8f, 12f, 7.5f, 6.4f, 7.5f);
                    Disc(g, Ink, Color.Empty, 4.5f, 11f, 2.4f); Disc(g, SteelL, Color.Empty, 4.5f, 11f, 1f); Disc(g, Ink, Color.Empty, 12f, 11f, 2.4f); Disc(g, SteelL, Color.Empty, 12f, 11f, 1f); break;
                case "chassis":
                    Lines(g, Steel, 1.6f, 1.5f, 11f, 4f, 5f, 12f, 5f, 14.5f, 11f, 1.5f, 11f); Lines(g, Steel, 1.2f, 4f, 5f, 6f, 11f, 9f, 5f, 11f, 11f, 12f, 5f);
                    Disc(g, Amber, FolderD, 8f, 8.2f, 1.8f); break;
                case "susp": case "kinematics":
                    Lines(g, Steel, 1.5f, 2f, 4f, 10f, 5.5f, 2f, 7f); Lines(g, Steel, 1.5f, 2f, 9.5f, 10f, 11f, 2f, 12.5f);
                    Lines(g, Orange, 1.4f, 3.5f, 11.2f, 9.6f, 6.2f);
                    Lines(g, Ink, 2.2f, 10f, 5f, 10.6f, 11.5f); using (var p = P(Ink, 1.5f)) g.DrawArc(p, 9.5f, 2f, 6f, 12f, -80, 160); break;
                case "spring":
                    Lines(g, Ink, 1.4f, 8f, 1f, 8f, 3f); Lines(g, Green, 1.6f, 8f, 3f, 12f, 4.5f, 4f, 6f, 12f, 7.5f, 4f, 9f, 12f, 10.5f, 4f, 12f, 8f, 13f); Lines(g, Ink, 1.4f, 8f, 13f, 8f, 15f);
                    Lines(g, Ink, 1.6f, 5f, 1f, 11f, 1f); Lines(g, Ink, 1.6f, 5f, 15f, 11f, 15f); break;
                case "damper":
                    Box(g, SteelL, Ink, 5.5f, 7f, 5f, 7.5f); Lines(g, Ink, 1.4f, 8f, 1.5f, 8f, 7f); Lines(g, Ink, 1.6f, 4f, 1.5f, 12f, 1.5f); break;
                case "tyre":
                    Disc(g, C(0x2B2F33), Color.Empty, 8f, 8f, 7f); Disc(g, C(0xB8C2CC), C(0x6C7A88), 8f, 8f, 3.8f); Disc(g, C(0x55606B), Color.Empty, 8f, 8f, 1.2f);
                    for (int i = 0; i < 5; i++) { double a = i * 2 * Math.PI / 5; Lines(g, C(0x6C7A88), 0.8f, 8f, 8f, 8f + 3.2f * (float)Math.Cos(a), 8f + 3.2f * (float)Math.Sin(a)); }
                    break;
                case "aero":
                    using (var path = new GraphicsPath())
                    {
                        path.AddBezier(1.5f, 9f, 4f, 4.5f, 10f, 4.5f, 14.5f, 7.5f); path.AddBezier(14.5f, 7.5f, 10f, 8.5f, 5f, 10.5f, 1.5f, 9f);
                        using (var b = B(Blue)) g.FillPath(b, path); using (var p = P(C(0x1E4C80))) g.DrawPath(p, path);
                    }
                    Lines(g, BlueL, 1f, 1f, 3.5f, 6f, 2.8f, 12f, 3.8f); Lines(g, BlueL, 1f, 2f, 13f, 7f, 12.8f, 14f, 11f); break;
                case "motor": case "powertrain":
                    for (int i = 0; i < 8; i++) { var st = g.Save(); g.TranslateTransform(8, 8); g.RotateTransform(i * 45); Box(g, Orange, C(0xA2520F), -1.4f, -7.4f, 2.8f, 3f); g.Restore(st); }
                    Disc(g, Orange, C(0xA2520F), 8f, 8f, 5f); Disc(g, White, C(0xA2520F), 8f, 8f, 2f); break;
                case "brake":
                    Disc(g, SteelL, Ink, 8f, 8f, 6.8f); Disc(g, Color.White, Ink, 8f, 8f, 2.2f);
                    for (int i = 0; i < 6; i++) { double a = i * Math.PI / 3 + 0.3; Disc(g, Steel, Color.Empty, 8f + 4.5f * (float)Math.Cos(a), 8f + 4.5f * (float)Math.Sin(a), 0.7f); }
                    Poly(g, Red, C(0x8E2219), 9.5f, 0.8f, 15f, 3.5f, 13.5f, 7.5f, 10.5f, 5f); break;
                case "flag": case "track":
                    Lines(g, Ink, 1.5f, 2.5f, 15f, 2.5f, 1.5f);
                    Box(g, White, Ink, 3f, 2f, 11f, 7f);
                    using (var b = B(C(0x222222))) for (int r = 0; r < 2; r++) for (int c = 0; c < 4; c++) if ((r + c) % 2 == 0) g.FillRectangle(b, 3f + c * 2.75f, 2f + r * 3.5f, 2.75f, 3.5f);
                    break;
                case "environment": case "globe":
                    Disc(g, C(0x4A90D9), C(0x1E4C80), 8f, 8f, 6.5f);
                    using (var p = P(White, 0.9f)) { g.DrawEllipse(p, 5f, 1.5f, 6f, 13f); g.DrawLine(p, 1.8f, 8f, 14.2f, 8f); g.DrawLine(p, 3f, 4.5f, 13f, 4.5f); g.DrawLine(p, 3f, 11.5f, 13f, 11.5f); }
                    break;
                case "steer":
                    Disc(g, Color.Empty, Ink, 8f, 8f, 6.2f, 2f); Lines(g, Ink, 1.8f, 2f, 8f, 14f, 8f); Lines(g, Ink, 1.8f, 8f, 8f, 8f, 14f); Disc(g, Red, Color.Empty, 8f, 8f, 1.8f); break;
                case "rig":
                    Box(g, Steel, Ink, 1f, 12.5f, 5.5f, 2f); Box(g, Steel, Ink, 9.5f, 12.5f, 5.5f, 2f);
                    Disc(g, C(0x2B2F33), Color.Empty, 3.75f, 9f, 3.3f); Disc(g, C(0x2B2F33), Color.Empty, 12.25f, 9f, 3.3f);
                    Lines(g, Blue, 1.6f, 3.75f, 5f, 3.75f, 3f, 12.25f, 3f, 12.25f, 5f); Lines(g, Green, 1.3f, 8f, 3f, 8f, 1f); break;
                case "mass":
                    Poly(g, C(0x55606B), C(0x2B2F33), 3f, 14.5f, 4.5f, 6f, 11.5f, 6f, 13f, 14.5f); using (var p = P(Ink, 1.5f)) g.DrawEllipse(p, 6f, 1.5f, 4f, 4.5f);
                    using (var f = new Font("Arial", 5.5f, FontStyle.Bold)) using (var b = B(White)) g.DrawString("kg", f, b, 4.6f, 8.2f); break;

                // ---------------------------------------------------------------- the parts (model browser)
                case "wishbone":
                    Poly(g, C(0xDCE6F2), Color.Empty, 1.5f, 3f, 1.5f, 13f, 14f, 8f);
                    Lines(g, Steel, 1.6f, 1.5f, 3f, 14f, 8f, 1.5f, 13f); Lines(g, Steel, 1.2f, 1.5f, 3f, 1.5f, 13f);
                    Disc(g, Amber, FolderD, 14f, 8f, 1.8f); Disc(g, Ink, Color.Empty, 1.5f, 3f, 1.3f); Disc(g, Ink, Color.Empty, 1.5f, 13f, 1.3f); break;
                case "rod":
                    Lines(g, Steel, 2f, 3f, 13f, 13f, 3f); Disc(g, Amber, FolderD, 3f, 13f, 2f); Disc(g, Amber, FolderD, 13f, 3f, 2f); break;
                case "upright":
                    Box(g, C(0x9FB4C8), Ink, 6f, 1.5f, 4f, 13f); Disc(g, White, Ink, 8f, 8f, 2.2f);
                    Lines(g, Ink, 1.2f, 10f, 3f, 13.5f, 3f); Lines(g, Ink, 1.2f, 10f, 13f, 13.5f, 13f); Lines(g, Ink, 1.2f, 2.5f, 10f, 6f, 10f); break;
                case "rocker":
                    Poly(g, C(0xB8C7D6), Ink, 2f, 12f, 14f, 9f, 7f, 2f); Disc(g, White, Ink, 2f, 12f, 1.6f); Disc(g, Amber, FolderD, 14f, 9f, 1.6f); Disc(g, Amber, FolderD, 7f, 2f, 1.6f); break;
                case "part":
                    Poly(g, C(0xB9CDE5), Ink, 8f, 1.5f, 14.5f, 4.5f, 8f, 7.5f, 1.5f, 4.5f); Poly(g, C(0x7EA3CF), Ink, 1.5f, 4.5f, 8f, 7.5f, 8f, 14.5f, 1.5f, 11.5f); Poly(g, C(0x4F7DB5), Ink, 8f, 7.5f, 14.5f, 4.5f, 14.5f, 11.5f, 8f, 14.5f); break;
                case "cm":
                    // the centre-of-mass symbol: a circle quartered black and white
                    Disc(g, White, Ink, 8f, 8f, 6f, 1.2f);
                    using (var b = B(Ink)) { g.FillPie(b, 2f, 2f, 12f, 12f, 180, 90); g.FillPie(b, 2f, 2f, 12f, 12f, 0, 90); }
                    break;

                // ---------------------------------------------------------------- run control
                case "run": Poly(g, Green, C(0x1D6B28), 4f, 2f, 14f, 8f, 4f, 14f); break;
                case "runbig": Disc(g, Green, C(0x1D6B28), 8f, 8f, 7f); Poly(g, White, Color.Empty, 6f, 4.5f, 12f, 8f, 6f, 11.5f); break;
                case "repeat":
                    using (var p = new Pen(Green, 2f)) g.DrawArc(p, 2f, 2.5f, 11f, 11f, 200, 290);
                    Poly(g, Green, Green, 1f, 5f, 5.5f, 5.2f, 3f, 9f); Poly(g, Green, C(0x1D6B28), 6.5f, 5.5f, 11f, 8f, 6.5f, 10.5f); break;
                case "stop": Box(g, Red, C(0x8E2219), 3f, 3f, 10f, 10f); break;
                case "setup":
                    Page(g); Lines(g, Ink, 1f, 5f, 7f, 12f, 7f); Lines(g, Ink, 1f, 5f, 10f, 12f, 10f); Lines(g, Ink, 1f, 5f, 13f, 9f, 13f);
                    Disc(g, Amber, FolderD, 9f, 7f, 1.3f); Disc(g, Amber, FolderD, 7f, 10f, 1.3f); break;
                case "home":
                    Poly(g, Red, C(0x8E2219), 1f, 8f, 8f, 1.5f, 15f, 8f, 13f, 8f, 8f, 3.8f, 3f, 8f);
                    Box(g, C(0xF2EEE4), Ink, 3.5f, 8f, 9f, 6.5f); Box(g, C(0x8A5A2B), Ink, 6.8f, 10f, 2.6f, 4.5f); break;
                case "runcontrol":
                    Box(g, White, Ink, 1.5f, 2.5f, 13f, 11f); Box(g, C(0x1E4C80), C(0x1E4C80), 1.5f, 2.5f, 13f, 2.5f);
                    Lines(g, Blue, 1f, 3f, 7f, 7f, 7f); Lines(g, Blue, 1f, 3f, 9f, 7f, 9f); Lines(g, Blue, 1f, 3f, 11f, 7f, 11f); Poly(g, Green, C(0x1D6B28), 9f, 6.5f, 13f, 9f, 9f, 11.5f); break;

                // ---------------------------------------------------------------- results
                case "plot": case "results":
                    Box(g, White, Ink, 1.5f, 1.5f, 13f, 13f); Lines(g, SteelL, 0.8f, 1.5f, 8f, 14.5f, 8f); Lines(g, SteelL, 0.8f, 8f, 1.5f, 8f, 14.5f);
                    Lines(g, Red, 1.4f, 2.5f, 12f, 5f, 9f, 8f, 10f, 10.5f, 5f, 13.5f, 3.5f); Lines(g, Blue, 1.2f, 2.5f, 13f, 6f, 12f, 9f, 12.5f, 13.5f, 8f); break;
                case "result":
                    Page(g); Lines(g, Red, 1.3f, 4.5f, 12.5f, 6.5f, 9.5f, 8.5f, 11f, 11.5f, 7f); break;
                case "animate":
                    Box(g, C(0x2B2F33), C(0x2B2F33), 1f, 3f, 14f, 10f); using (var b = B(White)) for (int i = 0; i < 5; i++) { g.FillRectangle(b, 2f + i * 2.8f, 3.8f, 1.4f, 1.2f); g.FillRectangle(b, 2f + i * 2.8f, 11f, 1.4f, 1.2f); }
                    Poly(g, AmberL, Color.Empty, 6f, 5.8f, 11f, 8f, 6f, 10.2f); break;
                case "table": case "keys":
                    Box(g, White, Ink, 1.5f, 2.5f, 13f, 11f); Box(g, C(0xD9E4F0), Ink, 1.5f, 2.5f, 13f, 2.8f);
                    for (int i = 0; i < 3; i++) Lines(g, SteelL, 0.8f, 1.5f, 7.5f + 2.6f * i, 14.5f, 7.5f + 2.6f * i); Lines(g, SteelL, 0.8f, 7f, 5.3f, 7f, 13.5f); break;
                case "overlay":
                    Box(g, White, Ink, 1.5f, 1.5f, 13f, 13f); Lines(g, Red, 1.4f, 2.5f, 11f, 6f, 7f, 9f, 9f, 13.5f, 4f);
                    using (var p = new Pen(Blue, 1.4f) { DashStyle = DashStyle.Dash }) g.DrawLines(p, new[] { new PointF(2.5f, 12.5f), new PointF(6f, 9f), new PointF(9f, 11f), new PointF(13.5f, 6f) }); break;
                case "log":
                    Box(g, C(0x1C2228), C(0x1C2228), 1f, 2f, 14f, 12f); Lines(g, C(0x48E06A), 1.2f, 2f, 10f, 4f, 10f, 5f, 5f, 7f, 12f, 9f, 6f, 10.5f, 9f, 14f, 9f); break;
                case "points": case "trophy":
                    Poly(g, Amber, FolderD, 4f, 2f, 12f, 2f, 11.5f, 7f, 8f, 9.5f, 4.5f, 7f); using (var p = P(FolderD, 1.2f)) { g.DrawArc(p, 1.5f, 2.5f, 3.5f, 4f, 90, 180); g.DrawArc(p, 11f, 2.5f, 3.5f, 4f, 270, 180); }
                    Box(g, Amber, FolderD, 7.2f, 9.5f, 1.6f, 3f); Box(g, C(0x8A5A2B), C(0x5C3B1B), 4.5f, 12.5f, 7f, 2.5f); break;
                case "library": case "versions":
                    Box(g, C(0x2F6DB5), Ink, 1.5f, 3f, 3f, 11.5f); Box(g, C(0x2E9E3E), Ink, 5f, 2f, 3f, 12.5f); Box(g, C(0xD23B2E), Ink, 8.5f, 4f, 2.6f, 10.5f);
                    var st2 = g.Save(); g.TranslateTransform(12.5f, 4.5f); g.RotateTransform(14); Box(g, Amber, Ink, 0, 0, 2.6f, 10f); g.Restore(st2); break;

                // ---------------------------------------------------------------- view
                case "view_iso": Cube(g, 0); break;
                case "view_front": Cube(g, 1); break;
                case "view_side": Cube(g, 2); break;
                case "view_top": Cube(g, 3); break;
                case "view_rear": Cube(g, 4); break;
                case "fit":
                    using (var p = P(Ink, 1.5f)) { g.DrawLines(p, new[] { new PointF(1.5f, 5.5f), new PointF(1.5f, 1.5f), new PointF(5.5f, 1.5f) }); g.DrawLines(p, new[] { new PointF(10.5f, 1.5f), new PointF(14.5f, 1.5f), new PointF(14.5f, 5.5f) }); g.DrawLines(p, new[] { new PointF(14.5f, 10.5f), new PointF(14.5f, 14.5f), new PointF(10.5f, 14.5f) }); g.DrawLines(p, new[] { new PointF(5.5f, 14.5f), new PointF(1.5f, 14.5f), new PointF(1.5f, 10.5f) }); }
                    Box(g, BlueL, Blue, 5f, 5f, 6f, 6f); break;
                case "camera":
                    Box(g, C(0x55606B), C(0x2B2F33), 1.5f, 4.5f, 13f, 9f); Box(g, C(0x55606B), C(0x2B2F33), 5f, 2.5f, 5f, 2f); Disc(g, C(0x9DC3EA), C(0x2B2F33), 8f, 9f, 3f); Disc(g, White, Color.Empty, 7f, 8f, 0.8f); break;
                case "eye": case "show":
                    using (var path = new GraphicsPath()) { path.AddBezier(1f, 8f, 4f, 3f, 12f, 3f, 15f, 8f); path.AddBezier(15f, 8f, 12f, 13f, 4f, 13f, 1f, 8f); using (var b = B(White)) g.FillPath(b, path); using (var p = P(Ink, 1.2f)) g.DrawPath(p, path); }
                    Disc(g, Blue, Color.Empty, 8f, 8f, 2.8f); Disc(g, C(0x111111), Color.Empty, 8f, 8f, 1.2f); break;
                case "grid":
                    using (var p = P(Steel, 1f)) for (int i = 0; i < 5; i++) { g.DrawLine(p, 1.5f + i * 3.25f, 1.5f, 1.5f + i * 3.25f, 14.5f); g.DrawLine(p, 1.5f, 1.5f + i * 3.25f, 14.5f, 1.5f + i * 3.25f); }
                    break;

                // ---------------------------------------------------------------- media (the animation)
                case "first": Box(g, Ink, Ink, 2.5f, 3f, 2f, 10f); Poly(g, Ink, Ink, 13.5f, 3f, 5.5f, 8f, 13.5f, 13f); break;
                case "play": Poly(g, C(0x1D6B28), C(0x1D6B28), 4f, 2.5f, 13.5f, 8f, 4f, 13.5f); break;
                case "pause": Box(g, Ink, Ink, 4f, 3f, 2.6f, 10f); Box(g, Ink, Ink, 9.4f, 3f, 2.6f, 10f); break;
                case "stepback": Poly(g, Ink, Ink, 10f, 3f, 3f, 8f, 10f, 13f); Box(g, Ink, Ink, 11.5f, 3f, 2f, 10f); break;
                case "stepfwd": Poly(g, Ink, Ink, 6f, 3f, 13f, 8f, 6f, 13f); Box(g, Ink, Ink, 2.5f, 3f, 2f, 10f); break;
                case "loop": using (var p = new Pen(Blue, 1.8f)) g.DrawEllipse(p, 2f, 4f, 12f, 8f); Poly(g, Blue, Blue, 9f, 2f, 12.5f, 4.2f, 9f, 6.5f); break;

                // ---------------------------------------------------------------- status and help
                case "ok": case "check": Disc(g, Green, C(0x1D6B28), 8f, 8f, 6.8f); Lines(g, White, 1.9f, 4.8f, 8.2f, 7f, 10.6f, 11.4f, 5.6f); break;
                case "warning":
                    Poly(g, Amber, C(0x9A6A06), 8f, 1.2f, 15f, 14.5f, 1f, 14.5f); Lines(g, Ink, 1.8f, 8f, 5.5f, 8f, 10f); Disc(g, Ink, Color.Empty, 8f, 12.3f, 1f); break;
                case "error": Disc(g, Red, C(0x8E2219), 8f, 8f, 6.8f); Lines(g, White, 1.9f, 5.3f, 5.3f, 10.7f, 10.7f); Lines(g, White, 1.9f, 10.7f, 5.3f, 5.3f, 10.7f); break;
                case "info": Disc(g, Blue, C(0x1E4C80), 8f, 8f, 6.8f); Lines(g, White, 1.9f, 8f, 7f, 8f, 11.8f); Disc(g, White, Color.Empty, 8f, 4.6f, 1.1f); break;
                // small arrows: a drop-down button's marker and a section's open / closed state
                case "dropdown": Poly(g, Ink, Color.Empty, 4.5f, 6.5f, 11.5f, 6.5f, 8f, 10.5f); break;
                case "expanded": Poly(g, Ink, Color.Empty, 4f, 6f, 12f, 6f, 8f, 11f); break;
                case "collapsed": Poly(g, Ink, Color.Empty, 6f, 4f, 11f, 8f, 6f, 12f); break;
                case "help":
                    Disc(g, Blue, C(0x1E4C80), 8f, 8f, 6.8f);
                    using (var f = new Font("Arial", 9f, FontStyle.Bold)) using (var b = B(White)) { var sf = new StringFormat { Alignment = StringAlignment.Center, LineAlignment = StringAlignment.Center }; g.DrawString("?", f, b, new RectangleF(0, 0.5f, 16, 16), sf); }
                    break;
                case "search": using (var p = P(Ink, 1.8f)) { g.DrawEllipse(p, 2f, 2f, 8.5f, 8.5f); g.DrawLine(p, 9.5f, 9.5f, 14f, 14f); } Disc(g, C(0xDCEBFA), Color.Empty, 6.25f, 6.25f, 3.2f); break;
                case "units": case "ruler":
                    var st3 = g.Save(); g.TranslateTransform(8, 8); g.RotateTransform(-35); Box(g, AmberL, FolderD, -7.5f, -2.6f, 15f, 5.2f);
                    using (var p = P(Ink, 0.9f)) for (int i = 0; i < 7; i++) g.DrawLine(p, -6f + i * 2f, -2.6f, -6f + i * 2f, i % 2 == 0 ? 0f : -1f); g.Restore(st3); break;
                case "messages": case "console":
                    Box(g, White, Ink, 1.5f, 2.5f, 13f, 11f); Box(g, C(0x1E4C80), C(0x1E4C80), 1.5f, 2.5f, 13f, 2.2f);
                    Lines(g, Ink, 1f, 3.5f, 7f, 10f, 7f); Lines(g, Green, 1f, 3.5f, 9f, 12f, 9f); Lines(g, Red, 1f, 3.5f, 11f, 8f, 11f); break;
                case "python": case "script":
                    Box(g, C(0x1C2228), C(0x1C2228), 1f, 2f, 14f, 12f); Lines(g, C(0x48E06A), 1.4f, 3.5f, 5.5f, 6.5f, 8f, 3.5f, 10.5f); Lines(g, White, 1.4f, 8f, 11f, 12f, 11f); break;
                case "settings": case "gear":
                    for (int i = 0; i < 8; i++) { var s4 = g.Save(); g.TranslateTransform(8, 8); g.RotateTransform(i * 45); Box(g, Steel, Ink, -1.3f, -7.3f, 2.6f, 2.8f); g.Restore(s4); }
                    Disc(g, Steel, Ink, 8f, 8f, 5f); Disc(g, White, Ink, 8f, 8f, 2f); break;
                case "dot_amber": Disc(g, Amber, C(0x9A6A06), 8f, 8f, 3.5f); break;
                case "dot_red": Disc(g, Red, C(0x8E2219), 8f, 8f, 3.5f); break;
                case "dot_grey": Disc(g, SteelL, Steel, 8f, 8f, 3.5f); break;
                default: Box(g, SteelL, Steel, 2.5f, 2.5f, 11f, 11f); break;
            }
        }

        /// <summary>The icon of a corner part (Template.MassRoles key).</summary>
        public static string ForRole(string role)
        {
            switch (role)
            {
                case "hub": return "tyre"; case "rotor": case "cal": return "brake"; case "motor": return "motor";
                case "uwb": case "lwb": return "wishbone"; case "toe": case "rod": return "rod"; case "upright": return "upright"; case "rocker": return "rocker";
            }
            return "part";
        }
        /// <summary>The icon of a subsystem in the model browser and the tool bars.</summary>
        public static string ForPart(Model.PartKind k)
        {
            switch (k)
            {
                case Model.PartKind.Chassis: return "chassis";
                case Model.PartKind.KinematicsFront: case Model.PartKind.KinematicsRear: return "susp";
                case Model.PartKind.Suspension: return "spring";
                case Model.PartKind.Tyres: return "tyre";
                case Model.PartKind.Aero: return "aero";
                case Model.PartKind.Powertrain: return "motor";
                case Model.PartKind.Brakes: return "brake";
                case Model.PartKind.Track: return "flag";
            }
            return "";
        }
    }
}
