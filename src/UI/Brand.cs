// EastDynamics - brand artwork (embedded PNGs from docs/brand) and the About dialog.
using System;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Windows.Forms;
using EastLap.IO;
using EastLap.Model;

namespace EastLap.UI
{
    public static class Brand
    {
        /// <summary>An embedded image resampled to the given height in pixels (null if the resource is missing).</summary>
        public static Image Image(string resource, int height)
        {
            try
            {
                using (var s = Res.Stream(resource))
                {
                    if (s == null) return null;
                    using (var src = System.Drawing.Image.FromStream(s))
                    {
                        int h = Math.Max(1, height), w = Math.Max(1, (int)Math.Round(src.Width * (double)h / src.Height));
                        var bmp = new Bitmap(w, h, System.Drawing.Imaging.PixelFormat.Format32bppArgb);
                        using (var g = Graphics.FromImage(bmp))
                        {
                            g.InterpolationMode = InterpolationMode.HighQualityBicubic; g.PixelOffsetMode = PixelOffsetMode.HighQuality; g.SmoothingMode = SmoothingMode.HighQuality;
                            g.DrawImage(src, new Rectangle(0, 0, w, h));
                        }
                        return bmp;
                    }
                }
            }
            catch { return null; }
        }
    }

    public static class AboutBox
    {
        public static void Show(IWin32Window owner)
        {
            var black = Theme.BrandBlack; var bone = Theme.BrandBone;
            var f = new Form
            {
                Text = "About " + AppInfo.Name, FormBorderStyle = FormBorderStyle.FixedDialog, MaximizeBox = false, MinimizeBox = false, ShowInTaskbar = false,
                StartPosition = FormStartPosition.CenterParent, BackColor = black, ForeColor = bone, Font = Theme.UiFont, ClientSize = new Size(Theme.Px(600), Theme.Px(380))
            };
            var logo = new PictureBox { Image = Brand.Image("logo_lockup.png", Theme.Px(72)), SizeMode = PictureBoxSizeMode.AutoSize, Location = new Point(Theme.Px(28), Theme.Px(28)), BackColor = black };
            var stripe = new Panel { BackColor = Theme.BrandGreen, Location = new Point(Theme.Px(28), Theme.Px(116)), Size = new Size(Theme.Px(544), Theme.Px(3)) };
            var stripe2 = new Panel { BackColor = Theme.BrandDeepGreen, Location = new Point(Theme.Px(28), Theme.Px(122)), Size = new Size(Theme.Px(300), Theme.Px(3)) };
            Label L(string t, int y, Font fo, Color c, int h = 22) => new Label { Text = t, Location = new Point(Theme.Px(28), Theme.Px(y)), Size = new Size(Theme.Px(544), Theme.Px(h)), Font = fo, ForeColor = c, BackColor = black, UseMnemonic = false };
            var ver = L($"Version {AppInfo.Version}{EastLap.Model.Edition.Label}", 138, Theme.Title, bone, 26);
            var eng = L("Simulation engine: " + EastLap.Native.NativeCore.Describe(), 168, Theme.UiFont, Theme.BrandGreen.Lighten(0.25), 22);
            var mbe = L("Multibody engine: " + (EastLap.Chrono.ChronoEngine.Available ? EastLap.Chrono.ChronoEngine.BuildInfo : "not found (reinstall EastDynamics: the installer includes it)"), 190, Theme.UiFont, Theme.BrandGreen.Lighten(0.25), 22);
            var desc = L("Vehicle builder with a versioned parts library, kinematics, aero packages with a ride-height map, lap simulation with one 15-DOF vehicle model " +
                "(g-g-v envelope, line and speed plan, lap driven by NMPC), a Project Chrono multibody car with a virtual K&C rig, kerbs and rough roads, MoTeC log correlation, " +
                "yaw moment diagrams, ride and damping, sweeps and sensitivities, tyre-derived kinematic targets, hardpoint / rocker / A-arm optimisers, the FSAE points estimator " +
                "and a Python scripting API.", 218, Theme.UiFont, Color.FromArgb(190, 190, 180), 80);
            var copy = L("© 2026 Eastyn Elcoate. Open source under the MIT licence.", 300, Theme.Small, Color.FromArgb(130, 132, 124), 20);
            var link = new LinkLabel { Text = EastLap.IO.Updater.Home.Replace("https://", ""), Location = new Point(Theme.Px(28), Theme.Px(320)), Size = new Size(Theme.Px(400), Theme.Px(20)), Font = Theme.Small, BackColor = black, LinkColor = Theme.BrandGreen.Lighten(0.25), ActiveLinkColor = bone };
            link.LinkClicked += (s, e) => EastLap.IO.Updater.Open(EastLap.IO.Updater.Home);
            var ok = Theme.Btn("OK", (s, e) => f.Close(), true, 90); ok.Location = new Point(Theme.Px(600 - 28 - 90), Theme.Px(380 - 28 - 30)); ok.Anchor = AnchorStyles.Bottom | AnchorStyles.Right;
            f.Controls.AddRange(new Control[] { logo, stripe, stripe2, ver, eng, mbe, desc, copy, link, ok });
            f.AcceptButton = ok; f.CancelButton = ok;
            f.ShowDialog(owner);
        }
    }

    static class ColorExt
    {
        /// <summary>Mixes the colour towards white by t (0..1).</summary>
        public static Color Lighten(this Color c, double t) => Color.FromArgb(c.A, (int)(c.R + (255 - c.R) * t), (int)(c.G + (255 - c.G) * t), (int)(c.B + (255 - c.B) * t));
    }
}
