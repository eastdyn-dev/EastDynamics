// EastDynamics - Help > Check for updates, and the once-a-day check at start-up. It asks GitHub for the latest release
// (Updater), and if it is newer it shows what changed and can download the installer (checked against the release's SHA-256)
// and run it. Nothing is downloaded or run without the user saying so.
using System;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using EastLap.IO;
using EastLap.Model;

namespace EastLap.UI
{
    public static class UpdateCheck
    {
        public static string Url => Theme.ReadSetting("update.url", Updater.DefaultUrl);
        public static bool Auto { get => Theme.ReadSetting("update.auto", "1") == "1"; set => Theme.WriteSetting("update.auto", value ? "1" : "0"); }

        /// <summary>At start-up: if automatic checks are on and none ran today, check in the background and, if a newer version is
        /// offered (and not one the user skipped), tell the user.</summary>
        public static void OnStartup(MainForm owner)
        {
            if (!Auto || Edition.Dev) return;   // a dev build is not replaced by the public release
            string today = DateTime.UtcNow.ToString("yyyy-MM-dd"); if (Theme.ReadSetting("update.last", "") == today) return;
            Task.Run(() =>
            {
                var r = Updater.Check(Url); Theme.WriteSetting("update.last", today);
                if (r.State != UpdateState.Available) return;
                if (!r.Mandatory && Theme.ReadSetting("update.skip", "") == r.Manifest.Version) return;
                try { owner.BeginInvoke((Action)(() => Offer(owner, r, auto: true))); } catch { }
            });
        }

        /// <summary>Help > Check for updates: check now and report, offering the download when one is available.</summary>
        public static void Manual(MainForm owner)
        {
            if (Edition.Dev)
            {
                MessageBox.Show(owner, $"This is a dev build of {AppInfo.Name} {AppInfo.Version}. It doesn't update itself from GitHub, because a GitHub release is the public build (no team car or data). Install the next dev build when you get one.", "Updates", MessageBoxButtons.OK, MessageBoxIcon.Information);
                return;
            }
            owner.Status("Checking for updates...");
            Task.Run(() =>
            {
                var r = Updater.Check(Url); Theme.WriteSetting("update.last", DateTime.UtcNow.ToString("yyyy-MM-dd"));
                try
                {
                    owner.BeginInvoke((Action)(() =>
                    {
                        if (r.State == UpdateState.Available) Offer(owner, r, auto: false);
                        else if (r.State == UpdateState.UpToDate) { owner.Status(r.Message); MessageBox.Show(owner, r.Message, "Updates", MessageBoxButtons.OK, MessageBoxIcon.Information); }
                        else { owner.Status("Update check failed."); MessageBox.Show(owner, "Could not check for updates:\n\n" + r.Error + "\n\nUpdate address: " + Updater.Resolve(Url) + "\nReleases: " + Updater.ReleasesPage, "Updates", MessageBoxButtons.OK, MessageBoxIcon.Warning); }
                    }));
                }
                catch { }
            });
        }

        static void Offer(MainForm owner, UpdateResult r, bool auto)
        {
            var m = r.Manifest; owner.Status(r.Message);
            string nt = (m.NotesText ?? "").Trim(); if (nt.Length > 1200) nt = nt.Substring(0, 1200).TrimEnd() + "...\r\n(the full notes are on the release page)";
            string notes = nt.Length == 0 ? "" : "\r\n\r\nWhat's new:\r\n" + nt.Replace("\n", "\r\n");
            string size = long.TryParse(m.Size, out var b) && b > 0 ? $" (about {b / 1048576.0:0.#} MB)" : "";
            string head = (r.Mandatory ? "A required update is available." : "An update is available.") + "\r\n\r\n" +
                $"{m.Product} {m.Version}{(string.IsNullOrWhiteSpace(m.Published) ? "" : "  (" + m.Published + ")")}\r\nYou have {AppInfo.Version}." + notes +
                "\r\n\r\nDownload and install it now?" + size + (r.Mandatory ? "" : "\r\n(Yes installs it, No skips this version, Cancel reminds you next time.)");
            var buttons = r.Mandatory ? MessageBoxButtons.OKCancel : MessageBoxButtons.YesNoCancel;
            var ans = MessageBox.Show(owner, head, "EastDynamics update", buttons, MessageBoxIcon.Information);
            if (ans == DialogResult.Yes || ans == DialogResult.OK) DownloadAndRun(owner, m);
            else if (ans == DialogResult.No && !r.Mandatory) { Theme.WriteSetting("update.skip", m.Version); owner.Status("Skipping EastDynamics " + m.Version + "."); }
        }

        static void DownloadAndRun(MainForm owner, UpdateManifest m)
        {
            var dlg = new Form { Text = "Downloading EastDynamics " + m.Version, Width = Theme.Px(460), Height = Theme.Px(140), StartPosition = FormStartPosition.CenterParent, FormBorderStyle = FormBorderStyle.FixedDialog, MaximizeBox = false, MinimizeBox = false, ControlBox = false, Font = Theme.UiFont };
            var lbl = new Label { Dock = DockStyle.Top, Height = Theme.Px(30), Padding = new Padding(Theme.Px(10), Theme.Px(8), 0, 0), Text = "Downloading the installer and checking it..." };
            var bar = new ProgressBar { Dock = DockStyle.Top, Height = Theme.Px(24), Margin = new Padding(Theme.Px(10)), Minimum = 0, Maximum = 100, Style = ProgressBarStyle.Continuous };
            var barHost = new Panel { Dock = DockStyle.Top, Height = Theme.Px(36), Padding = new Padding(Theme.Px(10), 0, Theme.Px(10), 0) }; barHost.Controls.Add(bar);
            dlg.Controls.Add(barHost); dlg.Controls.Add(lbl);
            string path = null; Exception err = null;
            dlg.Shown += (s, e) => Task.Run(() =>
            {
                try { path = Updater.Download(m, p => { try { dlg.BeginInvoke((Action)(() => bar.Value = (int)Math.Round(Math.Max(0, Math.Min(1, p)) * 100))); } catch { } }); }
                catch (Exception ex) { err = ex; }
                try { dlg.BeginInvoke((Action)(() => dlg.Close())); } catch { }
            });
            dlg.ShowDialog(owner);
            if (err != null) { MessageBox.Show(owner, "The update was not installed:\n\n" + err.Message, "Update", MessageBoxButtons.OK, MessageBoxIcon.Warning); owner.Status("Update failed: " + err.Message); return; }
            if (path == null) return;
            if (Environment.OSVersion.Platform != PlatformID.Win32NT)
            {
                MessageBox.Show(owner, "The verified installer was downloaded to:\n\n" + path + "\n\nRun it to update (this build is not on Windows, so it was not launched).", "Update", MessageBoxButtons.OK, MessageBoxIcon.Information); return;
            }
            if (MessageBox.Show(owner, "The installer was downloaded and its checksum matches the release. EastDynamics will close so it can update. Continue?", "Install update", MessageBoxButtons.OKCancel, MessageBoxIcon.Information) != DialogResult.OK) { owner.Status("Update downloaded: " + path); return; }
            if (Updater.LaunchInstaller(path)) owner.Close();
            else MessageBox.Show(owner, "Could not start the installer. It is here:\n\n" + path, "Update", MessageBoxButtons.OK, MessageBoxIcon.Warning);
        }
    }
}
