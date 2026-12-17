// EastDynamics - updates over the internet from GitHub Releases. A desktop app cannot be "pushed" to; instead it pulls: once a
// day (and from Help > Check for updates) it asks the GitHub API for the project's latest release. If that release is newer, it
// offers to download the installer attached to it and checks the download against the SHA-256 that the release lists (GitHub's
// own asset digest, or the SHA256SUMS.txt the release workflow attaches) before running it. Nothing is downloaded or run without
// the user saying so.
//
// Releases are made by pushing a version tag (vX.Y.Z): the release workflow builds the installer, writes SHA256SUMS.txt and
// publishes both. Lines in the release notes can mark an update as required:
//   Mandatory: true               every older version must update
//   Minimum: 4.3.0                versions older than this must update
//
// A self-hosted mirror can serve the same thing as a plain "key = value" file instead (Version, Url, Sha256, Size, Minimum,
// Mandatory, Published, Notes); settings.ini's update.url points at either, or at "owner/repo" for another GitHub project.
using System;
using System.Collections.Generic;
using System.Globalization;
using System.IO;
using System.Linq;
using System.Net;
using System.Security.Cryptography;
using System.Text;

namespace EastLap.IO
{
    /// <summary>A release on offer: from the GitHub API or a "key = value" file.</summary>
    public sealed class UpdateManifest
    {
        public string Product = "EastDynamics", Version = "", Url = "", Sha256 = "", Size = "", Minimum = "", Mandatory = "false", Published = "", Notes = "";
        /// <summary>The release's web page (GitHub), for its full notes.</summary>
        public string Page = "";
        public static readonly string[] Fields = { "Product", "Version", "Url", "Sha256", "Size", "Minimum", "Mandatory", "Published", "Notes" };
        string Get(string k)
        {
            switch (k)
            {
                case "Product": return Product; case "Version": return Version; case "Url": return Url; case "Sha256": return Sha256; case "Size": return Size;
                case "Minimum": return Minimum; case "Mandatory": return Mandatory; case "Published": return Published; case "Notes": return Notes;
            }
            return "";
        }
        void Set(string k, string v)
        {
            switch (k)
            {
                case "Product": Product = v; break; case "Version": Version = v; break; case "Url": Url = v; break; case "Sha256": Sha256 = v; break; case "Size": Size = v; break;
                case "Minimum": Minimum = v; break; case "Mandatory": Mandatory = v; break; case "Published": Published = v; break; case "Notes": Notes = v; break;
            }
        }
        static string Clean(string s) => (s ?? "").Replace("\r", " ").Replace("\n", "\\n").Trim();
        public bool IsMandatory => Mandatory.Trim().Equals("true", StringComparison.OrdinalIgnoreCase);
        public string NotesText => (Notes ?? "").Replace("\\n", "\n");

        /// <summary>The "key = value" form (for a self-hosted mirror or a local test).</summary>
        public string ToText()
        {
            var sb = new StringBuilder("# EastDynamics release\r\n");
            foreach (var f in Fields) sb.Append(f).Append(" = ").Append(Clean(Get(f))).Append("\r\n");
            return sb.ToString();
        }
        public static UpdateManifest Parse(string text)
        {
            var m = new UpdateManifest();
            foreach (var raw in (text ?? "").Replace("\r", "").Split('\n'))
            {
                var line = raw.Trim(); if (line.Length == 0 || line[0] == '#') continue;
                int eq = line.IndexOf('='); if (eq <= 0) continue; m.Set(line.Substring(0, eq).Trim(), line.Substring(eq + 1).Trim());
            }
            return m;
        }

        /// <summary>
        /// A GitHub API release (releases/latest): the version from the tag (v4.3.0), the installer from the asset named
        /// EastDynamics-*-Setup.exe, its SHA-256 from the asset's digest or the SHA256SUMS.txt asset (fetched with sums), and
        /// "Mandatory: true" / "Minimum: x.y.z" lines in the notes.
        /// </summary>
        public static UpdateManifest FromGitHub(string json, Func<string, string> fetch)
        {
            var o = Json.Parse(json) as Dictionary<string, object> ?? throw new InvalidDataException("the release information is not a JSON object");
            string S(Dictionary<string, object> d, string k) => d != null && d.TryGetValue(k, out var v) && v != null ? Convert.ToString(v, CultureInfo.InvariantCulture) : "";
            if (o.ContainsKey("message") && !o.ContainsKey("tag_name")) throw new InvalidDataException("GitHub: " + S(o, "message") + " (has a release been published yet?)");
            var m = new UpdateManifest { Version = S(o, "tag_name").TrimStart('v', 'V'), Page = S(o, "html_url"), Notes = (S(o, "body") ?? "").Replace("\r", "") };
            var pub = S(o, "published_at"); m.Published = pub.Length >= 10 ? pub.Substring(0, 10) : pub;
            foreach (var line in m.Notes.Split('\n'))
            {
                var t = line.Trim().TrimStart('*', '-', ' ').Replace("**", "");
                if (t.StartsWith("Mandatory:", StringComparison.OrdinalIgnoreCase)) m.Mandatory = t.Substring(10).Trim().ToLowerInvariant().StartsWith("true") || t.Substring(10).Trim().ToLowerInvariant().StartsWith("yes") ? "true" : "false";
                else if (t.StartsWith("Minimum:", StringComparison.OrdinalIgnoreCase)) m.Minimum = t.Substring(8).Trim().TrimStart('v', 'V');
            }
            var assets = (o.TryGetValue("assets", out var a) ? a as List<object> : null) ?? new List<object>();
            var setup = assets.OfType<Dictionary<string, object>>().FirstOrDefault(x => S(x, "name").StartsWith("EastDynamics", StringComparison.OrdinalIgnoreCase) && S(x, "name").EndsWith("-Setup.exe", StringComparison.OrdinalIgnoreCase));
            if (setup == null) throw new InvalidDataException($"release {m.Version} has no EastDynamics-*-Setup.exe attached");
            m.Url = S(setup, "browser_download_url"); m.Size = S(setup, "size");
            var digest = S(setup, "digest");
            if (digest.StartsWith("sha256:", StringComparison.OrdinalIgnoreCase)) m.Sha256 = digest.Substring(7).Trim().ToLowerInvariant();
            else
            {
                var sums = assets.OfType<Dictionary<string, object>>().FirstOrDefault(x => S(x, "name").StartsWith("SHA256SUMS", StringComparison.OrdinalIgnoreCase));
                if (sums != null && fetch != null) m.Sha256 = Sums(fetch(S(sums, "browser_download_url")), S(setup, "name"));
            }
            return m;
        }

        /// <summary>The checksum for a file name in a sha256sum listing ("hash  name" per line), or "".</summary>
        public static string Sums(string listing, string name)
        {
            foreach (var raw in (listing ?? "").Replace("\r", "").Split('\n'))
            {
                var parts = raw.Trim().Split(new[] { ' ', '\t' }, 2, StringSplitOptions.RemoveEmptyEntries); if (parts.Length < 2) continue;
                if (parts[1].Trim().TrimStart('*').Equals(name, StringComparison.OrdinalIgnoreCase) && parts[0].Length == 64) return parts[0].ToLowerInvariant();
            }
            return "";
        }

        /// <summary>The numeric version (digits and dots) as a System.Version, or null.</summary>
        public static System.Version Number(string v)
        {
            var s = new string((v ?? "").TrimStart('v', 'V').TakeWhile(c => char.IsDigit(c) || c == '.').ToArray()); var parts = s.Split('.').Where(p => p.Length > 0).ToArray();
            if (parts.Length == 0) return null; while (parts.Length < 2) parts = parts.Concat(new[] { "0" }).ToArray();
            return System.Version.TryParse(string.Join(".", parts.Take(4)), out var ver) ? ver : null;
        }
    }

    public enum UpdateState { UpToDate, Available, Error }

    public sealed class UpdateResult
    {
        public UpdateState State; public UpdateManifest Manifest; public string Message = "", Error = "";
        public bool Newer, Mandatory;
    }

    public static class Updater
    {
        /// <summary>The project on GitHub (owner/repo): its releases are the updates, its page the home page.</summary>
        public const string Repo = "eastdyn-dev/EastDynamics";
        public const string Home = "https://github.com/" + Repo;
        public const string ReleasesPage = Home + "/releases";
        /// <summary>The default update address: the GitHub API's latest release. settings.ini's update.url can name another
        /// "owner/repo", another API address, or a "key = value" file.</summary>
        public const string DefaultUrl = "https://api.github.com/repos/" + Repo + "/releases/latest";

        /// <summary>An "owner/repo" setting becomes its API address; anything else is used as given.</summary>
        public static string Resolve(string url)
        {
            url = (url ?? "").Trim(); if (url.Length == 0) return DefaultUrl;
            if (!url.Contains("://") && !Path.IsPathRooted(url) && url.Count(c => c == '/') == 1) return "https://api.github.com/repos/" + url + "/releases/latest";
            return url;
        }

        /// <summary>Reads the latest release at url (GitHub API, http(s) or a local "key = value" file). Does not download the installer.</summary>
        public static UpdateResult Check(string url, string currentVersion = null)
        {
            var r = new UpdateResult();
            try
            {
                url = Resolve(url); string text = Fetch(url);
                var m = text.TrimStart().StartsWith("{") ? UpdateManifest.FromGitHub(text, Fetch) : UpdateManifest.Parse(text); r.Manifest = m;
                if (!string.IsNullOrEmpty(m.Product) && m.Product != "EastDynamics") { r.State = UpdateState.Error; r.Error = "the release is for another product (" + m.Product + ")"; return r; }
                var cur = UpdateManifest.Number(currentVersion ?? AppInfo.Version); var nv = UpdateManifest.Number(m.Version);
                if (nv == null) { r.State = UpdateState.Error; r.Error = "the release has no version"; return r; }
                r.Newer = cur == null || nv > cur;
                var min = UpdateManifest.Number(m.Minimum);
                r.Mandatory = m.IsMandatory || (min != null && cur != null && cur < min);
                if (!r.Newer) { r.State = UpdateState.UpToDate; r.Message = $"EastDynamics {AppInfo.Version} is up to date."; return r; }
                if (!(Uri.TryCreate(m.Url, UriKind.Absolute, out var u) && (u.Scheme == "https" || u.Scheme == "file"))) { r.State = UpdateState.Error; r.Error = "the release's download address is not valid (it must be https)"; return r; }
                r.State = UpdateState.Available; r.Message = $"EastDynamics {m.Version} is available (you have {AppInfo.Version}).";
                return r;
            }
            catch (WebException ex) when ((ex.Response as HttpWebResponse)?.StatusCode == HttpStatusCode.NotFound) { r.State = UpdateState.Error; r.Error = "no release found at " + url + " (none published yet, or the address is wrong)"; return r; }
            catch (WebException ex) when (RateLimited(ex)) { r.State = UpdateState.Error; r.Error = "GitHub's limit on update checks from this network (60 an hour per address) was reached; try again later"; return r; }
            catch (Exception ex) { r.State = UpdateState.Error; r.Error = ex.Message; return r; }
        }

        /// <summary>GitHub answers 403 or 429 with "rate limit" in the body when a network has used up its unauthenticated calls.</summary>
        static bool RateLimited(WebException ex)
        {
            if (!(ex.Response is HttpWebResponse h) || ((int)h.StatusCode != 403 && (int)h.StatusCode != 429)) return false;
            try { using (var sr = new StreamReader(h.GetResponseStream())) return sr.ReadToEnd().IndexOf("rate limit", StringComparison.OrdinalIgnoreCase) >= 0; } catch { return (int)h.StatusCode == 429; }
        }

        static string Fetch(string url)
        {
            if (Uri.TryCreate(url, UriKind.Absolute, out var u) && u.IsFile) return File.ReadAllText(u.LocalPath);
            if (File.Exists(url)) return File.ReadAllText(url);
            try { ServicePointManager.SecurityProtocol |= (SecurityProtocolType)3072; } catch { }   // TLS 1.2
            using (var wc = new WebClient())
            {
                wc.Headers[HttpRequestHeader.UserAgent] = "EastDynamics/" + AppInfo.Version;   // GitHub's API requires a user agent
                if (url.Contains("api.github.com")) wc.Headers[HttpRequestHeader.Accept] = "application/vnd.github+json";
                wc.Encoding = Encoding.UTF8; return wc.DownloadString(url);
            }
        }

        /// <summary>Downloads the release's installer to a temp file and checks its SHA-256 against the one the release lists.
        /// Returns the path on success; throws on a network error, a missing checksum or a mismatch. progress is 0..1 (may be null).</summary>
        public static string Download(UpdateManifest m, Action<double> progress = null)
        {
            string name = "EastDynamics-" + new string((m.Version ?? "update").Where(c => char.IsLetterOrDigit(c) || c == '.').ToArray()) + "-Setup.exe";
            string dir = Path.Combine(Path.GetTempPath(), "EastDynamicsUpdate"); Directory.CreateDirectory(dir); string path = Path.Combine(dir, name);
            string want = (m.Sha256 ?? "").Trim().ToLowerInvariant();
            if (string.IsNullOrEmpty(want)) throw new InvalidDataException("the release does not list the installer's checksum, so the download cannot be checked");
            if (Uri.TryCreate(m.Url, UriKind.Absolute, out var u) && u.IsFile) File.Copy(u.LocalPath, path, true);
            else
            {
                try { ServicePointManager.SecurityProtocol |= (SecurityProtocolType)3072; } catch { }
                using (var wc = new WebClient())
                {
                    wc.Headers[HttpRequestHeader.UserAgent] = "EastDynamics/" + AppInfo.Version;
                    if (progress != null) wc.DownloadProgressChanged += (s, e) => progress(e.ProgressPercentage / 100.0);
                    var done = new System.Threading.ManualResetEventSlim(false); Exception err = null;
                    wc.DownloadFileCompleted += (s, e) => { err = e.Error; done.Set(); };
                    wc.DownloadFileAsync(u, path); done.Wait(); if (err != null) throw err;
                }
            }
            string got = Sha256File(path);
            if (got != want) { try { File.Delete(path); } catch { } throw new InvalidDataException("the downloaded installer's checksum does not match the release (expected " + want.Substring(0, Math.Min(12, want.Length)) + "..., got " + got.Substring(0, 12) + "...); it was not run"); }
            progress?.Invoke(1); return path;
        }

        public static string Sha256File(string path)
        {
            using (var sha = SHA256.Create()) using (var fs = File.OpenRead(path)) return BitConverter.ToString(sha.ComputeHash(fs)).Replace("-", "").ToLowerInvariant();
        }

        /// <summary>Runs the downloaded installer and asks the app to close so files can be replaced. Windows only (elsewhere it
        /// just opens the file's folder). The caller exits after this returns true.</summary>
        public static bool LaunchInstaller(string path)
        {
            try
            {
                if (Environment.OSVersion.Platform == PlatformID.Win32NT) System.Diagnostics.Process.Start(new System.Diagnostics.ProcessStartInfo(path) { UseShellExecute = true });
                else System.Diagnostics.Process.Start(new System.Diagnostics.ProcessStartInfo(Path.GetDirectoryName(path)) { UseShellExecute = true });
                return true;
            }
            catch { return false; }
        }

        /// <summary>Opens a web page in the default browser.</summary>
        public static void Open(string url) { try { System.Diagnostics.Process.Start(new System.Diagnostics.ProcessStartInfo(url) { UseShellExecute = true }); } catch { } }
    }
}
