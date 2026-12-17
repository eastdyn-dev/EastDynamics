# Releases and updates

EastDynamics updates itself from this repository's GitHub Releases. A desktop program cannot be *pushed* to, so it **pulls**: once
a day at start-up (Help > Check for updates at start-up) and from Help > Check for updates, it asks the GitHub API for the latest
release. If that release is newer than the installed version, it shows the release notes and offers to download the installer.
Nothing is downloaded or run without the user agreeing, and the download is checked against the SHA-256 that the release lists
(GitHub's own digest for the file, or the `SHA256SUMS.txt` attached to the release) before it runs.

## Making a release

1. `./set-version.sh 4.3.1` (it writes the version into the app, the installer and the Python package), then commit.
2. Start the **Release** workflow: on GitHub, **Actions > Release > Run workflow** (branch `main`). It makes the tag `v4.3.1` itself.
   Or push the tag from your own computer:

   ```
   git tag v4.3.1
   git push origin v4.3.1
   ```

3. The **Release** workflow (`.github/workflows/release.yml`) builds everything on Linux, runs the tests, builds
   `EastDynamics-4.3.1-Setup.exe`, writes `SHA256SUMS.txt` and publishes the release with both attached. The tag must match the
   version in the code, or the workflow stops and says so. Running it again for the same version replaces the files.
4. Edit the release notes on GitHub if you like: the app shows them. Two lines in the notes mark an update as required:

   ```
   Mandatory: true          every older version must update
   Minimum: 4.3.0           versions older than 4.3.0 must update
   ```

Pre-releases and drafts are not offered to users (the API's *latest release* skips them), so you can test a build as a
pre-release first.

## Notes

- Versions are compared numerically (`4.3.10` > `4.3.9`). A client never "updates" to an older or equal version.
- The update address is `https://api.github.com/repos/<owner>/<repo>/releases/latest` (`src/IO/Updater.cs`). A user or an IT
  department can point a copy elsewhere with `update.url` in `%APPDATA%\EastDynamics\settings.ini`: another `owner/repo`, another
  API address, or a plain `key = value` file on their own server (Version, Url, Sha256, Size, Minimum, Mandatory, Published, Notes).
- Unauthenticated GitHub API calls are limited per IP address (60 an hour), far more than a daily check needs, even for a whole
  team behind one connection.
- The installer runs on Windows; elsewhere the app downloads and checks it and says where it is.
