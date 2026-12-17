# Changelog

## 4.3.0 (first open-source release)

- **Open source** under the MIT licence. Licensing removed (licence files, machine codes, the 30-day trial and the viewer
  mode); all features are available without a licence.
- **Updates from GitHub Releases.** The app checks the project's latest release once a day (Help > Check for updates), shows the
  notes and installs it if you agree, after checking the download against the release's SHA-256. Releases are built and published by
  GitHub Actions (`UPDATES.md`).
- **Help > EastDynamics on GitHub** and **Help > Report a problem** link to the project.
- From 4.2.2: **no built-in car.** The program starts empty and everything about a vehicle comes from its project file; the tracks
  stay built in. A vehicle without a `.tir` fails the vehicle checks instead of running on a built-in tyre.
- From 4.2.2: **the steering column in 3-D:** steering wheel, universal joints or a bevel box and the pinion on the rack, turning
  with the rack in the model view, the K&C rig and the animations, and imported from SusProg3D files.
