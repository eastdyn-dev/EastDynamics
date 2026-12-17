# Changelog

## Unreleased

- **Example car.** `examples/QEV7.eastlap` is QUT Motorsport's 2026 electric car, QEV7, shared by the team: hardpoints,
  masses, springs and dampers, aero map, powertrain, brakes and steering column. Its tyres are a made-up PAC2002 fit of a
  generic 16 x 7.5-10 slick (`examples/tyres`), not team or TTC data. It laps its walked line of The Bend in about 81 s
  with a perfect driver (inside a 0.15 m corridor round the line, so it cannot cut through the cones). The installer puts it
  in the Examples folder, and the public tests check it opens, builds and carries no team tyre data.
- **Getting-started guide** for new members: [`docs/getting-started.md`](docs/getting-started.md).

## 4.3.2

- **Points estimator works on any track.** A track without cone boundaries or curvature columns (for example a walked line
  with x, y, z and width) stopped Run competition, Sensitivity and Run map with "track CSV needs numeric columns". The
  points estimator now works out the curvature from the line, as the rest of the app does. Calder Park and cone-boundary
  tracks give the same results as before.

## 4.3.1

- **Points estimator: full parameter names.** The Cars tab, the Map tab, the sensitivity results and the Excel sheets (Cars,
  Field and Parameter help) show each parameter's full name, for example "Centre of gravity height [m]" instead of "h".
  Workbooks with the old short headers still import. The Options and Competition tabs use full names as well, and the
  sensitivity chart writes each parameter's name under its bar.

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
