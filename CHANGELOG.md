# Changelog

## Unreleased

- **Public physics validation.** `EastLapTests physics` checks the 15-DOF model on a made-up example car that anyone can run:
  energy (a free vibration keeps its energy, the car only loses energy with its dampers and tyres, a coast-down against the
  drag and rolling resistance equation, the energy flows of an acceleration run), steady cornering against hand calculations
  (lateral load transfer and its split, body roll, slip angles, the understeer gradient, the skidpad limit speed) and the C++
  core against the C# engine. CI runs it on every push. `docs/VALIDATION.md` explains each check.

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
