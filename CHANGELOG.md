# Changelog

## Unreleased

- **Assetto Corsa export.** File > Export > Assetto Corsa car (and `EastDynamicsCli export-ac`) writes the vehicle as an
  Assetto Corsa car folder: suspension geometry from the hardpoints, heave and roll wheel rates, dampers, tyres fitted to
  the `.tir`, aero, motors, brakes and steering, with a box placeholder model to replace with your own. A report lists
  every number next to the 15-DOF model's and the approximations made. See [`docs/ASSETTO_CORSA.md`](docs/ASSETTO_CORSA.md).

## 4.4.0

- **Multibody engine works again.** The shipped `EastDynamicsChrono.dll` read an older model format (ABI 4) than the app
  writes (ABI 5), so the app switched the multibody car off in every release since it changed. The DLL is rebuilt for
  ABI 5 (Project Chrono 11.0.0-beta.2), CI now builds it from source on every run, and `native/chrono/build_mingw.sh`
  rebuilds it on Linux in one step.
- **Tyre fitter.** On the Tyres page (model browser), **Fit from data...** fits a complete PAC2002 `.tir` to tyre test data
  (MATLAB `.mat` or delimited text, z-up or z-down, units from the file): pure lateral, aligning moment, longitudinal and
  combined, with data-vs-fit plots, coefficient uncertainty and held coefficients reported. Also `EastDynamicsCli fit-tyre`.
  Written from the published equations (MIT). See [`docs/TYRE_FITTING.md`](docs/TYRE_FITTING.md).
- **Fewer duplicate commands.** Menus are File, Edit, View, Simulate, Tools and Help, one entry per command (the Adjust,
  Review and Settings menus are gone: Units is under Tools, 3-D background under View, Part loads and Log correlation under
  Tools). The tool bar drops the subsystem, tool and units icons. Simulate > Stop or Esc stops a run. The Model view loses
  its duplicate view list and background button.
- **Team builds.** `./build.sh dev` builds in a team's private cars, tyre fits and tracks (cloned as `private/`), for teams
  that keep their own data outside the public repo.
- **Steadier lap times when the car needs retry passes.** When the car leaves the line, the lap solver cuts the speed plan by
  4 % before that spot and drives the lap again until the lap finishes. It then refines each cut by bisection (to 1 %),
  keeping a smaller cut only when the whole lap still finishes, so nearly identical cars no longer end up a whole 4 % cut
  apart and a lap can only get faster than with whole cuts (the example car: 81.40 s before, 81.28 s now). A lap with
  failures takes two more passes per cut. If the car never finishes a lap, the notes now say there is no transient lap time.
- **Steadier NMPC laps.** The NMPC solver's gradient is a central difference with a wider step: lap-to-lap scatter between
  nearly identical cars drops by about a third (standard deviation 0.40 s to 0.27 s on Calder Park) and laps come out about
  0.6 s faster, for about 30 % more run time. The scatter is not gone; see `docs/VALIDATION.md`.
- **Physics validation: lap repeatability.** `EastLapTests physics lap` checks that nearly identical cars give nearly identical
  lap times, with and without retry passes (`docs/VALIDATION.md`).
- **Readable numbers.** Property grids show values to 6 significant figures instead of full double precision
  (617.165 rather than 617.16522084798589), and number lists read like "12 values, 2.468 to 4.191" instead of
  "Double[] Array". Run Control no longer repeats the status bar's message and engine state.
- **Run Control's Stop works.** While an analysis runs, the Run Control button reads Stop; it now stops the run instead
  of saying another analysis is running. The getting-started guide and README point at the model browser, Edit and Tools
  instead of the Adjust and Review menus that were removed.
- **Example car.** `examples/QEV7.eastlap` is QUT Motorsport's 2026 electric car, QEV7, shared by the team: hardpoints,
  masses, springs and dampers, aero map, powertrain, brakes and steering column. Its tyres are a made-up PAC2002 fit of a
  generic 16 x 7.5-10 slick (`examples/tyres`), not team or TTC data. It laps its walked line of The Bend in about 81 s
  with a perfect driver (inside a 0.15 m corridor round the line, so it cannot cut through the cones). The installer puts it
  in the Examples folder, and the public tests check it opens, builds and carries no team tyre data.
- **Getting-started guide** for new members: [`docs/getting-started.md`](docs/getting-started.md).
- **Page pass.** With no result open, the Results page shows its message across the full width and hides the empty
  animation and key-results panels. Point labels in the 3-D views and the START label on the track map sit on a
  translucent plate, so they stay readable over the geometry. Table column headers wrap instead of being cut off.
- **One look across the app.** Tabs, caption bars, overview cards and the Run Control banner use flat fills with hairline
  borders from one palette instead of mixed gradients and about 40 hard-coded colours. Drop-down buttons and the Track
  page's folding sections use drawn arrows instead of text characters, and the Track sections use the same blue headings
  as the other pages. The Hardpoints 3-D view has the Model view's icon tool bar. Code and script editors use the app's
  mono font. The main window, the progress bar and a few dialogs scale with the display setting, and the minimum window
  size fits a 1366 x 768 laptop.
- **Interface fixes.** Closed documents no longer react to project changes (closing Tyres, Vehicle data and others, then
  opening a project, could raise "DataGridView has no columns"). The document tabs get a list button when they don't fit.
  The live 3-D view and the plots no longer leak fonts and brushes while drawing. The two 3-D background menus stay in step.
  The vehicle summary no longer opens with all its text selected. A project that can't be opened from the command line
  now says why. Plots put the legend in the corner with the least data, show a constant line from zero, and track traces
  use round tick values. The Results page says what to do when no result is open, Log correlation's empty plots say to
  open a log, and disabled number fields drop the yellow "editable" fill. Damper groups in the property grid show their
  coefficients instead of a type name, and a plain (unmapped) input reads "Fixed value".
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
