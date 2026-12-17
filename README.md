<p align="center"><picture>
<source media="(prefers-color-scheme: dark)" srcset="docs/brand/lockup_dark.svg">
<img src="docs/brand/lockup_light.svg" alt="EastDynamics" width="520">
</picture></p>

<p align="center">
<b>Vehicle dynamics, kinematics and lap simulation for Formula Student / FSAE cars.</b><br>
Windows. Open source (MIT). Written by Eastyn Elcoate.
</p>

<p align="center">
<a href="https://github.com/eastdyn-dev/EastDynamics/releases/latest"><img alt="Latest release" src="https://img.shields.io/github/v/release/eastdyn-dev/EastDynamics?label=download"></a>
<a href="https://github.com/eastdyn-dev/EastDynamics/actions/workflows/build.yml"><img alt="Build" src="https://github.com/eastdyn-dev/EastDynamics/actions/workflows/build.yml/badge.svg"></a>
<a href="LICENSE"><img alt="MIT licence" src="https://img.shields.io/badge/licence-MIT-green"></a>
</p>

## What it does

- **Vehicle builder** with a versioned parts library: hardpoints, masses and inertias, springs and dampers, anti-roll bars,
  heave and roll elements, aero, tyres, brakes, steering and an EV powertrain, each a subsystem with its own versions and checks.
- **Kinematics:** double wishbones with push- or pull-rod rockers; bump, roll and steer curves, roll centres, anti-dive and
  anti-squat, Ackermann and bump steer; a virtual K&C rig. The 3-D views draw the whole corner, the rack and the steering column
  with its joints or bevel box, turning as the rack moves.
- **Tyres:** PAC2002 `.tir` files (Fy and Mz, Fx from a second file if you want), scaling factors and a choice of combined-slip
  model, and a Magic Formula fitter for your own test data (Fit from data, docs/TYRE_FITTING.md). Bring your own fits or
  data: the only tyre that comes with the program is the example car's made-up one.
- **Lap simulation** on one 15-DOF vehicle model: a g-g-v envelope, a line and speed plan inside the cones, and a lap driven by
  an NMPC driver. A track builder lays out cone courses; the Calder Park track and the FSAE-A 2026 The Bend preset are built in.
- **Multibody car** (Project Chrono): K&C, kerbs, rough roads, transient tests and laps on a full multibody model.
- **Analysis:** step steer, skidpad and acceleration events, yaw moment diagrams, LLTD and roll gradient, ride frequencies and
  damping, part loads in every link, sweeps, sensitivities and setup optimisation, tyre-derived kinematic targets, hardpoint,
  rocker and A-arm optimisers, and an FSAE points estimator.
- **Data:** MoTeC `.ld` log import and correlation, aero CFD summaries with ride-height maps, imports from DaveLap3D and
  SusProg3D, and exports to Excel, CSV, images, parameter files and FMI 2.0 FMUs.
- **Automation:** a command line (`EastDynamicsCli`) and a Python package for batch runs and your own scripts.

## Download

Get **`EastDynamics-<version>-Setup.exe`** from the [latest release](https://github.com/eastdyn-dev/EastDynamics/releases/latest) and run it
(Windows 10 or 11 with the .NET Framework 4.8, which Windows already has). It installs into Program Files, adds Start-menu and
desktop shortcuts, associates `.eastlap` files and puts the example car and tracks under `Examples`.

The app checks GitHub for a newer release once a day (Help > Check for updates, or turn it off there) and installs it only if you
say yes, after checking the download against the release's SHA-256.

## Getting started

EastDynamics opens with **no car**. Everything about a vehicle is stored in its project file (`.eastlap`).

New to it? Open the example car, **`Examples\QEV7.eastlap`** (QUT Motorsport's 2026 car, shared with a made-up tyre model),
and follow the [getting-started guide](docs/getting-started.md).

1. **Bring a car in.** File > Open project opens an `.eastlap` file. To start one, File > Import > DaveLap3D vehicle definition
   (`.vehicledef.xml`, for example from a hardpoint builder) brings in the hardpoints and masses; then fill in the subsystems
   under **Adjust**, and File > Import > SusProg3D adds suspension points and the steering column.
2. **Load your tyres** (double-click Tyres in the model browser, then Load .tir). The vehicle checks tell you what is still missing.
3. **Pick a track** (double-click Track in the model browser): a built-in one, the track builder, or your own CSV of cone lines or a driven line.
4. **Run something** from the Simulate menu or Run Control (Ctrl+2), then look at the results (F8). Save the vehicle
   (Ctrl+Shift+S) to make new versions of the subsystems you changed.

Tyre fits from the Tire Test Consortium are for TTC members only: load your own copy, and do not commit it anywhere public.

## Command line and Python

```
EastDynamicsCli info --project mycar.eastlap
EastDynamicsCli lap --project mycar.eastlap --set Vehicle.Tyres.GripScale=0.7
```

```python
from eastdynamics import Project
p = Project("mycar.eastlap")
p.set("Vehicle.Tyres.GripScale", 0.7)            # any project field, by path
print(p.characteristics()["RollGradient"])       # deg/g
```

See [`python/README.md`](python/README.md) and the scripts in `python/examples`.

## Build from source

The app is C# (.NET Framework 4.8, WinForms), the simulation core is C++ and the multibody engine is C++ on Project Chrono.

- **Linux (how the releases are built):** install the .NET SDK, `mono-devel` (for the reference assemblies), `g++-mingw-w64-x86-64`
  and `nsis`, then `./build.sh`. It builds the C++ core (`native/build.sh`), the app, the command line and the tests into `build/`.
  The multibody engine is prebuilt (`native/prebuilt`, see [`native/chrono/README.md`](native/chrono/README.md)).
- **Windows:** open `EastDynamics.csproj` in Visual Studio 2022 (or `dotnet build -c Release`); it copies the native DLLs from
  `build/` when they are there.
- **Tests:** `mono build/EastLapTests.exe public` (no car data needed; CI runs it) and `guard build/EastDynamics.exe` (checks the
  app carries no car or tyre data).
- **Installer:** `mono build/EastLapTests.exe examples dist/Examples`, then `makensis installer/EastDynamics.nsi`.

## Releases

Run `./set-version.sh X.Y.Z`, commit, then **Actions > Release > Run workflow** (or push a tag `vX.Y.Z`). GitHub Actions builds
the installer, attaches it with `SHA256SUMS.txt` to a release, and every installed copy is offered the update. Details in
[`UPDATES.md`](UPDATES.md).

## Contributing

Bug reports, feature requests and pull requests go through GitHub: see [`CONTRIBUTING.md`](CONTRIBUTING.md). Do not commit
car files, tyre fits or logs that are not yours to share.

## Models in brief

- **Kinematics:** an exact solver for the double-wishbone corner and its rocker, per wheel, tabulated over wheel travel and rack.
- **Tyres:** PAC2002 Fy and Mz with an optional separate Fx fit; the friction ellipse works in normalised slip from the zero-force
  slips, so camber thrust survives under drive and braking. A grip scale correlates the fits to your track surface.
- **15-DOF model:** body x, y, yaw, heave, roll and pitch, four wheel-hop and four wheel-spin DOFs, with tyre relaxation, exact
  rocker kinematics, jacking by virtual work, non-linear dampers, ARB, bump stops, traction control and ABS, power limits and
  electrical losses. The aero map is evaluated every step at the axle ride heights.
- **Lap:** the envelope is measured at steady state from the 15-DOF model; the line is smoothed for least curvature inside the
  cone lines and never tighter than the car's full-lock circle; the NMPC driver drives it on the 15-DOF model.
- **Multibody:** every upright, wishbone, rocker and link, the rack and the wheels as Project Chrono bodies joined by joints.

## Known limitations

- **Setup optimisation** scores on the planned lap by default, which is smooth but optimistic: confirm a setup with the transient
  laps it reports. The search is local.
- **Driven laps** follow the line to about a tenth of a metre, so tight hairpins can still brush cones the planned line clears.
- **Part inertia** has no products of inertia; aero maps are held (not extrapolated) outside the CFD cases.
- **FMU:** flat road, no wind, no driver inside; fixed step; no state save and restore.
- **Windows only** for the app itself; the command line and tests also run on Linux with Mono.

## Licence

MIT, copyright Eastyn Elcoate: see [`LICENSE`](LICENSE). The program includes Project Chrono, Eigen and OpenLibm under their own licences
([`THIRD-PARTY-NOTICES.md`](THIRD-PARTY-NOTICES.md)).
