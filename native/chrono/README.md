# EastDynamicsChrono: the multibody engine

`EastDynamicsChrono.dll` builds the car as a Project Chrono (11.0, Chrono::Vehicle) multibody system and runs manoeuvres on it. Each upright, wishbone, rocker and link, the rack and the wheels are bodies, connected by joints. The force laws are the 15-DOF model's, and the module reads the same packed model the 15-DOF C++ core reads (`EastDynamicsCore`, model ABI `ED_ABI_VERSION` in `native/include/edcore.h`). That includes the PAC2002 tyres with relaxation, spring curves and preloads, dampers, bump stops, the ARB, the aero map at the live ride heights, the powertrain with TC / ABS / LSD, the brakes and the path-following driver. So when the two engines disagree, the cause is the mechanics: real linkages instead of kinematic tables and virtual-work jacking.

## Build

The installer ships the DLL, so users have nothing to build. CI builds it from this folder on every build and release
(`.github/workflows/build.yml`, `release.yml`), so the DLL in the installer always reads the model ABI the app writes. The
copy in `native/prebuilt/win64/EastDynamicsChrono.dll` is for local builds (`build.sh` copies it into `build/` when there is
none), and CI fails if it falls behind the source.

**Windows DLL (cross-built on Linux):** one script fetches Project Chrono at a pinned commit, builds its core and vehicle
libraries with MinGW-w64 and then this module:

```
sudo apt install git cmake ninja-build g++-mingw-w64-x86-64 libeigen3-dev
native/chrono/build_mingw.sh              # build/EastDynamicsChrono.dll
native/chrono/build_mingw.sh --prebuilt   # also refreshes native/prebuilt/win64 (commit it after changing the model ABI)
python3 native/chrono/check_abi.py        # checks a DLL's interface and model ABI against the source
```

The first run builds Chrono (about 800 files) into `native/chrono/.chrono`; later runs reuse it and take a minute. With Visual
Studio 2022, build Chrono with `CH_ENABLE_MODULE_VEHICLE=ON` and `BUILD_SHARED_LIBS=OFF`, then this folder with CMake as below.

**Linux (tests, Python):** build Chrono 11 with `CH_ENABLE_MODULE_VEHICLE=ON`, then:

```
cmake -S native/chrono -B native/chrono/build -DCHRONO_SOURCE_DIR=<chrono> -DCHRONO_BUILD_DIR=<chrono-build> [-DEIGEN3_INCLUDE_DIR=<eigen>]
cmake --build native/chrono/build -j
cp native/chrono/build/libEastDynamicsChrono.so build/
```

Without `CHRONO_SOURCE_DIR` the module uses `find_package(Chrono COMPONENTS Vehicle)` against an installed Chrono.

If the DLL is missing, the app still runs: the multibody pages say so, and **File > About** shows whether the engine was found.

## C API (`include/edchrono.h`, `EDC_ABI_VERSION` 2)

```c
void* edc_car_create(const double* blob, int n, const char* geometry_json, char* err, int errlen);
int   edc_run(void* car, const char* spec_json, const char* csv_path, char* summary, int len, int* summary_needed,
              char* err, int errlen, edc_progress_fn progress, void* user);   // 0 ok, 1 error, 2 cancelled
int   edc_car_describe(void* car, char* out, int len);                       // bodies, joints, mass, DOF (JSON)
void  edc_car_free(void* car);
/* ABI 2: the same run with every recorded row handed to a callback while it computes (the Live view) */
typedef int (*edc_sample_fn)(const double* row, int n, const char* names, void* user);   // names '\n'-separated; non-zero = cancel
int   edc_run_live(void* car, const char* spec_json, const char* csv_path, char* summary, int len, int* summary_needed,
                   char* err, int errlen, edc_progress_fn progress, edc_sample_fn sample, void* user);
```

- `blob` is the 15-DOF model packed by `VehicleModel.PackNative()`.
- `geometry_json` comes from `ChronoEngine.GeometryJson()`, in mm and kg. It holds every hardpoint per corner, the part masses at their reference points (with each part's own inertia about its centre of mass, `"inertia": [ixx, iyy, izz]` in kg m², when given: added to the upright, the rod-carrying wishbone and the rocker bodies), the layout (push / pull rod and the part it is mounted on, heave / roll or coil-overs, which axle steers), the chassis mass, CoG and inertia, the joint compliance and the engine settings (`dt`, `collision`, `kappaRelax`, `solver`).
- The channels go to `csv_path` with `name [unit]` headers. They use the 15-DOF channel names, plus `load_*` member loads (+ tension) and the rig channels. `summary` receives a JSON object of numbers and arrays.

`tests/edc_test.cpp` is a command-line runner: `edc_test model.blob geometry.json spec.json [out.csv] [--describe]`. `EastDynamicsCli export-chrono <dir>` writes `model.blob` and `geometry.json` for it, and for the Python `MultibodyCar`.

## Run specs

Every spec is a JSON object with a `type` and these common keys: `dt` (s, default 5e-4), `sample_hz` (100), `grip` (a multiplier on the road grip) and `terrain`:

- `kerbs`: a list of `{x0, y0, psi_deg, length, n0, n1, height_mm, profile: trapezoid|sawtooth|sine|step, ramp, pitch}`
- `grip_patches`: `{x0, y0, x1, y1, factor}`
- `grid`: a height map `{nx, ny, x0, y0, dx, dy, z[mm]}`

| type | keys | summary |
|---|---|---|
| `settle` | `time` (2 s), `fixed` (chassis held) | wheel loads (and the 15-DOF static loads), travel, camber, toe and member loads at rest; total weight; ride-height change |
| `kc` | `tests` (heave, roll, steer, lateral, longitudinal, aligning, traction), `points` (21), `heave_mm` (40), `roll_deg` (2.5), `rack_mm` (full travel), `force_N` (1000), `moment_Nm` (100), `settle_s` | per corner: `camber_gain`, `bump_steer`, `wheel_rate`, `ride_rate`, `track_change`, `wheelbase_change`, `roll_camber`, `roll_steer`, `steer_gain`, `camber_compliance_lat`, `toe_compliance_lat`, `lateral_compliance`, `toe_compliance_long`, `long_compliance`, `toe_compliance_mz`, `jacking_brake`, `jacking_traction`; `roll_stiffness_front/rear`, `roll_stiffness_distribution_front`, `anti_dive_pct`, `anti_lift_pct`, `anti_squat_pct`, `steering_ratio` |
| `step_steer`, `sine_steer`, `freq_sweep` | `speed_kmh`, `rack_mm` or `steer_wheel_deg`, `t_start` (1 s), `ramp_s` (0.15), `duration`, `freq_hz`, `cycles`, `dwell` (sine with dwell), `f0_hz`, `f1_hz` | step: steady-state values, response time, overshoot, peak; sine with dwell: yaw-rate ratios at 1 s and 1.75 s; sweep: `freq_hz` with gain and phase arrays for yaw rate, ay, roll and body slip, `yaw_rate_bandwidth_hz` |
| `constant_radius` | `radius`, `speed_kmh`, `speed_end_kmh`, `laps`, `direction`, `road {class, seed}` | `max_ay`, understeer, roll and body-slip gradients |
| `straight` | `mode` accel / brake / coast / hold, `speed_kmh`, `distance` | `time`, `speed_end_kmh`, `max_ax`, `min_ax`, `stopping_distance`; per corner `Fz_max/min/mean`, `dynamic_load_coefficient`, `wheel_lift_time`, travel; `peak_load_*` |
| `kerb` | `speed_kmh`, `kerb {...}`, `side` left / right / both, `offset`, `distance`, `lead_m` (15) | as `straight` (the kerb starts at x = lead + 5 m) |
| `road` | `speed_kmh`, `distance`, `zl`, `zr` (mm), `dx` (m), or `road {class A-D, seed, gd}` | as `straight` |
| `lap` | `track {x, y, s, psi, k, length, closed}`, `vref`, `aref`, `lead_m` (25), `max_time`, `driver {preview_time, lateral_gain, heading_gain, speed_gain, yaw_rate_gain}` | `lap_time`, `max_ay`, `max_ax`, `min_ax`, `max_lateral_offset`, `avg_speed_kmh`, `energy_mech_kWh` |

`ChronoSpecs` (C#) and `eastdynamics.chrono.MultibodyCar` (Python) build these specs.

## Model notes

- **Wishbones:** a wishbone is two two-force legs (distance constraints) unless the rod is mounted on it. In that case the wishbone is a body, with a revolute pivot and a spherical ball joint. Compliance replaces the rigid links with stiff spring-dampers, and the pickups with bushings whose rotational stiffness is set from the radial stiffness and the leg length.
- **Rockers:** each rocker is a body on an ideal revolute; rocker-pivot compliance acts in series with the rod. Heave and roll elements run from rocker to rocker, and coil-overs from rocker to chassis. Every spring-damper is implicit in the time step.
- **Steering:** the rack is a prismatic body. With the rack DOF on, it is driven through the column compliance; otherwise it is driven by a position actuator. The pinion inertia is carried as rack mass, with a force that compensates its weight.
- **Tyres:** each tyre is the 15-DOF PAC2002 model (with relaxation) on Chrono's force-element tyre. The `envelope` contact (the default) filters the road over the contact patch, so kerbs and steps load the tyre the way a real carcass would.
- **Solver:** Euler implicit linearised, with sparse LU for the rigid car and sparse QR when any joint is compliant (LU pivoting is fragile with stiff bushings). A 0.5 ms step resolves the tyre, rack and bushing modes.
- **Known limitation:** if an arm carries the rod and its pickups and the rod are compliant too, its ball joint is kept rigid; the model description says so.
