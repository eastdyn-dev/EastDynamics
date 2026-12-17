# EastDynamics native simulation core (C++)

`EastDynamicsCore.dll` runs every time-domain inner loop of EastDynamics in C++. The C# application still builds
the car (parts, kinematic tables from Kernel A, rocker tables, tyres, aero map, powertrain) and hands the native
core one packed copy of the model; from then on the hot loops never touch managed code:

| C++ (`native/src`) | Replaces (C#) | Used by |
|---|---|---|
| `model.cpp` - 15-DOF derivative, RK4 step with ISO 8608 road input, model outputs | `VehicleModel.Derivative`, `Simulator.Step / Outputs` | every simulation: laps, envelope, events, skidpad, full-lock circles, characteristics, MMM, ride linearisation, sweeps, correlation |
| `tyre.cpp` - PAC2002 Fy / Mz / Fx, the four combined-slip methods | `Pac2002.Combined / VehicleForces` | inside the derivative |
| `expr.cpp` - value / map / expression inputs (brake bias, aero ClA / CdA / balance) | `ParamSource.Eval` (expressions are parsed in C# and sent as syntax trees) | inside the derivative |
| `drive.cpp` - track projection, path-following driver, NMPC predicted cost | `Track.Project`, `PathDriver.Update`, `NmpcController.Cost` | laps; one NMPC cost evaluation is a whole 1.5 s roll-out in a single native call |
| `api.cpp` - C interface and the reader of the packed model | - | `src/Native/NativeCore.cs`, `src/Native/NativePack.cs` |

The managed implementation is kept as the reference and as the fallback: if the DLL is missing, built for another
interface version, or turned off (File > C++ simulation engine, or the environment variable
`EASTDYNAMICS_ENGINE=managed`), the C# engine runs exactly as in 2.5.

## Numbers

Transcendental functions come from the bundled openlibm (FreeBSD msun, `third_party/openlibm`, BSD / MIT licences),
so the Windows DLL and the Linux test library use the same math routines whatever C runtime they are linked against (the tests here ran the Linux build).
The core is compiled with `-ffp-contract=off -fno-fast-math` (no fused multiply-adds, IEEE order of operations).
Where the C++ uses a closed form instead of the C# call sequence (sin(2 atan z) = 2z / (1 + z^2),
cos(atan z) = 1 / sqrt(1 + z^2), the wheel heading's cosine and sine from the spindle direction, load terms computed
once per tyre call) the results agree with the C# engine to rounding: `EastLapTests physics engines` checks it on a made-up car (see
`docs/VALIDATION.md`).

## Build

```
native/build.sh          # Windows x64 DLL (MinGW-w64, static runtime) + Linux .so, into ../build
native/build.sh win      # DLL only
```

The DLL depends only on `KERNEL32.dll` and `msvcrt.dll`. It must sit next to `EastDynamics.exe` (the installer and the
root `build.sh` put it there). With CMake (MSVC or MinGW): `cmake -S native -B native/out && cmake --build native/out --config Release`.

## Interface

`include/edcore.h`. Objects are immutable after creation except the wind (`ed_model_set_wind`) and the driver's
speed scales (`ed_driver_set_scale`), which the caller sets between runs; one model, track or driver can be used
from any number of threads at once (the NMPC's parallel finite-difference gradient does exactly that). The packed
model layout is versioned (`ED_ABI_VERSION`); the C# side refuses a DLL with another version.
