# eastdynamics (Python)

Python scripting for EastDynamics: laps, sweeps, car characteristics, the multibody (Project Chrono) car (K&C rig, kerbs,
rough road, steering tests, full laps) and MoTeC log correlation.

```
pip install ./python            # from the EastDynamics folder (pandas optional, for DataFrames)
set EASTDYNAMICS_DIR=C:\Program Files\EastDynamics    (if it is not found automatically)
```

```python
from eastdynamics import Project

p = Project("mycar.eastlap")                     # a car project file (there is no built-in car)
p.set("Vehicle.Tyres.GripScale", 0.68)          # any project field, by path
lap = p.lap(multibody=True)                     # 15-DOF lap, and the multibody car on the same plan
print(lap["lap_time"], lap["multibody"]["lap_time"])
print(p.sweep("Vehicle.RearSprings.HeaveRate", [40, 50, 60], metric="lap_time"))
kc = p.multibody("kc", points=21)              # K&C rig: camber gain, bump steer, compliance, anti-dive, roll stiffness
log = p.log_compare("session.ld")              # MoTeC .ld / CSV against a lap on the logged path
car = p.multibody_car()                        # direct ctypes access for fast loops
r = car.kerb(speed_kmh=60, height_mm=30)
```

`Project` runs `EastDynamicsCli.exe` (Windows; `mono` elsewhere). `MultibodyCar` loads `EastDynamicsChrono.dll`
directly. Run specs and every summary value are listed in `native/chrono/README.md`; field paths are the project's
(see a saved `.eastlap` file). See `examples/`.

## Manoeuvres, linearisation, FMU and parameter files

```python
from eastdynamics import Project
p = Project("my_car.eastlap")
r = p.run("step", speed_kmh=60, sw_deg=40, duration=4,
          script="OUTPUT lat [g] = ay\nEVENT time > 3 : release steer", channels=["yaw_rate", "lat"])
lin = p.linearise(speed_kmh=80, ay_g=0.5, matrices_dir="abcd")   # modes, gains; A, B, C, D files
p.export_fmu("my_car.fmu", speed_kmh=60)                           # FMI 2.0 co-simulation FMU
p.export_params("my_car.edpar"); p.check_params("changes.edpar")   # parameter files
p.outputs()                                                         # every output channel with unit and meaning
```

`run` kinds: `step` (steering wheel step), `coast`, `torque_step` (hand torque, steering by torque), `release` (hands off from a steady turn). The project's run setup (integrator, imported channels, start state) applies.
