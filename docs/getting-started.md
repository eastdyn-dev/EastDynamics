# Getting started with EastDynamics

This guide is for new QUT Motorsport members (and anyone else) opening EastDynamics for the first time. It takes about an hour.
By the end you will have opened a real car, looked at its suspension, run a lap and a skidpad, changed something and seen
what it does to the lap time.

You don't need to know vehicle dynamics yet. Where a term comes up, there is a line on what it means.

## 1. Install

1. Download `EastDynamics-<version>-Setup.exe` from the
   [latest release](https://github.com/eastdyn-dev/EastDynamics/releases/latest) and run it. It needs Windows 10 or 11.
2. The installer adds a Start-menu entry and an **Examples** folder (Start menu > EastDynamics > Examples). That folder has:
   - `QEV7.eastlap`: the example car.
   - `Tyres\Example_16x7.5-10_made_up.tir`: the example car's tyre model.
   - The Calder Park and FSAE-A 2026 The Bend tracks.

## 2. About the example car

`QEV7.eastlap` is QUT Motorsport's 2026 electric car, QEV7, shared as the example. It holds the real hardpoints, masses,
springs and dampers, the 2026 undertray and shark-fin aero map, the two rear hub motors and battery, the brakes, the steering
column and a walked line of The Bend.

**The tyres are made up.** The team's real tyre data comes from the Tire Test Consortium (TTC), which only members may use, so it
can't be shared. The example uses a hand-made PAC2002 tyre file that behaves like a typical FSAE slick, so lap times are
close to what the team's tyre data gives but not the same. For real work, load the team's own `.tir` (step 8).

Some numbers to know the car by: 294 kg as modelled, 40 % of the weight on the front, a 1535 mm wheelbase, a CG 225 mm off the ground and 80 kW.

## 3. Open it

1. Start EastDynamics. It opens with no car: every car lives in its own project file (`.eastlap`).
2. **File > Open project** and pick `Examples\QEV7.eastlap`. Work on a copy if you want to keep the original as it is
   (**File > Save project as**).
3. Double-click the car at the top of the model browser for the **Vehicle summary**. It lists the mass, weight split, ride frequencies, roll gradient and the rest of
   the car's headline numbers.
4. **Edit > Vehicle checks** (or the warning icon on the tool bar) opens the vehicle checks. With the example car it should show nothing serious: this is
   where the app tells you what is missing or odd once you start changing things.

## 4. Look around the car

The **Model view** (Ctrl+1) draws the car in 3-D. The **Model browser** on the left lists everything in the car.

Every part of the car has its own page under **Adjust**:

| Page | What's there |
|---|---|
| Hardpoints (Ctrl+H) | The suspension points: wishbones, pushrods, rockers, tie rods, wheel centres. Values are in mm, x forward, y left, z up. |
| Chassis and masses | The chassis mass and CG, the corner masses, the driver and other lumps. |
| Springs, dampers and anti-roll bars | QEV7 uses heave and roll springs (one element for both wheels going up together, one for the car rolling) instead of one spring per corner. |
| Tyres | The `.tir` files, a grip scale and the combined-slip model. |
| Aerodynamics | Downforce (ClA), drag (CdA) and the aero balance, here from a ride-height map. |
| Powertrain | Motors, gear ratio, power limit and battery. |
| Brakes and steering | Brake bias and discs; rack travel per turn of the steering wheel and the steering column. |
| Track | The track a lap runs on. The example uses its walked line of The Bend. |

Try **Simulate > Suspension Analysis > Parallel Wheel Travel**: it moves both front wheels up and down and plots camber,
toe (bump steer) and the roll centre against wheel travel. Then **Steering** to see the Ackermann.

## 5. Run a lap

1. **Simulate > Full-Vehicle Analysis > Course Events > Lap**, then Run.
2. The results open in **Results** (F8): lap time, the speed trace, lateral and longitudinal g, slip angles, tyre loads and
   about a hundred other channels. QEV7 on the made-up tyres does the walked line of The Bend (1.1 km) in about **81 s**.
3. Plot speed against distance and find where the car is slowest. Those are the corners that cost the most time.

**Why is it faster than the real car?** The model driver is perfect: it uses every bit of grip in every corner, every lap.
Real drivers don't, so real times are slower (the fastest car at The Bend in 2026, a heavy-aero AWD car, did 1:28.4). The
project setting for this is the driver grip use (`Sim.DriverGripUse`, 1 = perfect): at 0.9 the lap is about 84 s.
**Tools > Log correlation** can fit it, or the tyre grip scale, to a logged MoTeC lap. For comparing two setups, the perfect driver is what you want: it shows what the
car can do, not how the driver felt that day.

The lap follows the walked line within 0.15 m (Track in the model browser, Racing line: **Corridor around the track's line**), as a car must between
the cones. The other line settings let the car use the whole 4.5 m track width, which on a walked line means driving
straight through the cones and a lap about 20 s too quick.

The lap is driven by a model driver on a 15-DOF (15 degrees of freedom) car model: the body moves in all six directions,
each wheel spins and moves up and down, and the steering rack moves.

## 6. Run the FSAE events

**Simulate > Full-Vehicle Analysis > Course Events > FSAE Dynamic Events** runs skidpad, acceleration, autocross and
endurance. **Tools > FSAE points estimator** turns times into competition points, which is how the team decides whether a
change is worth it.

## 7. Change something and compare

This is the part that matters: change one thing, run again, compare.

1. In **Chassis and masses** (double-click it in the model browser), add 10 kg to the chassis mass (243.7 to 253.7 kg).
2. Run the lap again. It gets slower by about a tenth of a second.
3. Open both runs in **Results** to overlay them.
4. Put the mass back. Now try **Tyres**: grip scale 0.65 to 0.60 (8 % less grip, like a cold or dusty track).
   The lap gets about 1.5 s slower. Tyre grip is worth far more than 10 kg.

Read the notes under the lap time when you compare. The lap is run up to six times, slowing the speed plan by 4 % wherever
the car slid off the line. If a run ends with "the car held the line for the whole lap", its time is the driven lap. If not,
the time is the speed plan's, and small changes can move it by up to a second either way. For small changes, the
**Lap (speed plan)** time is the steadier one to compare.

**Edit > Save vehicle** (Ctrl+Shift+S) keeps each changed subsystem as a new version, so you can go back to any earlier one
(**Edit > Load vehicle version**). **File > Save project** writes it all to the `.eastlap` file.

Good next experiments: front/rear roll stiffness (watch the LLTD and the understeer), aero balance, gear ratio against the
acceleration time, and brake bias.

## 8. Use the team's real tyres

QUT Motorsport members get the team's `.tir` files, the QEV7 car on them, tracks and logs from the private
[EastDynamics-team](https://github.com/eastdyn-dev/EastDynamics-team) repository (ask the repo owner for access; the link only
works once you have it). Clone it as the `private` folder inside your EastDynamics folder; its README explains the rest, including
the team build (`./build.sh dev`). Never copy those files into this repository or share them outside the team: TTC data is
for members only.

Double-click **Tyres** in the model browser and use **Load .tir** for the front (and the rear if it differs), then run the lap again. The grip scale
(0.65 in the example) brings the test-machine grip down to what a real track gives. The team tunes it against logged laps.

## 9. Scripts and batch runs

Everything in the app can also run without it, from the command line or Python. This is handy for sweeps.

```
EastDynamicsCli info --project QEV7.eastlap
EastDynamicsCli lap --project QEV7.eastlap --set Vehicle.Tyres.GripScale=0.6
```

```python
from eastdynamics import Project
p = Project("QEV7.eastlap")
print(p.characteristics()["RollGradient"])                     # 1.25 deg/g
print(p.sweep("Vehicle.ChassisMass", [233.7, 243.7, 253.7], metric="qss_lap_time"))
```

See [`python/README.md`](../python/README.md) and `python/examples` for more.

## 10. Where to go next

- **Help > Workflow** in the app walks through a full design loop.
- **Help > Report a problem or ask for a feature** opens a GitHub issue.
- The [README](../README.md) lists everything the app can do, and how to build it from source.
