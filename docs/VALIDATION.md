# Physics validation

`EastLapTests physics` checks the 15-DOF vehicle model against physics you can work out by hand. It runs on a made-up example
car (`tests/PhysicsCar.cs`), so it needs no team's car, tyre or aero data, and CI runs it on every push.

```
./build.sh tests
mono build/EastLapTests.exe physics            # all four groups (about 30 s with the C++ core)
mono build/EastLapTests.exe physics energy     # or one group: energy, skidpad, lap, engines
EASTDYNAMICS_ENGINE=managed mono build/EastLapTests.exe physics   # the same checks on the C# engine
```

Every line prints the hand value, the model's value, the difference and the limit, so a failure says how far off it is.

## The example car

Every number in `PhysicsCar.cs` is invented for the tests. The car is laid out so that its behaviour can be worked out on
paper:

| | |
|---|---|
| Mass | 230 kg chassis with driver (CoG 790 mm ahead of the rear axle, 300 mm up) and 10 kg at each wheel centre: 270 kg, CG 285 mm high |
| Layout | wheelbase 1550 mm, track 1200 mm front and rear, wheel radius 200 mm |
| Suspension | parallel, equal-length, horizontal wishbones and a toe link parallel to them: the upright moves straight up and down, so there is no bump steer, no camber change against the body, no scrub at the design pose, and the roll centres are on the ground |
| Springs | wheel rates 30 N/mm front, 35 N/mm rear (no rockers), front anti-roll bar 10 N/mm at the wheel |
| Tyres | made-up PAC2002: peak friction 1.5, vertical stiffness 120 N/mm, cornering stiffness 20 x load per radian at the front and 30 x load at the rear (PKY2 is large, so the stiffness is very nearly proportional to load) |
| Aero | ClA 3.0 m², CdA 1.2 m², 45 % front, air 1.2 kg/m³ |
| Drive | two inboard motors on the rear wheels, 35 N m each, ratio 12, 95 % efficient, 80 kW limit |

`PhysicsCar.Car()` is the car with everything on. `PhysicsCar.Ideal()` turns off what the hand calculations leave out: the
aligning moment, camber thrust, load sensitivity, rolling resistance, the steering compliance (rack as a degree of freedom) and,
unless asked for, the aero.

## Energy

| Check | How | Limit |
|---|---|---|
| Free vibration keeps its energy | The car at rest, dropped from 15 mm up, 1 deg of roll and 0.5 deg of pitch, with the tyres' grip, every damper and the tyres' vertical damping off. The energy of the vertical motion (heave, roll and pitch of the body, the wheels, gravity, springs with their static preload, anti-roll bar, tyre springs) is measured from the static pose over 3 s. | within 0.5 % (it holds to 0.05 %) |
| The car only loses energy | The same drop with everything on. | never above where it started; under 5 % left after 1 s |
| Coast-down | From 25 m/s with no throttle or brake, against the hand equation (M + sum of I_wheel / R²) du/dt = -(ρ/2 CdA u² + Crr (M g + ρ/2 ClA u²)). | speed after 8 s within 0.5 % |
| Coast-down energy | Kinetic energy lost (body and wheel spin) against the work of drag, rolling resistance and tyre slip, added up from the model's outputs. | within 0.2 % |
| Acceleration | Full throttle from 3 m/s for 5 s: kinetic energy gained against the energy into the wheels less drag, rolling resistance and tyre slip; the battery energy is at least what reaches the wheels divided by efficiency / (1 + inverter loss), and the wheel power stays under the power limit. | within 0.2 %; 80 to 93.1 % of the battery energy at the wheels |

## Skidpad (steady cornering)

The `Ideal()` car is driven at 12 m/s with the steering held, at about 0.12 g, 0.23 g and 0.69 g, and its settled state is
compared with:

- **Lateral load transfer**, both axles: ΔFz_front + ΔFz_rear = M ay h / t (ΔFz is half the outside-minus-inside difference). Limit 2 %.
- **Its front share**: with the roll centres on the ground all of it goes through the springs, so the front share is the front's
  share of the roll stiffness. Each axle's roll stiffness is its wheel rate (spring + bar) in series with the tyre rate, times t²/2:
  front 21 600 N m/rad, rear 19 510 N m/rad, front share 0.525. Limit 2 %.
- **Body roll**: φ = M ay h / (K_front + K_rear). Limit 3 %. Like this formula, the 15-DOF model's roll equation has no
  M_s g h_s φ term (the body's weight moving outboard as it rolls); with it this car would roll about 1.6 % more.
- **Slip angles**: each axle carries M ay in the same split as its static load, so every tyre works at Fy / Fz = ay / g. On the
  tyre curve μ sin(C atan(B α)) with B C μ = cornering stiffness per unit load, α = tan(asin(ay / (g μ)) / C) / B. Limit 1.5 %.
- **Steer**: road-wheel steer = L / R + α_front - α_rear (the bicycle model). Limit 1 %.
- **Understeer gradient** between the two gentle runs: the bicycle model gives K = 1 / κ_front - 1 / κ_rear = 0.955 deg/g for
  linear tyres; between 0.12 and 0.23 g the tyre curve's own bend makes it 0.969 deg/g. Limit 3 %.
- **Skidpad limit speed** (`LapSim.Skidpad`, 9.125 m radius, with aero and no load sensitivity): M v² / R = μ (M g + ρ/2 ClA v²),
  so v = sqrt(μ g R / (1 - μ ρ ClA R / (2 M))) = 12.15 m/s. The model must reach 93 to 100.5 % of it: the driven rear tyres also
  carry the drive force against drag, and the path-following driver needs a little margin. It reaches about 96 %.

What the hand calculations leave out, and so sets the limits: the front wheels are steered, so their forces lean back by the
steer angle and the larger outside force pulls the nose out a little (about 1 % of the front slip angle at 0.7 g); the rear
tyres carry a little drive force (combined slip); roll moves the contact patches a fraction of a millimetre.

## Lap repeatability

A lap of the built-in Calder Park track with the path-following driver (no NMPC), on the example car and on copies 0.1 to
0.4 kg heavier:

- the same car twice gives exactly the same lap time;
- cars up to 0.4 kg apart are within 0.05 s (they are within about 0.02 s);
- the lap is within 3 % of its quasi-steady plan;
- with a 0.30 m line deviation limit, so the car leaves the line a few times a lap and the retry passes cut the speed plan
  there, every lap still finishes and the four cars are within 0.12 s (about 0.07 s). The retry passes first cut 4 % at a
  time until the lap finishes, then refine each cut by bisection (to 1 %), keeping a smaller cut only when the whole lap
  still finishes. With whole 4 % cuts the cars were 0.2 s apart.

The public tests also drive the example car (`examples/QEV7.eastlap`) round its walked line of The Bend and require the
15-DOF lap to finish, so a lap that runs out of retry passes (and would report only the planned time) fails the tests.

The NMPC lap is not checked here: each lap takes about 18 s, and its lap time still scatters between nearly identical cars
because the optimiser, with 4 iterations per solve, lands on different lines. Measured on this car and track, 16 cars
0.02 to 0.77 kg apart, all finishing without retry passes:

| NMPC gradient | Standard deviation | Range | Mean lap |
|---|---|---|---|
| forward difference, step 0.002 (before 4.4.0) | 0.40 s | 1.52 s | 78.94 s |
| central difference, step 0.05 (4.4.0) | 0.27 s | 1.06 s | 78.33 s |

The central difference costs about 30 % more time per lap (18 s against 14 s here). Compare setups with the path-following driver, or average several
NMPC laps, when the differences are under about half a second.

## Engines

The C++ core (`native/`) and the C# engine are built from the same model of the example car (everything on: aligning moment,
camber, combined slip, rack as a degree of freedom, tyre relaxation, aero, power limit).

- 300 random states and controls: the derivatives of all states, and the tyre forces, slips, loads, accelerations, aero and
  power agree to 1e-9 (relative). They agree to about 1e-12.
- A 4 s run with sine steer, throttle and then braking ends in the same state to 1e-7. It ends within about 1e-14.

The test fails if the C++ core is not built or not loaded (`native/build.sh`).
