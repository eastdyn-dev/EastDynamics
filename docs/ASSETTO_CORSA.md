# Assetto Corsa export

EastDynamics can write a vehicle as an Assetto Corsa car: the physics come from the project, and the car gets a box
model as a placeholder so it can be driven straight away. Replace the model with your own when you have one.

- App: **File > Export > Assetto Corsa car (physics, placeholder model)...**, then pick `assettocorsa\content\cars`.
  A folder named after the vehicle (lower case, underscores) is made there.
- Command line: `EastDynamicsCli export-ac <car folder> --project car.eastlap [--name "Screen name"]`.
  The folder's name is the car's id in Assetto Corsa; use lower case letters, digits and underscores.

The folder holds `data/` (unpacked), `<folder>.kn5` (placeholder model), `collider.kn5`, `ui/ui_car.json`,
`skins/default/` and `EastDynamics-export.txt`, which lists every number checked against the 15-DOF model side by
side and every approximation made. Assetto Corsa reads an unpacked `data/` folder in offline sessions; to race online,
pack it into `data.acd` with Content Manager or the official Car Tools.

## What carries over

| EastDynamics | Assetto Corsa |
| --- | --- |
| Wishbone and toe-link hardpoints | `suspensions.ini` double wishbones, so camber gain, bump steer, roll centres and anti-geometry come from the same points |
| Push rods, rockers, springs, ARBs (as wheel rates in heave and roll) | Heave springs carry the heave wheel rate, anti-roll bars the roll rate (corner springs are a token 1 N/m so the bump stops stay active) |
| Dampers (wheel-rate curves per mode) | Corner dampers = roll damping, heave dampers = the extra damping in heave, each fitted as slow/fast with a knee |
| Bump stop, droop limit | One linear stop rate (Assetto Corsa uses one rate for both) |
| Static camber and toe at design | `STATIC_CAMBER`, `TOE_OUT` |
| Mass, CG, sprung inertias | `car.ini`, with the hub inertias taken out so the totals match |
| Rack travel, rack per revolution, steering arm geometry | Steering ratio at centre and lock |
| PAC2002 `.tir` with the grip scale | Assetto Corsa's own tyre curve (version 10), fitted to the `.tir` at each axle's static load: peak friction and its load sensitivity, peak slip, fall-off, camber thrust and the camber effect on grip |
| Aero coefficients at static ride heights, front share, ride-height map | Body drag plus front and rear downforce elements at the axles; ride-height curves only when the map is not flat |
| Motor torque envelope, power limit, efficiency, reduction ratio | One torque curve at the motor shaft on a single fixed gear, automatic clutch |
| Brake torque at full pedal and bias | `brakes.ini` |
| ABS / traction control switches | `electronics.ini` |

Things Assetto Corsa cannot do the same way are listed in `EastDynamics-export.txt`: tyre shape is Assetto Corsa's
brush curve (not PAC2002), combined slip uses its friction circle, tyre temperature, pressure and wear are switched off,
progressive bump stops become linear, hydraulic brakes become a fixed share, torque vectoring is not exported.
For the closest match to EastDynamics, drive with track grip at 100 % and an ambient around 20 °C.

## Adding your own model

Make the model in Assetto Corsa's axes: **x to the car's left, y up, z forward, metres, origin on the ground under the
centre of gravity** (`car.ini`'s `GRAPHICS_OFFSET` moves it to the physics origin). Keep these node names, which Assetto
Corsa animates:

- `WHEEL_LF`, `WHEEL_RF`, `WHEEL_LR`, `WHEEL_RR` at the wheel centres (the tyre and rim go under them)
- `SUSP_LF` ... `SUSP_RR` (uprights, move with the wheel without spinning) and `DISC_LF` ... `DISC_RR`
- `STEER_HR`, `STEER_LR` (steering wheel, high and low detail), `COCKPIT_HR`, `COCKPIT_LR`

Export it as `<folder>.kn5` with the Assetto Corsa SDK's ksEditor (or replace the file named in `data/lods.ini`) and
update `data/colliders.ini` if the body size changes a lot. The physics do not depend on the model.

The car has no sound bank, so it is silent. Content Manager can borrow another car's sounds (Car > Sounds) for testing.
