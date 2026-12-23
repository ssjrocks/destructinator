# Vehicles: the node-beam soft body

Cars, trucks, buses and road tankers are soft bodies: a lattice of point masses (nodes) joined by beams that bend
and stay bent, on wheels with tyres, suspension, a drivetrain and brakes. The same solver is meant for aircraft and
ships' superstructures later (BUILD_PLAN M4). All the numbers below are game physics, set to behave like the real
vehicles in published tests.

Code: `Source/DestructCore/{Public,Private}/SoftBody/` (`NodeBeam`, `Vehicle`, `VehicleDesigns`), in the core, so
it builds and tests without Unreal; the game actor is `ADestructVehicle` (`Source/DestructGame`).

## The solver (`NodeBeam`)

- **Nodes and beams.** Each beam is elastic, then perfectly plastic. Past its crush force (compression) or yield
  force (tension) its rest length moves instead, so a crumpled front stays crumpled. Crushed below `minLength` of
  its built length it densifies (stiffness × `denseStiffness`): folded metal stacks up solid. Stretched past
  `breakStrain` of plastic strain it breaks.
- **Time step.** Semi-implicit Euler in substeps of at most 0.5 ms: 17 a 1/120 s world step. The lattice's
  stiffest beam sets the step it can take (a Gershgorin bound on its stiffness over the node masses), and
  `VehicleDesigns` keeps every vehicle's stable step above 0.5 ms: sedan 0.56 ms, truck 0.75, bus 0.77,
  tanker 0.79.
- **Contact.** Node spheres, plus skin points (each panel's centre and edge midpoints, weighted over its corner
  nodes), against oriented boxes. They collide with speculative pushout impulses and Coulomb friction. Skin points
  stop a thin pole slipping between nodes; a skin point stops colliding once its panel tears apart. Only boxes near
  the body's swept bounds are tested.
- **Unsprung mass.** The wheels, hubs and brakes ride on their struts' mount nodes. Along a strut they move on the
  spring; across it, their mass goes with the mount nodes ("cross mass"), so braking and cornering carry the whole
  car's mass.

## The vehicle (`Vehicle`)

- **Wheels.** Each wheel has a one-degree-of-freedom strut (spring and damper) from its mount nodes.
  - Tyres follow Pacejka's combined-slip magic formula (C 1.4, E 0.3, peak μ 1.0 on dry road).
  - Wheel spin is solved implicitly, so a locked or spinning wheel stays stable at 2 kHz.
  - ABS holds the slip near the peak.
- **Drivetrain.** An engine torque curve, an automatic gearbox, a final drive and the wheels driven, plus brakes,
  a hand brake and air and rolling drag.
- **Controls.** Throttle −1…1 (below zero it brakes, and once stopped it reverses), steer −1…1 (positive is right),
  and the hand brake.
- **Two modes.**
  - Standalone (`Vehicle(spec, at, yaw)` and `addFixedBox`), for tests.
  - In the debris world (`Vehicle(world, spec, at, yaw)`): it steps inside the world's advance (`beforeStep` and
    `afterStep`) against the world's boxes.
    - Debris pieces take its impulses directly in Jolt.
    - Blows on solids are summed per solid. `deliver()` hands them to `DebrisWorld::addBlow` between advances, and a
      building takes them through `applyImpulse` (the world drops blows on the ground).
    - `deliver()` also thaws frozen debris just ahead of the vehicle (`DebrisWorld::thawNear`), which it couldn't
      push while frozen.

## Designs (`VehicleDesigns`)

`buildLattice(LatticePlan)` builds a vehicle from stations along its length. Each station has a floor, a window line,
a roof and a half width, and there are 3 columns by 3 rows of nodes at each station.

- **Cells.** Each cell between stations has a stiffness and a crush force, divided over its straight beams and
  single diagonals. Each beam is weighted by the mass of the rows it joins, so the floor, which carries the load
  paths, is the strongest.
- **Rails and glass.** Rails (the frame or longitudinal members) multiply the floor beams; glass is weak.
- **Cabin.** The passenger cell is a set of stations whose nodes are kept for measuring the cabin.
- **Rigid blocks.** The engine and the rear engine are stiff blocks of nodes.
- **Payload groups.** A payload group spreads a mass over its stations' nodes.

| | nodes | beams | mass | wheels | layout |
|---|---|---|---|---|---|
| `sedan()` | 162 | 921 | 1.55 t | 4 | 4.7 m, front engine, front-wheel drive, 150 kW |
| `truck()` | 171 | 978 | 11.1 t | 6 | cab over, a box body on a ladder frame |
| `tanker()` | 171 | 978 | 6 t empty (24.9 t with 14 t in the test) | 6 | the truck with four tank compartments |
| `bus()` | 153 | 868 | 12.7 t | 4 | 12 m, rear engine 3.45 m behind the rear axle |

## Checked (`core/tests/SoftBodyTests.cpp`, all passing)

| Test | Result | Bound in the test, and its source |
|---|---|---|
| Beam elastic, plastic | energy held within the test's bound; plastic rest length 0.91 of built | exact |
| Sedan settles | 4 wheels down, tyre loads = weight within 3 %, 57 % on the front axle, body ≥ 0.1 m clear of the road | design |
| 0-100 km/h | 9.5 s | 7-10 s, published times for mid-size petrol sedans of that power |
| 100-0 km/h | 38.9 m | 35-40 m, published braking tests of mid-size cars (about 1 g) |
| Cornering | 0.92 g | μ 1.0 tyres |
| Full frontal, 56 km/h | dynamic crush 0.72 m, CFC 60 peak 37.9 g on the cabin, stopped at 87 ms, rebound 2.5 m/s, cabin 0.026 m, 73 % of the energy plastic | see below |
| Side pole, 29 km/h | 0.32 m left at the pole | 0.25-0.5 m, an estimate (below) |
| Truck, bus, tanker | settle clear of the road; 0-30 km/h in 4.5 / 4.8 / 10.8 s; 30-0 in 4.1 / 4.6 / 4.3 m; 0 beams broken | design |
| In a debris world | drives on the ground and pushes a crate to 8.2 m/s; 20.1 kN s into a wall, equal to what the world's loads show; a frozen crate stays still unless `deliver()` thaws it | exact |
| Frame time | 0.12 ms per 120 Hz frame for the sedan alone | under 1 ms |

**The frontal test and its sources.** The test is NCAP's full-frontal rigid barrier at 56 km/h (35 mph), NHTSA's
test procedure for FMVSS 208 and NCAP.
- Locey et al. (2012), *Homogenization of Vehicle Fleet Frontal Crash Pulses from 2000-2010*, Ann Adv Automot Med
  56:299-311 (<https://pmc.ncbi.nlm.nih.gov/articles/PMC3503406>):
  - Glass (2002), cited there, averaged 86 vehicles: a 28.7 g peak deceleration over a 120 ms pulse at 56 km/h.
  - Over model years 2000-2010, mid-size cars' peak deceleration rose by 0.40 g a year and their pulses shortened
    by 0.74 ms a year.
- NHTSA's test reports (<https://nrd-static.nhtsa.dot.gov/>) give each car's measured crush profile.
- The sedan's 37.9 g peak is above Glass's fleet average, as modern mid-size cars are. The test's bounds (crush
  0.55-0.75 m, 30-55 g, stopped in 55-95 ms) are estimates around these sources, not one car's report.
- The deceleration is the mean motion of all nodes behind the firewall, filtered at CFC 60 (SAE J211-1). The
  lattice cabin is softer than a real steel cell, so one node would ring.

**The pole test.** It is Euro NCAP's former perpendicular pole test: a 254 mm pole at 29 km/h, at the driver's
head. Today's protocol uses a 75° oblique pole at 32 km/h (Euro NCAP side impact protocol,
<https://www.euroncap.com/media/91702/euro-ncap-protocol-crash-protection-side-impact-v11.pdf>). The 0.25-0.5 m
bound for the crush left at the pole is an estimate; it hasn't been checked against a published test's intrusion.

## In the game

- **City streets.** Ground made of triangles (`DebrisWorld::addMeshSolid`) carries vehicles as a box does: each step
  the vehicle collects the triangles near it as one-sided faces (`ObstacleFace`), its wheels cast at them and its body
  presses on them. Checked in the core: flat out for 5 s with some steering a sedan ends in the same place on a mesh of
  2.5 m cells as on a box, to the centimetre, and a wall made of two triangles stops it (front crushed 1.2 m). A body
  node smaller than a ridge's angle can sink 4 cm into it: the wedge above a convex edge belongs to neither triangle.
- **Getting in.** G gets into the nearest car within 5 m (else the nearest crane within 8 m), and G again gets out
  on its left side with the hand brake on.
- **Driving.** At the wheel, W/S give throttle and brake (held, S reverses once stopped), A/D steer and Space is
  the hand brake. The camera orbits the car, and the tool line shows its speed, gear, crush and what it struck.
- **The actor.** `ADestructVehicle` draws the lattice's panels as a procedural mesh (paint, glass, dark trim,
  lamps and the inside), with the wheels as cylinders. It ticks before the debris world, steps inside the world's
  advance, and calls `deliver()` once a frame.
- **Script commands:**
  - `car spawn sedan|truck|tanker|bus X Y YAW`;
  - `car crash KIND B I J STOREY`: a car facing a column's outer face, 6.5 m off;
  - `car launch KMH`, `car throttle|steer|handbrake V`, `car payload GROUP KG`;
  - `car enter|exit|remove`;
  - `carinfo [all]`.
- **Checked headless** (`tools/scripts/vehicle.txt`, 12 checks in `tools/test_game.sh`):
  - The sedan stands, reaches 73 km/h in 6 s flat out, loses 35 km/h in 1 s of full braking, backs up at 21 km/h
    and turns right at full lock.
  - Rolled at 50 km/h into the walk-up's west wall, its front crumples 0.55 m and it strikes the wall with
    27.2 kN s (m(v + rebound) for 1.55 t), which wakes the building for each blow. The wall holds: one car at
    50 km/h doesn't knock out a brick party wall's pier here.
  - The truck, the tanker with 14 t and the bus stand on their wheels, and the bus reaches 31 km/h in 5 s.
- **Pictures.** `tools/scripts/vehicle_shots.txt` takes offscreen pictures: the sedan, truck and bus parked, and the
  sedan crumpled against the wall. The hull is right side out and the crumpled front shows.
- **Frame time in the game.** The soft body takes 0.10-0.34 ms a world step (17 substeps) and peaks at 0.47 ms.
  One step during the turn took 9.5 ms. It happened once, while eight other sessions' builds shared the CPU; the
  cause wasn't found.

## Building a road tanker (for the fuel stream)

```cpp
#include "SoftBody/Vehicle.h"
#include "SoftBody/VehicleDesigns.h"
using namespace dc::softbody;

Vehicle tank(world, tanker(), at /* m, world */, yaw /* rad */);   // steps inside world.advance from now on
for (int k = 0; k < 4; ++k) tank.setPayload(k, kg[k]);             // compartments 0-3, front to back; fuel mass, kg
// each frame, between the world's advances:
tank.deliver();                                                    // blows to buildings, thaw debris ahead
```

- **Draining.** `setPayload` can be called any time between advances: lower it as a compartment drains.
- **Finding a compartment's nodes.** Each compartment is a payload group. `spec().payload[k]` gives its first and
  last stations, and the nodes are `(station * 3 + column) * 3 + row`. For a leak or fire, check whether those
  nodes' beams broke (`body().brokenCount()`, per beam `body().broken(i)`) or whether the shell crushed in (the
  nodes' positions against `spec().nodes`).
- **In the game,** `ADestructVehicle::Spawn(World, "tanker", ...)` and `SetPayload(Group, Kg)` do the same, and
  `Physics()` gives the core `Vehicle`.

## Not modelled yet

- Glass that breaks, doors that open, a separate engine block that tears loose, and fuel or fire (the fuel
  stream's).
- Tyres that burst, wheels that break off or bend their struts. The struts stay on their mount nodes, however
  far those move.
- Aircraft and ships, which would use the same `NodeBeam`.
- Other cars driving under AI, trailers and articulated buses.
- The residual (static) crush in the frontal test is 0.77 m at the bumper. That is more than the 0.38-0.45 m
  maximum post-test crush in the two NHTSA reports looked at (2024 SUVs, stiffer than a sedan), so the front may
  spring back too little; not yet checked against a sedan's report.
