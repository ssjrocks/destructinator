# The truck crane

`dc::physics::Crane` (`Source/DestructCore/Public/Physics/Crane.h`) is a wheeled truck crane built from rigid
bodies in the debris world (Jolt, 120 Hz, world metres). In the game it carries the wrecking ball (tool 8,
`ADestructCrane`; docs/game.md says how to work it). It drives, sets up on outriggers, slews, luffs, hoists
and lets the ball fall free. It can be hit by debris and pushes the player, and it tips if it is overloaded.

## The model

| Part | What it is |
|---|---|
| Carrier | one body, 30 t, 11 x 2.55 x 1.0 m chassis and a cab; its centre of mass 0.3 m ahead of the middle and 0.1 m low |
| Wheels | 6 (front axle steers, the two rear axles are driven), radius 0.6 m, on Jolt's `WheeledVehicleController`: suspension 1.5 MN/m with 0.3 m of travel, an automatic five-speed gearbox, two differentials, brakes 60 kN m a wheel |
| Engine | 2400 N m, 2200 rpm |
| Outriggers | four beams out to 3.4 m each side and four jacks that push their pads 0.25 m below the wheels: part of the carrier's own shape (a mutable compound), so the crane stands on them as rigidly as on its chassis. They go out (0.6 m/s) and down (0.15 m/s) only when the crane is standing still |
| Upper works | a body on a slewing ring: 10 t of deck and cab and a 12 t counterweight 3 m behind the ring; slews at 0.2 rad/s (400 kN m) |
| Boom | 30 m, 4.5 t, a body hinged at its foot: luffs at 0.12 rad/s (5 MN m) between 10 and 82 degrees |
| Hoist | the ball's cable (DestructCore's `Striker`: docs/structure-solver.md, "Wrecking ball"), from the boom's tip: 1 m/s, lifts up to 53 kN, its brake holds 79 kN (twice and three times the 2.7 t ball's weight) whatever ball is on it: 0.9 to 3.6 t (docs/tools.md) |
| Drag line | from a fairlead on the upper works to the ball, hauling at up to 100 kN |

The slew and luff drives are motors on the hinges: while their lever is held, they run at the rate asked
for, reached at 0.1 rad/s^2 (no jerk on the boom); let go, they hold where they are (a stiff spring, 20 Hz).

**The ball and the crane are coupled through the cable.** The ball isn't a Jolt body: it is stepped by the
building it may touch, inside the frame's own steps (or by `ADestructCrane` in the open), since its contact with
a column is far too stiff to step at 120 Hz. Each frame the cable's impulse on the ball (and the drag line's
pull) goes back to the boom's tip (and the fairlead) as a force over the crane's next steps. Fed back a frame
late, a stiff pendulum would gain energy; so the boom carries the ball's mass at its tip, and is given only
what the cable does beyond moving that mass with the tip, F = tip load - m (g - a_tip). The swing then neither
grows nor damps from the coupling (tested below).

Every part is in one collision group with the ball's solid and the player's capsule, so they don't collide with
each other (the cab with its own boom, or the player inside it). Debris and the ground collide with all of it,
and a crane driven into a building gives the structure a blow, as debris does.

## Checked (`core/tests/CraneTests.cpp`, all passing)

| Test | Expected | Got |
|---|---|---|
| parked on flat ground | 6 wheels down, level, the suspension a little compressed | 6 wheels down, the chassis 1.237 m up (built at 1.250), tilt 0.81 degrees |
| 8 s at full throttle | moving off through the gears | 6.7 m/s (24 km/h), gear 4, 31.7 m on |
| steering right at a quarter of the lock | turns toward +Y (right in Unreal's axes), stays upright | heading (0.95, 0.30) after 2 s, tilt 0.9 degrees |
| braking from 6.7 m/s | about half a g on dry tarmac | stopped in 1.4 s, 0.48 g |
| outriggers out and down | the pads take it off its wheels, level | set in 10.9 s: 4 pads down, 0 wheels, risen 0.239 m, tilt 0.00 degrees; stowed again in 10.9 s, 6 wheels down |
| slew and luff, then let go | the rates asked for; held without drift | 0.200 rad/s; 0.289 rad in 3 s (0.288 asked); 0.0000 rad moved in 3 s held |
| boom at 0.30 rad on outriggers (tip 24 m past the front pads) | tips at the load that balances it about the pads | measured: 10 535 kg on the hook; 90 % of it holds (0.4 degrees, 4 pads down), 110 % tips over (178.8 degrees) |
| the ball swinging 20 degrees on the rigged crane for 2 minutes | neither grows nor dies away fast (air drag only) | 19.9 -> 18.2 degrees in 117 s: halves in about 880 s; the crane doesn't move (tilt 0.00) |
| driven into a structure wall at 3.7 m/s | the wall gets the blow | 101 383 N s into the structure |

## Not modelled yet

- The boom and cable are rigid: they don't flex, so a swing loses nothing to them. Air drag (0.5 rho Cd A v^2,
  Cd 0.5) is all that slows a swing; a real crane's boom and rigging take a little more out of it. The operator
  stops a swing by slewing and luffing against it, as in a real crane.
- The boom can't be hit and bent: it is a rigid body that debris bounces off.
- No hydraulics or engine load from slewing and hoisting, no fuel; the wheels' grip is Jolt's (one friction
  value for tyres on the test block's ground).
- The carrier's own mass and the counterweight are figures for a typical 50 t truck crane, not a real model.
