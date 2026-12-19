# Structure solver: status and measurements

What the frame solver in `Source/DestructCore/*/Structure/` does today, what's checked, and what isn't
realistic yet. Design: [DESIGN.md](DESIGN.md) section 3.

## What it does

- Linear-elastic 3D frame analysis: Euler-Bernoulli beam elements, 6 DOF per node, self-weight and
  floor line loads as consistent nodal loads, sparse LDLT (Eigen) with AMD ordering.
- Section properties and capacities: steel I and box sections (plastic moments, web and flange
  shear), reinforced-concrete rectangles (ACI 318 squash load, cracked stiffness, simplified bending and
  shear).
- Member checks: tension, compression with Euler buckling (Rankine-Gordon), biaxial bending (linear
  interaction), shear. The governing mode is reported.
- Loss of support: members cut off from every support are reported as falling.
- Mechanisms: a singular or indefinite stiffness matrix is reported as a mechanism.
- Failure loop: solve, break every member over capacity, solve again, until nothing more breaks.
- Tower designer: regular steel moment-frame towers sized by LRFD for gravity loads (no wind).

## Checked against textbook results (`core/tests`, 15 tests, all passing)

Cantilever tip deflection and rotation on both axes (PL³/3EI, PL²/2EI), a cantilever rotated in plan,
axial shortening (PL/EA), torsion (TL/GJ), fixed-fixed and simply supported beams under uniform load
(wL⁴/384EI, 5wL⁴/384EI, wL²/12, wL²/24, wL²/8, reactions), Euler buckling load and mode, a portal frame with
a rigid beam (sway Hh³/24EI, H/2 per column, base moment Hh/4), global equilibrium of a designed tower (base
reactions = weight to 1e-8), load moving to neighbours when a column is removed, loss of support, brittle
failure of an overloaded cantilever, and mechanism detection.

## Measured (2026-12-19, `dc_bench`, one thread, Release, gcc 15)

| Tower | DOF | Factorise | Solve |
|---|---|---|---|
| 10 storeys, 4x4 bays | 1,500 | 6 ms | 0.1 ms |
| 30 storeys, 6x6 bays | 8,820 | 73 ms | 3.3 ms |
| 60 storeys, 6x6 bays | 17,640 | 154 ms | 7.8 ms |
| 100 storeys, 4x4 bays | 15,000 | 48 ms | 4.8 ms |
| 100 storeys, 6x6 bays | 29,400 | 253 ms | 15 ms |

All towers sit at about 0.65 utilisation under their everyday load. Columns shorten 22 mm at 10 storeys and
282 mm at 100 (elastic shortening; real towers are built long to make up for it).

The static failure loop treats members as brittle (a member at capacity is removed), so it's only a quick
screen. The dynamic solver below is the one that decides what happens in the game.

## Dynamic solver (`DynamicFrame`)

Corotational 3D beam elements stepped explicitly (symplectic Euler) at the stable step from a Gershgorin
bound, mass lumped at the nodes (members plus the floor load they carry), fixed-end moments for distributed
loads, rotary-inertia scaling, mass and stiffness-proportional damping (no mass damping on pieces cut loose
while they fall freely; once one lies on the ground or a slab it is damped like the frame, or a beam resting
across a slab edge rings for ever). Plastic hinges at member ends (perfectly plastic, moment capacity reduced by axial
force), tension yield with plastic stretch.

**How members fail.** What breaks is a member's *connection*, not the member:
- A connection lets go when its hinge rotation passes the rotation capacity (0.05 rad, typical of steel
  moment connections), when the member's plastic stretch passes 5 % of its length (the more rotated end
  goes), or when shear passes its capacity. The released end gets a node of its own carrying half the
  member's mass and load, so the member hangs from its other end or falls free.
- A column (or any member) pushed past its buckling load (Rankine-Gordon, from the storey length) buckles:
  it keeps 30 % of its buckling load and shortens plastically at that load. Once shortened by 30 % it is
  crushed and lets go of both ends. Beams under a live slab buckle about their strong axis only (the slab
  braces them sideways).
- Tools take section away (`setMemberRemaining`): stiffness and every capacity scale with what is left; at
  nothing left the member is removed.
- Every change is reported as an event (released, buckled, crushed, removed) with the time and the mode.

**Contact.** Nodes stand for the members' sections (radius half the section depth). They land on the
ground plane and on floor panels (each bay's slab, a quad on its four corner nodes), with friction (0.5) and
a flat-face rolling resistance (a member turns over an edge only when the moment beats the contact force
times its half-width, so a beam lying on its flange stays put and a standing column topples only once its
weight is outside its base). A slab passes what lands on it to its corner nodes, so its beams and columns
carry it, but it can't push back harder than its punching shear (ACI 318: 0.33 sqrt(f'c) on the perimeter
d/2 out from the load, about 0.5 MN for a 150 mm slab under a 0.5 m beam): past that, the piece crushes its
way through and falls on. A node below a slab's mid-plane is *through* it until it has cleared the slab, and so
is one that comes in from the side already deeper than it could have sunk from above in a step (it meets the
slab's edge, not its top): neither is pushed out of the top. Without this, a node crossing the mid-plane from
below got the full punching force over the whole contact depth, about 40 m/s on a 192 kg beam end, and loose
beams were thrown hundreds of metres. A slab stays while two opposite edges are still connected; when it goes
it falls as debris, and its floor load and mass leave the beams it bore on. Nothing collides with the slab it
was part of (the model puts slabs through the beam axes, though they sit on top). Contact stiffness, damping
and friction are sized at each node from what the step's stability limit leaves free; against a slab, for the
node and the slab's mass at the contact point together (reduced mass), at the lowest frequency any of them
can take.

**Debris on the frame.** Debris resting on members and slabs (Jolt, `DebrisWorld`) becomes added mass on
their nodes: it weighs on them and moves with them, so a floor carrying a pile sags and swings with the
pile's inertia. Debris landing gives the nodes a blow, once, when a piece goes from falling to supported: its
momentum change, at most a full stop and bounce. A piece already resting gives no blows as its support moves:
feeding its reaction back every step is the added-mass instability of partitioned coupling, and it blew the
frame apart. Small changes in how a pile shares its weight don't wake a frame at rest (2 % of a node's own
weight or mass).

**At rest.** When every node has been slower than 5 mm/s for a second, the frame stops stepping until
something changes it (a force, a cut, a release).

Checked (14 tests): settling to PL³/3EI; large deflection against Bisshopp-Drucker's elastica (tip drop
0.3018 L vs 0.30174 L); first natural frequency of a cantilever (5.896 Hz vs 5.916 Hz Euler-Bernoulli); a
large rigid rotation gives no force; elastic below 8 Mp/L (PL³/192EI); a three-hinge mechanism runs away
when the beam can't develop axial tension; with ends held, the beam carries 1.5x its plastic collapse load in
catenary tension at yield (0.335 m sag, matches the hand calculation); with real connection rotation
capacity the same beam's connections let go and it falls, with no mass lost; a dropped beam comes to rest at
its half-depth on the ground and goes to sleep; a 119 kg offcut dropped on a slab rests on it, and the
columns below carry exactly its weight (1.17 kN); a slab goes when its supporting edges go; a slowly loaded
column stands below its buckling load and above it buckles, folds and is crushed; halving every section
doubles a cantilever's deflection; results are bit-identical at any thread count, through a collapse.

Designed steel towers, one ground column cut suddenly, ground at z = 0 (`dc_bench`, 16 threads):

| Tower | Cut | Result | Speed |
|---|---|---|---|
| 10 storeys, 4x4 bays | corner | stands; 20 beams hinge; corner sags 425 mm; at rest after 14.9 s | 30x real time |
| 10 storeys, 4x4 bays | interior | the four beams into the column on every floor let go at their outer connections (their support moment is the larger), the column stack falls with them and crushes on the ground: 886 t of 7203 t comes down, the rest stands; at rest after 17 s | 6.7x |
| 30 storeys, 6x6 bays | corner | stands; corner sags 449 mm; at rest after 15.7 s | 3.9x |
| 30 storeys, 6x6 bays | interior | the same, over 30 floors: 2618 t of 49622 t down | 1.1x |

(Measured before fallen slabs took their floor load off the beams.) `dc_collapse [seconds] [i] [j]` runs the
10-storey tower in 1/60 s frames as the game does and prints the fastest and highest node every half second.
Cutting each of ten ground columns in turn: no node above the 40 m roof, at most 29 m/s (free fall from the
roof is 28 m/s), at rest after 15-60 s.

Before slab contact was capped at punching shear, beam ends landing on the floor below hit like steel on
steel (tens of MN against columns good for 10 MN), the neighbouring columns buckled and the collapse
spread through most of the building. Real slabs punch through first.

### Threads

Each step runs in parallel: elements compute their end forces into their own slots, then nodes sum and
move. Results are bit-identical at any thread count (tested). Measured on the Core Ultra 9 285K (8
performance + 16 efficiency cores), 3 s after a ground column is cut, simulated seconds per real second:

| Tower | 1 thread | 4 | 8 | 12 | 16 | 24 |
|---|---|---|---|---|---|---|
| 30 storeys 6x6, corner cut (3990 members) | 4.8x | 15.2x | 23.3x | 28.2x | 31.2x | 3.8x |
| 30 storeys 6x6, interior cut | 1.5x | 4.8x | 8.4x | 9.4x | 9.4x | 1.2x |
| 100 storeys 6x6, corner cut (13300 members) | 0.4x | 1.4x | 2.6x | 3.1x | 3.7x | 1.0x |

With all 24 threads busy, the OS preempts a worker for the desktop and the whole step waits for it, so the
default leaves a third of the cores free. Inside Unreal the engine's task graph runs these loops instead,
next to rendering and Chaos, so the game figures will be lower. That is to be measured in M1.

## Not realistic yet

- **No floor slabs as members.** Their weight reaches the beams by tributary width, but their strength
  doesn't. In real buildings a composite concrete floor acts as a membrane and ties the frame together, and
  it's often why a steel building survives losing an interior column. Without it the interior-cut results
  above are on the pessimistic side. Next: slab grillage members with membrane action.
- Members don't collide with each other, only nodes with slabs and the ground: a falling beam passes
  through a column, and debris lands on the nodes it hits, not along its whole length.
- Columns are single elements per storey, so they can't buckle geometrically: buckling is a capacity check,
  then the residual-strength model above.
- A slab has no strength of its own beyond punching: it can't span over a lost beam or tie the frame as
  a membrane.
- No wind or lateral design in the tower designer.
- Static solver speed: factorising a 100-storey 6x6 tower takes 250 ms on one thread. That's fine at map load,
  but a candidate for supernodal or multithreaded factorisation.
- Dynamic solver speed: loose pieces are light and stiff, so once there is debris the step drops about 4x
  (to 0.6 ms) and slows the whole building: the 30-storey interior collapse runs at 1.1x real time. Next:
  hand pieces that no longer touch the structure to rigid-body physics, and step quiet parts less often.
