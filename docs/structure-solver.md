# Structure solver: status and measurements

What the frame solver in `Source/DestructCore/*/Structure/` does today, what's checked, and what isn't
realistic yet. Design: [DESIGN.md](DESIGN.md) section 3.

## What it does

- Linear-elastic 3D frame analysis: Euler-Bernoulli beam elements, 6 DOF per node, self-weight and
  floor line loads as consistent nodal loads, sparse LDLT (Eigen) with AMD ordering.
- Section properties and capacities: steel I and box sections (plastic moments, web and flange
  shear), reinforced-concrete rectangles (ACI 318: squash load, cracked stiffness, bending with the
  axial-force interaction below, shear with the concrete's share depending on axial force).
- Member checks: tension, compression with Euler buckling (Rankine-Gordon), biaxial bending, shear. The
  governing mode is reported. Steel bending uses a linear interaction with axial force. Concrete uses a
  P-M curve through the section's balance point (where the bars yield as the concrete crushes; β1 and the
  strain limits from ACI 318): up to the balance load, compression *raises* the moment capacity, beyond it
  the capacity falls to nothing at the squash load. Concrete shear is ACI 318 22.5.6.1 / 22.5.7.1: the
  concrete's share Vc grows with compression (1 + σ/14 MPa, at most 2.5x) and falls with tension
  (1 − 0.29 σ). Without that a column pulled sideways by a falling floor sheared off long before it could
  have bent, and one cut column brought the whole concrete tower down.
- Loss of support: members cut off from every support are reported as falling.
- Mechanisms: a singular or indefinite stiffness matrix is reported as a mechanism.
- Failure loop: solve, break every member over capacity, solve again, until nothing more breaks.
- Tower designer: regular moment-frame towers sized by LRFD for gravity loads (no wind), in steel
  (`designSteelTower`) or reinforced concrete (`designConcreteTower`). The concrete designer sizes each
  column for its axial load and the joint moment from the beams (unbalanced at edges, live load pattern
  inside), picking the smallest square from 0.30 to 1.50 m and 1-4 % bars that passes; beams from span/16
  with their web's own weight; and iterates the frame's self-weight (it changes the loads it was sized for)
  until it settles. 4x4 bays, 10 storeys: 0.75 m ground columns with about 4 % bars, 0.60 x 0.45 m beams,
  0.2 m slabs, 1988 t of frame.

## Checked against textbook results (`core/tests/StructureTests.cpp`, 16 tests, all passing)

Cantilever tip deflection and rotation on both axes (PL³/3EI, PL²/2EI), a cantilever rotated in plan,
axial shortening (PL/EA), torsion (TL/GJ), fixed-fixed and simply supported beams under uniform load
(wL⁴/384EI, 5wL⁴/384EI, wL²/12, wL²/24, wL²/8, reactions), Euler buckling load and mode, a portal frame with
a rigid beam (sway Hh³/24EI, H/2 per column, base moment Hh/4), global equilibrium of a designed tower (base
reactions = weight to 1e-8), load moving to neighbours when a column is removed, loss of support, brittle
failure of an overloaded cantilever, mechanism detection, and a designed concrete tower standing with
room to spare (base reactions = weight, highest utilisation 0.54, sections in the usual ranges).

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

**How members fail.** What breaks is a member's *connection*, not the member. The limits are the material's
(steel and concrete differ), falling back to `DynamicSettings`:
- A connection lets go when its hinge rotation passes the rotation capacity, when the member's plastic stretch
  passes its tension ductility (the more rotated end goes), or when shear passes its capacity. The released end
  gets a node of its own carrying half the member's mass and load, so the member hangs from its other end or
  falls free. Steel: 0.05 rad (typical of moment connections), 5 % stretch.
- Concrete hinges soften: past 0.04 rad the concrete cover has spalled and the hinge holds only 20 % of its
  moment, on the bars, until 0.1 rad, when they break (ASCE 41-17 table 10-7 for the first figures; the 0.1 rad
  is our estimate for bars pulling out, NIST TN 1720 shows the same shape). 2 % stretch, and a crushed column
  keeps 20 % of its load until shortened by 10 %.
- A piece loose at both ends (falling free) still breaks when bent past its rotation capacity beyond what it
  carried when it came loose. Without that a loose column piece leaning on a slab edge kept folding, piled up
  2 rad of hinge rotation and threw a node at 198 m/s.
- A column (or any member) pushed past its buckling load (Rankine-Gordon, from the storey length) buckles:
  it keeps 30 % of its buckling load and shortens plastically at that load. Once shortened by 30 % it is
  crushed and lets go of both ends. Beams under a live slab buckle about their strong axis only (the slab
  braces them sideways).
- Tools take section away (`setMemberRemaining`): stiffness and every capacity scale with what is left; at
  nothing left the member is removed.
- Every change is reported as an event (released, buckled, crushed, removed, detached) with the time and the
  mode; a removed or detached member's event carries its ends' velocities, so the game's debris goes on as the
  member was moving and turning.
- With `detachLoosePieces` (the game sets it), a single member that has come loose from everything leaves the
  frame whole as a `Detached` event, for rigid-body physics to take on. Loose members are light and stiff and
  set the frame's step; handing them over keeps the frame fast and gets them proper rigid-body contact. A loose
  piece of two or more members stays in the frame (it still bends and breaks).
- A node left with no members carries nothing (its mass, joint inertia and loads are cleared). Before, crumbs
  of mass and force on such a node flew it 662 m.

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

Checked (`DynamicTests.cpp`, 19 tests): settling to PL³/3EI; large deflection against Bisshopp-Drucker's elastica (tip drop
0.3018 L vs 0.30174 L); first natural frequency of a cantilever (5.896 Hz vs 5.916 Hz Euler-Bernoulli); a
large rigid rotation gives no force; elastic below 8 Mp/L (PL³/192EI); a three-hinge mechanism runs away
when the beam can't develop axial tension; with ends held, the beam carries 1.5x its plastic collapse load in
catenary tension at yield (0.335 m sag, matches the hand calculation); with real connection rotation
capacity the same beam's connections let go and it falls, with no mass lost; a dropped beam comes to rest at
its half-depth on the ground and goes to sleep; a 119 kg offcut dropped on a slab rests on it, and the
columns below carry exactly its weight (1.17 kN); a slab goes when its supporting edges go; a slowly loaded
column stands below its buckling load and above it buckles, folds and is crushed; halving every section
doubles a cantilever's deflection; a concrete hinge softens to 20 % of its moment (25 of 126 kN·m) and holds
until 0.1 rad; a node left without members carries nothing; a loose single member leaves the frame whole with
its velocity, and a loose piece of two members stays; results are bit-identical at any thread count, through
a collapse.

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

The designed 10-storey concrete tower (4x4 bays of 9 m), each ground column on one quarter cut in turn
(`dc_collapse 90 i j concrete`):

| Cut (i, j) | Slabs left of 160 | At rest after |
|---|---|---|
| (0, 0) corner | 150 | 49 s |
| (1, 0) edge | 140 | 21.5 s |
| (2, 0) edge | 140 | 18 s |
| (1, 1) interior | 120 | not in 90 s: two nodes at 20.6 m creep 1-2 cm/s |
| (2, 1) interior | 120 | 25.5 s |
| (2, 2) centre | 120 | 19 s |

At most 27 m/s, nothing above the roof. For the centre cut: 80 beam ends let go in bending, 5 columns buckle,
no shear failures. That the bays round the column fall is expected for a frame designed for gravity only: to
hang the floors above by catenary action over the doubled span, the beams would have to sag about 1.4 m, 0.16
rad, more than the 0.1 rad their bars take. Steel results didn't change with any of the concrete work
(22.3, 24.2 and 0.2 m/s for the same three cuts as before).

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
- No wind or lateral design in the tower designer, and no alternate-path design (GSA, UFC 4-023-03): neither
  kind of designed frame survives losing an interior column without the bays round it falling.
- Concrete members are one material: the bars aren't modelled apart from the concrete, so tools cut
  reinforced concrete like plain concrete, and a column that has spalled can't be left hanging on its bars.
- Concrete beams are rectangles under the slab; the slab's flange (T-beam action) isn't counted.
- Static solver speed: factorising a 100-storey 6x6 tower takes 250 ms on one thread. That's fine at map load,
  but a candidate for supernodal or multithreaded factorisation.
- Dynamic solver speed: loose pieces are light and stiff, so once there is debris the step drops about 4x
  (to 0.6 ms) and slows the whole building: the 30-storey interior collapse runs at 1.1x real time. Single
  loose members now go to rigid-body physics (`detachLoosePieces`); loose pieces of several members don't yet.
  A collapsing 10-storey frame costs about 0.14 ms a step, 50-70 ms per simulated second (steel 49.7 ms,
  concrete 68.4 ms, `dc_collapse`). In the game (headless editor build), a building's tick during a collapse
  costs about 0.2 ms per solver step, drawing updates included (8.7 ms for 39 steps concrete, 10.0 ms for 56
  steps steel, averaged over ticks slow enough to be logged).
