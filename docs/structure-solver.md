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

## Checked against textbook results (`core/tests/StructureTests.cpp`, all passing)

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
bound, each `advance` in equal steps no longer than that (split again if the stable step shrinks as members go).
Whole stable steps and a short one for the rest, as before 2026-12-23, were stable at each length but not at the
two in turn, for contacts sized to most of what the stable step leaves: a column piece standing on a slab,
advanced 0.5 ms at a time (steps of 0.36 and 0.14 ms), bounced on it at up to 170 times its weight and fell over,
and the game ended every frame on such a step. Mass lumped at the nodes (members plus the floor load they carry), fixed-end moments for distributed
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
- A slab panel stands while the members along two opposite edges are whole (one beam, or a run of them in line, as
  a wall's bands through its strips' nodes), or along all four.
- A column (or any member) pushed past its buckling load (Rankine-Gordon, from the storey length) buckles and
  shortens plastically. A steel member is then a mechanism of plastic hinges at its ends and middle, which
  carries k Mp / sqrt(2 s L) at a shortening s since it buckled (virtual work; k = 4 with both ends fixed, one
  less for each pinned end; Mp reduced for that load, the weaker axis), never more than its buckling load nor
  less than 30 % of it: a stocky ground column keeps most of its load over the first centimetres and is down to
  the 30 % after tens. Other materials keep 30 % at once. Once shortened by 30 % it is crushed and lets go of
  both ends. Beams under a live slab buckle about their strong axis only (the slab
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
can take. That budget keeps one contact stable, and contacts on one node add up: a slab corner on the ground
under four heavy nodes resting on its slab had five springs and five rebound limits each setting its speed for
the step, and flipped up and down every step for minutes. So each contact gets its share of the node's budget
(of the node and of each corner), the count held at its highest for a second so that a contact coming and going
doesn't change the others' stiffness each step; what a support holds up is not shared. A node keeps to the slab
triangle it touched while no other is 1 mm deeper (two slabs lying level, it switched between them every step
with its whole weight). On the ground, friction and a resting face are a stop, not a damper, and so is a
resting face on a slab: they stop the slide or turn the step would make, from everything on the node, up to what
the contact holds (0.5 of the normal force; the normal force times the half-width). A stop can't overshoot, so it needs none of the step's damping budget.
Taking a share of the speed the node already had instead, it never stopped the push of the step itself, and a
node pushed sideways crept at dt a / share however far inside friction the push was: column bases at the edge of
the 30-storey heap crept 20-75 mm a half minute, and a beam pushed at a third of its friction 16 mm in 10 s
(now 0). On a slab the resting face was a damper till 2026-12-23, so a node on one turned under any moment, only
slowed: 110 s after the notch cut a column's top joint lying on a fallen slab turned back and forth at up to
0.13 rad/s, swinging the free end of the 4 m column piece on it 19 cm up and down. A core test stands a 2 m piece of
0.3 m box on a slab: it stands at 3-8 degrees from upright (its top moving 0.0001-0.0002 mm in a second) and tips
over at 9.5 degrees and more, its weight past the edge of its base at asin(2 r / L) = 8.6. Against a slab, static
friction is a spring in the slab's plane, from the point of the slab the node
stuck to (kept as weights of that triangle's corners, so it moves with the slab, and carried over when the node
moves onto the slab's other half or the next slab) to the node, as stiff as the normal spring, damped by a stop of
a share of the sliding speed, and the whole capped at 0.5 of the normal force; past that the node slides and the
point follows it (2026-12-23). At right angles to the normal spring and no stiffer, it leaves the node's stiffest
direction, and the stable step, as they were. (A stop as on the ground would push the slab's light corners with
the node's whole weight's worth of friction.) With the damper alone, a node held well inside friction crept down
a sloping slab at whatever speed the damper let it: a column lying on a fallen floor at 26 degrees slid at 2 cm/s
for half a minute and more, and the tower cut along one side never came to rest. A core test sets a 2 m offcut on
a slab: at 10-25 degrees it holds (0.000 mm in 1 s; with the damper alone 1.0-1.4 mm/s at 20-25), and at 32 and
40 degrees it slides at g (sin a - mu cos a), 1.04 and 2.55 m/s^2.

**Contacts don't bounce harder than things do.** A penalty spring hands back what it stored, and more when the
overlap grows within one step: in the 30-storey drop a 192 kg beam end landed on a slab at 0.33 m/s and left at
1.1 m/s, and nodes were kicked at 0.7-4 m/s 40 s after the cut. So a contact pushes no harder than sends the node
out at 0.4 of its fastest approach in that contact plus 0.1 m/s (`contactRestitution`, `contactPushOut`), counting
the other loads on it that step; slabs and the ground alike. With it, nothing in that pile moves faster than
0.1 m/s from 28 s after the cut. A push-out of 0.03 m/s was quieter on average but let one 2 m/s kick through at
40 s; 0.004 m/s let kicks of up to 4 m/s through.

**Sleeping nodes.** A pile doesn't come to rest all at once: beam ends go on settling over warped slabs after
the rest of it has stopped. So nodes sleep on their own (`nodeSleep`): one that has been slower than 5 mm/s for 0.5 s and whose forces
balance is held where it lies, its slab contact (and the reaction on the slab) kept as it was, and a member with
both ends asleep isn't worked out again. Balanced means the forces on it, not counting the damping of its own
motion, would accelerate it at under 0.05 m/s^2 (half a percent of g), allowing what static friction (0.5 of the
normal force) and a flat face lying on its support hold. The ground, and rubble frozen on it, count as rigid: they
push back with whatever presses the node into them, and friction holds with that. (Held to the ground spring's
push at the depth it fell asleep at, a beam end lying on the ground under 17 t woke whenever its load changed by
the threshold, half a percent of it, as the frame round it settled by micrometres: 118 times in two minutes, and
the frame never rested.) A slab keeps its spring: what it pushes with goes to its corners. Nothing that comes from moving counts: its own damping,
its members' stiffness damping, its contacts' damping and sliding friction; their springs alone hold it (counted,
those forces balanced a node creeping at the rest speed, gone the step it fell asleep, and two thirds of the
nodes woken by forces in the 30-storey drop were woken within 5 ms of falling asleep). Without the balance rule a
heavily damped node creeping towards its balance slower than 5 mm/s fell asleep short of it; without the friction
allowance a node pushed sideways against a slab never balanced (that friction acts only once it slides) and half
the pile never slept. A sleeping node wakes the step its forces stop balancing, when a member on it breaks, yields, lets go or
changes, when the slab under it moves, or for a blow that would move it faster than 5 mm/s. Like the frame as a
whole at rest, it keeps the force it fell asleep under until it changes by 2 % of its own weight and 1 N, and the
debris on it until that changes by 2 % of what it carries, debris included, and 1 kg (debris shares a pile's
weight a little differently every step, and a light beam end under a pile carries ten times its own mass). The
debris is judged by its average over 0.5 s, so a change that comes and goes leaves it asleep (87 % of the changes
that woke sleeping nodes went back within 0.5 s), and a node falls asleep only once the debris on it has settled
to within that 2 %. With debris, 1666 of the 1707 nodes of the 30-storey drop are asleep 109 s after the cut,
and once it has settled the frame costs 0.15 ms a frame at the median, 0.62 ms at p99, and the whole game thread with the debris 0.48 / 1.96 ms (`tools/scripts/bench_drop30_settled.txt`, headless and uncapped). The offcut-on-a-floor test still passes
its weight to the columns within 2 %. In the 30-storey drop (`dc_stepprobe 30 6`, frame alone) 1517 of the 1823
nodes still carrying mass are asleep 31 s after the cut, against 850 without the friction allowance, and the frame
costs 4.0 ms a 1/60 s of simulation there instead of 8 ms.

A loose node woken and asleep again within 5 mm of where it lay was woken for nothing: each time doubles the change in
its debris and the force left over that wake it, up to 8 times as much, until it moves further (`patience`). With the
thresholds fixed, beam ends under a settling heap woke 50 to 130 times in two minutes, moving under a millimetre each
time. What still stands keeps to the thresholds as they are. With this and the balance rule for loose parts above, the
pile of the notch-felled 10-storey tower came to rest in all of 18 runs, in 18 to 83 s (2026-12-24); before, 3 in 20
hadn't after 120 s.

**Debris on the frame, in a pile.** Each piece passes its weight, and what lies on it, to what holds it up: the
structure and pieces below it that it touches, each by how much that contact points up (highest pieces first).
Only the points of a contact within 2 mm, or closing fast enough to meet within the step, hold a piece up, and its
load sits at those points: Jolt reports contacts up to 2 cm apart (its speculative distance), and counted whole, a
slab piece lying on others 15-17 mm above a beam end gave the end 1.5 t, and a beam 12 mm under a slab piece lying
across two floors took a third of it. A piece that rested on something less than 0.25 s ago and is still within
contact range of it, in a low bounce, still rests on it. A slow node that a piece bears on and lets go of in turn as
it moves (a long beam's free end just under the edge of a piece lying on rubble) keeps its share between what it
carried at the last two turns, and settles at the share it balances: given the piece's whole share or none, it swung
for good (`balanceShare`). Part of something nothing holds up, a node may move faster (2 m/s) and take longer between
turns (12 s) and still count, within a metre of its last turn, and heads for the middle of the two: a felled column
lying across a block in the notch's pile rocked 30-70 cm every 5-10 s, its light end rising through 17 t of pile before
it felt them.
A piece with nothing below it (wedged between others) leaves its weight to its pile, shared over the pile's
structure supports. Shared over a whole pile by contact count instead, a beam in a heap carried as much of the
heap as the floor under it. Once it was shared among everything a pile rests on by contact, so a beam end moving
away from the pieces on it lost its share at once and got it back as it sprang up into them: one frame late, the
load pumped light beam ends up and down. In the 30-storey drop a 320 kg beam end
went between 0.2 t and 10.6 t of debris and 0.26 m and 0.84 m every 0.8 s, for minutes. So debris joins a node
over about 2 s (`addedMassTime`; landing blows still arrive at once). None leaves a node lying on the ground or
rubble while anything is left on it: what it doesn't need goes into the ground; and more of it arriving on such a
node doesn't wake it at rest (it only presses it harder on what holds it up). (Let go there, a joist end pushed
up by its beam under a pile, its share 64 kg on the ground and 2.7 t 45 cm up, rose through the pile before the
weight came and was back down before it went, 45 cm every 4.5 s for minutes.) When the frame comes to rest, every node
takes up the rest of its debris at once, and only one still short by more than would wake a frame at rest (2 %
of its own mass) keeps it going: waiting for every node to finish never ended under a pile that shares its weight
a little differently every step.

**A frame at rest and its debris.** A frame at rest isn't stepped, so it averages each node's debris itself
(`idle`, every tick) and wakes only once that average has moved 2 % of what the node carries (and 1 kg) from what
it came to rest with: woken by the raw share, the walk-up's frame never rested after its long cut (34 874 wakes
in 211 s). A node that isn't stepped (held fixed, or gone from the frame) takes its debris at once. Debris damps
what it lies on (`debrisDamping`, 2.5 /s per kg of it: a beam end under 1.4 t of rubble rang at 4.3 Hz for
minutes at 1 %, now about 5 %).

**Rubble.** Debris frozen in a heap (`DebrisWorld` freezes pieces that have settled) holds up the frame's nodes
as the ground does (`updateRubble`): a box whose face under the node points at least 60° up gives that node the
ground's spring, damping, friction and rebound limit along the face's normal. A box the node's centre is inside
doesn't (the node passed through it before it froze), nor one lying on the node (its weight already comes as the
node's debris). A box that froze already overlapping a node's contact sphere holds the node where it is and
doesn't push it out: debris settles against the members' boxes, not the nodes' spheres, and in the walk-up all
58 contacts began that way, up to 83 cm deep. Pushed out with the ground's stiffness, the nodes were levered up
and the rest of the walls fell. A frame at rest wakes when a box a node rests on thaws or goes. Only frames that
have broken get rubble; one gets all there is when it first breaks, then the changes after each debris step.

Tried and taken out again: rubble damping a member moving through it (as in a particle damper). It calmed the
30-storey pile (fastest node 60-100 s after the drop 0.1-0.2 m/s, against 0.4-0.7 m/s without), but as a damper
on the whole speed it held a walk-up's failing frame node to a 3.6 cm/s crawl for minutes, and capped, or acting
only on the speed's fast part, it went with debris pieces thrown out of the walk-up's pile at 110-150 m/s, in 3 of
5 runs against none in 4 without it (how, not found). Pinned on the frame, a pile's motion now dies away by itself
more slowly: some beam ends cantilevered over it vibrate at 1.6-1.7 Hz for a minute or more.

**Debris on the frame.** Debris resting on members and slabs (Jolt, `DebrisWorld`) becomes added mass on
their nodes: it weighs on them and moves with them, so a floor carrying a pile sags and swings with the
pile's inertia. Debris landing gives the nodes a blow, once, when a piece goes from falling to supported: its
momentum change, at most a full stop and bounce. A piece already resting gives no blows as its support moves:
feeding its reaction back every step is the added-mass instability of partitioned coupling, and it blew the
frame apart. Small changes in how a pile shares its weight don't wake a frame at rest (2 % of a node's own
weight or mass).

**At rest.** When every node has been slower than 5 mm/s for a second, the frame stops stepping until
something changes it (a force, a cut, a release).

Checked (`DynamicTests.cpp`, 46 tests, the masonry and Timoshenko ones above among them): settling to PL³/3EI; large deflection against Bisshopp-Drucker's elastica (tip drop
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
a collapse; a beam dropped on two boxes of rubble rests a node radius above them, and one end falls to the ground
when its box goes; rubble lying on a node or round its centre doesn't hold it; a brick frozen 5 cm into a beam
end's contact sphere moves it 0.005 mm; debris on a 50 kg beam tip damps it by 2.5 x 50 / 2M (1.14 /s measured,
1.16 expected); debris on fixed or gone nodes never wakes a frame at rest; a beam end lying on the ground under
2 t of a pile, pushed up with 8.6 kN, stays down and keeps the 2 t when the pile's share moves off it (64 kg left),
stays at rest while 0-200 kg more shifts on and off it, and is lifted once nothing is left on it; a node at rest
on the ground sleeps on under 200 kg of new debris, and a cantilever's tip in the air wakes for 5 kg.

Designed steel towers, one ground column cut suddenly, ground at z = 0 (`dc_bench`, 16 threads; before the floors
were diaphragms, which changed this: see "Floors as diaphragms" below):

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
(`dc_collapse 90 i j concrete`; before the floors were diaphragms):

| Cut (i, j) | Slabs left of 160 | At rest after |
|---|---|---|
| (0, 0) corner | 150 | 49 s |
| (1, 0) edge | 140 | 21.5 s |
| (2, 0) edge | 140 | 18 s |
| (1, 1) interior | 120 | not in 90 s: two nodes at 20.6 m creep 1-2 cm/s |
| (2, 1) interior | 120 | 25.5 s |
| (2, 2) centre | 120 | 19 s |

With the floors diaphragms, static friction on slabs and equal steps (2026-12-23), the (1, 1) cut leaves all 160
slabs and comes to rest by 14 s. At most 27 m/s, nothing above the roof. For the centre cut: 80 beam ends let go in bending, 5 columns buckle,
no shear failures. That the bays round the column fall is expected for a frame designed for gravity only: to
hang the floors above by catenary action over the doubled span, the beams would have to sag about 1.4 m, 0.16
rad, more than the 0.1 rad their bars take. Steel results didn't change with any of the concrete work
(22.3, 24.2 and 0.2 m/s for the same three cuts as before).

Before slab contact was capped at punching shear, beam ends landing on the floor below hit like steel on
steel (tens of MN against columns good for 10 MN), the neighbouring columns buckled and the collapse
spread through most of the building. Real slabs punch through first.

### Floors as diaphragms, and a lost column (2026-12-23)

Why the bays round a cut interior column fell: the beams into it couldn't hang. With nothing to hold the columns
round it in place, the beams over the lost column dragged them in instead of stretching. Watched at the 10-storey
tower's fifth floor over a cut centre column, with the connections allowed to turn without limit: the beams' axial
force stayed under 170 kN and their length 9.000 m while their hinges passed 0.2 rad, and the node fell at 2.4 m/s.
A real floor slab is far stiffer in its own plane than the columns are sideways, and that is what lets the beams
into a lost column stretch and carry it as cables (catenary action).

- **The slab in its plane** (`TowerSpec::diaphragm`, on by default in both towers): each bay's slab is an X of two
  pinned concrete struts corner to corner, members of their panel (`Member::panel`). Together they are as stiff in
  shear as the slab cracked (a quarter of G t uncracked, an estimate; uncracked, they set the step at 2.0 ms against
  3.1), as strong in compression as a bottle-shaped strut without the bars of ACI 318-14 23.5 (Table 23.4.3, 0.85 x
  0.6 f'c), and in tension only as strong as the bars across their cracks (`slabMesh` each way: 0.18 % in the
  concrete tower, ACI 318-19 24.4.3.2's least; 0.1 % of welded wire in the steel tower's composite deck, an
  estimate), torn after 0.3 % stretch (an estimate). They have no mass (the slab's weight is in its beams' line
  loads) and bend with nothing, so they don't slow the step by their bending (pinned at both ends, a member's
  bending no longer counts in the stable step: the towers' X braces gain the same). They aren't drawn; tools, blasts
  and the wrecking ball act on the slab, not on them; they go when their slab falls or is broken, and a hole blown
  in a slab by C4 takes its share of them.
- **The steel beams' connections turn 0.13 rad** before they break (`TowerSpec::connectionRotation`, the beams'
  material; columns keep the steel default, 0.05). Under a lost column a beam also stretches, and its connections
  turn further than in a seismic test: in NIST TN 1669's full-scale tests of two-bay assemblies from ten-storey
  frames, the middle column pushed down, welded unreinforced flanges with bolted webs (WUF-B, intermediate moment
  frames) reached 0.081 rad at their peak load and reduced beam sections (RBS, special moment frames) 0.140, about
  twice the seismic values. The tower has RBS-type connections, less about 0.01 rad of the beam's own elastic turn.
  (At 0.08 rad, a WUF-B frame's, the beams over a lost interior column let go before they can hang, and the bays fall.)

- **A slab that has lost an edge** (`DynamicFrame::panelSag`, 2026-12-24). The beam cut, or let go, the slab's weight
  on it passes to the two opposite edges it still spans between, half to each (before, a quarter of the slab left the
  building with the beam while the slab stayed). There it carries its load as a plastic plate, by the lowest of the
  hinge-line layouts (Johansen's yield lines) over the three or two edges it has: for a square bay 14.1 or 8 times
  (m + m') / L². m is the bars each way and, along its ribs, the composite deck's sheet (20 gage, 0.91 mm, at 275 MPa:
  estimates), at 0.75 and 0.65 of the thickness; m' the bars over an edge the next slab goes on beyond. Past that it
  sags, one unknown, its mass moving with it, and if the slabs beyond both its supports hold it there, its steel
  stretches and it hangs: load L² / 8 = m + m' + N d. At 7 % of its span (1 % of stretch, an estimate) it tears
  through and falls. A slab with nothing beyond a support can't hang from it, so a corner bay's falls sooner.
  In the steel tower (9 m bays, 5.25 kPa) a slab whose beam along the ribs is cut stays up flat; without both of those
  it hangs 0.22 m down on its deck; without the beam the ribs rest on, it has only its light mesh, and falls. The
  concrete tower's, with 0.18 % of bars each way, stays up without one beam and hangs 0.48 m down without two.
  The game draws it as flat plates down to its lowest line, with debris solids to match (two to each side, the pair
  toward an edge it still has less deep); torn, it falls in those pieces (`tools/scripts/slabs.txt`).
- **A slab squeezed between its beams falls** (`DynamicFrame::breakSqueezedSlabs`, 2026-12-24). 120 times a second, a
  slab with a side or a diagonal between its corners down to 60 % of what was built breaks (an estimate: folded that far,
  its steel would have ruptured well before). Two whole opposite edges alone kept it up before, however close its beams
  came as a bay folded, down to nothing in a felled tower. The flat plate debris meets, laid along what was left of its
  sides, then spun with its edge at up to 645 m/s (`DC_SHAPE=1 dc_collapse 9 4 0 wedge=3`; 13 with the rule), and threw
  debris out of the pile: in 48 replays of eight felling notches two pieces went over 45 m/s, the fastest 90 (a fall from
  the roof gives 28). In 48 with the rule none did, the fastest 36.5. Since a slab stays up on the others when one of its
  beams is cut, more of them came to this. Breaking slabs at 5 % of squeeze or stretch was tried and is worse: the steel tower
  cut on one side ended in a pile 7-15 m high, still settling after one to two minutes; with this rule, 4.2-4.8 m and
  20-42 s, as without one (4.2-6.4 m, 23-36 s).

Results, `dc_collapse 8 i j [options]`, at the towers' own loads (D + 0.5 L):

| Tower | Cut | Result |
|---|---|---|
| 10-storey steel | interior (2, 2) | stands: the floors over it sag 0.76 m and stop by 9 s; nothing else gives way |
| | edge (2, 0), corner (0, 0) | stand the same way (at most 0.6 m/s anywhere) |
| | the front line (5 columns, `rows=1`) | its 40 slabs fall and its bare frame hangs from the floors behind, its roof 3.9 m down and 3.1 m in, at rest by 20 s; the rest stands. (Before a cut beam's slabs passed their weight on, 2026-12-24, it dropped all the way) |
| | two lines (10 of 25, `rows=2`) | the part over them hangs on the next line and leans the back toward the cut; that line's columns buckle under it, and the whole tower comes down in its own footprint: the pile 7.1 m high, 104 of its 160 slabs whole, at rest by 31.5 s (which floors break turns on the smallest change: 69 to 136 slabs in earlier versions). Without the slabs' struts the two lines dropped and the rest stood untouched |
| | a felling notch (`wedge=3`: the front line cut on 3 storeys, the next on 2, the next on 1) | the whole tower comes down toward the cut, the back rows' roof landing 10-12 m out (`wedge=4`, the last row 20 m), at rest by 29.5-31.5 s, 108 of its 160 slabs whole. Without the struts the back two lines stood untouched |
| the same, designed for 0.6 of its loads (`under=0.6`) | interior, corner | stand |
| | edge | the columns beside it buckle, 40 of the 160 slabs, those round it, fall, and the bare frame stays hanging (with slabs that couldn't tear off it, and kept loading it, the whole of it came down) |
| 30-storey steel | interior (3, 3), (1, 1); edge (3, 0), (1, 0); corner (0, 0) | stands (at most 0.8 m/s anywhere) |
| 10-storey concrete | interior (2, 2) | stands |
| | edge (2, 0), corner (0, 0) | the beams over it let go in bending, and the bays round it fall: 2 bays of each floor for the edge |

The check of GSA 2016 and UFC 4-023-03 (nonlinear dynamic, the column taken out at once, the floors loaded with
1.2 D + 0.5 L; `gsa` in `dc_collapse`) is a core test,
`a_steel_tower_carries_its_floors_round_any_one_lost_column_and_an_under_designed_one_does_not`: the steel tower's
roof over the lost column is 0.91, 0.93 and 0.95 m down after 8 s for an interior, an edge and a corner column, at
rest and nothing else given way; designed for 0.6 of its loads, an edge column's loss brings the 40 slabs round it down and 179
members give way. The concrete tower doesn't pass: at 1.2 D + 0.5 L the ends of the beams over a lost interior
column fail in shear at once (40 of them in 0.5 s) and the bays round it fall. It is designed for gravity alone;
an alternate-path design would give it more stirrups and continuous bottom bars, which `designConcreteTower` doesn't
do.

What they cost: the 10-storey steel tower has 970 members instead of 650, and steps 2.74 ms instead of 3.12 (set
by the struts' stretching at the floors' nodes); the 30-storey, 6150 instead of 3990 at 2.05 ms instead of 2.19.
12 s of collapse (`dc_collapse 12`, 16 threads): two rows of the 10-storey tower cut, 2.63 s (1.35 s without the
struts, when less of it came down); all 49 ground columns of the 30-storey, 8.23 s (9.40 s); two of its rows,
9.82 s (7.44 s).

### Brick walk-up: masonry and timber

`designWalkup` (`WalkupDesigner.h`) designs a New York brick walk-up of about 1900 on a 25 x 60 ft lot: five
storeys (12 ft at the ground, 10 ft 6 in above), load-bearing brick walls with three windows a storey in the
front and rear, and timber joists spanning the 7.6 m between the party walls. Wall thicknesses follow the 1901
Building Code of the City of New York (section 31), the joists its safe-load rule for yellow pine (section 59)
under its dwelling floor load (section 130): 3 x 14 in joists, four to each 1.5 m of wall, safe for 3430 lb
each against 3023 lb of load. 480 members, 759 t; under everyday load the most used member is at 0.32
(`designed_walkup_stands_within_the_1901_code`).

The walls are an *equivalent frame*, the usual way of analysing masonry buildings: the front and rear walls as
piers between the windows and spandrels over them, the party walls (no windows) as upright strips tied at
every floor by a band. Each member stands for its share of the brickwork and its mass, so strips and bands
together are the whole wall.

- **Brick in lime mortar** (`makeMasonry`): ASCE 41-17 chapter 11's default strength for solid-unit masonry,
  expected value f'm 5.4 MPa; E = 550 f'm, G = 0.4 E, 1920 kg/m³. Flexural tension 0.1 MPa across the bed
  joints and 0.4 MPa along them (EN 1996-1-1 table 3.5).
- **Rocking.** Under compression a pier or strip rocks on its toe: its moment capacity is the axial load times
  half its depth (as thin as the wall is the other way), it keeps that moment as it tilts, and past 0.05 rad it
  is falling. Checked: 0.8 x the rocking force holds, 1.2 x turns it over.
- **Bed-joint sliding** (Mohr-Coulomb, EN 1996-1-1 3.6.2): 0.1 MPa plus 0.4 times the compression across the
  joint. A band lies along the bed joints, so the compression that resists its shear is the upright wall's at
  its ends, not the band's own axial force (none). Before, a two-strip cut sheared every band at once (134-148
  kN against 139 kN) and the whole building came down.
- **Timber** (`makeTimber`): longleaf pine, the code's "yellow pine", from the USDA Wood Handbook for clear wood,
  kept at 0.9 of its stiffness and 0.4 of its strength for knots and grain (our estimate inside the range of
  grading rules): E 12.3 GPa, 40 MPa bending, 30 MPa compression, 2.5 MPa shear. A joist member carries a
  group of joists, drawn (and broken into debris) one by one.
- **Pinned ends.** Joists sit in pockets in the wall, and anchors tie them in at the wall end only: no moment
  at a pinned end, in both solvers. A pinned end on a node left with only that member (not a support) loses its
  pin and takes the rotation the member's own bending gives it, without a jump. Twist at pinned ends is the
  exact swing-twist angle. Before, the old twist formula mixed in swing, torsion grew at a pinned end whose
  free node turned, and it pushed a joist's mid node up 40 s into a collapse.
- **Shear deformation** (Timoshenko) for sections with shear areas, in both solvers: walls are deep and short.
  Checked: a 2 m cantilever 1 m deep deflects PL³/3EI + PL/(G As) to 1e-9 static, 5e-3 dynamic.
- **Slab contact crushes.** Past the punching cap a slab's contact gives way plastically: the extra overlap is
  crushed, not stored, so a piece is not pushed back out of the slab as it leaves. A 1356 kg band piece was
  thrown at 21 m/s that way.
- **A node's contact size follows its live members.** It shrinks to the largest section still on it: a node
  that kept a failed wall strip's 0.76 m radius held a joist end deep in a floor and threw it at 30 m/s. An end
  let go at ground level gets its height then (so as not to be pushed out of the ground), and grows back to its
  whole size, 5 mm a step (inside what a slab takes as come from above), once in the air and clear of everything: kept small, a ground column's base thrown onto a fallen slab lay on it
  at its centre, half its section in the slab (2026-12-23).

Cuts in the ground storey, 60 s each (`dc_collapse 60 WALL FIRST walkup width=N`: N members of the wall from
the FIRST, loose pieces detached as in the game), worst speed after the first 0.5 s:

| Cut | At rest after | Slabs left of 130 | Worst speed |
|---|---|---|---|
| front wall, pier 1 | 7.5 s | 130 | 0 |
| left party wall, 2 strips from 6 | 7.5 s | 130 | 0 |
| left party wall, 4 strips from 5 | 8.5 s | 130 | 0 |
| left party wall, 6 strips from 3 | 33.5 s | 23 | 17.1 m/s |
| left party wall, all 12 | not in 60 s (one node moving) | 34 | 15.7 m/s |
| front wall, piers 1-2 | 9.0 s | 130 | 0 |
| front wall, piers 0-3 | 23.5 s | 120 | 14.2 m/s |
| right party wall, all 12 | not in 60 s (two nodes moving) | 28 | 15.7 m/s |

Nothing goes above the 16.5 m roof in any of them, and free fall from the roof is 18 m/s. Small cuts arch over:
the wall above a cut pier or a few strips carries itself across the gap. Longer cuts bring down the floors
on that side, and the walls left standing stand.

### Concrete block of flats: cross walls (2026-12-22)

`designBlock` (`BlockDesigner.h`) designs a slab block of flats of the 1960s-80s: BaysX bays of 6 m between
concrete cross walls running front to back, 12 m deep, Floors storeys of 2.8 m, 180 mm flat slabs spanning one way
from cross wall to cross wall, and front and back walls of 200 mm concrete with two 2.4 x 1.5 m windows a bay
(a 1.0 m pier between them, the cross walls' ends at their other sides). Loads: the slab, 1.5 kPa of finishes and
half of ASCE 7's 1.92 kPa residential live load (0.96 kPa roof); f'c 30 MPa, 420 MPa bars at 0.4 % both ways. The
cross walls are sized storey by storey from the top so that gravity is at most half a tied column's design
strength (0.65 x 0.80 x 0.85 f'c), at least 180 mm: 180 mm all the way up in the 12-storey block, at 36 %.
611 nodes, 1188 members, 5 404 t (`a_block_of_flats_stands_and_a_felling_notch_tips_all_of_it`).

The walls are a grillage, as the walk-up's party walls: each cross wall is five upright strips on lines 3 m apart
from the front wall to the back (the end ones half as wide, on the front and back walls' lines and drawn inward
from there: `Section::offset`), tied at every floor by a band a full storey deep (drawn 0.5 m deep, the rest of the
wall's height drawn as the strips). The front and back walls are piers between the windows and spandrels across
the floors. Concrete walls (`makeConcreteWall`) have the wall's in-plane shear strength, ACI 318-19 11.5.4.3,
Acv (0.17 sqrt(f'c) + rho fy), at most 0.66 sqrt(f'c) Acv, and deflect in shear (shear areas 5/6 of the section).

- **Shear yielding.** A reinforced concrete wall (`MemberRole::Wall`, concrete) past its shear strength doesn't let
  go: its end moments are held to what brings its shear to that strength, (V - w l / 2) l / 2 each, and its hinges
  take the slide until their rotation limit (0.1 rad), when it lets go as a member does in bending. Real walls slide
  on their cracks at about that shear, the bars through the crack clamping it (shear friction, ACI 318-19 22.9).
- **A slide doesn't stretch.** A racked wall's ends move across it, which lengthens the line between them by
  L (sqrt(1 + t^2) - 1) at a racking angle t (the mean of its hinges' turns the same way); that is taken off its
  axial strain. Counted as stretch it pulled the bands to their bars' tension strength within 3 cm of slide.
- **Bands bend up to their shear strength.** In the solid wall a band stands for, the wall can't hinge along an
  upright line between two strips; a cross wall's band is given the bending strength that makes its shear
  strength the limit (`BlockDesigner.cpp`, 3.4 times its own at 2.8 m deep).
- **Time step.** 0.58 ms, set by the walls' own stiffness over their mass nearly everywhere (596 of 611 nodes
  within 2x of it): no node along a band is without a strip's mass, and no band is shorter than the strips are
  wide. `dc_stepprobe block`. A 10 s fall takes 2.5 s on one thread (`dc_collapse 10 0 0 block cuty=7`).
- **Probed** (`dc_collapse SECONDS 0 0 block cuty=F [storeys=N]`: cuts every ground-storey wall piece whose line is
  at y < F, on the N lowest storeys; the roof report by strip line, negative lean toward the front): cutting the
  front wall and the cross walls' front ends (12.5 % of the depth), or any one strip, it stands at rest; cutting
  37.5 % or 62.5 %, the whole block leans toward the front and comes down, the roof 10-14 m out; 87.5 %, it sits
  down with 4 m of lean (what it would turn on crushes); a notch of 62.5 % three storeys high, the roof 13-23 m out.

### Wrecking ball

A wrecking ball is a `Striker`: a heavy ball (2.7 t, radius 0.45 m in the game) on a cable that doesn't stretch.
`DynamicFrame::advance(seconds, striker)` steps it with the frame, in the frame's own steps, whenever it may
touch a member, so the contact is as stable as the frame. A frame at rest stays at rest while the ball passes
near it, and wakes on the first touch.

- **Contact crushes.** The force is the struck material's crushing strength (fc for concrete and masonry, fy for
  steel, a fifth of fc for timber across the grain) over the area of the sphere pressed in to the depth crushed so
  far, pi (2 R d - d^2). The crushed depth stays, and unloading is elastic (stiffness 2 E a, a the contact radius),
  so the energy that went into crushing is gone, as in a real blow: the ball comes back off a concrete column at a
  quarter of its speed. A blow's crater, 4/3 a d across the section, comes off the member's section when it's over.
- **The member is checked as a beam under the ball.** Fixed at both ends (simply supported if an end is pinned or
  has let go), loaded where it is struck: over its shear capacity at an end, or over the load that makes it a
  mechanism (hinges at the ends and under the ball, 2 Mp L / (a b); Mp with the member's axial force, so a brick
  pier rocks on its thickness), it breaks out, and the ball and the broken piece share their momentum. It breaks
  where in the step its strength was passed, the way from the last step's force to this one's: the ball takes each
  step's force from where it is at the step's start, which over the blow is half the last step's force too little,
  and the last step's force whole, past the break. (Not made up, the ball came out of a column at 1.55-1.66 m/s by
  where in a step the break fell, against 1.60 by momentum; now 1.59-1.60, advanced 1/30 to 1/144 s at a time.)
  The check is quasi-static: the contact lasts 10-20 ms, a few times a storey-high member's first period.
- **The frame takes the force at the member's ends**, as the equivalent nodal forces and moments of a point
  load. Members meeting at a joint show the ball one surface: hits on the same side within the ball's radius
  share one force.
- The contact is never stiffer than the explicit step allows for the lighter side (the ball or the node taking
  most of the force); light members are struck more softly than their material says.
- **A steel member folds instead of coming out whole.** When a blow would take a steel member (longer than 1 m)
  past its mechanism load, and the shear check at its ends holds, it yields at the mechanism load and folds at
  the point struck: a kink of the depth the ball's work over that load gives, which the member keeps. It stays
  attached, shorter along its chord by the fold, and its ends turn by the fold's angle. Axial compression then
  pushes the kink on (it sits where N d (1/a + 1/b) meets the mechanism load), so a folded column can go on
  folding under its storeys; past 0.4 rad of hinge rotation it tears at the kink and the two halves come away.
  Its end hinges are in the member beside its connections (capacity design), so the fold doesn't count against
  the connections' rotation capacity. Struck again from another side, it folds that way too.
- **Floor slabs are struck too.** A slab panel is a plate whose four corners are frame nodes. Struck on its face,
  it bends as one mass-spring (a quarter of its mass, the stiffness of a clamped plate under a central load,
  D / (0.0116 L^2)), with the ball's crushing law in series. It yields at the load its bottom steel can carry
  in a fan of yield lines (2 pi m_p, 0.18 % steel at 420 MPa for concrete) and breaks when the load reaches its
  punching shear (the shear stress over 2 pi (a + d/2) d) or it has sagged half its thickness; then it shares
  its momentum with the ball and the frame drops it (it falls as debris). The corners get the force by their
  bilinear weights. An edge-on hit is a member-like crush of the slab's edge.
- **The cable is a winch with a brake.** It doesn't stretch. The winch reels in or pays out at its line speed,
  never pulling more than its rated pull (it stalls on a ball it can't lift); the brake holds up to its rating
  and slips beyond it, paying out cable. Let off, the ball falls free, the drum's own drag only. The anchor (the
  boom's tip) moves with the crane while the ball is stepped, and the impulse the cable gave the ball over the
  frame's steps is handed back, for the crane to take at its tip.

Checked (`core/tests/DynamicTests.cpp`):

| Test | Expected | Got |
|---|---|---|
| 12 m pendulum let go at 10 degrees | period 6.962 s | 6.963 s, 99.3 % of the energy kept a swing |
| 0.75 m concrete column (fc 40 MPa), ball at 2 m/s | peak v sqrt(m k) = 1.11 MN, crater 0.22 % of the section | 1.10 MN, 0.22 %, back at 0.53 m/s |
| the same at 5.6 m/s (twice its breaking load) | breaks at 1.54 MN, ball on at 1.60 m/s | 1.54 MN, 1.60 m/s (1.59-1.60 advanced 1/30-1/144 s at a time) |
| brick pier (1.5 x 0.3 x 3 m, 300 kN) at 6 m/s | rocks over at 105 kN, ball on at 3.06 m/s | 105 kN, 3.05 m/s |
| a loose steel beam struck off centre | momentum kept | 2700.0 of 2700.0 N s |
| the game's walk-up, hauled back 40 degrees on 15 m | hangs clear; knocks the pier out | 0 blows hanging; 8.2 m/s, 73 kN, pier out |
| brake let off for 1 s, then on (it holds 3 g) | 9.81 m/s, 4.9 m of cable paid out; stops in v^2 / 4g = 2.45 m | 9.81 m/s; 2.46 m |
| the winch reeling in 1 m/s for 3 s, rated 2 g | rises 3 - 1 / (2 g) = 2.949 m, tension the weight after | 2.950 m, tension = weight; a 0.5 g winch lifts nothing |
| the tip swept sideways at 2 m/s for 3 s | the cable's impulse is the ball's momentum change less gravity's | equal |
| ball at 6 m/s into the middle of a 4 m, 300 mm steel box column (12 mm walls) | folds at its mechanism load, 2 Mp = 1.03 MN, 41.8 mm deep (energy / load), stays | 1.03 MN, 46.9 mm, attached |
| the same at 11 m/s | folds at the same load, about 160 mm deep (ends turned 0.08 rad), stays | 1.03 MN, 158 mm, attached |
| folded from -x, then struck again from -y at 6 m/s | folds that way too, at its load that way (1.03 MN) | 1.01 MN, the kink now 47 mm in x and 47 mm in y |
| ball set down on a 150 mm concrete slab (4 x 4 m bay, fc 30 MPa) | it holds: 26 kN against the fan load of 77 kN | holds, 5 mm down (setting it down jolts the slab to the fan load, which yields it a little) |
| ball dropped 3 m onto the slab | it breaks; the ball goes on at 4.72 m/s (momentum shared, then the fan load over t/2) | breaks, 4.54 m/s |

Not modelled: cracking beyond the crater (the section loses only what is crushed); a slab cracking partly (it holds
or breaks whole); folding of concrete or timber members (they break out whole, which is what they do).

### Blast (`applyBlast`, 2026-12-22)

An explosion gives the frame one impulse at each node (docs/blast.md): each member is sampled about every 25 cm
along its length, each piece showing its section's outline to the charge, with the net impulse per area of the
air blast on a face (Kinney & Graham's incident impulse, reflected) shared between the member's two nodes by where
along it the piece is; each slab is sampled at 4 x 4 points, pushed along its normal. A frame at rest wakes for it.
What the charge cuts and breaches is taken off the members' sections first (the game's `Detonate`), so the push
lands on the frame as cut. Checked (`BlastTests.cpp`, 6 tests): Kinney & Graham's overpressure (1 MPa at 1 m and
10 kPa at 10 m from 1 kg, within 20 %) and impulse (117 Pa s at 1 m, within 5 %) and their cube-root scaling; the
net push on a face, the incident impulse far off and 5-7 times it at 0.3 m; Gurney's open-faced sandwich (0.5477
sqrt(2E) at a mass ratio of 1, sqrt(3)/400 at 200); the area a box shows; a beam beside a charge pushed away with
the integral of the impulse on its face (within 3 %, sampled every 25 cm) and not along it, and nothing beyond
the reach; debris thrown and thawed only within reach; and the breach fragments' total push (sqrt(3)/2 sqrt(2E)
per kg of charge, within 1 %).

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
default leaves a third of the cores free.

A frame of under 1024 nodes runs its loops on one thread (2026-12-21): handing a few chunks of a few hundred nodes
to Unreal's task graph cost more than the work, at the walk-up's short step 276 times a 1/30 s frame. Settling
after its long cut (headless, 20 s bench) the walk-up took 5.0 ms a frame in parallel, 3.3 ms on one thread; the
30-storey tower's settled heap (1700 nodes) 0.37 ms in parallel and 2.5 ms on one, so it stays parallel.

Since 2026-12-22 the rule counts the nodes that moved in the last step (`DynamicSettings::parallelFrom`, 256), not
the frame's nodes: those only grow, as members break off them, so the block of flats (611 nodes, 1188 members) ran
on one thread until its fall had split enough of them, and a frame mostly in pieces ran in parallel however little
of it moved. `dc_collapse`, wall time for 12 s of simulated time: the block's fall 3.5 s before, 2.7 s now (4.8 s on
one thread; 2.46 s from 128 nodes, 3.25 s from 512); the 10-storey tower's cut 1.66 s, now 0.95 s; the 30-storey
tower (2.4 s for 10 s with two rows cut), the walk-up and the concrete tower unchanged. In the game (headless,
1/30 s frames) the block's fall went from 11.7 / 25 ms of solver a frame (p50 / p99) to 9.1 / 16.5 ms.

### Mass scaling (2026-12-21)

The step is set by the node stiffest for its mass. A break can leave a light node on a stiff member: in the
walk-up a 6-7 kg joist end left bare (its floor fell) halved the step, 0.25 to 0.12 ms, and doubled the frame's
cost. Such a node gets extra mass, so the frame steps as it was built, at most 4 times the node's own mass
(`massScaling`), and only if all of it together is within 0.03 % of the frame's mass as built
(`massScalingBudget`); otherwise nothing is scaled. The extra mass has its weight, so a scaled piece falls and
swings as before (`a_light_piece_left_by_a_break_keeps_the_step_and_falls_at_g`: a link let go falls 0.4431 m in
0.3 s scaled and unscaled), and what it hangs on carries the extra: in the walk-up 78-155 kg in all, of 759 t, holds
a 0.242 ms step, and the walk-up settling costs 1.27 ms a frame (2.6-2.8 ms without).

It is for a few light nodes only. The 30-storey tower's step as built (2.19 ms) is set by joints carrying floors;
once the floors fall the whole bare frame steps at 0.60 ms (column ends, below). Scaling that back changes how the
tower falls: 3900 t scaled with its weight crushed it (5740 pieces, against 2500-2700 unscaled); 250 t within a
1 % budget still broke it into 3700, with the weight or without (inertia that weighs nothing makes a joint fall
late), and pieces thrown at 150 m/s. So the tower isn't scaled. Proper selective mass scaling (extra mass that
leaves rigid motion alone, a non-diagonal mass matrix) would be the way to a longer step there.

### The 30-storey drop, step by step (2026-12-20)

`core/bench/StepProbe.cpp` (`dc_stepprobe 30 6 2`): the 30-storey 6x6 steel tower, 1519 nodes and 3990 members,
every ground column cut at once, timed by phase per step; it prints a fingerprint of all node positions, so a
change meant to be exact is checked to the last bit. Standing, the stable step is 2.19 ms (slab mass sits on the
joints); from about 2 s after the cut it is 0.60 ms, set by bare column ends (a 384 kg node on a 4 m column alone:
its axial mode, 2c/L).

The slab contact search was most of the cost: every node tested against every slab near it, in a grid of
horizontal cells only, and a 30-storey stack of slabs over every cell.

| Change (exact: same fingerprint) | Step, falling | Step, in the pile |
|---|---|---|
| Before | 785-801 us | 1398-1629 us |
| Cells 2 m high as well | 687 us | |
| Grid by counting sort into dense cells, slabs rejected by their bounding box first | 146 us | 364 us |
| Each slab's two triangles worked out once a step, not once per node | | 298 us |
| A node outside a triangle rejected before the division | | 290 us |

In the pile, per step: members 39 us, topology 10, slab grid 40, slab search 160, nodes 19. The pile is
genuinely dense there: 157680 node-slab pairs a step to look at, 24576 nodes over a slab. Then, with nodes
sleeping (above), the frame costs 4.0 ms per 1/60 s of simulation 30 s after the cut. Not exact, so checked by
the tests and the game: the contact bounce cap, node sleeping and debris joining over 2 s. Inside Unreal the engine's task graph runs these loops instead,
next to rendering and Chaos, so the game figures will be lower. That is to be measured in M1.

Tried and dropped (2026-12-22): per-node slab lists (Verlet lists). Each node kept the slabs within a skin of
touching it, and the grid was searched again only once slab corners had moved a quarter of the skin. That was
exact (same fingerprint, and a 10-storey drop to the last bit), but no faster: 235-254 us a step, 6-12 s after
the cut, with skins of 0-20 cm. The grid was built a tenth as often (36 to 20 us a step), but the search grew
(102 to 139 us): making the lists costs more than they save. In a pancaked pile the work is genuine. A node sits
at the corners of four slabs on each floor, and 6-12 floors lie within one contact band, so each awake node is
within reach of about 32 slabs: 64 triangles near their planes and 12 under it, every step. In the game the
slab search is 70 % of the solver's CPU time in the 30-storey drop (perf, 24 s from 2 s after the cut).

## Buildings from map records

`ArchetypeDesigner` builds the frames this solver runs for any building on the map: six structural systems by era and
use, fitted to the footprint and designed by analysis in `FrameSolver` (docs/archetypes.md).

## Not realistic yet

- **A whole slab doesn't bend.** On all four of its edges it is only a diaphragm (struts, above), which hang as cables
  once tilted; one that has lost an edge bends and hangs (above). No slab acts with its beams as a composite section,
  and the struts have the mesh's strength alone, without a composite deck's sheet. In NIST's column-loss studies a
  composite floor adds markedly to what its frame carries, so a lost column is on the safe side here.
- A sagging slab's pull isn't felt by the beams it hangs from, debris on it doesn't add to its load, frame nodes meet it
  as if it were flat, one with a hole blown in it is drawn flat again, and the filler beams a steel floor has between its main ones aren't there to help it.
- Members don't collide with each other, only nodes with slabs, the ground and frozen rubble: a falling beam
  passes through a column, and debris lands on the nodes it hits, not along its whole length. Rubble still
  moving (not frozen) doesn't hold nodes up: they sink through it until it freezes.
- Columns are single elements per storey, so they can't buckle geometrically: buckling is a capacity check,
  then the residual-strength model above.
- No wind or lateral design in the tower designer, and no alternate-path design (GSA, UFC 4-023-03). The steel
  tower passes the alternate-path check as designed (its connections RBS-type, its floors diaphragms); the concrete
  tower doesn't (its edge and corner columns at its own loads, an interior column at the GSA load).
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
