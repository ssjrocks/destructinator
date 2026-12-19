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
loads, rotary-inertia scaling, mass and stiffness-proportional damping (no mass damping on pieces cut loose,
which fall freely). Plastic hinges at member ends (perfectly plastic, moment capacity reduced by axial
force), tension yield with plastic stretch, fracture by hinge rotation capacity (0.05 rad), tension
ductility (5 % of length), shear and buckling.

Checked (8 tests): settling to PL³/3EI; large deflection against Bisshopp-Drucker's elastica (tip drop
0.3018 L vs 0.30174 L); first natural frequency of a cantilever (5.896 Hz vs 5.916 Hz Euler-Bernoulli); a
large rigid rotation gives no force; elastic below 8 Mp/L (PL³/192EI); a three-hinge mechanism runs away
when the beam can't develop axial tension; with ends held, the beam carries 1.5x its plastic collapse load in
catenary tension at yield (0.335 m sag, matches the hand calculation); and with real connection rotation
capacity the same beam fractures and falls.

Designed steel towers, one ground column cut suddenly (5 s simulated, one thread):

| Tower | Cut | Result | Speed |
|---|---|---|---|
| 10 storeys, 4x4 bays | corner | stands; 20 beams hinge up to 0.046 rad (8 % short of fracture); corner sags 425 mm | 42x real time |
| 10 storeys, 4x4 bays | interior | the 40 beams framing into the column line fracture at their connections before catenary tension builds; the column stack above falls | 9.6x |
| 30 storeys, 6x6 bays | corner | stands; corner sags 449 mm | 5.1x |
| 30 storeys, 6x6 bays | interior | same punch-through as at 10 storeys | 1.5x |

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
- No contact: pieces that come loose fall through everything. In the game they go to Unreal's rigid-body
  physics as debris.
- Columns are single elements per storey, so they can't buckle geometrically: buckling is a capacity check
  and breaks the member.
- No wind or lateral design in the tower designer.
- Static solver speed: factorising a 100-storey 6x6 tower takes 250 ms on one thread. That's fine at map load,
  but a candidate for supernodal or multithreaded factorisation.
- Dynamic solver speed: the step drops to 0.6 ms when a node is left with little mass (a column stack
  whose beams broke away), and that slows the whole building. Next: hand loose pieces to rigid-body physics
  at once, and step quiet parts of a building less often.
