# Water, buoyancy and flooding

DESIGN.md section 8 in code: hulls that float by the pressure on them, compartments that flood through holes, and
boats that list, trim, capsize and sink according to where they were holed. The core is `dc::water` in
`Source/DestructCore/{Public,Private}/Water/`, tested in `core/tests/WaterTests.cpp`; the game side is
`DestructBoat.{h,cpp}` (the test basin and the boat in it).

| File | What it holds |
|---|---|
| `Water/Mesh.h` | closed triangle meshes: volume, centroid, containment, welding, clipping by a plane with the cut capped, hulls lofted from an offsets table |
| `Water/Hydrostatics.h` | pressure on a mesh in still water, floating attitude, righting lever (GZ), metacentre |
| `Water/Vessel.h` | a rigid hull afloat in 6 degrees of freedom, with compartments, openings and floodwater |
| `Water/Boats.h` | hulls divided at bulkheads; the 24 m workboat |

Units are metres, kilograms and seconds, z up. The game passes Unreal's (left-handed) coordinates straight in: the
core's algebra is the same either way and a hull symmetric about its centreline doesn't notice.

## Hull geometry

A hull is a closed, outward-wound triangle mesh, its keel at z = 0, x forward from midships. `HullForm` lofts one
from an offsets table (half-breadths at stations and waterlines): each section is mirrored to the port side, and
each quad between two stations splits along its shorter diagonal, which follows a curved surface best and is the
same on a quad and its mirror image, so the lofted hull stays exactly symmetric. Welding merges the points where
the two sides meet (keel, stem, a cut-up stern) and drops the zero-thickness fins that leaves.

Compartments are the hull clipped between bulkhead planes (`divide`); clipping caps each cut with the polygon it
leaves (boundary edges chained into loops, ear-clipped). The compartments of a hull add up to its volume exactly
(tested to 1e-9).

## Hydrostatics

Pressure is linear in depth, so its integral over a flat triangle is exact: each triangle is clipped at the
waterline and its force and moment summed in closed form (for a moment, the integral of a product of two linear
fields over a triangle is A/12 (sum of the products at the corners + product of the sums)). Volume and centre of
buoyancy follow from the divergence theorem with fields that vanish on the waterplane, so the hull needs no cap
at the waterline; the waterplane's area, centroid and second moments come from Green's theorem along the cut
edges. For a closed hull this gives Archimedes' force through the centre of buoyancy at any attitude (tested),
and the same integration takes any other pressure field (waves later).

`floatAt` finds the floating attitude (heave, heel, trim) by damped Newton iteration on the net force and moments;
`righting` gives GZ at a heel with trim free; `metacentre` gives BM and GM from the waterplane's second moments.
Loads other than the hull's own weight and buoyancy (floodwater as added weight, or holed compartments as lost
buoyancy) come in as `ExtraLoads`.

Checks (WaterTests): a 60 x 12 m box barge's draught, GM and GZ against the analytic wall-sided values to 26
degrees and the exact two-dimensional values from 30 to 90 degrees (to 1e-7); the Wigley hull
(y = B/2 (1 - (2x/L)^2)(1 - (z/T)^2), Wigley 1934, a standard test form) converging on its exact volume, centre of
buoyancy and waterplane at second order as its offsets are refined.

A published GZ curve for a real hull form (its offsets and a GZ curve published with them) isn't in the tests yet:
two searches found no open source with both. The Wigley checks stand in for a curved hull meanwhile.

## The vessel in motion

`Vessel` steps a rigid hull at 120 Hz (the game's step), linearly implicit Euler with the Jacobians of drag,
damping and contact, so it stays stable at that step with stiff contact:

- **Buoyancy**: the hydrostatic pressure over the wetted triangles of the hull at its pose, every step.
- **Added mass**: six constants from strip theory with Lewis sections (Lewis 1929), from the intact floating
  condition: heave from the sections' infinite-frequency added mass, sway with the free surface as a rigid lid,
  pitch and yaw as those times the lever squared, surge after Soding (1982), roll as 0.15 of the hull's roll
  inertia. Floodwater adds its own mass and inertia about the centre of gravity every step.
- **Radiation damping** as a fraction of critical per mode, using the waterplane's stiffness at the time: heave
  and pitch 0.25, roll 0.03 (`VesselSpec::zetaHeave` and the rest). The periods come out of stiffness and added
  mass (tested against the analytic heave and roll periods); the decay rates are estimates, not computed from the
  hull. A strip or panel radiation model would replace them.
- **Viscous drag** per wetted triangle: 0.5 rho Cd A v^2 against the normal component of the flow (Cd 0.5) and the
  ITTC 1957 friction line along it.
- **Contact**: penalty springs at the hull's vertices (a hull resting on its bottom sinks in about 5 cm),
  critically damped, with Coulomb friction (0.5), against the basin's bed and walls. `contactPoints` add the
  corners of rigid parts above the deck (the workboat's deckhouse, wheelhouse roof and hatch coaming), which touch
  the bed but give no buoyancy.

## Flooding

Each compartment has a permeability (SOLAS II-1 regulation 7-3: 0.95 for stores and voids, 0.85 for machinery) and
openings: holes to the sea, doors and hatches between compartments or to the deck, open or shut.

- **Floodwater** is quasi-static: in each compartment it lies with a level surface at every step, its weight at
  its centroid. As the hull heels that centroid moves toward the low side, which is the free-surface effect, exact
  in statics (tested: GM less the free-surface correction i rho / displacement). Sloshing is left out.
- **Flow** through an opening is orifice flow, Q = Cd A sqrt(2 g dh) with Cd 0.6, summed over 8 horizontal strips
  for an opening taller than 5 cm, so a hole half under the water passes only its wet part. Flow in one step is
  limited to half of what would bring the two sides level, which keeps the last of a flood from overshooting.
  Tested against Torricelli's draining time.
- **Air**: a compartment vents through any opening above its water; one with no vent keeps its air, which is
  compressed (Boyle) and holds the water back (tested: a sealed compartment holed in its bottom fills only until
  its air's pressure balances the sea's).
- **Bulkheads and hatches** give way when the head on them passes `failHead`, opening `failArea` (the workboat's
  bulkheads at 6 m, about twice the head to the deck; its hatch at 3 m: estimates, not from a structural check).
- **Down-flooding**: openings in the deck or the deckhouse (the engine room's door) let water in once the hull
  heels or settles far enough to put them under (tested: a deck hatch near the side, held at 20 and 35 degrees of
  heel, floods the hull only at 35).

Checks: bilging a midship compartment gives the same equilibrium by lost buoyancy and by added weight, with GM
times displacement equal both ways; a flooded wing compartment heels the barge to its static angle; a barge with
negative GM lolls to the wall-sided angle; holed in every compartment, a barge sinks to the bed.

## The workboat

A 24 m steel workboat (`dc::water::workboat`): 6.4 m beam, 3 m to the deck, round bilges, a fine bow and a transom
stern; 170 t, KG 2.2 m, its centre of gravity 1.3 m aft of midships (engine and deckhouse aft). It floats at 1.31 m
forward and 1.39 m aft, GM 0.83 m, and meets the general criteria of the IMO 2008 Intact Stability Code (MSC.267(85),
Part A 2.2): area under the GZ curve 0.125 m rad to 30 degrees (0.055 needed) and 0.209 to 40 (0.09), 0.084 between
them (0.03), GZ 0.48 m at 30 degrees (0.2), its maximum 0.49 m at 34 degrees (25 or more).

Five compartments between bulkheads at x = -9, -3, 4 and 9 m: aft peak, engine room (its door in the deckhouse open, the
sill 0.3 m above the deck), hold (hatch closed), store, fore peak. Holed in the hold it survives: in the game it
settles at 2.33 m forward and 1.71 m aft (1.5 degrees by the bow), GM 0.28 m, 84 m3 in the hold, the same to the
millimetre as the lost-buoyancy model gives. Holed in every compartment it sinks, and turns over as it goes: once
under, its centre of gravity (2.2 m) is above the centre of what buoyancy it has left (about 1.5 m), so it is
unstable upright, and it comes to rest on the bed on its side, on the deckhouse's corners.

## In the game

`ADestructWater` builds the test basin at play time (`UDestructWaterSubsystem`, TestBlock only; `-DcNoBoat` leaves
it out): an 80 x 24 m dock at (-60, -100) m, its water at -1 m and its bed at -10 m, quay walls, a floor and a
slipway at the west end to walk out by. The 2 km ground slab is hidden and four pieces of it put back round the
hole, so the map and `make_content.py` stay as they are until the city maps bring a harbour. The water's surface is
drawn as a flat plane; the core sees the slipway's toe as the west wall.

`ADestructBoat` owns a `Vessel`, steps it at 120 Hz from the frame time (at most 12 steps a frame) and draws it
from its pose: the hull as a procedural mesh in three sections (red bottom to just over its waterline, blue
topsides, green deck), with collision so the tools and the player find it, and the deckhouse, wheelhouse, hatch
and mast as boxes on it. It sleeps when still for 2 s with no water moving, and a cut, a blast or a script wakes
it. A step costs about 50 us (600 s of the boat's time ran in 3.3 s), so a boat at sea takes about 0.6 % of a core.

Holes from the tools (`ADestructCharacter`):

- The grinder, torch and lance cut the shell (8 mm plate; the deck 6 mm) at their rates on steel: the kerf (3 mm,
  3 mm, 30 mm) is a slot that leaks as it lengthens, and once a cut has gone 1 m the plate inside it falls out, a
  hole about 32 cm across. A cut is followed within 25 cm on the hull, so the tool can be held on one spot while
  the boat moves. Above the deck a cut lets no water in.
- C4 placed on the hull rides with it. Set off, the share of it on the hull cuts a hole by the steel-cutting rule
  the game uses on members (`C4ToCut`, DestructTools.h), its perimeter the length that rule cuts through the
  plate; the blast pushes each face of the hull above the water that faces it (Blast.h's reflected impulse).
  A charge under the water acts far harder on a hull than the same charge in air; that is not modelled.

Script commands (DestructBoat.h): `boatinfo` (its state and the lost-buoyancy model's equilibrium for its holes),
`boathole X Y Z AREA` (a hole at a body point, m), `boataim X Y Z DIST` (the player looking at a body point from
DIST m), `boatrun T` (T s of its time at once, for tests), `boatplace X Y YAW`. `tools/scripts/boat.txt` and the
boat block of `tools/test_game.sh` check, from the log, that it floats upright and is drawn where it floats, that
C4 above the water holes it and lets no water in, that the lance cuts through the hold's bottom, that the hold
floods and the boat settles within 2 cm of the model's draughts, and that holed everywhere it sinks to the bed.

## Not modelled yet

- Waves and wind (the pressure integration takes any pressure field; the waterplane terms assume still water).
- Propulsion and steering: the workboat has no engine, propeller or rudder, and nothing to drive it with.
- Water inside the hull isn't drawn, the player can't swim (no water volume) and walks on the basin's bed.
- Debris and the crane don't see the water or the boat: the debris world's ground is unbroken over the basin, so
  debris falling there rests at ground level over the water, and passes through the boat.
- The hull is rigid: plating doesn't dent or tear except where a tool cuts it.

## Coupling with the node-beam solver

The vehicles stream's soft-body (node-beam) solver should carry what is not hull:

- **Superstructure** (deckhouse, wheelhouse, mast, a crane or deck cargo) as node-beam bodies fixed to the hull at
  deck nodes. Each substep the hull gives the fixed nodes its pose, velocity and acceleration; the bodies give back
  the forces at those nodes, which go into `Vessel::applyForce`. They then crush on the bed or against a quay
  instead of standing on the rigid `contactPoints`, which they replace.
- **Vehicles on deck or driven off the quay**: the hull as a moving collision shape for the node-beam contact (its
  triangles at the pose of the step), the contact forces fed back the same way.
- **Hull plating** later: panels between frames as node-beam shells over the rigid hull, a dent changing the
  hull's mesh and a tear becoming an opening, once the solver handles plates.

Until then the hull stays rigid and its superstructure is drawn on it.

## Sources

- Buoyancy and stability: A. Biran, *Ship Hydrostatics and Stability* (2003); IMO, *International Code on Intact
  Stability, 2008* (resolution MSC.267(85)).
- Lewis sections and added mass: F. M. Lewis (1929), *The inertia of the water surrounding a vibrating ship*;
  J. M. J. Journee and W. W. Massie, *Offshore Hydromechanics* (TU Delft, 2001); H. Soding (1982) for surge.
- Wigley hull: W. C. S. Wigley (1934), *A comparison of experiment and calculated wave-profiles and wave-resistances
  for a form having parabolic waterlines*.
- Friction: ITTC 1957 model-ship correlation line. Seawater: ITTC 7.5-02-01-03 (1025.9 kg/m3, 15 C).
- Permeability: SOLAS chapter II-1, regulation 7-3.
