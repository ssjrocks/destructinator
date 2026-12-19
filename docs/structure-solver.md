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

## Not realistic yet

- **Members are brittle.** A member at its capacity is removed. Real steel beams form plastic hinges and
  keep carrying load while they rotate; at large deflection they hang like cables (catenary action). Because
  of this, removing one interior ground column from the designed towers breaks every beam framing into that
  column line (40 beams at 10 storeys) and drops the column stack above. That's a punch-through a real steel
  moment frame usually wouldn't show. Next: plastic hinges, then corotational large-deflection analysis for
  catenary action.
- No dynamics yet: no dynamic amplification when a member goes suddenly, no impacts.
- No slabs as members (their weight reaches the beams by tributary width) and no wind or lateral design.
- Speed: factorising a 100-storey 6x6 tower takes 250 ms on one thread, fine in the background but too slow
  for a fast cascade. Next: keep the factorisation and update it for each broken member (low-rank update),
  nested-dissection ordering, multithreaded supernodal factorisation.
