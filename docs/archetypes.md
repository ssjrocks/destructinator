# Archetype structures: a structural model for any building on the map

`Source/DestructCore/*/Structure/ArchetypeDesigner.*` turns a map's building record (`Map/BuildingRecord.h`:
footprint polygon in local metres, holes, party walls, ground elevation, roof height, floors, year built, MapPLUTO
`BldgClass` and OSM `building=*`) into a frame for the solvers. That frame is the structural system a building of
that era and use was built with, fitted to its footprint and sized by load to its era's code (DESIGN.md section 3.3).
The same model goes to `FrameSolver` and `DynamicFrame`, as the test block's towers do.

```cpp
const dc::structure::ArchetypeBuilding b = dc::structure::designArchetype(record);
// b.model: building-local (x along the grid's main axis, origin at a grid corner, z = 0 at record.groundZ)
// b.origin, b.yaw: where that frame stands on the map; b.toMap() / b.toLocal()
// b.choice, b.gridX/gridY, b.bays, b.levels, b.parts (what each member is), b.summary
```

In the game, `ADestructBuilding::SetBuildingRecord` builds one: spawn the actor deferred, call it, then
`FinishSpawning(ArchetypeTransform())`. The script command `archetype X Y W D FLOORS HEIGHT YEAR CLASS [YAW]` builds a
rectangle that way, `archetypeinfo` logs each one's state, and `tools/scripts/archetypes.txt` (in `tools/test_game.sh`)
checks that three of them stand.

## Choosing the system

| Archetype | When | Structure |
|---|---|---|
| `SteelPortal` | industrial (MapPLUTO E, F; OSM industrial, warehouse, factory, shed...), 1-2 storeys | steel portal frames |
| `BrickJoist` | before 1900 and up to 7 storeys, or homes before 1930 up to 6 | brick bearing walls, timber joists |
| `RivetedSteel` | before 1946 | riveted steel frame, masonry cladding |
| `Supertall` | from 1990, 200 m or 55 storeys and more | concrete core, mega-columns, outriggers |
| `SteelCoreOffice` | offices, and other buildings over 12 storeys | steel frame, concrete core, curtain wall |
| `FlatSlab` | the rest (homes and others, 1946 on) | reinforced-concrete flat slab |

The use comes from `BldgClass` (O and K offices and shops; A-D, H, R and S homes and hotels; E and F industrial),
else from OSM's `building=*`. Gaps are filled with care:
no floors gives roof height over a storey height of the use (office 3.8 m, industrial 5 m, homes 3.2 m before 1946,
else 3.0 m); a roof over 6 m a storey gets floors = height / 6; no height and no floors gives 3 storeys (1 if industrial);
no year gives 1910 for up to 6 storeys and 1965 for taller buildings. `ArchetypeOptions::forceArchetype` overrides.

## Fitting the grid

The footprint's smallest-area rectangle over its hull edges sets the grid: local x along its longer side. Grid lines
divide each side equally at a target bay of the system:

| System | Target bay |
|---|---|
| riveted | 6 m |
| office | 9 m |
| supertall | a quarter of the width, kept within 6-9 m (a 2 x 2 bay core in a 4 x 4 grid) |
| flat slab | 6.5 m |
| portal | 6.5 m between frames, spans up to 30 m |
| brick | 1.5 m wall strips, joist spans up to 7.7 m (25 ft) |

A bay is part of the building if at least half its area is inside the polygon (clipped, less holes), so L-shapes,
courts and odd lots get a frame of whole bays.

The outer grid lines lie on the rectangle's sides. With `ArchetypeOptions::insetEdge`, which the city maps use, they
stand back from them by half a column and the cladding (0.2 m for brick walls, 0.35 m for a portal, 0.6-1.1 m for
frames, more for taller ones), so that the building with its front on (docs/kit.md) fills its footprint and no more.
`ArchetypeOptions::layoutOnly` stops after the grid, bays and storeys (microseconds), for drawing a building that isn't
designed yet.

The core is a block of up to 3 x 3 bays wholly inside, with a ring of bays round it, as near the centroid and the
wanted share of the floor as there is (office 15 %, supertall 25 %). Offices get one from 6 storeys and flat slabs
from 12. A floor too narrow for a ring (Lever House's two bays) gets none and relies on its frame.

## The six systems

**Brick walls and timber joists.** This is the walk-up (`WalkupDesigner`, docs/structure-solver.md), generalised to
any footprint.
- Bearing walls run along x at most 7.7 m apart, with joists spanning between them.
- The walls across their ends are fronts with piers between windows, or party walls without them (the record's
  `partyWall` per edge).
- Walls are the 1901 New York building code's thicknesses: 12-16 in for a walk-up, 4 in more for each 25 ft above
  75 ft. Joists take the code's safe loads (`Joist1901`).
- It is checked, not designed, under full loads.

**Riveted steel frame, 1890-1945.**
- Built-up columns and beams of 33 ksi (228 MPa) steel on a 6 m grid.
- Heavy floors (cinder-concrete arches, terracotta fireproofing, tile partitions): 4.8 kPa dead.
- A masonry front carried storey by storey on the edge beams: 4.0 kPa of wall.
- Rigid joints take the wind.

**Steel frame with a concrete core, 1946-1989** (and later offices under supertall height).
- A36 steel (248 MPa), A992 from 1990 (345 MPa), on a 9 m grid.
- Composite floors 4.0 kPa dead and a light curtain wall (0.6 kPa).
- A concrete core of 28 MPa, 35 MPa from 1970.
- Beams frame into the core on shear tabs (pinned at the core), so the frame doesn't take the core's share of the wind.

**Supertall, 1990 on.**
- A 70 MPa core of a quarter of the floor and perimeter mega-columns only, at the same stress as the core under
  service loads, so the two shorten alike.
- A core two bays or more across has columns at the grid points inside it. (Left out until 2026-12-24, its floors
  spanned 18 m with nothing under the middle: they sagged up to 15 cm there and bounced for 8 s at the start.)
- Composite steel floors span from the core to the perimeter as gravity framing, every beam pinned at both ends.
- Outrigger trusses on the core's lines to the perimeter, with belt trusses round it, are X braces in a storey,
  about every 17 storeys and spread evenly up the height. For 85 storeys that is at 14, 28, 43, 57 and 71.
- The floors above and below an outrigger, and the next floor out each way, are its chords: heavy H sections pinned
  at both ends, as outriggers are connected to mega-columns.
- Mega-columns carry ACI's most shear reinforcement (Vs = 0.66 √f'c b d) against the outriggers' thrust, and up to
  6 % bars.

**Concrete flat slab, 1946 on.**
- Plates of 21 MPa (before 1971), 28 MPa (to 2000) or 35 MPa, plus 14 MPa over 15 storeys.
- Square columns, and a shear-wall core from 12 storeys.
- Slab strips are beam members as wide as their tributary width, drawn at most 1.2 m wide and cracked to a quarter.
  The plate is thick enough for ln/30 (at least 180 mm) and for punching round a 400 mm column with a 20 % margin.
- Each strip's bars are designed, from 0.18 % to 2 %.

**Steel portal frames, industrial.**
- Fixed-base frames across the short way every 6.5 m, pitched 6 degrees, with spans of 30 m at most (internal
  columns between).
- Eaves beams and ridge purlins, X bracing in the end bays of walls and roof, light sheeting.
- Wind on the walls (0.8 / 0.5 q) and uplift on the roof (0.7 q).

## Concrete cores

A core is walls modelled as the block of flats' cross walls are (docs/structure-solver.md), strips and bands:
- **Strips.** A vertical strip stands at every grid point of the core's faces, and between them no more than about
  4 m apart. A strip is a wall section of its share of the face (ACI wall shear, `makeConcreteWall`); corner strips
  are L sections with both faces' pieces.
- **Bands.** A horizontal band at every floor ties the strips into a wall.
- **Thickness.** Each storey starts from gravity, at half of 0.65 x 0.8 x 0.85 f'c with at least 0.25 m, in 0.05 m
  steps.
- **Design.** Each five-storey tier is designed two ways: its thickness for compression, buckling and shear, its bars
  (0.5 % to 4 %) for bending and the tension of overturning. When one runs out of steps the other takes its members.
- **Floors.** They meet the core on pinned connections.

## Loads and codes

- **Dead and live loads.** Dead loads are per system as above, plus each member's own weight. Live loads are 2.4 kPa
  for offices and 1.92 kPa for homes (ASCE 7-22 Table 4.3-1); EN 1991-1-1's 3.0 / 2.0 kPa are close. The service
  case for the game is D + 0.5 L.
- **Wind** (ASCE 7-22 chapters 26-27):
  - Velocity pressure q = 0.613 Kz 0.85 V², with exposure B's profile Kz = 2.01 (z / 365.76)^(2/7) above 9.1 m
    (as tabulated in ASCE 7-16), and V = 52.3 m/s (117 mph, about the map's strength-level speed for New York,
    risk category II).
  - Windward 0.8 qz, leeward 0.5, 0.3 or 0.2 of q at the roof by L / B, with a gust factor of 0.85.
  - Applied at each floor in four directions.
- **Combinations and resistance factors** by the code of the building's year:
  - **Steel before 1986, AISC allowable stress.**
    - Combinations: D + L, D + 0.75 L + 0.45 W, 0.6 D + 0.6 W.
    - Steel stress 0.6 fy (shear 0.67 of that).
    - Concrete in such a building gets ACI's strength factors divided by 1.55.
  - **Steel from 1986, LRFD (AISC 360, ASCE 7).**
    - Combinations: 1.2 D + 1.6 L, 1.2 D + 0.5 L + 1.0 W, 0.9 D + 1.0 W.
    - φ: steel 0.9; concrete axial 0.65 x 0.8, flexure 0.9, shear 0.75.
  - **Concrete.**
    - ACI 318-63 to 1970: 1.5 D + 1.8 L. ACI 318-71 to 2001: 1.4 D + 1.7 L, wind as 0.75 (1.4 D + 1.7 L + 1.7 x 0.6 W),
      overturning 0.9 D + 1.3 x 0.6 W. φ 0.7 x 0.8 / 0.9 / 0.85.
    - From 2002, as LRFD.
    - Columns and walls bending under little thrust are tension-controlled: φ rises from the compression value to
      the flexural one as the load falls from 0.1 f'c Ag to none (ACI 318-95 9.3.2.2).
  - **Masonry and timber** keep their code's own allowable values (φ = 1).

## Design by analysis

Members start from hand sizing (`MemberSizing.h`: tributary loads, beams at wL²/10, or wL²/8 where pinned).
Then up to 10 passes each analyse every combination (gravity, four winds and four overturning cases) in
`FrameSolver`, take each member's utilisation over φ, and raise the sizes of groups whose worst member is over 1:
- **Ladders.** Each member type steps up a ladder of sections, cut to those that give the most strength for their
  area: steel boxes and I-beams by buckling load over their length, square concrete columns by width and bars
  separately, H-section chords for outriggers.
- **Growth.** A group grows as if its strength followed its metric, at most 1.5 times in a pass, plus 4 %. A member
  near its tension strength shows a ratio far beyond what it needs.
- **Groups by failure mode.** Some groups answer only to members failing in bending or tension (bars), others only
  to the rest (thickness, width).
- **Forced members.** A group stops once three bumps leave its worst ratio within 3 % of the last and still over
  1.03. That member's demand grows with its size (it is forced by its neighbours' shortening), and more of it
  wouldn't help.

Every case here converges within the 10 passes (432 Park takes 8).

## Checked (`core/tests/ArchetypeTests.cpp`, all passing)

Six archetypes stand under their design loads in `FrameSolver`, with weight equal to base reaction, and come to rest
in `DynamicFrame` started from it with no member released:

| Case | Design / service utilisation | Design time | To rest | Stable step |
|---|---|---|---|---|
| walk-up, 5 storeys, 1895 | 0.49 / 0.33 | 6 ms | 3.0 s | 0.25 ms |
| riveted office, 12, 1925 | 0.98 / 0.50 | 0.69 s | 1.5 s | 2.25 ms |
| steel office + core, 20, 1970 | 1.00 / 0.53 | 2.2 s | 1.5 s | 0.80 ms |
| supertall, 56 (230 m), 2010 | 1.00 / 0.58 | 8.2 s | 1.5 s | 0.64 ms |
| flat slab, 14, 1975 | 1.00 / 0.59 | 0.71 s | 1.5 s | 0.56 ms |
| warehouse, 1980 | 0.93 / 0.40 | 1 ms | 1.5 s | 2.22 ms |

Five Midtown footprints give sensible grids and members:

| Building | Grid | Members, as designed |
|---|---|---|
| Seagram (1958, 38 storeys) | 5 x 3 bays of 8.5 m (its real 27 ft 9 in) | columns 1.15 m, beams 0.65 m, a core 2 x 1 bays, walls 0.80 m |
| Lever House (1952, 24) | 6 x 2 bays | no core: two bays across have no room for one |
| 432 Park (2015, 85, 426 m) | 4 x 4 bays of 7.1 m | mega-columns 1.30 m, walls 0.85 m, five outrigger levels |
| walk-up, 25 x 80 ft | 16 strips | 12-20 in walls, 8-14 in joists |
| warehouse, 80 x 40 m | 12 frames, two 20 m spans | rafters 0.75 m |

## Not realistic yet

- 432 Park's real core is about 9 m square inside a concrete perimeter tube. The archetype's core is half the floor
  wide, with outriggers, as most supertalls are.
- Floors are diaphragm struts and beams; a flat slab is strips: nothing spans two ways or as a membrane (as for the
  towers).
- No transfer structures, setbacks or podiums: every storey has the footprint of the ground storey.
- Foundations are fixed bases.
- Design time grows with height: the Midtown test's five buildings take 40 s together, most of it 432 Park's. A map
  builder should design once and keep the model, rather than design at play time.
- Felling a core building as one piece would need the solver to step stiff walls faster (BUILD_PLAN, 0.6.0 note).
  Standing, the buildings with cores here step at 0.56-0.80 ms, against 2.2 ms for the riveted frame and the
  portals.
