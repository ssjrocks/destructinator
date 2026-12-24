# The building kit

What the buildings are drawn with: a modular kit of Nanite meshes made in code, one procedural material, and the
facades of each era laid out on the frame. The solver doesn't know any of it is there: members, slabs and debris
stay boxes for the solver, the debris world and the player, and only the drawing changes (decision 2026-12-23).

## Making it

```bash
tools/build.sh editor
tools/editor.sh --mem 24G --script tools/editor/make_kit.py
```

`make_kit.py` makes the material `/Game/Destruct/Kit/M_Kit` (a Custom node whose code is
`tools/editor/kit_material.hlsl`) and runs the console command `dc.MakeKit` (`DestructKitBuilder.cpp`, editor
builds only), which builds the meshes vertex by vertex and saves them as `/Game/Destruct/Kit/SM_Kit<Name>`. Run it
again after changing either; an existing M_Kit only gets its code replaced, so delete `Content/Destruct/Kit/M_Kit.uasset`
first when the graph itself changes. `--nullrhi` runs it without a GPU (while a game runs), but the material is
then saved without compiling, so a GPU run is still needed to see a shader error. Until the kit exists, the game
falls back to the engine cube and `M_Structure`.

## Meshes (`EKitMesh`, `DestructKit.h`)

All are 100 cm unit shapes centred on the origin, scaled per instance to the box they stand for, so a
mesh's instance transform is the same as the solver's box.

| Mesh | What | Used for |
|---|---|---|
| Box | a plain box | members, slabs, frames, bands |
| BoxChamfer | a box with its edges chamfered (3 % of its size) | stone piers |
| Cornice | a moulded cornice profile, outward +Y | walk-up and 1930s crowns |
| WindowFrame | a frame and meeting rail (bars 5 % of the window's size) | every window |
| Chunk | an irregular broken lump | concrete and stone debris, sills, cladding |
| ConcreteEnd | a length of concrete broken at one end, rebar sticking out | blown and cut concrete members |
| SlabEdge | a slab piece with a broken edge and its rebar | broken slabs |
| BrickCluster / BrickFew | bricks still in their mortar, and a few loose | masonry walls and spandrels |
| SteelI / SteelBox | a rolled I-section and a box section, torn at one end | steel members |
| TimberEnd | a timber end split into splinters | timber members |
| GlassShard | a broken piece of a pane | falling glass |
| GlassPane | a pane: one face, outward +Y | standing glass |

## The material (`M_Kit`)

One opaque material for everything, with ten per-instance custom data floats (`FKitLook`, `DestructKit.h`):

| Float | Meaning |
|---|---|
| 0-2 | linear colour |
| 3, 4 | metallic, roughness |
| 5 | surface (`EKitSurface`): concrete, brick, stone, terracotta, steel, wood, glass, metal, precast, render, granite, or plain |
| 6 | which of the instance's axes is up, and which run against the building's axes (`DestructKit::SetFrame`) |
| 7-9 | the box's lower corner along those axes, m (so patterns line up across neighbouring instances) |

Patterns are worked out in the building's metres, not the instance's, so a brick course runs on across piers and
spandrels and broken faces show the same bond. Brick is American common bond (a header course every sixth),
225 x 75 mm bricks on 10 mm raked joints; concrete has form-tie holes and plywood seams; precast has its panel joints.
The mesh's second UV channel says which faces are broken (rough, with rebar in concrete) and which are modelled
mortar or bars. The material reads the instance's own transform (`TRANSFORMSOURCE_INSTANCE`): Unreal's "Local"
space in a pixel shader is the component's, not the instance's.

## Facades (`DestructFacade.*`)

`ADestructBuilding::Facade` picks the facade; `Auto` goes by the building's design:

| Design | Facade | What it has |
|---|---|---|
| walk-up (`WalkupSpec`) | `Tenement1900` | sash windows 15 cm back in the brick, brownstone sills and lintels, a shopfront and door at the street, a pressed-metal cornice on brackets |
| steel tower, 20 floors or more | `Masonry1930s` | limestone piers, buff brick spandrels, five steel windows a bay, a polished granite base storey, a glazed terracotta crown, parapet and cornice |
| steel tower, under 20 floors | `CurtainWall1960s` | a stick curtain wall on a 1.5 m module: bronze mullions and transoms, bronze-tinted glass, opaque spandrel glass |
| concrete frame | `GlassModern` | white slab-edge bands and floor-to-ceiling low-e glass with slim aluminium mullions |
| block of flats (`BlockSpec`) | `Precast1970s` | bronze-anodised aluminium windows in the openings, sill flashings, precast copings; the facade walls drawn as precast |
| a map building (an archetype design) | by its record: see "City buildings" below | the same kinds in the building's own wall, and two more: `Postwar1950s`, wide aluminium windows in brick, or narrow ones in a precast grid, over a granite plinth; `Sheeting`, a brick dwarf wall, ribbed sheets and a strip of windows under the eaves |

`None` leaves the frame bare. The facade is laid out in panels, a bay of a storey each, hung on the four frame
nodes at the panel's corners: its parts follow them bilinearly, so a racked storey leans its windows with it.
Parts are kept in component space, and only panels whose corners moved more than 3 mm are drawn again, in runs of
consecutive instances (`BatchUpdateInstancesTransforms`, no render-state rebuilds).

The glass is a one-faced pane: from inside, its back is culled and the player sees out. It casts no shadow and is
in neither Lumen's scene nor the ray tracing scene, so the rooms behind keep their daylight.

### City buildings (`DestructFront.*`)

A map building's front goes by the system the designer chose for its record (docs/archetypes.md), its year, use and
height (`DestructFront::Of`):

| System | Front | Wall |
|---|---|---|
| brick walls and joists | `Tenement1900` | brownstone or red brick before 1900; limestone, red or buff brick after |
| riveted steel | `Masonry1930s` | the same up to 40 m; limestone or buff brick above |
| steel office, from 1955 and 45 m | `CurtainWall1960s`, from 1980 `GlassModern` | blue or green glass |
| steel office, earlier or lower | `Postwar1950s` | white brick or precast |
| supertall | `GlassModern` | blue or green glass |
| concrete flat slab | `Postwar1950s`; from 1985 and 45 m `GlassModern` with its slabs' white edges | homes white, buff or red brick; others white brick or precast |
| portal frame | `Sheeting` | grey or white sheets |

Where a kind has several walls, a hash of the building's city number (BIN) picks one, so it is the same every time.

- **Its faces** are the edges between bays that are built and bays that aren't, joined into straight runs, so an
  L-shaped or notched plan gets its inner corners too. Each run hangs on its outer columns (or a brick building's
  piers and bearing walls); one of two faces wraps each outer corner. A bearing wall is the frame's own brick, drawn
  in the front's colour, with windows set on it: they are drawn, the wall behind them is whole.
- **Against a neighbour** (its roof higher than the panel's middle, within 10 m and right in front of it) a panel is a
  plain wall of common brick without windows, as a lot-line wall is.
- **In line with the massing.** The city's designs set their outer columns back from the footprint's outline by half a
  column and the cladding (`ArchetypeOptions::insetEdge`), so the front stands on the outline, where the massing's wall
  was: within 3 cm on 18 of 20 buildings checked, 10 cm for the brick ones (their sills and cornices).
- **On a worker.** `FDestructFacadeLayout` works the panels and parts out on the city's design thread
  (`ADestructBuilding::PrepareFacade`: 0.1-2.4 ms for up to 4 800 parts); the game thread only makes the instances.
- `dc.City.Facades 0` leaves the frames bare.

**The massing has the same windows.** `M_CityFront` (`tools/editor/make_city_front.py`, code in
`city_front_material.hlsl`) draws the front's piers, windows, spandrels and mullions on the massing's plain walls, in
the bays and storeys the building will have when it goes live: the designer's grid alone (`ArchetypeOptions::layoutOnly`)
takes 4 ms for all of Bryant Park's 397 buildings and 6 ms for Midtown's 3574 as the map loads. No triangles but a cut at
the first floor, no textures: four UV sets carry the bay, the storey and the kind. Windows smaller than a pixel fade to
their average. `dc.City.Windows 0`, set before the map loads, draws the walls plain.

### When it breaks

A panel's glass goes first, then its frames and cladding:

| Cause | Glass | Frames and cladding |
|---|---|---|
| racking (storey drift over height, from the panel's diagonals) | 1-1.2 % punched windows, 2.5 % curtain wall, 3.5 % modern unitised | 4-7 % |
| stretch or squeeze along an edge | 2 % | 6 % |
| warp: a corner out of the others' plane, over the diagonal | 2 % of a pane's (its share of the bay's twist) | 6 % of the bay's |
| a member along its edge gone | | all of it |
| a blast: incident overpressure (Kinney & Graham) reflected by up to x2 by facing | 6-7 kPa annealed, 12 kPa heat-strengthened | 25-40 kPa |

The drift limits are the glass-fallout range of curtain-wall racking tests (AAMA 501.6) and of FEMA P-58's glazing
fragilities; the pressures the range of breakage pressures for annealed and heat-strengthened panes of these sizes
(ASTM E1300, F2248) and of the hazard levels of the GSA / ISC window criteria, with reflection as UFC 3-340-02's
low-pressure limit. A blast's wave reaches a pane r m off r / 340 s after the charge, so far panes go later.

Fire (docs/fire.md) breaks windows in its own model (`BuildingFire::breakWindow`, from heat and blast) and opens
them as vents. The facade's panes don't follow it yet: a window the fire breaks stays drawn whole, and a blast breaks
the fire's windows and the facade's panes each by its own rule. Joining them (the fire's broken windows shatter the
matching panes, one blast rule for both) is still to do.

Glass falls as `GlassShard` debris, by the camera's distance (what can be seen breaking): six shards a pane within
15 m, two within 40 m, one within 100 m, none further. A blast throws them by its impulse over the pane's mass per
area. Within 30 m frames and bars fall in lengths up to 2.5 m and cladding in pieces of about 0.8 m (stone and
terracotta as lumps, brick as clusters); further off, bars whole, cladding in 2 m pieces, and a curtain wall panel's
mullions and transoms together, as the grid they are bolted into, folded into a bundle as long as its longest bars
and 0.6 x 0.3 m across (one piece, drawn as a frame: a thousand separate 4-9 m bars on a fallen tower's pile kept it
from ever coming to rest). A building's facade
throws at most 120 shards and 60 pieces a frame (the rest wait for the next) and 800 shards and 1000 pieces in all.
The pieces are added at the end of the frame (`ADestructDebris::AddPieceLater`), so breaking never makes the
buildings wait for the debris step running alongside them. Cladding of brick, stone, terracotta, precast or render
puffs dust as it breaks off, as members do (`ADestructEffects::Broke`, docs/effects.md); glass and metal frames
don't. A shard shatters at the first thing it hits into fragments too
small to keep: the debris world drops it as soon as its velocity changes by more than falling does (over 1 m/s
sideways or 0.5 m/s upward), or once it has had time to fall to the ground and 1.5 s more at the latest. Kept as
rigid glass plates until they reached the ground, they knocked the collapsing frame about and left piles that took
several times as long to come to rest. `debrisinfo` ends with how many went at a hit and how many at their time;
`dc.FacadeDebris` (1 glass, 2 frames and cladding, 3 both, 0 none) leaves kinds out, to see what each costs. The script command `debrisinfo` counts the frames'
debris first (what `tools/test_game.sh` checks) and the facades' apart.

## Frame time

Measured 2026-12-24 with `tools/scripts/bench.txt` and `bench_far.txt` (uncapped, `--no-present`, editor build
`-game`, 1920 x 1080, RTX 5080), the same build with the kit and with `Content/Destruct/Kit` moved aside (engine
cubes, no facades), runs alternated (`tools/kit_ab.sh`), with other sessions' builds loading the CPU (load 10-18):

| Run | With the kit: frame ms p50 / p99 | Without: p50 / p99 |
|---|---|---|
| at rest, over the test block | 3.9 / 6.3, 3.9 / 8.1 | 5.5 / 8.0, 5.7 / 15.6 |
| far view, the 30-storey tower from 140 m | 4.4 / 6.8 | 5.8 / 9.6 |
| 10-storey tower, four middle ground columns cut | 8.0 / 19.2, 7.8 / 18.5 | 5.8 / 8.4, 7.2 / 23.8 |
| the same, since shards go after their fall and far grids fall whole (load 11-14) | 7.2 / 16.3 (idle 4.0 / 11.2) | 5.7 / 8.8 (idle 5.5 / 8.2) |

At rest the Nanite kit is cheaper than the engine cube (not Nanite), facades and all. The cut costs more: with the
kit the floors' sag pulls the ground storeys' anchors 50-60 cm out of plane, and 60 of the tower's 160 curtain-wall
panels come down: about 1 300 more bodies in the debris world at first (whose step then takes 8-10 ms), now 60
grids and the shards while they fall. Each kit run also had
one 42-44 ms frame at rest, not traced. In the screenshot runs the HUD reads 11-23 fps: that is presenting
through Xvfb, not the game.

## Members and slabs breaking

The breaks are `ADestructBuilding`'s (`DestructBuilding.cpp`); the kit gives each its shape:

| Member | Breaks into |
|---|---|
| concrete column, beam or wall | `ConcreteEnd` lengths, bars out at the broken end; blown cells as `Chunk` |
| concrete slab | `SlabEdge` strips and quarters, broken edge outward |
| masonry wall | `BrickCluster` pieces, blown cells as `BrickFew` |
| steel I-section, box | `SteelI`, `SteelBox`, torn at the cut |
| timber | `TimberEnd`, splintered at the break |

Folded steel stays drawn as its two bent pieces. All debris is Jolt boxes in `ADestructDebris`, drawn per kit shape
(one instanced component a shape, `ADestructDebris::ShapeComponent`).

## Dressing other buildings (for city maps)

A building made from a tower, walk-up or block design gets its facade with no extra work: set
`ADestructBuilding::Facade` to pick another era or `None`. For other buildings, or to dress city blocks that aren't
simulated:

- Draw with `DestructKit::Mesh(EKitMesh)` and `DestructKit::Material()` on an instanced static mesh component with
  `kKitFloats` custom data floats.
- Fill an `FKitLook` (colour, metallic, roughness, surface), call `DestructKit::SetFrame(Look, InstanceTransform)` so
  its patterns line up with its neighbours', and write it with `FKitLook::Write`.
- Keep the instance scale in metres per 100 cm unit, the instance's X along the wall, Y out of the building and Z
  up for the facade meshes (Cornice, WindowFrame, GlassPane).
- Glass: a `GlassPane` component with shadows, distance-field lighting, Lumen and ray tracing off (as
  `FDestructFacade::Create` sets them).

The looks the facades use (`kLimestone`, `kBuffBrick`, `kTerracotta`, ...) are at the top of `DestructFacade.cpp`.

The city maps do both ("City buildings", above): a building the player can break has the kit's facade, and the massing
of the others has its windows drawn by a material on plain walls.
