# Maps from real places: format and registry

**Status: format 1, 2026-12-23.** The map builder (`tools/map/build_map.py`) writes this format and the game
loads it (`ADestructCity`). New fields go at the end of a record, with a new format version.

## Files and registry

Each map is one file, `maps/<id>.dcmap`, under the project folder. The packaged game stages `maps/` as plain files
(`DirectoriesToAlwaysStageAsNonUFS` in `Config/DefaultGame.ini`, with `/Engine/Maps/Entry` in `MapsToCook`), so the
game reads them the same way in both builds. The map picker lists `maps/*.dcmap` and reads only each file's
header (below): id, name, area and credits.

## Coordinates

- Local metres in a transverse Mercator projection centred on the map's origin:
  `+proj=tmerc +lat_0=<lat> +lon_0=<lon> +k=1 +x_0=0 +y_0=0 +ellps=WGS84`. x is east, y is north, z is up.
  The scale is exact at the origin and stays well under 1 mm per 10 m across a few km.
- Elevations (z, ground elevation) are metres above NAVD88, as USGS 3DEP gives them.
- Polygons: the first ring is the outer ring, counter-clockwise seen from above (x east, y north). Any further
  rings are holes, clockwise. Rings are not closed: the last point is not repeated.
- The game converts to Unreal axes (cm, left-handed) when it loads the map.

## Layout

Little-endian throughout.

```
"DCMAP" (5 bytes), u8 format version (1)
u32 header length, header (UTF-8 JSON)
chunks to the end of the file: 4-byte tag, u32 payload length, payload
```

A reader skips chunks it doesn't know. `str` is a u32 index into the `STRS` chunk (0 means none). `ring` is
u32 n followed by n pairs of f32 x, y. `polygon` is u16 ring count followed by its rings.

### Header (JSON)

| Field | |
|---|---|
| `id`, `name` | e.g. `midtown`, "Midtown Manhattan" |
| `area` | the place in words, e.g. "Bryant Park to Times Square, New York" |
| `area_km2` | the map's land area |
| `bbox` | `{south, west, north, east}`, degrees WGS84 |
| `origin` | `{lat, lon, z}`: the local frame's origin; z is the terrain there (m above NAVD88), which the game puts at world Z = 0 |
| `projection` | the frame as a PROJ string (above) |
| `rect` | `[x0, y0, x1, y1]`: the bounding box in local metres, the part of the map that is drawn |
| `spawn` | `{x, y, yaw}`: where the player starts (the sidewalk nearest the origin), yaw in radians from +x toward +y, along the kerb |
| `built` | ISO date the builder ran |
| `format` | the format version again |
| `counts` | `{buildings, parts, areas, lines, props}` |
| `credits` | lines to show in game, e.g. "© OpenStreetMap contributors (ODbL)", "NYC Open Data", "USGS 3DEP" |
| `sources` | `[{name, url, licence, retrieved}]` for each dataset |

### Chunks

| Tag | Payload |
|---|---|
| `STRS` | u32 count, then count NUL-terminated UTF-8 strings (index 0 is the empty string) |
| `TERR` | terrain heightfield: u32 nx, u32 ny, f32 x0, f32 y0 (sample (0, 0), the south-west corner), f32 spacing (m), f32 zBase, then nx·ny i16 heights in cm above zBase, rows south to north, each west to east |
| `AREA` | ground polygons draped on the terrain: u32 count, then for each u8 kind, u8 flags, polygon. Kinds: 1 carriageway, 2 sidewalk, 3 kerb, 4 plaza, 5 grass or park, 6 water, 7 rail bed, 8 parking |
| `LINE` | centrelines, for markings and later traffic: u32 count, then for each u8 kind (OSM highway or railway class), u8 lanes, u8 flags (bit 0 one-way), f32 width (m), str name, ring of points |
| `PROP` | u32 count, then for each u8 kind, f32 x, y, z, f32 yaw (rad, from +x toward +y), f32 size (m: a tree's height, a car's length), u64 OSM node id (0 if none). Kinds: 1 tree, 2 street lamp, 3 hydrant, 4 bench, 5 traffic signal, 6 parked car, 7 litter bin, 8 bollard, 9 sign |
| `BLDG` | u32 count, then one building record each (below) |
| `PART` | parts of buildings that differ in height (OSM `building:part`: setbacks, a tower on its base): u32 count, then for each u32 building (index into `BLDG`), f32 min height and f32 height (m above the building's ground elevation), polygon |

`LINE` kinds: OSM `highway` 1 motorway, 2 trunk, 3 primary, 4 secondary, 5 tertiary, 6 residential, 7 unclassified,
8 service, 9 footway, 10 pedestrian, 11 cycleway, 12 steps, 13 path, 14 living street (links count as their road);
OSM `railway` 20 rail, 21 subway, 22 light rail; 40 kerb (the city's curb lines, the edge of a sidewalk). Kinds 1 to
8 and 14 carry traffic. Flags: bit 0 one-way, bit 1 bridge, bit 2 tunnel, bit 3 crossing (`footway=crossing`).

### Building record

These are the fields the archetype designer takes, as `dc::map::BuildingRecord`
(`Source/DestructCore/Public/Map/BuildingRecord.h`, agreed with the archetypes stream). Values are what the sources
say: 0 or empty means no source had it, and nothing is derived from the other fields (the designer fills gaps, and
the massing drawn until then uses the same rule).

| Field | Type | |
|---|---|---|
| id | u32 | index in this file, stable for one build of the map |
| osm type, osm id | u8 (0 none, 1 way, 2 relation), u64 | OpenStreetMap source |
| bin | u32 | NYC Building Identification Number (0 if none) |
| bbl | u64 | NYC borough-block-lot (0 if none) |
| ground elevation | f32 | m above NAVD88: the lowest terrain under the footprint |
| height | f32 | roof, m above the ground elevation (NYC footprints' roof height, else OSM `height`); 0 unknown |
| height source | u8 | 0 unknown, 1 NYC footprints, 2 OSM `height` |
| floors | u16 | storeys above ground (MapPLUTO `NumFloors`, else OSM `building:levels`); 0 unknown |
| year built | u16 | NYC footprints' construction year, else MapPLUTO `YearBuilt`; 0 unknown |
| building class | str | MapPLUTO `BldgClass`, e.g. `O4` (office tower) or `C7` (walk-up with stores) |
| OSM building | str | OSM `building` tag, e.g. `office`, `apartments`, `yes` |
| footprint | polygon | local metres: outer ring counter-clockwise, holes clockwise |
| party walls | u8 per outer-ring edge | 1 where another building's footprint stands against edge i (outer[i] to outer[i+1]), else 0 |

## Building a map

```
python3 -I tools/map/build_map.py bryant-park           # or midtown; areas are in tools/map/areas.json
python3 -I tools/map/build_map.py midtown --offline     # rebuild from what is already downloaded
python3 -I tools/map/build_map.py midtown --refresh     # download everything again
```

Downloads are cached in `build/mapdata/<area>/` (gitignored): OpenStreetMap through the Overpass API, NYC Open Data
through its Socrata API (building footprints `5zhs-2jue`, MapPLUTO `64uk-42ks`, planimetric roadbed `i36f-5ih7`,
sidewalks `52n9-sdep` and curbs `5xvt-8cbk`, the 2015 street tree census `uvpi-gqnh`), and a 1 m elevation grid
from the USGS 3DEP image service. The builder needs Python 3 with NumPy, SciPy and Pillow; it projects coordinates itself.

What it takes from where:

- **Buildings**: NYC footprints (buildings proper: feature codes 2100, 5100 and 5110) give the footprint, roof
  height, ground elevation and year; OSM ways with a matching `nycdoitt:bin` add their tags, and OSM buildings
  with no footprint under them are added. MapPLUTO gives the lot's floors (to the tallest building on the lot) and
  building class (to all of them). The ground elevation is the lowest 3DEP terrain under the footprint. Party walls
  are footprint edges with another building's edge parallel within 0.6 m along more than half their length.
  Parts come from OSM `building:part` with `height` and `min_height`.
- **Streets**: roadbed and sidewalk polygons and curb lines from the city's planimetric data; parks, plazas and
  water from OSM; centrelines from OSM.
- **Props**: living street trees from the census, with heights from trunk diameter (a fit to the US Forest Service's
  urban tree growth tables, McPherson et al. 2016, Northeast region; capped at 28 m); OSM trees, lamps, hydrants, benches, bins and bollards; traffic signals at the corners of
  junctions; parked cars along curbs (none near junctions, hydrants or bus stops); generated lamps every 30 m and
  hydrants every 90 m where OSM has few.
- **Terrain**: 3DEP turned into street level and sampled on a 2 m grid over the map plus a 20 m margin. The lidar
  keeps what the map draws itself or a street doesn't have (kerbed sidewalks, traffic islands and malls, areaways
  and grates along the building line); a 5 m median, a 9 m opening and a 1.5 m Gaussian take them out (0.11-0.15 m
  RMS), and the game sets sidewalks on 15 cm kerbs over it.

## In the game

A map is played on the engine's empty Entry level: `/Engine/Maps/Entry?DcMap=<id>` as the level URL, or
`-DcMap=<id>` on the command line. The game mode spawns `ADestructCity` before the player; it loads the file and
builds the scene in tiles of 250 m: one procedural mesh per tile for the solid surfaces (with collision) and one
for the paint, instanced meshes for the props, then sun, sky and fog, and the map's player start. The props' parts
one bumps into (trunks, poles, hydrants, bins, bollards, bench seats, car bodies) collide; crowns, wheels, car
cabins and lamp and signal heads don't. Past the map's edge the ground goes on, easing to one height over the
first kilometre and then flat to 20 km, so streets don't end at a drop.
`ADestructCity::ListMaps()` gives the picker every map's header, and `OpenMap()` travels to one.

Measured on this PC (RTX 5080, 1920x1080, editor build, `tools/scripts/bench_city.txt`, medians of 8 s each):

| map | triangles | prop instances (solid) | load | frame at street level | from 600 m up |
|---|---|---|---|---|---|
| Bryant Park | 123 000 | 9 500 | 0.1-0.2 s | | |
| Midtown | 980 000 | 81 000 (20 000) | 1.3-1.5 s | 11.2-11.8 ms (GPU 11.0-11.5, render thread 4.9, game 2.0) | 7.2 ms (GPU 6.2) |

![Midtown from 600 m up over the Hudson side, the Empire State Building in the middle, tools/scripts/city_midtown_shots.txt](images/midtown-skyline.jpg)
![42nd Street looking east toward the Chrysler Building, at eye height on the roadway](images/midtown-42nd-street.jpg)
![Bryant Park map: Sixth Avenue looking north along the park, tools/scripts/city_shots.txt](images/bryant-park-sixth-avenue.jpg)

Midtown is all loaded at once; streaming it in pieces is still to do. At street level the GPU sets the pace, with the
virtual shadow map's marking queue overflowing (it warns on screen): the buildings and props aren't Nanite.

The script command `city` (for `-DcScriptFile=`) logs the map's counts and load times and where the player stands:
height above the terrain and above the floor, and the movement mode; `floor X Y` the top surface at a map point and
its look. `tools/scripts/city_test.txt` is the headless check (in `tools/test_game.sh`), `city_shots.txt` and
`city_midtown_shots.txt` the screenshots, `bench_city.txt` the frame-time bench. `tools/map/camera.py` gives the
`cam` line for a place: on the road nearest it at eye height, or from one place aimed at another.

Found while building it (Unreal 5.9):

- A body setup's cooked collision is keyed on its flags and the mesh's `GetMeshId`, which the procedural mesh
  leaves empty, so in editor builds every procedural mesh got one stale cook from the derived-data cache.
  `UDestructCityMesh` returns a hash of its colliding triangles.
- Triangles keep the map's counter-clockwise order: `ToWorld`'s y flip and Unreal's left-handed view cancel.

## Breakable buildings

Any building on a city map can be broken. Until the player has business with it, a building is massing: prisms of
its footprint (or its parts) in its tile's massing mesh. A building goes live when the player comes within 60 m of
its footprint (`dc.City.LiveRadius`), aims at it from up to 400 m (as far as the tools reach; a live one is found
through the debris world's boxes, since its members have no collision of their own), or when a building coming down
is within three quarters of its own height of it (at least 15 m: a progressive collapse spreads its rubble about half
its height round it). The city then designs its structure from its record on a thread of its own
(`designArchetype`, docs/archetypes.md; two at once, `dc.City.DesignThreads`), the most wanted first, and swaps an
`ADestructBuilding` in for the massing: the building is spawned where the design stands (`SetArchetypeDesign`,
`ArchetypeTransform`) and in the same frame its tile's massing mesh is rebuilt without it, its collision cooked on a
worker while the old collision stays. Up to 8 buildings are live at once (`dc.City.MaxLive`); one a collapse may
reach goes live past that, up to 16. An untouched building at rest that nothing has wanted for 5 s goes back to
massing and keeps its design for the next time; a damaged one stays live. `dc.City.Breakable 0` turns it off (and
sends the untouched ones back).

On a city map the debris world has no flat ground, only a floor 100 m down for what gets past the city's. The ground
tiles round the player, each vehicle, what the spawn menu places and each live building (each 250 m tile's terrain,
streets, sidewalks and kerbs as one fixed triangle mesh; `ADestructDebris::CoverGround`,
`ADestructCity::CoverDebrisGround`) and the massing of every
building within reach of a live one go into it as mesh solids (`ADestructDebris::AddMeshSolid`,
`DebrisWorld::addMeshSolid`), so rubble lands on the street, the terrain and the buildings next door; a building going
live takes its massing's solid out and one going back puts it in again. A mesh solid is solid from one side only, so
each triangle is turned to face the way its normals do, and vertices within 1 mm are made one so that neighbouring
triangles share their edges (debris catches on a seam). A destroyed `ADestructBuilding` takes its boxes out of the
debris world with it.

A live building's frame stands on level ground at its record's ground height, the lowest ground round it, while the
terrain under its footprint follows the slope (on Bryant Park up to 1.9 m higher at the back of the 6-storey
building). So when a building goes live its footprint is levelled in its tiles' terrain, as a real building's ground
floor is cut into a slope, and so is the ground round it out to 1.5 m, as an excavation is dug wider than its walls: the
members on the outline are centred on it, and at a corner most of a column lies outside it. Without the margin, a
corner column of that building, cut free, lay 1.4 m into the hillside behind the mesh's one-sided faces and fell
through it to the floor 100 m down, in 3 of 3 runs. The grid's triangles that the levelled ground's edge crosses are
split down to 25 cm and every vertex in it is set to the floor, which keeps the mesh closed, with a steep band 25 cm
wide for the cut (tiles with 8 footprints levelled have up to 29 000 triangles, from 25 000). The tile's
terrain section and its debris solid are made again on a worker thread, and the old ones stay until the new are in.
The footprint stays levelled after the building goes back to massing.

Script commands (map metres): `citybuilding X Y` makes the building at that point live and keeps it so,
`citycut X Y S0 S1` cuts every column and wall of its storeys S0 to S1 (0 the ground storey), `cityaim X Y S` stands
the player on the ground 1.2 m outside its nearest standing column of storey S and aims at it, `citydebris X Y R [Z]`
logs the debris within R m against all of it and what lies under world height Z m (20 m below the map's origin unless
given, which only what went through the ground reaches), `cityinfo` each live building's state (at rest, members damaged or gone, the
frame's mass and how far its centre has moved since it went live, its facade and how much of it is left) and the swap counts and times, and `citywait S`
waits until the designs asked for are live and their ground is made. `tools/scripts/city_break.txt` (in
`tools/test_game.sh`) first has a sedan stand on West 40th Street on Bryant Park and drive off along it on the mesh
ground. Then the player burns into a ground-storey column of the 6-storey building of 1930 on the south side of that
street with the thermal lance for 3 s, from the sidewalk 1.0 m away (one member damaged), and the building is brought
down by cutting its two lowest storeys; the test checks that the live buildings have fronts of their time, whole, that
it falls and its front with it, that its neighbours stand and keep theirs, and that its pile
comes to rest on the street and its own site, none of it through the ground. `bench_city_live.txt` measures Midtown's frame time with buildings live round the player.

Measured on Bryant Park (headless, from the script's start on the park side of West 40th Street): 8 buildings go
live round the player, each
designed in 0.03-0.9 s (a 4-storey brick building 0.13 s, the 23-storey hotel 0.9 s, a 33-storey flat slab of 2018
8.7 s). The design thread also sets up the building's frame as `ADestructBuilding::BeginPlay` would
(`PrepareFrame`: its static equilibrium, then 0.2 s settled), which was most of the spawn: before, spawning took
6-40 ms for steel frames (half the static solve, half the 0.2 s) and 90-140 ms for brick buildings (80-130 ms of it
the 0.2 s, whose stiff walls take small steps); now 1-11 ms. Rebuilding a tile's massing and the massing's debris
solids takes 1-2 ms more (up to 6.5 ms in Midtown). Levelling a footprint is the slow part, so it waits: the tile's
terrain and its welded debris mesh are made on a worker (4-9 ms; Midtown's tiles of up to 30 000 triangles, up to
21 ms), and in later frames its terrain section goes in (2-3 ms) and then its debris solid (3-7 ms; up to 18 ms in
Midtown with the PC's other jobs running, as Jolt builds the mesh on the game thread). With the 1.5 m margin, measured
on Bryant Park with the PC loaded (load average 20-26 from other test runs), a worker took up to 22 ms, a terrain
section up to 13 ms and a debris solid up to 25 ms; these were not measured again unloaded. Cut through its two lowest storeys, the 6-storey building's frame comes down 13 m and its 8
neighbours stand untouched, in each of the runs below. In 5 runs with its footprint levelled, its 113-157 t of debris
(177-199 pieces) all lay within 40 m of it on the street and its site, and everything was at rest 23-34 s after the
cut (in 3 more with the 1.5 m margin and the city's ground over main's floor: 131-140 t, 187-194 pieces, all within
40 m, none through the ground, at rest 20-24 s after the cut); before the footprint was levelled, in 2 of 3 runs the wreck was still moving 2 minutes after the cut, waking
under the debris on the sloping ground above it. The sedan on the street's mesh stands with its wheels down (tilted
5.7 degrees, as the street's cross slope there is 5.2) and reaches 47 km/h in 4 s flat out, 28 m along the street.
A live building at rest costs no simulation time (0.00 ms a frame for all 8).

Measured on Midtown (`bench_city_live.txt`, offscreen at 1920x1080 on the RTX 5080, 2026-12-24), 8 s each with every
building massing, then with the buildings round the player live and at rest, then massing again:

| Where | Live | GPU ms, massing / live / massing again | Frame ms p50, the same |
|---|---|---|---|
| 42nd Street at Fifth Avenue, looking east | 8 | 11.9 / 5.5 / 12.0 | 12.2 / 11.7 / 15.1 |
| Fifth Avenue, looking north | 7 | 11.4 / 6.8 / 12.0 | 39.3 / 7.7 / 12.7 |

The GPU draws the live buildings faster than their massing: their frames have no walls yet, which is probably most
of it (not checked), and will change with the era facades. The frame times, set by the game and render threads,
went with the PC's other jobs (its load average rose from 16 to 44 on 24 threads during the run; the first Fifth
Avenue bench came at the worst of it), so they show no cost of their own for the live buildings; with all 7 at rest
on Fifth Avenue their simulation took 0.00 ms a frame. (On 42nd Street two of the 8 went live during the bench and
were still settling, up to 23 ms of simulation a frame, from a gap in `citywait` since closed.) Designs took up to
6 s for most buildings and 74-139 s for the biggest towers round Fifth Avenue under that load (a 36-storey tower of
2002 with 9864 members took 105 s in a quieter run); until its design is done a tower stays massing.

A live building has the front of its time, and its massing the same front drawn flat on its walls: the same wall, bays,
storeys and windows (docs/kit.md, "City buildings"), so little changes when one takes the other's place.

Not yet: the structure is the archetype's, a rectangular grid fitted to the footprint's main axis, so a building with
setbacks or an odd footprint still changes shape when it goes live, and its parapet (0.9-1.3 m) comes up over the
massing's flat roof. Designs are made on demand, and a big tower's takes
minutes; storing them with the map (which needs a way to save archetype models) would make towers ready at once.
Jolt builds each ground tile's mesh solid on the game thread (3-18 ms a tile); building it on a worker would take the
last hitch out of going live. `car spawn` puts a car's wheels at world height 0, which on a city map can be under the
street (West 40th Street is at -0.66 m, so the test's car drops 0.7 m onto it).

## Licence

The maps are derived from OpenStreetMap, so each `maps/*.dcmap` is a Derivative Database under the Open Database
License 1.0, offered under that licence; the NYC Open Data and USGS parts carry no restrictions. Each map's header
holds its credits, which the game shows, and its sources. See `THIRD_PARTY_NOTICES.md`.
