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

## Licence

The maps are derived from OpenStreetMap, so each `maps/*.dcmap` is a Derivative Database under the Open Database
License 1.0, offered under that licence; the NYC Open Data and USGS parts carry no restrictions. Each map's header
holds its credits, which the game shows, and its sources. See `THIRD_PARTY_NOTICES.md`.
