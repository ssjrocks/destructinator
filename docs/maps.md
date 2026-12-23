# Maps from real places: format and registry

**Status: draft, 2026-12-23.** This is the format the map builder (`tools/map/`) will write and the game will load.
Nothing is built yet. The fields below are settled enough for the archetype designer and the map picker to code
against. New fields go at the end of a record, with a new format version.

## Files and registry

Each map is one file, `maps/<id>.dcmap`, under the project folder. The packaged game stages `maps/` as plain files,
so the game reads them the same way in both builds. The map picker lists `maps/*.dcmap` and reads only each file's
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
| `origin` | `{lat, lon}`: the local frame's origin |
| `built` | ISO date the builder ran |
| `counts` | `{buildings, props, roads, ...}` |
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
