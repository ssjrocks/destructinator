// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// A building as a map file records it (docs/maps.md, "Building record"): real footprint, height, age and use
// from open data, nothing about its structure. The archetype designers take one of these and design the
// structure (DESIGN.md section 3.3); the map loader fills them from a .dcmap file.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace dc::map {

// Local metres in the map's own frame: x east, y north (z up), origin at the map's origin.
struct Point2 {
    double x = 0, y = 0;
};
using Ring = std::vector<Point2>;  // not closed: the last point isn't repeated

enum class OsmType : uint8_t { None = 0, Way = 1, Relation = 2 };

// Where roofHeight came from, best first.
enum class HeightSource : uint8_t {
    NycFootprints = 0,  // NYC Open Data building footprints' roof height (measured)
    OsmHeight = 1,      // OpenStreetMap height tag
    FromFloors = 2,     // floors x 3.5 m
    Default = 3,        // nothing known
};

struct BuildingRecord {
    uint32_t id = 0;  // index in its map file
    OsmType osmType = OsmType::None;
    uint64_t osmId = 0;
    uint32_t bin = 0;  // NYC Building Identification Number, 0 if none
    uint64_t bbl = 0;  // NYC borough-block-lot, 0 if none
    double groundZ = 0;     // m above NAVD88: the lowest terrain under the footprint
    double roofHeight = 0;  // m above groundZ
    HeightSource heightSource = HeightSource::Default;
    int floors = 0;     // storeys above ground (MapPLUTO NumFloors, else OSM building:levels); 0 unknown
    int yearBuilt = 0;  // 0 unknown
    std::string buildingClass;  // MapPLUTO BldgClass, e.g. "O4" (office tower), "C7" (walk-up with stores)
    std::string use;            // OSM building tag, e.g. "commercial", "apartments"
    // footprint[0] is the outer ring, counter-clockwise seen from above; any further rings are holes, clockwise.
    std::vector<Ring> footprint;
};

}  // namespace dc::map
