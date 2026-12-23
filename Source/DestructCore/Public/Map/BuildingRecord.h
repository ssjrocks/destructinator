// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// A building as a map file records it (docs/maps.md, "Building record"): its real footprint, height, age and use
// from open data, and nothing about its structure. The archetype designer takes one of these and designs the
// structure (DESIGN.md section 3.3) in the record's frame; the map loader fills them from a .dcmap file.
// Values are what the sources say: 0 or empty means no source had it. Nothing here is derived from the other
// fields (the designer fills gaps itself).
#pragma once

#include "DcEigen.h"

#include <cstdint>
#include <string>
#include <vector>

namespace dc::map {

enum class OsmType : uint8_t { None = 0, Way = 1, Relation = 2 };

// Where height came from.
enum class HeightSource : uint8_t {
    None = 0,           // unknown (height 0)
    NycFootprints = 1,  // NYC Open Data building footprints' roof height (measured from aerial survey)
    OsmHeight = 2,      // OpenStreetMap height tag
};

struct BuildingRecord {
    uint32_t id = 0;  // index in its map file
    // Map-local metres, x east, y north, origin at the map's origin. Rings are not closed (the first point isn't
    // repeated). The outer ring is counter-clockwise seen from above, holes (courtyards) clockwise.
    std::vector<Eigen::Vector2d> outer;
    std::vector<std::vector<Eigen::Vector2d>> holes;
    // Per edge of the outer ring (edge i runs from outer[i] to outer[(i + 1) % n]): 1 where another building's
    // footprint stands against it (a party wall in a row of attached buildings), else 0.
    std::vector<uint8_t> partyWall;
    double groundZ = 0;  // m above NAVD88: the lowest terrain under the footprint (USGS 3DEP)
    double height = 0;   // m, roof above groundZ; 0 unknown
    HeightSource heightSource = HeightSource::None;
    int floors = 0;     // storeys above ground (MapPLUTO NumFloors, else OSM building:levels); 0 unknown
    int yearBuilt = 0;  // NYC footprints' construction year, else MapPLUTO YearBuilt; 0 unknown
    std::string bldgClass;    // MapPLUTO BldgClass, e.g. "O4" (office tower), "C7" (walk-up with stores)
    std::string osmBuilding;  // OSM building=*, e.g. "office", "apartments", "yes"
    // Source ids.
    OsmType osmType = OsmType::None;
    uint64_t osmId = 0;
    uint32_t bin = 0;  // NYC Building Identification Number, 0 if none
    uint64_t bbl = 0;  // NYC borough-block-lot, 0 if none
};

}  // namespace dc::map
