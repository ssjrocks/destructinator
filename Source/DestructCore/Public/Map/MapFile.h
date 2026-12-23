// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Reads a map file (.dcmap, docs/maps.md): a real place built from open data by tools/map/build_map.py. Local
// metres, x east, y north, z up (heights above NAVD88); polygons have their outer ring counter-clockwise and their
// holes clockwise, not closed.
#pragma once

#include "Core/Api.h"
#include "Map/BuildingRecord.h"

#include <cstdint>
#include <string>
#include <vector>

namespace dc::map {

enum AreaKind : uint8_t { Roadbed = 1, Sidewalk, Kerb, Plaza, Grass, Water, RailBed, Parking };
enum PropKind : uint8_t { Tree = 1, Lamp, Hydrant, Bench, Signal, ParkedCar, Bin, Bollard, Sign };
// Line kinds: OSM highway classes 1-14 (1 motorway ... 8 service, 9 footway, 10 pedestrian, 11 cycleway, 12 steps,
// 13 path, 14 living street), rail 20, subway 21, light rail 22, the city's kerb lines 40.
enum LineFlag : uint8_t { OneWay = 1, Bridge = 2, Tunnel = 4, Crossing = 8 };
constexpr uint8_t kLineKerb = 40;
inline bool isVehicleRoad(uint8_t kind) { return (kind >= 1 && kind <= 8) || kind == 14; }

struct Terrain {
    uint32_t nx = 0, ny = 0;
    double x0 = 0, y0 = 0, spacing = 1, zBase = 0;  // sample (0, 0) is the south-west corner
    std::vector<int16_t> heightCm;                  // above zBase, rows south to north
    // Bilinear between samples, clamped to the grid (m above NAVD88).
    DC_API double height(double x, double y) const;
};

struct Polygon {
    std::vector<Eigen::Vector2d> outer;
    std::vector<std::vector<Eigen::Vector2d>> holes;
};

// A piece of a building with its own height (OSM building:part): a tower's setbacks.
struct BuildingPart {
    uint32_t building = 0;              // index into MapFile::buildings
    double minHeight = 0, height = 0;   // m above the building's groundZ
    Polygon shape;
};

struct Area {
    uint8_t kind = 0, flags = 0;
    Polygon shape;
};

struct Line {
    uint8_t kind = 0, lanes = 0, flags = 0;
    double width = 0;  // m, 0 unknown
    std::string name;
    std::vector<Eigen::Vector2d> points;
};

struct Prop {
    uint8_t kind = 0;
    double x = 0, y = 0, z = 0;  // z: m above NAVD88, where it stands
    double yaw = 0;              // rad from +x toward +y
    double size = 0;             // m: a tree's or lamp's height, a car's length
    uint64_t osmId = 0;
};

struct MapFile {
    int version = 0;
    std::string header;  // the JSON header (name, area, credits, origin, spawn...)
    Terrain terrain;
    std::vector<BuildingRecord> buildings;
    std::vector<BuildingPart> parts;
    std::vector<Area> areas;
    std::vector<Line> lines;
    std::vector<Prop> props;
};

// Reads a .dcmap. With headerOnly only version and header are filled (for listing maps). On failure returns false
// with the reason in *error.
DC_API bool readMapFile(const std::string& path, MapFile& out, std::string* error = nullptr, bool headerOnly = false);

}  // namespace dc::map
