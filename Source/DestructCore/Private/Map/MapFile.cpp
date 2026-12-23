// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Map/MapFile.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>

#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "map files are little-endian; this reader copies them straight into memory"
#endif

namespace dc::map {

double Terrain::height(double x, double y) const {
    if (nx < 2 || ny < 2) return zBase;
    const double fx = std::clamp((x - x0) / spacing, 0.0, nx - 1.000001);
    const double fy = std::clamp((y - y0) / spacing, 0.0, ny - 1.000001);
    const uint32_t i = static_cast<uint32_t>(fx), j = static_cast<uint32_t>(fy);
    const double u = fx - i, v = fy - j;
    auto h = [&](uint32_t a, uint32_t b) { return heightCm[static_cast<size_t>(b) * nx + a] * 0.01; };
    return zBase + h(i, j) * (1 - u) * (1 - v) + h(i + 1, j) * u * (1 - v) + h(i, j + 1) * (1 - u) * v +
           h(i + 1, j + 1) * u * v;
}

namespace {

struct Reader {
    const uint8_t* p;
    const uint8_t* end;
    bool ok = true;

    template <class T>
    T get() {
        T v{};
        if (static_cast<size_t>(end - p) < sizeof(T)) {
            ok = false;
            p = end;
            return v;
        }
        std::memcpy(&v, p, sizeof(T));
        p += sizeof(T);
        return v;
    }
    void ring(std::vector<Eigen::Vector2d>& out) {
        const uint32_t n = get<uint32_t>();
        if (!ok || static_cast<size_t>(end - p) / 8 < n) {
            ok = false;
            return;
        }
        out.resize(n);
        for (uint32_t i = 0; i < n; ++i) {
            float xy[2];
            std::memcpy(xy, p + 8 * static_cast<size_t>(i), 8);
            out[i] = Eigen::Vector2d(xy[0], xy[1]);
        }
        p += 8 * static_cast<size_t>(n);
    }
    void polygon(std::vector<Eigen::Vector2d>& outer, std::vector<std::vector<Eigen::Vector2d>>& holes) {
        const uint16_t rings = get<uint16_t>();
        if (!ok || rings == 0) {
            ok = false;
            return;
        }
        ring(outer);
        holes.resize(rings - 1u);
        for (auto& h : holes) ring(h);
    }
};

bool fail(std::string* error, const std::string& why) {
    if (error) *error = why;
    return false;
}

}  // namespace

bool readMapFile(const std::string& path, MapFile& out, std::string* error, bool headerOnly) {
    out = MapFile{};
    std::ifstream f(path, std::ios::binary);
    if (!f) return fail(error, "can't open " + path);
    char magic[6];
    uint32_t headerLen = 0;
    if (!f.read(magic, 6) || std::memcmp(magic, "DCMAP", 5) != 0) return fail(error, path + " isn't a map file");
    out.version = static_cast<uint8_t>(magic[5]);
    if (out.version != 1) return fail(error, path + ": format version " + std::to_string(out.version) + " isn't known");
    if (!f.read(reinterpret_cast<char*>(&headerLen), 4) || headerLen > (64u << 20)) return fail(error, path + ": bad header");
    out.header.resize(headerLen);
    if (!f.read(out.header.data(), headerLen)) return fail(error, path + ": header cut short");
    if (headerOnly) return true;
    std::vector<uint8_t> rest((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());

    std::vector<std::string> strings{""};
    auto str = [&](uint32_t i) { return i < strings.size() ? strings[i] : std::string(); };
    size_t at = 0;
    while (at + 8 <= rest.size()) {
        char tag[5] = {};
        uint32_t len = 0;
        std::memcpy(tag, rest.data() + at, 4);
        std::memcpy(&len, rest.data() + at + 4, 4);
        at += 8;
        if (len > rest.size() - at) return fail(error, path + ": chunk " + tag + " cut short");
        Reader r{rest.data() + at, rest.data() + at + len};
        const std::string t(tag);
        if (t == "STRS") {
            const uint32_t n = r.get<uint32_t>();
            strings.clear();
            for (uint32_t i = 0; i < n && r.ok; ++i) {
                const uint8_t* z = static_cast<const uint8_t*>(std::memchr(r.p, 0, r.end - r.p));
                if (!z) {
                    r.ok = false;
                    break;
                }
                strings.emplace_back(reinterpret_cast<const char*>(r.p), z - r.p);
                r.p = z + 1;
            }
        } else if (t == "TERR") {
            Terrain& T = out.terrain;
            T.nx = r.get<uint32_t>();
            T.ny = r.get<uint32_t>();
            T.x0 = r.get<float>();
            T.y0 = r.get<float>();
            T.spacing = r.get<float>();
            T.zBase = r.get<float>();
            const size_t n = static_cast<size_t>(T.nx) * T.ny;
            if (!r.ok || static_cast<size_t>(r.end - r.p) < 2 * n || T.spacing <= 0) {
                r.ok = false;
            } else {
                T.heightCm.resize(n);
                std::memcpy(T.heightCm.data(), r.p, 2 * n);
            }
        } else if (t == "BLDG") {
            const uint32_t n = r.get<uint32_t>();
            out.buildings.reserve(std::min<uint32_t>(n, 1u << 20));
            for (uint32_t i = 0; i < n && r.ok; ++i) {
                BuildingRecord b;
                b.id = r.get<uint32_t>();
                b.osmType = static_cast<OsmType>(r.get<uint8_t>());
                b.osmId = r.get<uint64_t>();
                b.bin = r.get<uint32_t>();
                b.bbl = r.get<uint64_t>();
                b.groundZ = r.get<float>();
                b.height = r.get<float>();
                b.heightSource = static_cast<HeightSource>(r.get<uint8_t>());
                b.floors = r.get<uint16_t>();
                b.yearBuilt = r.get<uint16_t>();
                const uint32_t cls = r.get<uint32_t>(), osm = r.get<uint32_t>();
                b.bldgClass = str(cls);
                b.osmBuilding = str(osm);
                r.polygon(b.outer, b.holes);
                const size_t edges = b.outer.size();
                if (!r.ok || static_cast<size_t>(r.end - r.p) < edges) {
                    r.ok = false;
                    break;
                }
                b.partyWall.assign(r.p, r.p + edges);
                r.p += edges;
                out.buildings.push_back(std::move(b));
            }
        } else if (t == "PART") {
            const uint32_t n = r.get<uint32_t>();
            for (uint32_t i = 0; i < n && r.ok; ++i) {
                BuildingPart part;
                part.building = r.get<uint32_t>();
                part.minHeight = r.get<float>();
                part.height = r.get<float>();
                r.polygon(part.shape.outer, part.shape.holes);
                out.parts.push_back(std::move(part));
            }
        } else if (t == "AREA") {
            const uint32_t n = r.get<uint32_t>();
            for (uint32_t i = 0; i < n && r.ok; ++i) {
                Area a;
                a.kind = r.get<uint8_t>();
                a.flags = r.get<uint8_t>();
                r.polygon(a.shape.outer, a.shape.holes);
                out.areas.push_back(std::move(a));
            }
        } else if (t == "LINE") {
            const uint32_t n = r.get<uint32_t>();
            for (uint32_t i = 0; i < n && r.ok; ++i) {
                Line l;
                l.kind = r.get<uint8_t>();
                l.lanes = r.get<uint8_t>();
                l.flags = r.get<uint8_t>();
                l.width = r.get<float>();
                l.name = str(r.get<uint32_t>());
                r.ring(l.points);
                out.lines.push_back(std::move(l));
            }
        } else if (t == "PROP") {
            const uint32_t n = r.get<uint32_t>();
            for (uint32_t i = 0; i < n && r.ok; ++i) {
                Prop q;
                q.kind = r.get<uint8_t>();
                q.x = r.get<float>();
                q.y = r.get<float>();
                q.z = r.get<float>();
                q.yaw = r.get<float>();
                q.size = r.get<float>();
                q.osmId = r.get<uint64_t>();
                out.props.push_back(q);
            }
        }  // other chunks are skipped
        if (!r.ok) return fail(error, path + ": chunk " + t + " is malformed");
        at += len;
    }
    for (const BuildingPart& part : out.parts)
        if (part.building >= out.buildings.size()) return fail(error, path + ": a part's building is missing");
    return true;
}

}  // namespace dc::map
