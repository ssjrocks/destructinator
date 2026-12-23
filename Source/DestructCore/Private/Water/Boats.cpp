// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Water/Boats.h"

#include <algorithm>
#include <cmath>

namespace dc::water {

std::vector<Compartment> divide(const TriMesh& hull, const std::vector<double>& bulkheads,
                                const std::vector<std::string>& names, const std::vector<double>& permeability) {
    std::vector<Compartment> out;
    const Eigen::AlignedBox3d bb = hull.bounds();
    const Vec3 pad(1, 1, 1);
    std::vector<double> x{bb.min().x() - 1};
    x.insert(x.end(), bulkheads.begin(), bulkheads.end());
    x.push_back(bb.max().x() + 1);
    for (std::size_t i = 0; i + 1 < x.size(); ++i) {
        Compartment c;
        c.name = i < names.size() ? names[i] : "compartment " + std::to_string(i);
        c.permeability = i < permeability.size() ? permeability[i] : 0.95;
        c.mesh = clipBox(hull, Eigen::AlignedBox3d(Vec3(x[i], bb.min().y() - 1, bb.min().z() - 1),
                                                   Vec3(x[i + 1], bb.max().y() + 1, bb.max().z() + 1)));
        out.push_back(std::move(c));
    }
    return out;
}

HullForm workboatForm() {
    const double L = 24, B = 6.4, D = 3.0, bilge = 0.8;
    HullForm f;
    for (int i = 0; i <= 24; ++i) f.x.push_back(-12.0 + i);
    f.z = {0, 0.15, 0.4, 0.8, 1.3, 1.9, 2.5, D};
    for (double x : f.x) {
        const double xi = x / L;
        std::vector<double> row;
        for (double z : f.z) {
            // Midship section: a flat bottom turning up into the side through a round bilge.
            const double s = z < bilge ? B / 2 - bilge + std::sqrt(bilge * bilge - (bilge - z) * (bilge - z)) : B / 2;
            double k = 1;
            if (xi > 0.1) k = 1 - std::pow((xi - 0.1) / 0.4, 1.6 + 1.2 * z / D);  // the bow: finer low down
            if (xi < -0.3) k = 1 - 0.6 * (1 - z / D) * std::pow((-0.3 - xi) / 0.2, 2);  // the run up to a transom
            row.push_back(std::max(0.0, s * k));
        }
        f.y.push_back(row);
    }
    return f;
}

VesselSpec workboat() {
    VesselSpec s;
    s.name = "workboat";
    s.hull = workboatForm().mesh();
    const double D = 3.0, B = 6.4;
    // Loaded: about 1.2 m draught forward and 1.45 m aft, GM about 0.8 m; it meets the general criteria of the IMO
    // 2008 Intact Stability Code (checked in WaterTests). Engine and deckhouse aft; KG about 0.73 D.
    s.mass = 170e3;
    s.cog = Vec3(-1.3, 0, 2.2);
    s.gyration = Vec3(0.38 * B, 0.25 * 24, 0.26 * 24);  // roll 0.38 B, pitch and yaw about L / 4
    const std::vector<double> bulkheads{-9, -3, 4, 9};
    s.compartments = divide(s.hull, bulkheads, {"aft peak", "engine room", "hold", "store", "fore peak"},
                            {0.95, 0.85, 0.95, 0.95, 0.95});
    // The bulkheads: closed, each giving way over a quarter of its area under 6 m of head (about twice what it is
    // built for, the head to the deck; an estimate).
    for (std::size_t i = 0; i < bulkheads.size(); ++i) {
        Opening o;
        o.name = "bulkhead " + std::to_string(i + 1);
        o.a = int(i);
        o.b = int(i) + 1;
        o.at = Vec3(bulkheads[i], 0, D * 0.5);
        o.height = 0.9 * D;
        o.open = false;
        o.failHead = 6.0;
        o.failArea = 0.25 * B * D;
        s.openings.push_back(o);
    }
    Opening door;  // the engine room's door in the deckhouse, 0.7 x 1.4 m, its sill 0.3 m over the deck, left open
    door.name = "engine room door";
    door.a = 1;
    door.at = Vec3(-6, -1.6, D + 1.0);
    door.area = 0.7 * 1.4;
    door.height = 1.4;
    s.openings.push_back(door);
    Opening hatch;  // the hold's hatch, 2.5 x 2 m on a 0.4 m coaming, its cover on
    hatch.name = "hold hatch";
    hatch.a = 2;
    hatch.at = Vec3(0.5, 0, D + 0.4);
    hatch.open = false;
    hatch.failHead = 3.0;
    hatch.failArea = 5.0;
    s.openings.push_back(hatch);
    // The deckhouse over the engine room, the wheelhouse on it and the hold's hatch coaming, as the game draws them
    // (DestructBoat.cpp): their top corners touch the bed and walls when it lies on its side or upside down.
    for (double y : {-1.6, 1.6})
        for (double x : {-9.0, -3.2}) s.contactPoints.emplace_back(x, y, D + 2.3);
    for (double y : {-1.7, 1.7})
        for (double x : {-7.8, -4.0}) s.contactPoints.emplace_back(x, y, D + 4.2);
    for (double y : {-1.05, 1.05})
        for (double x : {-0.8, 1.8}) s.contactPoints.emplace_back(x, y, D + 0.7);
    return s;
}

}  // namespace dc::water
