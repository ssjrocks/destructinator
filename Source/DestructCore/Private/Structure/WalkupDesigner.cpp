// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Structure/WalkupDesigner.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <map>

namespace dc::structure {

namespace {

constexpr double kInch = 0.0254, kFoot = 0.3048, kPound = 4.448222;  // m, m, N

// 1901 code section 31: thickness of a dwelling-house wall `height` tall (curb to top of wall) in the storey
// whose floor is `base` above the curb. Over 50 ft, 16 in in the storey next above the foundation; over 60 ft,
// 16 in up to 25 ft; over 75 ft, 20 in to 40 ft and 16 in to 75 ft; 12 in above. (The code goes on for taller
// walls; walk-ups don't need it.)
double codeThickness(double height, double base) {
    const double h = height / kFoot, b = base / kFoot;
    double inches = 12;
    if (h > 75) inches = b < 40 ? 20 : b < 75 ? 16 : 12;
    else if (h > 60) inches = b < 25 ? 16 : 12;
    else if (h > 50) inches = b < 1 ? 16 : 12;
    return inches * kInch;
}

// 1901 code section 59: safe uniformly distributed load of a wood beam, lb: its area in square inches times its
// depth in inches over its span in feet, times 140 for yellow pine.
double safeLoad(double bIn, double dIn, double spanFt) { return 140.0 * bIn * dIn * dIn / spanFt; }

struct Joist {
    double b = 0, d = 0;  // inches
    double safe = 0, load = 0;  // lb
};

// The lightest joist (then the deepest) whose safe load covers the floor load on its share, its own weight
// included. Tenement joists were 3 or 4 in wide (3 x 10 to 3 x 14 typical), and no deeper than five times their
// width: deeper and thinner, they roll over between the rows of bridging.
Joist sizeJoist(double pressure, double pitch, double span, const Material& timber) {
    Joist best;
    double bestArea = 1e9;
    const double spanFt = span / kFoot;
    for (const double b : {3.0, 4.0})
        for (const double d : {6.0, 7.0, 8.0, 9.0, 10.0, 11.0, 12.0, 14.0, 16.0}) {
            if (d > 5 * b) continue;
            const double own = timber.density * 9.81 * b * d * kInch * kInch;  // N/m
            const double load = (pressure * pitch + own) * span / kPound;
            const double safe = safeLoad(b, d, spanFt);
            if (safe < load) continue;
            const double area = b * d;
            if (area < bestArea - 1e-9 || (area < bestArea + 1e-9 && d > best.d)) {
                bestArea = area;
                best = {b, d, safe, load};
            }
        }
    if (best.d == 0) best = {4.0, 16.0, safeLoad(4, 16, spanFt), 0};  // nothing passes: the largest
    return best;
}

}  // namespace

std::uint32_t Walkup::wall(int w, int k, int storey) const {
    const int K = std::max(piers, strips);
    if (w < 0 || w > 3 || k < 0 || k >= wallCount(w) || storey < 0 || storey >= spec.floors) return kNone;
    return walls[static_cast<std::size_t>((storey * 4 + w) * K + k)];
}

Walkup designWalkup(const WalkupSpec& specIn) {
    Walkup out;
    WalkupSpec spec = specIn;
    spec.floors = std::max(1, spec.floors);
    spec.windows = std::max(0, spec.windows);
    out.spec = spec;
    Model& m = out.model;
    const int F = spec.floors;
    const double W = spec.width, D = spec.depth;

    std::vector<double> z(static_cast<std::size_t>(F) + 1, 0.0);
    for (int l = 1; l <= F; ++l) z[l] = spec.groundStorey + (l - 1) * spec.storeyHeight;
    const double height = z[F] + spec.parapet;
    out.thickness.resize(static_cast<std::size_t>(F));
    for (int s = 0; s < F; ++s) out.thickness[s] = codeThickness(height, z[s]);

    const Material brick = makeMasonry(spec.fm), timber = makeTimber();
    const auto mb = m.addMaterial(brick), mt = m.addMaterial(timber);
    const double rho = brick.density;

    // Party-wall strips (and the joist groups on them) along the depth; piers across the front and rear.
    const int n = std::max(2, static_cast<int>(std::lround(D / spec.stripLength)));
    const double s = D / n;
    out.strips = n;
    const int nw = spec.windows;
    out.piers = nw + 1;
    const double tTop = out.thickness[F - 1];
    const double pier = (W + tTop - nw * spec.windowWidth) / (nw + 1);
    std::vector<double> px(static_cast<std::size_t>(nw) + 1), sy(static_cast<std::size_t>(n));
    for (int i = 0; i <= nw; ++i) px[i] = -0.5 * tTop + 0.5 * pier + i * (pier + spec.windowWidth);
    for (int k = 0; k < n; ++k) sy[k] = (k + 0.5) * s;

    // The band of wall round each floor: from the window heads below to the sills above (centred on the floor
    // line), and at the roof up to the top of the parapet.
    const double half = std::max(0.2, 0.5 * (spec.storeyHeight - spec.windowHeight));
    auto below = [&](int l) { return l == 0 ? 0.0 : half; };
    auto above = [&](int l) { return l == 0 ? 0.0 : l == F ? spec.parapet : half; };

    std::map<std::array<long long, 3>, std::uint32_t> ids;
    auto node = [&](double x, double y, int l) {
        const std::array<long long, 3> key{std::llround(x * 1000), std::llround(y * 1000), l};
        if (auto it = ids.find(key); it != ids.end()) return it->second;
        const std::uint32_t id = m.addNode({x, y, z[l]}, l == 0 ? kFixAll : 0);
        ids.emplace(key, id);
        return id;
    };
    auto member = [&](std::uint32_t a, std::uint32_t b, const Section& sec, std::uint32_t mat, MemberRole role,
                      const Eigen::Vector3d& up) { return m.addMember(a, b, m.addSection(sec), mat, role, up); };

    // Walls: piers and strips storey by storey. Each stands for its length of wall between the bands.
    const int K = std::max(out.piers, n);
    out.walls.assign(static_cast<std::size_t>(F) * 4 * K, Walkup::kNone);
    for (int st = 0; st < F; ++st) {
        const double t = out.thickness[st], h = z[st + 1] - z[st];
        const double clear = std::max(0.0, h - above(st) - below(st + 1)) / h;
        auto slot = [&](int w, int k) -> std::uint32_t& {
            return out.walls[static_cast<std::size_t>((st * 4 + w) * K + k)];
        };
        for (int i = 0; i <= nw; ++i)
            for (const int w : {0, 2}) {
                const double y = w == 0 ? 0.0 : D;
                const Section sec = makeMasonryRect(brick, pier, t, false, rho * t * pier * clear);
                slot(w, i) = member(node(px[i], y, st), node(px[i], y, st + 1), sec, mb, MemberRole::Wall,
                                    Eigen::Vector3d::UnitX());
            }
        for (int k = 0; k < n; ++k)
            for (const int w : {1, 3}) {
                const double x = w == 1 ? W : 0.0;
                // The end strips share their last half-thickness with the front or rear wall.
                const double own = (k == 0 || k == n - 1) ? s - 0.5 * t : s;
                const Section sec = makeMasonryRect(brick, s, t, false, rho * t * own * clear);
                slot(w, k) = member(node(x, sy[k], st), node(x, sy[k], st + 1), sec, mb, MemberRole::Wall,
                                    Eigen::Vector3d::UnitY());
            }
    }

    // Bands, the joist floors and the roof, level by level.
    const double span = W - out.thickness[std::min(1, F - 1)];
    const int pieces = std::max(1, static_cast<int>(std::lround(s / spec.joistSpacing)));
    const double pitch = s / pieces;
    const Joist floorJoist = sizeJoist(spec.floorDead + spec.partitions + spec.liveLoad, pitch, span, timber);
    const Joist roofJoist = sizeJoist(spec.roofDead + spec.roofLive, pitch, span, timber);
    out.joistWidth = floorJoist.b * kInch;
    out.joistDepth = floorJoist.d * kInch;
    out.joistsPerStrip = pieces;
    out.joistSafeLoad = floorJoist.safe;
    out.joistLoad = floorJoist.load;

    for (int l = 1; l <= F; ++l) {
        const double tb = out.thickness[l - 1], tu = l < F ? out.thickness[l] : tb;
        const double depth = below(l) + above(l), bandMass = rho * (tb * below(l) + tu * above(l));
        // In the front and rear walls the band is the spandrel between the windows. The party walls have no
        // windows: across a lost strip the whole wall spans, from half-way up the storey below to half-way up
        // the storey above (or the parapet's top), as in a grillage model of a plate. Its strength and stiffness
        // are that whole depth's; it is drawn, and weighs, as the band, the strips holding the rest.
        const Section band = makeMasonryRect(brick, depth, tb, true, bandMass);
        const double full = 0.5 * (z[l] - z[l - 1]) + (l < F ? 0.5 * (z[l + 1] - z[l]) : spec.parapet);
        Section solid = makeMasonryRect(brick, full, tb, true, bandMass);
        solid.depth = depth;
        auto chain = [&](std::vector<double> at, bool alongX, double fixed, const Section& band) {
            std::sort(at.begin(), at.end());
            for (std::size_t a = 0; a + 1 < at.size(); ++a) {
                const std::uint32_t na = alongX ? node(at[a], fixed, l) : node(fixed, at[a], l);
                const std::uint32_t nb = alongX ? node(at[a + 1], fixed, l) : node(fixed, at[a + 1], l);
                member(na, nb, band, mb, MemberRole::Wall, Eigen::Vector3d::UnitZ());
            }
        };
        // Front and rear: corner, piers, corner; with a node at midspan for the floor's anchor.
        std::vector<double> xs{0.0, W};
        xs.insert(xs.end(), px.begin(), px.end());
        double mid = 0.5 * W;
        for (const double x : px)
            if (std::abs(x - mid) < 0.05) mid = x;
        if (std::find(xs.begin(), xs.end(), mid) == xs.end()) xs.push_back(mid);
        chain(xs, true, 0.0, band);
        chain(xs, true, D, band);
        std::vector<double> ys{0.0, D};
        ys.insert(ys.end(), sy.begin(), sy.end());
        chain(ys, false, 0.0, solid);
        chain(ys, false, W, solid);

        // Joist groups from party wall to party wall, resting in pockets (pinned), each in two members so its
        // midspan, where a simply supported joist breaks, has a node.
        const Joist& j = l == F ? roofJoist : floorJoist;
        const Section joists = makeTimberRect(timber, j.b * kInch, j.d * kInch, pieces, pitch);
        const double pressure = l == F ? spec.roofDead + spec.liveFraction * spec.roofLive
                                       : spec.floorDead + spec.partitions + spec.liveFraction * spec.liveLoad;
        const Eigen::Vector3d w(0, 0, -pressure * s);
        for (int k = 0; k < n; ++k) {
            const std::uint32_t a = node(0, sy[k], l), c = node(0.5 * W, sy[k], l), b = node(W, sy[k], l);
            const std::uint32_t m0 = member(a, c, joists, mt, MemberRole::Beam, Eigen::Vector3d::UnitZ());
            const std::uint32_t m1 = member(c, b, joists, mt, MemberRole::Beam, Eigen::Vector3d::UnitZ());
            m.members[m0].pinned = 1;
            m.members[m1].pinned = 2;
            m.members[m0].lineLoad = m.members[m1].lineLoad = w;
            out.joists.push_back(m0);
            out.joists.push_back(m1);
        }
        // Wrought-iron anchors tie the front and rear walls to the floor (section 60), through the end joists
        // and the boards: a joist-sized tie at midspan, nailed to the joists and pinned at the wall (an iron
        // strap built into the brickwork holds no moment).
        const Section tie = makeTimberRect(timber, j.b * kInch, j.d * kInch);
        for (const auto& [y, yj] : {std::pair{0.0, sy.front()}, std::pair{D, sy.back()}}) {
            const std::uint32_t id = member(node(mid, y, l), node(0.5 * W, yj, l), tie, mt, MemberRole::Brace,
                                            Eigen::Vector3d::UnitZ());
            m.members[id].pinned = 1;
        }

        // Floor boards span from joist to joist: half-bays either side of midspan, so their supporting edges
        // are the joist members themselves. The bays at the front and rear run from the wall to the first joist.
        std::vector<double> rows{0.0};
        rows.insert(rows.end(), sy.begin(), sy.end());
        rows.push_back(D);
        for (std::size_t r = 0; r + 1 < rows.size(); ++r) {
            const double y0 = rows[r], y1 = rows[r + 1];
            const double xm0 = r == 0 ? mid : 0.5 * W, xm1 = r + 2 == rows.size() ? mid : 0.5 * W;
            m.panels.push_back({node(0, y0, l), node(xm0, y0, l), node(xm1, y1, l), node(0, y1, l)});
            m.panels.push_back({node(xm0, y0, l), node(W, y0, l), node(W, y1, l), node(xm1, y1, l)});
        }
    }

    // Two layers of 7/8 in boards. They break through under about 2 MPa of shear on the punching perimeter
    // (pine's shear strength across the boards, less for the joints between them: an estimate).
    m.panelThickness = 2 * 0.875 * kInch;
    m.panelLift = 0.5 * out.joistDepth + 0.5 * m.panelThickness;
    m.panelMaterial = MaterialKind::Timber;
    m.panelDensity = 500.0;
    m.panelPunch = 2e6;
    return out;
}

}  // namespace dc::structure
