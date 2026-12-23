// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "SoftBody/VehicleDesigns.h"

#include <algorithm>
#include <cmath>

namespace dc::softbody {

namespace {

constexpr int idOf(int st, int c, int r) { return (st * 3 + c) * 3 + r; }

}  // namespace

VehicleSpec buildLattice(const LatticePlan& p) {
    VehicleSpec s;
    s.name = p.name;
    const int S = int(p.stations.size());
    const double d0 = p.stations.front().d, L = p.stations.back().d - d0;
    s.nodes.resize(std::size_t(S) * 9);
    s.nodeMass.assign(std::size_t(S) * 9, 0.0);
    s.nodeRadius.assign(std::size_t(S) * 9, p.nodeRadius);
    std::vector<double> xs(std::size_t(S), 0.0);
    for (int st = 0; st < S; ++st) {
        const LatticeStation& t = p.stations[std::size_t(st)];
        xs[std::size_t(st)] = 0.5 * L - (t.d - d0);
        const double z[3] = {t.zBottom, t.zMid, t.zTop};
        for (int c = 0; c < 3; ++c)
            for (int r = 0; r < 3; ++r) s.nodes[std::size_t(idOf(st, c, r))] = Vec3(xs[std::size_t(st)], (c - 1) * t.halfWidth, z[r]);
    }
    // The lattice's mass by row weight and the length of body each station stands for.
    double wsum = 0;
    for (int st = 0; st < S; ++st) {
        const double span = 0.5 * (p.stations[std::size_t(std::min(st + 1, S - 1))].d - p.stations[std::size_t(std::max(st - 1, 0))].d);
        for (int c = 0; c < 3; ++c)
            for (int r = 0; r < 3; ++r) {
                const double w = p.rowWeight[std::size_t(r)] * span;
                s.nodeMass[std::size_t(idOf(st, c, r))] = w;
                wsum += w;
            }
    }
    for (double& m : s.nodeMass) m *= p.bodyMass / wsum;
    for (const LatticePlan::Mass& m : p.masses) s.nodeMass[std::size_t(idOf(m.station, m.column, m.row))] += m.kg;

    std::vector<int> block(std::size_t(S) * 9, -1);
    for (std::size_t b = 0; b < p.rigid.size(); ++b) {
        const LatticePlan::Block& k = p.rigid[b];
        for (int st = k.s0; st <= k.s1; ++st)
            for (int c = k.c0; c <= k.c1; ++c)
                for (int r = k.r0; r <= k.r1; ++r) block[std::size_t(idOf(st, c, r))] = int(b);
    }
    auto rigidPair = [&](int a, int b) { return block[std::size_t(a)] >= 0 && block[std::size_t(a)] == block[std::size_t(b)]; };
    std::vector<std::uint8_t> glassSide(std::size_t(S), 0), glassTop(std::size_t(S), 0);
    for (const LatticePlan::Glass& g : p.glass)
        for (int c = g.s0; c <= g.s1 && c < S - 1; ++c) {
            if (g.sides) glassSide[std::size_t(c)] = 1;
            if (g.top) glassTop[std::size_t(c)] = 1;
        }

    // Cells: every pair of nodes one station apart and at most one column or one row apart (straight beams and
    // single diagonals in the faces and the middle planes). A beam's share of the cell's stiffness follows the mass
    // of the rows it joins, so each node's beams suit its mass (the step the lattice can take is the same for all).
    const double meanRow = (p.rowWeight[0] + p.rowWeight[1] + p.rowWeight[2]) / 3;
    for (int g = 0; g + 1 < S; ++g) {
        const CellZone& z = p.cells[std::size_t(g)];
        struct Pair {
            int a, b;
            double cosx, f;
            bool lateral;
        };
        std::vector<Pair> pairs;
        double sum = 0;
        for (int c = 0; c < 3; ++c)
            for (int r = 0; r < 3; ++r)
                for (int c2 = std::max(0, c - 1); c2 <= std::min(2, c + 1); ++c2)
                    for (int r2 = std::max(0, r - 1); r2 <= std::min(2, r + 1); ++r2) {
                        if (c2 != c && r2 != r) continue;
                        const int a = idOf(g, c, r), b = idOf(g + 1, c2, r2);
                        if (rigidPair(a, b)) continue;
                        const Vec3 dv = s.nodes[std::size_t(b)] - s.nodes[std::size_t(a)];
                        const double cosx = std::abs(dv.x()) / dv.norm();
                        double f = 0.5 * (p.rowWeight[std::size_t(r)] + p.rowWeight[std::size_t(r2)]) / meanRow;
                        if (r == 0 && r2 == 0 && c == c2) f *= z.rail;
                        if (glassSide[std::size_t(g)] && c == c2 && c != 1 && r != r2 && r >= 1 && r2 >= 1) f *= p.glassShare;
                        if (glassTop[std::size_t(g)] && r == 2 && r2 == 2 && c != c2) f *= p.glassShare;
                        pairs.push_back({a, b, cosx, f, c2 != c});
                        sum += f * cosx * cosx;
                    }
        const double kb = z.stiffness / sum, dy = z.crush / z.stiffness;
        for (const Pair& q : pairs) {
            BeamSpec bs;
            bs.k = kb * q.f;
            bs.yieldCompression = bs.k * dy * q.cosx;
            if (q.lateral) bs.yieldCompression = std::min(bs.yieldCompression, z.lateral);
            bs.yieldTension = bs.yieldCompression * z.tension;
            bs.minLength = z.minLength;
            bs.denseStiffness = z.dense;
            bs.breakStrain = z.breakStrain;
            bs.tag = z.tag;
            s.beams.push_back({q.a, q.b, bs});
        }
    }
    // Each station's own frame.
    for (int st = 0; st < S; ++st)
        for (int c = 0; c < 3; ++c)
            for (int r = 0; r < 3; ++r)
                for (int c2 = std::max(0, c - 1); c2 <= std::min(2, c + 1); ++c2)
                    for (int r2 = std::max(0, r - 1); r2 <= std::min(2, r + 1); ++r2) {
                        if (c2 * 3 + r2 <= c * 3 + r) continue;
                        const int a = idOf(st, c, r), b = idOf(st, c2, r2);
                        if (rigidPair(a, b)) continue;
                        BeamSpec bs;
                        bs.k = p.sideStiffness[std::size_t(st)];
                        bs.yieldCompression = p.sideStrength[std::size_t(st)];
                        bs.yieldTension = 4.0 * bs.yieldCompression;
                        bs.minLength = 0.3;
                        bs.breakStrain = 0.2;
                        bs.tag = 9;
                        s.beams.push_back({a, b, bs});
                    }
    // Rigid blocks: every pair of their nodes.
    for (std::size_t b = 0; b < p.rigid.size(); ++b) {
        std::vector<int> ns;
        for (std::size_t i = 0; i < block.size(); ++i)
            if (block[i] == int(b)) ns.push_back(int(i));
        for (std::size_t i = 0; i < ns.size(); ++i)
            for (std::size_t j = i + 1; j < ns.size(); ++j) {
                BeamSpec bs;
                bs.k = p.rigid[b].k;
                bs.dampingRatio = 0.1;
                bs.tag = 8;
                s.beams.push_back({ns[i], ns[j], bs});
            }
    }

    // Wheels: struts fixed to the sill node at the axle's station, the beltline above it and the sills either side.
    std::vector<std::uint8_t> arch(std::size_t(S), 0);
    double xf = 0, xr = 0;
    int nf = 0, nr = 0;
    for (const LatticeAxle& a : p.axles) {
        for (int c : {0, 2}) {
            WheelSpec w = a.wheel;
            w.mount = {idOf(a.station, c, 0), idOf(a.station, c, 1), idOf(a.station - 1, c, 0), idOf(a.station + 1, c, 0)};
            w.hub = Vec3(xs[std::size_t(a.station)], (c - 1) * a.halfTrack, w.radius);
            s.wheels.push_back(w);
        }
        if (a.wheel.maxSteer > 0)
            xf += xs[std::size_t(a.station)], ++nf;
        else
            xr += xs[std::size_t(a.station)], ++nr;
        arch[std::size_t(a.station - 1)] = arch[std::size_t(a.station)] = 1;
    }
    s.wheelbase = (nf && nr) ? xf / nf - xr / nr : 0.0;

    // Panels, wound so their normal points out.
    auto quad = [&](int a, int b, int c, int d, const Vec3& out, PanelKind k) {
        const Vec3 n = (s.nodes[std::size_t(b)] - s.nodes[std::size_t(a)]).cross(s.nodes[std::size_t(d)] - s.nodes[std::size_t(a)]);
        if (n.dot(out) < 0) std::swap(b, d);
        s.panels.push_back({{a, b, c, d}, k});
    };
    for (int g = 0; g + 1 < S; ++g) {
        for (int j = 0; j < 2; ++j) {
            quad(idOf(g, j, 2), idOf(g + 1, j, 2), idOf(g + 1, j + 1, 2), idOf(g, j + 1, 2), Vec3::UnitZ(),
                 glassTop[std::size_t(g)] ? PanelKind::Glass : PanelKind::Paint);
            quad(idOf(g, j, 0), idOf(g + 1, j, 0), idOf(g + 1, j + 1, 0), idOf(g, j + 1, 0), -Vec3::UnitZ(), PanelKind::Dark);
        }
        for (int c : {0, 2})
            for (int t = 0; t < 2; ++t) {
                if (t == 0 && arch[std::size_t(g)]) continue;  // the wheel arch
                const PanelKind k = t == 1 && glassSide[std::size_t(g)] ? PanelKind::Glass : PanelKind::Paint;
                quad(idOf(g, c, t), idOf(g + 1, c, t), idOf(g + 1, c, t + 1), idOf(g, c, t + 1), Vec3::UnitY() * (c - 1), k);
            }
    }
    for (int end : {0, S - 1})
        for (int j = 0; j < 2; ++j)
            for (int t = 0; t < 2; ++t)
                quad(idOf(end, j, t), idOf(end, j + 1, t), idOf(end, j + 1, t + 1), idOf(end, j, t + 1),
                     end == 0 ? Vec3::UnitX() : Vec3(-Vec3::UnitX()),
                     t == 0 ? PanelKind::Dark : (end == 0 ? PanelKind::Light : PanelKind::Paint));

    const int cs = std::clamp(p.cabinStation, 0, S - 1);
    for (int st = std::max(0, cs - p.cabinSpan); st <= std::min(S - 1, cs + p.cabinSpan); ++st)
        for (int c = 0; c < 3; ++c)
            for (int r = 0; r < 2; ++r) s.cabin.push_back(idOf(st, c, r));
    const int fs = std::max(0, cs - 2), rs = std::min(S - 1, cs + 2);
    s.frameNodes = {idOf(fs, 0, 0), idOf(fs, 2, 0), idOf(rs, 0, 0), idOf(rs, 2, 0)};
    for (int c = 0; c < 3; ++c)
        for (int r = 0; r < 3; ++r) s.front.push_back(idOf(0, c, r));
    for (const auto& range : p.payload) {
        std::vector<int> g;
        for (int st = range[0]; st <= range[1]; ++st)
            for (int c = 0; c < 3; ++c)
                for (int r = 1; r < 3; ++r) g.push_back(idOf(st, c, r));
        s.payloadGroups.push_back(g);
    }
    s.length = L;
    for (const LatticeStation& t : p.stations) s.width = std::max(s.width, 2 * t.halfWidth), s.height = std::max(s.height, t.zTop);
    s.engine = p.engine;
    s.gearbox = p.gearbox;
    s.dragArea = p.dragArea;
    s.seat = p.seat;
    return s;
}

LatticePlan sedanPlan() {
    LatticePlan p;
    p.name = "sedan";
    // Station: back from the front bumper, sill, beltline and roof heights, half width (m). Front axle at 0.95, rear at
    // 3.75 (2.8 m wheelbase); the firewall at 1.2; A-pillar 1.2-1.85, B-pillar 2.45, C-pillar 3.35-4.05.
    p.stations = {{0.00, 0.30, 0.55, 0.75, 0.82}, {0.12, 0.25, 0.60, 0.80, 0.88}, {0.40, 0.20, 0.68, 0.86, 0.92},
                  {0.70, 0.20, 0.74, 0.90, 0.92}, {0.95, 0.20, 0.80, 0.93, 0.92}, {1.20, 0.20, 0.86, 0.98, 0.92},
                  {1.55, 0.20, 0.90, 1.22, 0.92}, {1.85, 0.20, 0.92, 1.42, 0.92}, {2.15, 0.20, 0.93, 1.45, 0.92},
                  {2.45, 0.20, 0.93, 1.45, 0.92}, {2.75, 0.20, 0.93, 1.45, 0.92}, {3.05, 0.20, 0.93, 1.44, 0.92},
                  {3.35, 0.20, 0.94, 1.40, 0.92}, {3.75, 0.20, 0.94, 1.22, 0.92}, {4.05, 0.20, 0.94, 1.05, 0.91},
                  {4.35, 0.22, 0.93, 1.04, 0.90}, {4.60, 0.25, 0.90, 1.02, 0.88}, {4.85, 0.30, 0.70, 0.95, 0.82}};
    // The front: bumper beam and crash boxes, then the rails round the engine, stiffening toward the firewall; the
    // passenger cell far stronger; the boot like the front but weaker.
    auto cell = [](double k, double f, std::uint8_t tag, double rail = 1.0) {
        CellZone z;
        z.stiffness = k;
        z.crush = f;
        z.tag = tag;
        z.rail = rail;
        return z;
    };
    p.cells = {cell(1e7, 150e3, 1),       cell(1.5e7, 250e3, 1),    cell(2e7, 330e3, 1),      cell(2.5e7, 400e3, 1),
               cell(3e7, 450e3, 1),       cell(5e7, 700e3, 2, 1.5), cell(6e7, 1.5e6, 2, 1.5), cell(6e7, 1.5e6, 2, 1.5),
               cell(6e7, 1.5e6, 2, 1.5), cell(6e7, 1.5e6, 2, 1.5), cell(6e7, 1.5e6, 2, 1.5), cell(6e7, 1.5e6, 2, 1.5),
               cell(6e7, 1.5e6, 2, 1.5), cell(4e7, 700e3, 2, 1.5), cell(2e7, 300e3, 3),     cell(1.5e7, 200e3, 3),
               cell(1e7, 100e3, 3)};
    for (std::size_t i = 5; i <= 13; ++i) p.cells[i].lateral = 3e3;  // doors, pillars and sills against a pole
    p.sideStiffness.assign(p.stations.size(), 8e5);
    p.sideStrength.assign(p.stations.size(), 5e3);
    for (std::size_t i : {std::size_t(0), std::size_t(1), p.stations.size() - 2, p.stations.size() - 1}) p.sideStiffness[i] = 3e5;
    for (std::size_t i = 0; i < p.stations.size(); ++i)
        if (i < 5 || i > 13) p.sideStrength[i] = 20e3;
    p.bodyMass = 1170;
    // A transverse engine and gearbox, 220 kg, as a rigid block in the middle of the bay.
    p.rigid.push_back({2, 3, 1, 1, 0, 1, 3e6});
    for (int st = 2; st <= 3; ++st)
        for (int r = 0; r <= 1; ++r) p.masses.push_back({st, 1, r, 55.0});
    p.glass = {{6, 11, true, false}, {5, 6, false, true}, {12, 13, false, true}};
    LatticeAxle front, rear;
    front.station = 4;
    front.wheel.springRate = 30e3;
    front.wheel.damping = 2400;
    front.wheel.unsprungMass = 42;
    front.wheel.maxSteer = 0.6;
    front.wheel.brakeTorque = 2600;
    front.wheel.driveShare = 0.5;
    rear.station = 13;
    rear.wheel.springRate = 24e3;
    rear.wheel.damping = 2000;
    rear.wheel.unsprungMass = 38;
    rear.wheel.brakeTorque = 1400;
    rear.wheel.handBrakeTorque = 1600;
    p.axles = {front, rear};
    p.dragArea = 0.64;  // Cd 0.29, 2.2 m^2
    p.cabinStation = 9;
    p.cabinSpan = 3;
    p.seat = Vec3(0.5 * 4.85 - 2.3, -0.37, 1.15);
    return p;
}

VehicleSpec sedan() { return buildLattice(sedanPlan()); }

LatticePlan truckPlan() {
    LatticePlan p;
    p.name = "truck";
    const double cabB = 0.75, cabM = 1.6, cabT = 3.0, bodyM = 1.3, bodyT = 3.6, hw = 1.25;
    p.stations = {{0.00, 0.60, 1.30, 2.80, hw}, {0.25, cabB, cabM, cabT, hw}, {0.75, cabB, cabM, cabT, hw},
                  {1.25, cabB, cabM, cabT, hw}, {1.75, cabB, cabM, cabT, hw}, {2.25, cabB, cabM, cabT, hw}};
    for (double d = 2.6; d < 9.45; d += 0.6) p.stations.push_back({d, cabB, bodyM, bodyT, hw});
    p.stations.push_back({9.5, cabB, bodyM, bodyT, hw});
    const std::size_t S = p.stations.size();
    auto cell = [](double k, double f, double rail, std::uint8_t tag) {
        CellZone z;
        z.stiffness = k;
        z.crush = f;
        z.rail = rail;
        z.tag = tag;
        return z;
    };
    p.cells.push_back(cell(6e6, 300e3, 3, 1));
    for (int i = 1; i < 5; ++i) p.cells.push_back(cell(1.5e7, 800e3, 3, 2));
    p.cells.push_back(cell(1e7, 600e3, 3, 1));  // between the cab and the body: the frame, which carries the bending
    while (p.cells.size() < S - 1) p.cells.push_back(cell(2e7, 1.5e6, 3, 2));
    p.sideStiffness.assign(S, 4e6);
    p.sideStrength.assign(S, 150e3);
    for (std::size_t i = 0; i < 6; ++i) p.sideStiffness[i] = 3e6, p.sideStrength[i] = 120e3;
    p.bodyMass = 6200;
    p.rigid.push_back({1, 3, 1, 1, 0, 1, 2e7});  // the engine under the cab, 1.3 t
    for (int st = 1; st <= 3; ++st)
        for (int r = 0; r <= 1; ++r) p.masses.push_back({st, 1, r, 1300.0 / 6});
    p.glass = {{1, 4, true, false}};
    LatticeAxle front;
    front.station = 3;
    front.halfTrack = 1.03;
    WheelSpec& f = front.wheel;
    f.radius = 0.52, f.width = 0.3, f.unsprungMass = 400, f.inertia = 12, f.strut = 0.35;
    f.springRate = 300e3, f.damping = 18e3, f.bump = 0.10, f.droop = 0.12, f.stopRate = 8e6;
    f.tyreRate = 900e3, f.tyreDamping = 2000, f.mu = 0.85, f.anglePeak = 0.10;
    f.maxSteer = 0.6, f.brakeTorque = 14e3;
    p.axles.push_back(front);
    // Driven tandem: dual wheels, each pair one wheel here.
    for (double d : {6.2, 7.4}) {
        LatticeAxle a;
        for (std::size_t i = 0; i < S; ++i)
            if (std::abs(p.stations[i].d - d) < 0.01) a.station = int(i);
        a.halfTrack = 0.92;
        WheelSpec& w = a.wheel;
        w = f;
        w.unsprungMass = 700, w.inertia = 30, w.springRate = 450e3, w.damping = 25e3, w.tyreRate = 1.6e6, w.tyreDamping = 3000;
        w.maxSteer = 0, w.brakeTorque = 18e3, w.handBrakeTorque = 18e3, w.driveShare = 0.25;
        p.axles.push_back(a);
    }
    p.engine.torque = {{600, 1000}, {1000, 1900}, {1400, 1900}, {1800, 1550}, {2100, 1250}};
    p.engine.idleRpm = 600, p.engine.redlineRpm = 2100, p.engine.inertia = 3.0, p.engine.braking = 300;
    p.gearbox.ratios = {9.0, 6.4, 4.6, 3.3, 2.4, 1.7, 1.25, 1.0};
    p.gearbox.reverse = 9.0, p.gearbox.finalDrive = 4.1, p.gearbox.efficiency = 0.92;
    p.gearbox.upRpm = 1800, p.gearbox.downRpm = 1000, p.gearbox.shiftTime = 0.5;
    p.dragArea = 5.9;
    p.cabinStation = 3;
    p.seat = Vec3(0.5 * 9.5 - 1.0, -0.6, 2.4);
    p.nodeRadius = 0.08;
    p.payload = {{6, int(S) - 1}};
    return p;
}

VehicleSpec truck() { return buildLattice(truckPlan()); }

VehicleSpec tanker() {
    LatticePlan p = truckPlan();
    p.name = "tanker";
    // A tank of four compartments on the frame instead of the box: lower and rounder (the lattice draws it boxy), a
    // stiffer shell. Each compartment is a payload group (its fuel's mass on its nodes).
    const std::size_t S = p.stations.size();
    for (std::size_t i = 6; i < S; ++i) p.stations[i].zTop = 3.2, p.stations[i].zMid = 1.4;
    for (std::size_t i = 6; i < S; ++i) p.sideStrength[i] = 250e3;
    p.bodyMass = 6000;
    p.payload.clear();
    const int body0 = 6, n = int(S) - body0;
    for (int k = 0; k < 4; ++k) p.payload.push_back({body0 + k * n / 4, body0 + (k + 1) * n / 4 - 1});
    return buildLattice(p);
}

LatticePlan busPlan() {
    LatticePlan p;
    p.name = "bus";
    const double B = 0.35, M = 1.25, T = 3.0, hw = 1.275;
    // Stations about 0.85 m apart: a bus is one long box whose bending the lattice must carry (its rear engine hangs
    // 3.45 m behind the rear axle), and longer cells carry more bending for the stiffness a 2 kHz step allows. The front
    // axle at 2.55 m, the rear at 8.55.
    p.stations = {{0.00, 0.40, 1.10, 2.90, hw}, {0.25, B, M, T, hw}};
    for (const double d : {0.9, 1.7, 2.55, 3.4, 4.25, 5.1, 5.95, 6.8, 7.65, 8.55, 9.4, 10.25, 11.1})
        p.stations.push_back({d, B, M, T, hw});
    p.stations.push_back({11.6, B, M, T, hw});
    p.stations.push_back({12.0, 0.40, M, 2.95, hw});
    p.rowWeight = {1.2, 1.0, 0.9};  // the floor, the window line and the roof alike: a box body
    const std::size_t S = p.stations.size();
    auto cell = [](double k, double f, double rail, std::uint8_t tag) {
        CellZone z;
        z.stiffness = k;
        z.crush = f;
        z.rail = rail;
        z.tag = tag;
        return z;
    };
    p.cells = {cell(8e6, 250e3, 2, 1), cell(1.2e7, 400e3, 2, 1)};
    while (p.cells.size() < S - 1) p.cells.push_back(cell(1.1e8, 900e3, 2, 2));  // stiff as the 2 kHz step allows
    p.sideStiffness.assign(S, 2e6);
    p.sideStrength.assign(S, 80e3);
    p.bodyMass = 8600;
    p.rigid.push_back({int(S) - 3, int(S) - 2, 1, 1, 0, 1, 2e7});  // the rear engine, 1.6 t
    for (int st = int(S) - 3; st <= int(S) - 2; ++st)
        for (int r = 0; r <= 1; ++r) p.masses.push_back({st, 1, r, 400.0});
    p.glass = {{1, int(S) - 3, true, false}};
    auto stationAt = [&](double d) {
        for (std::size_t i = 0; i < S; ++i)
            if (std::abs(p.stations[i].d - d) < 0.01) return int(i);
        return 1;
    };
    LatticeAxle front, rear;
    front.station = stationAt(2.55);
    front.halfTrack = 1.05;
    WheelSpec& f = front.wheel;
    f.radius = 0.48, f.width = 0.28, f.unsprungMass = 450, f.inertia = 12, f.strut = 0.3;
    f.springRate = 180e3, f.damping = 15e3, f.bump = 0.09, f.droop = 0.1, f.stopRate = 6e6;
    f.tyreRate = 1e6, f.tyreDamping = 2000, f.mu = 0.85, f.anglePeak = 0.10;
    f.maxSteer = 0.6, f.brakeTorque = 12e3;
    rear.station = stationAt(8.55);
    rear.halfTrack = 0.95;
    rear.wheel = f;
    rear.wheel.unsprungMass = 800, rear.wheel.inertia = 25, rear.wheel.springRate = 280e3, rear.wheel.damping = 20e3;
    rear.wheel.tyreRate = 1.8e6, rear.wheel.maxSteer = 0, rear.wheel.brakeTorque = 15e3, rear.wheel.handBrakeTorque = 15e3;
    rear.wheel.driveShare = 0.5;
    p.axles = {front, rear};
    p.engine.torque = {{600, 900}, {1100, 1250}, {1500, 1250}, {2000, 1000}, {2300, 850}};
    p.engine.idleRpm = 600, p.engine.redlineRpm = 2300, p.engine.inertia = 2.5, p.engine.braking = 250;
    p.gearbox.ratios = {3.36, 1.91, 1.42, 1.0, 0.72, 0.62};
    p.gearbox.reverse = 4.0, p.gearbox.finalDrive = 5.74, p.gearbox.upRpm = 2000, p.gearbox.downRpm = 1100, p.gearbox.shiftTime = 0.4;
    p.dragArea = 5.25;
    p.cabinStation = 3;
    p.seat = Vec3(0.5 * 12.0 - 0.9, -0.75, 2.0);
    p.nodeRadius = 0.08;
    return p;
}

VehicleSpec bus() { return buildLattice(busPlan()); }

}  // namespace dc::softbody
