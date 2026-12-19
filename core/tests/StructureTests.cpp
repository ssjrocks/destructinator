// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Frame solver against textbook results (DESIGN.md section 12).
#include "TestHarness.h"

#include "Structure/FrameSolver.h"
#include "Structure/TowerDesigner.h"
#include "Structure/WalkupDesigner.h"

#include <cmath>
#include <cstdio>

using namespace dc::structure;
using Eigen::Vector3d;

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Beam {
    Model m;
    std::uint32_t mat = 0, sec = 0;
    Section s;
    Material steel;
};

Beam beamSetup() {
    Beam b;
    b.m.selfWeight = false;
    b.steel = makeSteel();
    b.mat = b.m.addMaterial(b.steel);
    b.s = makeSteelI(b.steel, 0.5, 0.25, 0.010, 0.016);
    b.sec = b.m.addSection(b.s);
    return b;
}

// A straight run of `n` elements from p0 to p1; returns the node ids.
std::vector<std::uint32_t> run(Beam& b, const Vector3d& p0, const Vector3d& p1, int n,
                               std::uint8_t fix0, std::uint8_t fix1,
                               const Vector3d& up = Vector3d::UnitZ(),
                               MemberRole role = MemberRole::Beam) {
    std::vector<std::uint32_t> ids;
    for (int k = 0; k <= n; ++k) {
        const std::uint8_t fix = k == 0 ? fix0 : (k == n ? fix1 : 0);
        ids.push_back(b.m.addNode(p0 + (p1 - p0) * (double(k) / n), fix));
    }
    for (int k = 0; k < n; ++k) b.m.addMember(ids[k], ids[k + 1], b.sec, b.mat, role, up);
    return ids;
}

double totalGravityLoad(const Model& m) {
    double w = 0;
    for (const Member& mem : m.members) {
        if (mem.failed) continue;
        const double L = (m.nodes[mem.n1].pos - m.nodes[mem.n0].pos).norm();
        w += (m.sections[mem.section].massPerLength * mem.remaining * 9.81 - mem.lineLoad.z()) * L;
    }
    return w;
}

}  // namespace

TEST(section_I_with_full_web_is_a_rectangle) {
    const Material st = makeSteel();
    const Section s = makeSteelI(st, 0.4, 0.2, 0.2, 0.02);
    CHECK_REL(s.A, 0.4 * 0.2, 1e-12);
    CHECK_REL(s.Iz, 0.2 * 0.4 * 0.4 * 0.4 / 12.0, 1e-12);
    CHECK_REL(s.Iy, 0.4 * 0.2 * 0.2 * 0.2 / 12.0, 1e-12);
    CHECK_REL(s.Mz, 0.2 * 0.4 * 0.4 / 4.0 * st.fy, 1e-12);  // plastic modulus b h^2 / 4
}

TEST(cantilever_tip_load_strong_axis) {
    for (int n : {1, 4}) {
        Beam b = beamSetup();
        const double L = 5.0, P = 10e3;
        auto ids = run(b, {0, 0, 0}, {L, 0, 0}, n, kFixAll, 0);
        b.m.loads.push_back({ids.back(), {0, 0, -P}, {0, 0, 0}});
        const SolveResult r = solveStatic(b.m);
        CHECK(r.ok);
        const double EI = b.steel.E * b.s.Iz;
        CHECK_REL(r.displacement(ids.back()).z(), -P * L * L * L / (3 * EI), 1e-9);
        CHECK_REL(std::abs(r.nodeDisplacement[6 * ids.back() + 4]), P * L * L / (2 * EI), 1e-9);
        CHECK_REL(r.members[0].maxMz, P * L, 1e-9);
        CHECK_REL(r.members[0].maxVy, P, 1e-9);
    }
}

TEST(deep_cantilever_deflects_in_shear_too) {
    // Timoshenko: a 2 m cantilever 1 m deep deflects PL^3/3EI + PL/(G As), the shear part a fifth of the
    // bending part, whatever the number of elements.
    for (int n : {1, 4}) {
        Beam b;
        b.m.selfWeight = false;
        b.steel = makeSteel();
        b.mat = b.m.addMaterial(b.steel);
        b.s = makeSteelI(b.steel, 1.0, 0.25, 0.25, 0.02);  // a solid 1 m x 0.25 m rectangle
        b.s.Asy = b.s.Asz = 5.0 / 6.0 * b.s.A;
        b.sec = b.m.addSection(b.s);
        const double L = 2.0, P = 1e6;
        auto ids = run(b, {0, 0, 0}, {L, 0, 0}, n, kFixAll, 0);
        b.m.loads.push_back({ids.back(), {0, 0, -P}, {0, 0, 0}});
        const SolveResult r = solveStatic(b.m);
        CHECK(r.ok);
        const double bend = P * L * L * L / (3 * b.steel.E * b.s.Iz), shear = P * L / (b.steel.G * b.s.Asy);
        CHECK_REL(r.displacement(ids.back()).z(), -(bend + shear), 1e-9);
        CHECK(shear > 0.15 * bend);
        CHECK_REL(r.members[0].maxMz, P * L, 1e-9);  // shear deformation doesn't change the moments here
    }
}

TEST(cantilever_tip_load_weak_axis) {
    Beam b = beamSetup();
    const double L = 3.0, P = 2e3;
    auto ids = run(b, {0, 0, 0}, {L, 0, 0}, 3, kFixAll, 0);
    b.m.loads.push_back({ids.back(), {0, P, 0}, {0, 0, 0}});
    const SolveResult r = solveStatic(b.m);
    CHECK(r.ok);
    CHECK_REL(r.displacement(ids.back()).y(), P * L * L * L / (3 * b.steel.E * b.s.Iy), 1e-9);
    CHECK_REL(r.members[0].maxMy, P * L, 1e-9);
}

TEST(cantilever_rotated_in_plan_deflects_the_same) {
    const double L = 5.0, P = 10e3, th = 0.6457;
    Beam b = beamSetup();
    auto ids = run(b, {1, 2, 3}, Vector3d(1, 2, 3) + L * Vector3d(std::cos(th), std::sin(th), 0), 2,
                   kFixAll, 0);
    b.m.loads.push_back({ids.back(), {0, 0, -P}, {0, 0, 0}});
    const SolveResult r = solveStatic(b.m);
    CHECK(r.ok);
    CHECK_REL(r.displacement(ids.back()).z(), -P * L * L * L / (3 * b.steel.E * b.s.Iz), 1e-9);
}

TEST(column_axial_shortening) {
    Beam b = beamSetup();
    const double L = 4.0, P = 1e6;
    auto ids = run(b, {0, 0, 0}, {0, 0, L}, 1, kFixAll, 0, Vector3d::UnitX(), MemberRole::Column);
    b.m.loads.push_back({ids.back(), {0, 0, -P}, {0, 0, 0}});
    const SolveResult r = solveStatic(b.m);
    CHECK(r.ok);
    CHECK_REL(r.displacement(ids.back()).z(), -P * L / (b.steel.E * b.s.A), 1e-9);
    CHECK_REL(r.members[0].maxCompression, P, 1e-9);
    CHECK_NEAR(r.members[0].maxTension, 0.0, 1e-6);
}

TEST(cantilever_torsion) {
    Beam b = beamSetup();
    const double L = 2.0, T = 500.0;
    auto ids = run(b, {0, 0, 0}, {L, 0, 0}, 2, kFixAll, 0);
    b.m.loads.push_back({ids.back(), {0, 0, 0}, {T, 0, 0}});
    const SolveResult r = solveStatic(b.m);
    CHECK(r.ok);
    CHECK_REL(r.nodeDisplacement[6 * ids.back() + 3], T * L / (b.steel.G * b.s.J), 1e-9);
    CHECK_REL(r.members[0].torsion, T, 1e-9);
}

TEST(fixed_fixed_beam_uniform_load) {
    Beam b = beamSetup();
    const double L = 8.0, w = 10e3;
    auto ids = run(b, {0, 0, 0}, {L, 0, 0}, 2, kFixAll, kFixAll);
    for (Member& mem : b.m.members) mem.lineLoad = {0, 0, -w};
    const SolveResult r = solveStatic(b.m);
    CHECK(r.ok);
    const double EI = b.steel.E * b.s.Iz;
    CHECK_REL(r.displacement(ids[1]).z(), -w * L * L * L * L / (384 * EI), 1e-9);
    CHECK_REL(r.members[0].maxMz, w * L * L / 12, 1e-9);     // at the supports
    CHECK_REL(std::abs(r.members[0].end1[5]), w * L * L / 24, 1e-9);  // at midspan
}

TEST(simply_supported_beam_uniform_load) {
    Beam b = beamSetup();
    const double L = 10.0, w = 20e3;
    auto ids = run(b, {0, 0, 0}, {L, 0, 0}, 8, kFixUx | kFixUy | kFixUz | kFixRx, kFixUy | kFixUz);
    for (Member& mem : b.m.members) mem.lineLoad = {0, 0, -w};
    const SolveResult r = solveStatic(b.m);
    CHECK(r.ok);
    const double EI = b.steel.E * b.s.Iz;
    CHECK_REL(r.displacement(ids[4]).z(), -5 * w * L * L * L * L / (384 * EI), 1e-9);
    double mMax = 0;
    for (const MemberResult& mr : r.members) mMax = std::max(mMax, mr.maxMz);
    CHECK_REL(mMax, w * L * L / 8, 1e-9);
    CHECK_REL(r.members[0].end0[1], w * L / 2, 1e-9);  // support reaction
}

TEST(pinned_ends_carry_no_moment) {
    // Pins at both ends of a run between fixed supports make it simply supported; a pin at one end, a propped
    // cantilever (fixed-end moment wL^2/8).
    const double L = 10.0, w = 20e3;
    {
        Beam b = beamSetup();
        auto ids = run(b, {0, 0, 0}, {L, 0, 0}, 2, kFixAll, kFixAll);
        b.m.members[0].pinned = 1;
        b.m.members[1].pinned = 2;
        for (Member& mem : b.m.members) mem.lineLoad = {0, 0, -w};
        const SolveResult r = solveStatic(b.m);
        CHECK(r.ok);
        const double EI = b.steel.E * b.s.Iz;
        CHECK_REL(r.displacement(ids[1]).z(), -5 * w * L * L * L * L / (384 * EI), 1e-9);
        CHECK(std::abs(r.members[0].end0[5]) < 1e-6 * w * L * L && std::abs(r.members[1].end1[5]) < 1e-6 * w * L * L);
        CHECK_REL(std::abs(r.members[0].end1[5]), w * L * L / 8, 1e-9);  // midspan
        CHECK_REL(r.members[0].end0[2] == 0 ? r.members[0].end0[1] : std::hypot(r.members[0].end0[1], r.members[0].end0[2]),
                  w * L / 2, 1e-9);
    }
    {
        Beam b = beamSetup();
        run(b, {0, 0, 0}, {L, 0, 0}, 2, kFixAll, kFixAll);
        b.m.members[1].pinned = 2;
        for (Member& mem : b.m.members) mem.lineLoad = {0, 0, -w};
        const SolveResult r = solveStatic(b.m);
        CHECK(r.ok);
        CHECK_REL(std::abs(r.members[0].end0[5]), w * L * L / 8, 1e-9);
        CHECK(std::abs(r.members[1].end1[5]) < 1e-6 * w * L * L);
    }
}

TEST(a_masonry_pier_rocks_at_its_toe) {
    // Moment capacity of a no-tension pier under compression C: C d/2 (1 - C/Nc), most at half the squash load.
    const Material brick = makeMasonry();
    const Section s = makeMasonryRect(brick, 1.5, 0.3);
    const double Nc = s.Nc, d = 1.5;
    CHECK_REL(s.Nc, 5.4e6 * 0.45, 1e-12);
    CHECK_REL(momentCapacity(s.Mz, s.Mbz, s.Nbz, s.Nc, s.Nt, -0.1 * Nc, s.rockZ), 0.1 * Nc * d / 2 * 0.9, 1e-12);
    CHECK_REL(momentCapacity(s.Mz, s.Mbz, s.Nbz, s.Nc, s.Nt, -0.5 * Nc, s.rockZ), Nc * d / 8, 1e-12);
    CHECK(momentCapacity(s.Mz, s.Mbz, s.Nbz, s.Nc, s.Nt, -Nc, s.rockZ) == s.Mz);  // crushed: only the bond
    // Bed joints slide at 0.1 MPa plus 0.4 times the compression.
    CHECK_REL(shearCapacity(s.Vy, s.Vcy, s.A, -300e3, s.shearFriction), 0.1e6 * 0.45 + 0.4 * 300e3, 1e-12);
    CHECK_REL(shearCapacity(s.Vy, s.Vcy, s.A, 10e3, s.shearFriction), 0.1e6 * 0.45, 1e-12);
}

TEST(slender_column_buckles_before_squashing) {
    Model m;
    m.selfWeight = false;
    const Material st = makeSteel();
    const std::uint32_t mat = m.addMaterial(st);
    const Section s = makeSteelBox(st, 0.1, 0.005);
    const std::uint32_t sec = m.addSection(s);
    const double L = 6.0, P = 100e3;
    const auto a = m.addNode({0, 0, 0}, kFixAll);
    const auto b = m.addNode({0, 0, L}, kFixUx | kFixUy | kFixRz);
    m.addMember(a, b, sec, mat, MemberRole::Column, Vector3d::UnitX());
    m.loads.push_back({b, {0, 0, -P}, {0, 0, 0}});
    const SolveResult r = solveStatic(m);
    CHECK(r.ok);
    const double Ncr = kPi * kPi * st.E * s.Iy / (L * L);
    CHECK_REL(r.members[0].bucklingLoad, Ncr, 1e-12);
    CHECK(r.members[0].governing == FailureMode::Buckling);
    CHECK_REL(r.members[0].utilisation, P * (1.0 / s.Nc + 1.0 / Ncr), 1e-9);
}

TEST(portal_frame_with_rigid_beam_sways_as_textbook) {
    // Fixed-base portal whose beam is (nearly) rigid: each column is fixed-fixed against sway, so
    // the sway is H h^3 / (24 E I), each column takes H/2 and the base moment is H h / 4. The
    // textbook result also assumes the columns don't stretch, so they are made axially rigid
    // (otherwise the overturning couple tilts the beam and adds about 1.5 % sway, which is real).
    Beam b = beamSetup();
    Section rigid = b.s;
    rigid.A *= 1e5;
    rigid.Iz *= 1e5;
    rigid.Iy *= 1e5;
    const std::uint32_t rigidSec = b.m.addSection(rigid);
    Section stiffColumn = b.s;
    stiffColumn.A *= 1e5;
    b.sec = b.m.addSection(stiffColumn);
    const double h = 4.0, L = 6.0, H = 50e3;
    const auto a0 = b.m.addNode({0, 0, 0}, kFixAll);
    const auto a1 = b.m.addNode({0, 0, h});
    const auto c0 = b.m.addNode({L, 0, 0}, kFixAll);
    const auto c1 = b.m.addNode({L, 0, h});
    const auto colA = b.m.addMember(a0, a1, b.sec, b.mat, MemberRole::Column, Vector3d::UnitX());
    const auto colC = b.m.addMember(c0, c1, b.sec, b.mat, MemberRole::Column, Vector3d::UnitX());
    b.m.addMember(a1, c1, rigidSec, b.mat, MemberRole::Beam);
    b.m.loads.push_back({a1, {H, 0, 0}, {0, 0, 0}});
    const SolveResult r = solveStatic(b.m);
    CHECK(r.ok);
    // Column local y is global X, so end0[1] is the base shear and end0[5] the base moment.
    const double vA = r.members[colA].end0[1], vC = r.members[colC].end0[1];
    CHECK_REL(vA + vC, -H, 1e-9);  // reactions balance the load
    CHECK_REL(vA, -H / 2, 1e-4);
    CHECK_REL(vC, -H / 2, 1e-4);
    CHECK_REL(std::abs(r.members[colA].end0[5]), H * h / 4, 1e-4);
    CHECK_REL(r.displacement(a1).x(), H * h * h * h / (24 * b.steel.E * b.s.Iz), 1e-4);
}

TEST(designed_tower_base_reactions_equal_its_weight) {
    TowerSpec spec;
    spec.baysX = 3;
    spec.baysY = 2;
    spec.floors = 10;
    Tower t = designSteelTower(spec);
    const SolveResult r = solveStatic(t.model);
    CHECK(r.ok);
    double base = 0;
    for (int j = 0; j <= spec.baysY; ++j)
        for (int i = 0; i <= spec.baysX; ++i) base += r.members[t.column(i, j, 0)].end0[0];
    CHECK_REL(base, totalGravityLoad(t.model), 1e-8);
    // A code-designed frame under its everyday load stays well within capacity.
    double uMax = 0;
    for (const MemberResult& mr : r.members) uMax = std::max(uMax, mr.utilisation);
    CHECK(uMax < 1.0);
    std::printf("    10-storey tower: %d DOF, max utilisation %.2f\n", r.dofs, uMax);
}

TEST(designed_concrete_tower_stands_with_room_to_spare) {
    TowerSpec spec = concreteTowerSpec();
    spec.baysX = 3;
    spec.baysY = 2;
    spec.floors = 10;
    Tower t = designConcreteTower(spec);
    const SolveResult r = solveStatic(t.model);
    CHECK(r.ok);
    double base = 0;
    for (int j = 0; j <= spec.baysY; ++j)
        for (int i = 0; i <= spec.baysX; ++i) base += r.members[t.column(i, j, 0)].end0[0];
    CHECK_REL(base, totalGravityLoad(t.model), 1e-8);
    double uMax = 0;
    for (const MemberResult& mr : r.members) uMax = std::max(uMax, mr.utilisation);
    CHECK(uMax < 1.0);
    // Proportions of a real 10-storey flat-slab frame with 9 m bays: ground columns 0.6-0.9 m square, beams
    // span / 12 to span / 18 deep.
    const Section& col = t.model.sections[t.model.members[t.column(1, 1, 0)].section];
    const Section& beam = t.model.sections[t.model.members[t.beams[1]].section];
    CHECK(col.depth >= 0.6 && col.depth <= 0.9);
    CHECK(beam.depth >= spec.span / 18 && beam.depth <= spec.span / 12);
    std::printf("    10-storey concrete tower: column %.2f m, beam %.2f x %.2f m, max utilisation %.2f\n", col.depth,
                beam.depth, beam.width, uMax);
}

TEST(designed_walkup_stands_within_the_1901_code) {
    // A five-storey walk-up on a 25 x 60 ft lot: 16 in walls in the ground storey and 12 in above (it is over
    // 50 ft to the parapet), joists sized by the 1901 rule, brickwork under the code's 8 tons/ft^2 for lime
    // mortar, and every member within its capacity.
    const WalkupSpec spec;
    const Walkup w = designWalkup(spec);
    CHECK_REL(w.thickness[0], 16 * 0.0254, 1e-12);
    CHECK_REL(w.thickness[1], 12 * 0.0254, 1e-12);
    CHECK(w.joistSafeLoad >= w.joistLoad);
    const SolveResult r = solveStatic(w.model);
    CHECK(r.ok);
    double base = 0, stress = 0;
    for (int side = 0; side < 4; ++side)
        for (int k = 0; k < w.wallCount(side); ++k) {
            const std::uint32_t id = w.wall(side, k, 0);
            const MemberResult& mr = r.members[id];
            const double n = std::abs(mr.end0[0]);
            base += mr.end0[0];
            stress = std::max(stress, n / w.model.sections[w.model.members[id].section].A);
        }
    CHECK_REL(base, totalGravityLoad(w.model), 1e-8);
    CHECK(stress < 8 * 2000 * 4.448222 / (0.3048 * 0.3048));  // 8 short tons per square foot
    double uMax = 0;
    std::uint32_t worst = 0;
    for (std::uint32_t i = 0; i < r.members.size(); ++i)
        if (r.members[i].utilisation > uMax) uMax = r.members[i].utilisation, worst = i;
    CHECK(uMax < 1.0);
    std::printf("    walk-up: %zu members, %.0f t, joists %.0f x %.0f in x %d per strip (safe %.0f lb, load %.0f lb), "
                "wall stress %.2f MPa, max utilisation %.2f (member %u, role %d)\n",
                w.model.members.size(), totalGravityLoad(w.model) / 9.81 / 1000, w.joistWidth / 0.0254,
                w.joistDepth / 0.0254, w.joistsPerStrip, w.joistSafeLoad, w.joistLoad, stress / 1e6, uMax, worst,
                int(w.model.members[worst].role));
}

TEST(removed_column_load_moves_to_its_neighbours) {
    TowerSpec spec;
    spec.baysX = 3;
    spec.baysY = 3;
    spec.floors = 6;
    Tower t = designSteelTower(spec);
    const SolveResult before = solveStatic(t.model);
    CHECK(before.ok);
    const std::uint32_t removed = t.column(1, 1, 0);
    const std::uint32_t neighbour = t.column(2, 1, 0);
    t.model.members[removed].failed = true;
    const SolveResult after = solveStatic(t.model);
    CHECK(after.ok);
    CHECK(!after.members[removed].active);
    double base = 0;
    for (int j = 0; j <= spec.baysY; ++j)
        for (int i = 0; i <= spec.baysX; ++i)
            if (t.column(i, j, 0) != removed) base += after.members[t.column(i, j, 0)].end0[0];
    CHECK_REL(base, totalGravityLoad(t.model), 1e-8);
    CHECK(after.members[neighbour].maxCompression > 1.15 * before.members[neighbour].maxCompression);
    std::printf("    neighbour column load %.0f kN -> %.0f kN\n",
                before.members[neighbour].maxCompression / 1e3,
                after.members[neighbour].maxCompression / 1e3);
}

TEST(cutting_all_ground_columns_drops_everything_above) {
    TowerSpec spec;
    spec.baysX = 1;
    spec.baysY = 1;
    spec.floors = 2;
    Tower t = designSteelTower(spec);
    for (int j = 0; j <= 1; ++j)
        for (int i = 0; i <= 1; ++i) t.model.members[t.column(i, j, 0)].failed = true;
    const SolveResult r = solveStatic(t.model);
    CHECK(!r.ok);  // nothing left standing to solve
    CHECK(r.fallingMembers.size() == t.model.members.size() - 4);
}

TEST(overloaded_cantilever_breaks_and_its_tip_falls) {
    Beam b = beamSetup();
    const double L = 6.0;
    auto ids = run(b, {0, 0, 0}, {L, 0, 0}, 3, kFixAll, 0);
    // Tip load just above the root's bending capacity P L = Mz.
    b.m.loads.push_back({ids.back(), {0, 0, -1.05 * b.s.Mz / L}, {0, 0, 0}});
    const ProgressiveResult p = runProgressiveFailure(b.m);
    CHECK(!p.events.empty());
    CHECK(p.events.front().member == 0);
    CHECK(p.events.front().mode == FailureMode::Bending);
    CHECK(p.falling.size() == 2);
}

TEST(torsion_free_beam_is_reported_as_a_mechanism) {
    Beam b = beamSetup();
    run(b, {0, 0, 0}, {4, 0, 0}, 2, kFixUx | kFixUy | kFixUz, kFixUx | kFixUy | kFixUz);
    const SolveResult r = solveStatic(b.m);
    CHECK(!r.ok);
    CHECK(r.error.find("mechanism") != std::string::npos);
}
