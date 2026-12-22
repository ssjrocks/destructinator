// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Structure/StructuralModel.h"

#include <algorithm>
#include <cmath>

namespace dc::structure {

Material makeSteel(double fy) {
    Material m;
    m.kind = MaterialKind::Steel;
    m.E = 200e9;
    m.G = 77e9;
    m.density = 7850.0;
    m.fy = fy;
    m.fc = fy;
    m.ft = fy;
    return m;
}

Material makeConcrete(double fc, double fyRebar) {
    Material m;
    m.kind = MaterialKind::ReinforcedConcrete;
    const double fcMPa = fc / 1e6;
    m.E = 4700.0 * std::sqrt(fcMPa) * 1e6;  // ACI 318-19 19.2.2.1
    m.G = m.E / (2.0 * (1.0 + 0.2));        // Poisson's ratio 0.2
    m.density = 2400.0;
    m.fy = fyRebar;
    m.fc = fc;
    m.ft = 0.62 * std::sqrt(fcMPa) * 1e6;   // modulus of rupture, ACI 318-19 19.2.3.1
    // ASCE 41-17 Table 10-7 (beams controlled by flexure, conforming transverse reinforcement): plastic
    // rotation at loss of strength b = 0.03-0.05 rad, residual strength c = 0.2. Past it the concrete has
    // crushed, but the continuous bars (ACI 318-19 9.7.7 structural integrity reinforcement) still tie the
    // beam to the column: in NIST's full-scale column-removal tests (TN 1720, 2011) the beams carried the
    // load by catenary action until the bottom bars fractured. The rotation at which that happens is an
    // estimate here.
    m.softeningRotation = 0.04;
    m.residualMoment = 0.2;
    m.rotationCapacity = 0.1;
    m.residualCompression = 0.2;
    // Rebar stretches 9 % or more before it breaks, but in a member only the bars at a few cracks yield, so
    // the member as a whole tears at a far smaller stretch (an estimate).
    m.tensionDuctility = 0.02;
    // Crushed concrete inside its ties holds on through less shortening than folding steel (an estimate).
    m.crushStrain = 0.1;
    return m;
}

Material makeMasonry(double fm) {
    Material m;
    m.kind = MaterialKind::Masonry;
    // ASCE 41-17 chapter 11: default lower-bound compressive strength of solid-unit masonry 600 psi, expected
    // 1.3 times that (5.4 MPa); modulus 550 f'm, shear modulus 0.4 E. Solid brickwork about 120 lb/ft^3.
    m.fc = fm;
    m.E = 550.0 * fm;
    m.G = 0.4 * m.E;
    m.density = 1920.0;
    // Flexural tension across the bed joints, lime mortar: EN 1996-1-1 table 3.5 gives 0.1 MPa for clay units in
    // mortar weaker than M5 (lime mortar is weaker still; an estimate).
    m.ft = 0.1e6;
    // A rocking pier holds its moment as it tilts (the toe carries it); much past 0.05 rad it is falling and
    // the bricks at its toe have crushed (an estimate). It cracks open at once in tension, and crushing is
    // brittle.
    m.rotationCapacity = 0.05;
    m.tensionDuctility = 0.001;
    m.residualCompression = 0.1;
    m.crushStrain = 0.02;
    return m;
}

Material makeTimber() {
    Material m;
    m.kind = MaterialKind::Timber;
    // Longleaf pine, the "yellow pine" of the 1901 New York code. USDA Wood Handbook (FPL-GTR-282), clear
    // wood at 12 % moisture: modulus of elasticity 13.7 GPa, rupture 100 MPa, crushing parallel to grain
    // 58 MPa, shear 10.4 MPa, specific gravity 0.59. Structural joists with knots, checks and slope of grain
    // keep about 0.9 of the stiffness and 0.4 of the strength (an estimate in the range of grading rules).
    m.E = 12.3e9;
    m.G = m.E / 16.0;
    m.density = 650.0;
    m.fy = 40e6;  // bending and tension along the grain
    m.fc = 30e6;  // compression along the grain
    m.ft = 2.5e6; // shear
    // Timber breaks in bending with little warning: the tension side snaps soon after the compression side
    // starts to crush (an estimate). A joist sits 4 in deep in its wall pocket (1901 code section 59): pulled
    // along, it slides out over that much, about 3 % of a half joist.
    m.rotationCapacity = 0.02;
    m.tensionDuctility = 0.03;
    m.residualCompression = 0.3;
    m.crushStrain = 0.1;
    return m;
}

Section makeSteelI(const Material& steel, double h, double b, double tw, double tf) {
    Section s;
    const double hw = h - 2.0 * tf;  // clear web height
    s.A = 2.0 * b * tf + hw * tw;
    s.Iz = (b * h * h * h - (b - tw) * hw * hw * hw) / 12.0;        // strong axis
    s.Iy = 2.0 * tf * b * b * b / 12.0 + hw * tw * tw * tw / 12.0;  // weak axis
    s.J = (2.0 * b * tf * tf * tf + hw * tw * tw * tw) / 3.0;       // open thin-walled section
    const double Zz = b * tf * (h - tf) + tw * hw * hw / 4.0;       // plastic moduli
    const double Zy = tf * b * b / 2.0 + hw * tw * tw / 4.0;
    s.Nc = s.A * steel.fy;
    s.Nt = s.A * steel.fy;
    s.Mz = Zz * steel.fy;
    s.My = Zy * steel.fy;
    s.Vy = 0.6 * steel.fy * h * tw;           // web shear (AISC G2.1, Cv = 1)
    s.Vz = 0.6 * steel.fy * 2.0 * b * tf;     // flange shear
    s.massPerLength = s.A * steel.density;
    s.shape = SectionShape::I;
    s.depth = h;
    s.width = b;
    s.web = tw;
    s.flange = tf;
    return s;
}

Section makeSteelBox(const Material& steel, double b, double t) {
    Section s;
    const double bi = b - 2.0 * t;
    s.A = b * b - bi * bi;
    s.Iy = s.Iz = (b * b * b * b - bi * bi * bi * bi) / 12.0;
    const double bm = b - t;                   // centreline width
    s.J = bm * bm * bm * t;                    // Bredt: 4 Am^2 t / perimeter
    const double Z = (b * b * b - bi * bi * bi) / 4.0;
    s.Nc = s.A * steel.fy;
    s.Nt = s.A * steel.fy;
    s.My = s.Mz = Z * steel.fy;
    s.Vy = s.Vz = 0.6 * steel.fy * 2.0 * b * t;  // two walls in each direction
    s.massPerLength = s.A * steel.density;
    s.shape = SectionShape::Box;
    s.depth = s.width = b;
    s.web = s.flange = t;
    return s;
}

Section makeConcreteRect(const Material& c, double b, double h, double rho, double cover, double cracked) {
    Section s;
    const double Ag = b * h;
    const double As = rho * Ag;
    // Effective (cracked) stiffness, ACI 318-19 6.6.3.1.1.
    s.A = Ag;
    s.Iz = cracked * b * h * h * h / 12.0;
    s.Iy = cracked * h * b * b * b / 12.0;
    const double a = std::max(b, h), d = std::min(b, h);
    s.J = 0.15 * a * d * d * d;  // cracked torsional stiffness, roughly 0.5 of the gross value
    s.Nc = 0.85 * c.fc * (Ag - As) + c.fy * As;  // ACI 318-19 22.4.2.2
    s.Nt = c.fy * As;
    // Bending: a quarter of the steel on each face; tension face yields with lever arm h - 2 cover
    // (ignores the concrete block's contribution, which is small for symmetric sections).
    s.Mz = 0.25 * As * c.fy * std::max(h - 2.0 * cover, 0.1 * h);
    s.My = 0.25 * As * c.fy * std::max(b - 2.0 * cover, 0.1 * b);
    // Balance point (ACI 318-19 22.2: concrete strain 0.003 as the tension bars yield; both faces' bars yield
    // and cancel in the axial force): the concrete block 0.85 fc a b, a = beta1 c_b, c_b = d 0.003 / (0.003 + ey).
    const double fcMPa = c.fc / 1e6;
    const double beta1 = std::clamp(0.85 - 0.05 * (fcMPa - 28.0) / 7.0, 0.65, 0.85);
    const double ey = c.fy / 200e9;
    auto balance = [&](double depth, double width, double M0, double& Nb, double& Mb) {
        const double a = beta1 * (depth - cover) * 0.003 / (0.003 + ey);
        Nb = 0.85 * c.fc * a * width;
        Mb = M0 + Nb * 0.5 * (depth - a);
    };
    balance(h, b, s.Mz, s.Nbz, s.Mbz);
    balance(b, h, s.My, s.Nby, s.Mby);
    // Shear: concrete contribution 0.17 sqrt(fc) b d (ACI 318-19 22.5.5.1), doubled for typical stirrups.
    const double vc = 0.17 * std::sqrt(c.fc / 1e6) * 1e6;
    s.Vcy = vc * b * (h - cover);
    s.Vcz = vc * h * (b - cover);
    s.Vy = 2.0 * s.Vcy;
    s.Vz = 2.0 * s.Vcz;
    s.massPerLength = Ag * c.density;
    s.shape = SectionShape::Rectangle;
    s.depth = h;
    s.width = b;
    return s;
}

Section makeConcreteWall(const Material& c, double t, double l, double rho, double cover, double cracked) {
    Section s = makeConcreteRect(c, t, l, rho, cover, cracked);
    const double root = std::sqrt(c.fc / 1e6) * 1e6, Acv = t * l;
    s.Vcy = 0.17 * root * Acv;
    s.Vy = std::min((0.17 * root + rho * c.fy) * Acv, 0.66 * root * Acv);
    // A wall's pieces are deep for their length: they deflect in shear as much as in bending.
    s.Asy = s.Asz = 5.0 / 6.0 * Acv;
    return s;
}

Section makeMasonryRect(const Material& mat, double d, double t, bool horizontal, double massPerLength) {
    Section s;
    s.A = d * t;
    s.Iz = t * d * d * d / 12.0;
    s.Iy = d * t * t * t / 12.0;
    const double a = std::max(d, t), b = std::min(d, t);
    s.J = a * b * b * b * (1.0 / 3.0 - 0.21 * b / a);
    s.Nc = mat.fc * s.A;
    s.Nt = mat.ft * s.A;
    // Without compression it holds only what the mortar's bond gives; with it, it rocks (rockY, rockZ).
    const double ft = horizontal ? 4.0 * mat.ft : mat.ft;  // EN 1996-1-1 table 3.5: 0.4 MPa along the bed joints
    s.Mz = ft * t * d * d / 6.0;
    s.My = ft * d * t * t / 6.0;
    s.rockZ = d;
    s.rockY = t;
    // Bed-joint sliding, EN 1996-1-1 3.6.2: fvk = fvk0 + 0.4 sigma, fvk0 = 0.1 MPa for clay units in M1-M2 mortar.
    s.Vy = s.Vz = 0.1e6 * s.A;
    s.shearFriction = 0.4;
    s.Asy = s.Asz = 5.0 / 6.0 * s.A;  // rectangle
    s.massPerLength = massPerLength >= 0 ? massPerLength : s.A * mat.density;
    s.shape = SectionShape::Rectangle;
    s.depth = d;
    s.width = t;
    return s;
}

Section makeTimberRect(const Material& mat, double b, double h, int pieces, double pitch) {
    Section s;
    const double n = std::max(pieces, 1);
    s.A = n * b * h;
    s.Iz = n * b * h * h * h / 12.0;
    s.Iy = n * h * b * b * b / 12.0;
    const double a = std::max(b, h), c = std::min(b, h);
    s.J = n * a * c * c * c * (1.0 / 3.0 - 0.21 * c / a);
    s.Nc = mat.fc * s.A;
    s.Nt = mat.fy * s.A;
    // Elastic section moduli: timber breaks at its first fibre's strength rather than going fully plastic.
    s.Mz = mat.fy * n * b * h * h / 6.0;
    s.My = mat.fy * n * h * b * b / 6.0;
    s.Vy = s.Vz = mat.ft * s.A / 1.5;  // parabolic shear stress: peak 1.5 V / A
    s.massPerLength = s.A * mat.density;
    s.shape = SectionShape::Rectangle;
    s.depth = h;
    s.width = b;
    s.pieces = static_cast<int>(n);
    s.pitch = pitch;
    return s;
}

std::uint32_t Model::addNode(const Eigen::Vector3d& p, std::uint8_t fixedMask) {
    nodes.push_back(Node{p, fixedMask});
    return static_cast<std::uint32_t>(nodes.size() - 1);
}

std::uint32_t Model::addMaterial(const Material& m) {
    materials.push_back(m);
    return static_cast<std::uint32_t>(materials.size() - 1);
}

std::uint32_t Model::addSection(const Section& s) {
    sections.push_back(s);
    return static_cast<std::uint32_t>(sections.size() - 1);
}

std::uint32_t Model::addMember(std::uint32_t a, std::uint32_t b, std::uint32_t section,
                               std::uint32_t material, MemberRole role,
                               const Eigen::Vector3d& upHint) {
    Member m;
    m.n0 = a;
    m.n1 = b;
    m.section = section;
    m.material = material;
    m.role = role;
    m.upHint = upHint;
    members.push_back(m);
    return static_cast<std::uint32_t>(members.size() - 1);
}

}  // namespace dc::structure
