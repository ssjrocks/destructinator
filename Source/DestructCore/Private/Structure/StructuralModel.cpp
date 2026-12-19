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
