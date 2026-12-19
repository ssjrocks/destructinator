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

Section makeConcreteRect(const Material& c, double b, double h, double rho, double cover) {
    Section s;
    const double Ag = b * h;
    const double As = rho * Ag;
    // Effective (cracked) stiffness, ACI 318-19 6.6.3.1.1: 0.7 Ig for columns. We use one value for
    // all RC members for now; beams (0.35 Ig) come with member-role-specific stiffness later.
    s.A = Ag;
    s.Iz = 0.7 * b * h * h * h / 12.0;
    s.Iy = 0.7 * h * b * b * b / 12.0;
    const double a = std::max(b, h), d = std::min(b, h);
    s.J = 0.15 * a * d * d * d;  // cracked torsional stiffness, roughly 0.5 of the gross value
    s.Nc = 0.85 * c.fc * (Ag - As) + c.fy * As;  // ACI 318-19 22.4.2.2
    s.Nt = c.fy * As;
    // Bending: a quarter of the steel on each face; tension face yields with lever arm h - 2 cover
    // (ignores the concrete block's contribution, which is small for symmetric sections).
    s.Mz = 0.25 * As * c.fy * std::max(h - 2.0 * cover, 0.1 * h);
    s.My = 0.25 * As * c.fy * std::max(b - 2.0 * cover, 0.1 * b);
    // Shear: concrete contribution 0.17 sqrt(fc) b d (ACI 318-19 22.5.5.1), doubled for typical stirrups.
    const double vc = 0.17 * std::sqrt(c.fc / 1e6) * 1e6;
    s.Vy = 2.0 * vc * b * (h - cover);
    s.Vz = 2.0 * vc * h * (b - cover);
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
