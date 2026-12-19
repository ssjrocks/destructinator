// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Structural model: nodes, materials, cross-sections and members of a building's frame.
//
// Units are SI throughout (m, N, Pa, kg, s). Coordinates are right-handed with +Z up. Unreal's
// centimetres and left-handed axes are converted at the engine boundary, never in here.
//
// Member local axes: x runs from node 0 to node 1. Local y is the member's "up hint" with its x
// component removed; local z = x cross y. A section's Iz is for bending that deflects the member along
// local y (the strong axis of a beam whose up hint is +Z), Iy for bending that deflects along local z.
#pragma once

#include "Core/Api.h"

#include "DcEigen.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <vector>

namespace dc::structure {

enum class MaterialKind : std::uint8_t { Steel, ReinforcedConcrete, Masonry, Timber };

struct Material {
    MaterialKind kind = MaterialKind::Steel;
    double E = 0;        // Young's modulus used for stiffness, Pa (cracked-section value for concrete)
    double G = 0;        // shear modulus, Pa
    double density = 0;  // kg/m^3 of the gross section
    double fy = 0;       // steel or rebar yield strength, Pa
    double fc = 0;       // concrete or masonry compressive strength, Pa
    double ft = 0;       // tensile strength of the matrix (concrete, masonry, timber), Pa
    // How a member of it fails in the dynamic solver; 0 takes DynamicSettings' value (set for steel).
    double rotationCapacity = 0;     // rad of plastic hinge rotation at which the member end lets go
    // Past softeningRotation (rad, 0 = never) a hinge keeps only residualMoment of its plastic moment, but
    // holds on (the bars still tie it) until rotationCapacity.
    double softeningRotation = 0;
    double residualMoment = 1;
    double tensionDuctility = 0;     // plastic stretch, share of the length, at which it tears
    double residualCompression = 0;  // share of its buckling or crushing load it keeps while it shortens
    double crushStrain = 0;          // shortening, share of the length, at which it is crushed and lets go
};

// Structural steel, e.g. A992 / S355 (fy 345 MPa).
DC_API Material makeSteel(double fy = 345e6);
// Reinforced concrete with cylinder strength fc and rebar yield fyRebar. E follows ACI 318
// (4700 sqrt(fc[MPa]) MPa).
DC_API Material makeConcrete(double fc = 40e6, double fyRebar = 420e6);

enum class SectionShape : std::uint8_t { Rectangle, I, Box };

struct Section {
    // Outline, for contact and drawing: depth along local y, width along local z; web and flange (or wall)
    // thickness for I and box sections.
    SectionShape shape = SectionShape::Rectangle;
    double depth = 0, width = 0, web = 0, flange = 0;
    // Stiffness properties.
    double A = 0;   // m^2
    double Iy = 0;  // m^4, bending deflecting along local z
    double Iz = 0;  // m^4, bending deflecting along local y
    double J = 0;   // m^4, torsion constant
    // Ultimate (unfactored) capacities, all positive.
    double Nc = 0;  // squash load in compression, N (buckling is checked per member length)
    double Nt = 0;  // tension capacity, N
    double My = 0;  // moment capacity about local y, N m
    double Mz = 0;  // moment capacity about local z, N m
    double Vy = 0;  // shear capacity along local y, N
    double Vz = 0;  // shear capacity along local z, N
    // Axial-bending interaction. Zero (steel): the plastic moment falls linearly with the axial force. Reinforced
    // concrete: compression first raises the moment capacity, up to the balance point (Nby, Mby about local y;
    // Nbz, Mbz about z), and only then lowers it to zero at the squash load.
    double Nby = 0, Mby = 0, Nbz = 0, Mbz = 0;
    // The concrete's share of Vy and Vz with no axial force (0 for steel); axial force changes it (shearCapacity).
    double Vcy = 0, Vcz = 0;
    double massPerLength = 0;  // kg/m
};

// Shear capacity under axial force N (tension positive) from the capacity V without axial force, of which the
// concrete carries Vc, on gross area A. ACI 318-19 22.5.6.1 and 22.5.7.1: compression raises the concrete's
// share by 1 + Nu / (14 Ag) (MPa), at most to 0.42 / 0.17 of it; tension lowers it by 1 - 0.29 Nu / Ag.
inline double shearCapacity(double V, double Vc, double A, double N) {
    if (Vc <= 0 || A <= 0) return V;
    const double stress = std::abs(N) / A / 1e6;
    const double factor = N < 0 ? std::min(1.0 + stress / 14.0, 0.42 / 0.17) : std::max(0.0, 1.0 - 0.29 * stress);
    return V + Vc * (factor - 1.0);
}

// Moment capacity under axial force N (tension positive) from the pure-bending moment M0, the balance point
// (Nb compression, Mb; Nb = 0 for a linear interaction), squash load Nc and tension capacity Nt. All
// capacities positive.
inline double momentCapacity(double M0, double Mb, double Nb, double Nc, double Nt, double N) {
    if (N >= 0) return Nt > 0 ? M0 * std::max(0.0, 1.0 - N / Nt) : 0.0;
    const double C = -N;
    if (Nb <= 0) return M0 * std::max(0.0, 1.0 - C / Nc);
    if (C <= Nb) return M0 + (Mb - M0) * C / Nb;
    return Mb * std::max(0.0, (Nc - C) / (Nc - Nb));
}

// Steel I-section: depth h along local y, flange width b along local z.
DC_API Section makeSteelI(const Material& steel, double h, double b, double tw, double tf);
// Square hollow steel box, outer width b, wall thickness t.
DC_API Section makeSteelBox(const Material& steel, double b, double t);
// Rectangular RC section: width b along local z, depth h along local y, total rebar ratio
// rho = As / Ag split equally between the four faces, cover to the bar centres. Bending stiffness is the
// gross section's times `cracked` (ACI 318-19 6.6.3.1.1: 0.7 for columns, 0.35 for beams).
DC_API Section makeConcreteRect(const Material& concrete, double b, double h, double rho, double cover,
                                double cracked = 0.7);

enum class MemberRole : std::uint8_t { Column, Beam, Brace, SlabStrip, Wall };

// Bit mask of restrained degrees of freedom on a node.
enum DofMask : std::uint8_t {
    kFixUx = 1 << 0, kFixUy = 1 << 1, kFixUz = 1 << 2,
    kFixRx = 1 << 3, kFixRy = 1 << 4, kFixRz = 1 << 5,
    kFixAll = 0x3F,
};

struct Node {
    Eigen::Vector3d pos = Eigen::Vector3d::Zero();
    std::uint8_t fixed = 0;  // DofMask bits
};

struct Member {
    std::uint32_t n0 = 0, n1 = 0;
    std::uint32_t section = 0;
    std::uint32_t material = 0;
    Eigen::Vector3d upHint = Eigen::Vector3d::UnitZ();
    MemberRole role = MemberRole::Beam;
    // Fraction of the cross-section still there (tools remove material). Scales stiffness and capacity.
    double remaining = 1.0;
    // Load the member carries besides its own weight (floor loads on beams), global, N/m.
    Eigen::Vector3d lineLoad = Eigen::Vector3d::Zero();
    bool failed = false;
};

struct NodalLoad {
    std::uint32_t node = 0;
    Eigen::Vector3d force = Eigen::Vector3d::Zero();   // N
    Eigen::Vector3d moment = Eigen::Vector3d::Zero();  // N m
};

struct DC_API Model {
    std::vector<Node> nodes;
    std::vector<Material> materials;
    std::vector<Section> sections;
    std::vector<Member> members;
    std::vector<NodalLoad> loads;
    // Floor areas as quads of four nodes in order round the edge. Their weight already reaches the beams as
    // line loads; the quads are what falling parts land on, and what the game draws as floors.
    std::vector<std::array<std::uint32_t, 4>> panels;
    double panelThickness = 0.15;  // m, for contact and drawing
    double panelStrength = 30e6;   // Pa, concrete cylinder strength of the panels (sets punching shear)
    // The slabs sit on their beams: mid-plane this far above the plane of the corner nodes, m.
    double panelLift = 0.0;
    Eigen::Vector3d gravity{0.0, 0.0, -9.81};
    bool selfWeight = true;

    std::uint32_t addNode(const Eigen::Vector3d& p, std::uint8_t fixed = 0);
    std::uint32_t addMaterial(const Material& m);
    std::uint32_t addSection(const Section& s);
    std::uint32_t addMember(std::uint32_t n0, std::uint32_t n1, std::uint32_t section,
                            std::uint32_t material, MemberRole role,
                            const Eigen::Vector3d& upHint = Eigen::Vector3d::UnitZ());
};

}  // namespace dc::structure
