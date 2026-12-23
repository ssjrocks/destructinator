// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// How the game's fires heat structural members, and what that does to their strength and stiffness:
//
// - Steel by the lumped-capacitance method of EN 1993-1-2 4.2.5: unprotected (4.25) or behind fire protection
//   (4.27). A whole section is at one temperature, which holds for steel's conductivity and thin plates.
// - Concrete, timber, brick and room linings by one-dimensional heat conduction into the exposed face
//   (ThermalProfile), with the codes' temperature-dependent properties: EN 1992-1-2 3.3 for concrete, EN 1995-1-2
//   Annex B for timber (calibrated by the code so that its 300 C isotherm, the char line, moves at the charring rate
//   of Table 3.1). Corners of a section heated from two sides combine the faces' profiles by the product rule, exact
//   for constant properties and a constant surface temperature.
// - The reduction factors each member then has (MemberFire, what DynamicFrame::setMemberFire takes): steel by EN
//   1993-1-2 Table 3.1; reinforced concrete by the 500 C isotherm method (EN 1992-1-2 Annex B.1) with its bars at
//   their temperatures (Table 3.2a); timber by the reduced cross-section method (EN 1995-1-2 4.2.2).
//
// Exposure is what a fire does to a surface: the gas round it (with its convective coefficient) and the radiation
// falling on it. The compartment fires give one per member; other fires (pool fires, fireballs) add their own.
#pragma once

#include "Core/Api.h"
#include "Fire/FireCurves.h"
#include "Structure/StructuralModel.h"

#include <cstdint>
#include <vector>

namespace dc::fire {

struct Exposure {
    double gasT = kAmbient;  // K: the gas round the surface (a flame, a hot layer)
    double hc = 0;           // W/m^2 K: convective coefficient to that gas
    double qInc = 0;         // W/m^2: radiation falling on the surface, from everything it sees
};
// Still air at 20 C round a member: natural convection (4 W/m^2 K, EN 1991-1-2 3.1(5)) and the surroundings'
// radiation.
DC_API Exposure ambientExposure();
// A surface engulfed in gas at T (K) that radiates as a grey body of emissivity eps (EN 1991-1-2 3.1: theta_r =
// theta_g, eps_f = 1 by default); hc 35 W/m^2 K for natural fires (3.3.1.1), 25 for the standard fire.
DC_API Exposure gasExposure(double T, double hc = 35.0, double eps = 1.0);
// Another source's exposure on top of a base one. Each counts the surroundings at 20 C in the part of the view its
// flames don't fill, so the radiation adds less one ambient term; the hotter gas wins, with its coefficient.
DC_API Exposure combine(const Exposure& base, const Exposure& extra);
// Net heat flux into a surface at Ts (K) of emissivity eps (EN 1991-1-2 (3.1)-(3.3)), W/m^2.
DC_API double netFlux(const Exposure& e, double Ts, double eps);
// The temperature a perfect insulator would reach under the exposure: eps sigma T^4 + hc T = eps qInc + hc Tg
// (Wickstrom's adiabatic surface temperature). It stands for the gas temperature in formulas written for gas
// alone (protected steel), so that radiation from a flame the member isn't in still counts.
DC_API double adiabaticSurfaceTemperature(const Exposure& e, double eps);

// ---- Steel ----
struct SteelHeating {
    // Unprotected: k_sh Am/V (shadow effect included); protected: Ap/V, the protection's inner perimeter over the
    // steel's area. 1/m.
    double sectionFactor = 0;
    // Fire protection: thickness (m, 0 = none), conductivity (W/m K), density (kg/m^3) and specific heat (J/kg K).
    double dp = 0, lambdaP = 0, rhoP = 0, cP = 0;
};
// The steel's temperature (K) dt seconds on, from T: EN 1993-1-2 (4.25) in steps of at most 5 s, or (4.27) in steps
// of at most 30 s with the gas temperature taken as the exposure's adiabatic surface temperature, astPrev being that
// at the start of the step (updated to its value at the end).
DC_API double heatSteel(double T, const SteelHeating& h, const Exposure& e, double dt, double& astPrev);
// k_sh Am/V of an unprotected steel section (EN 1993-1-2 4.2.5.1, Table 4.2): heated all round, or on three sides
// (a beam under a slab: the top of its top flange covered). I-sections get the shadow factor 0.9 (Am/V)_b / (Am/V).
DC_API double steelSectionFactor(const structure::Section& s, bool threeSided);
// Ap/V of protection boxed round the section, or sprayed on its contour (Table 4.3).
DC_API double steelProtectedFactor(const structure::Section& s, bool threeSided, bool boxed);
// The thickness of a protection material that keeps steel of Ap/V below criticalC for `minutes` of the standard
// fire, as protection is specified (assessed against ISO 834 for a period and a critical temperature). m.
DC_API double protectionThickness(double ApV, double lambdaP, double rhoP, double cP, double minutes, double criticalC);

// ---- One-dimensional conduction into a solid ----
enum class SolidKind : std::uint8_t { Concrete, Timber, Brick, Gypsum };
struct SolidSpec {
    SolidKind kind = SolidKind::Concrete;
    double thickness = 0.2;   // m: the solid (a slab, a board) or how deep the profile reaches into a thick one
    double dx = 0.0025;       // m: node spacing
    double density = 2300.0;  // kg/m^3 at 20 C (timber: dry)
    double moisture = 0.015;  // concrete: share by weight (EN 1992-1-2 3.3.2); timber: 0.12
    bool siliceous = true;    // concrete's aggregate
    bool lowerConductivity = true;  // concrete: EN 1992-1-2's lower limit (as Annex A), else the upper
    // The far face: losing heat to still air at 20 C (9 W/m^2 K, convection and radiation together: EN 1991-1-2
    // 3.1(5)), or adiabatic (a thick solid, or one heated the same from both sides: then thickness is half of it).
    bool backToAir = false;
    double emissivity = 0.7;
};
class DC_API ThermalProfile {
public:
    explicit ThermalProfile(const SolidSpec& spec = {});
    // dt seconds with the exposed face under e. Returns the mean heat flux into the solid over that time, W/m^2.
    double step(const Exposure& e, double dt);
    double surface() const { return T_.front(); }  // K
    double back() const { return T_.back(); }      // K
    double at(double depth) const;                  // K at a depth (m) from the exposed face
    // The depth (m) at which the temperature first falls to `kelvin`: 0 if the surface is below it, the whole
    // thickness if all of it is above.
    double depthOf(double kelvin) const;
    double time() const { return time_; }          // s since it was first heated
    double maxSurface() const { return maxSurface_; }  // the hottest the face has been, K
    const SolidSpec& spec() const { return s_; }

private:
    void props(double T, double& k, double& rc) const;  // conductivity, and density times specific heat
    SolidSpec s_;
    std::vector<double> T_, scratch_;
    double time_ = 0, maxSurface_ = kAmbient;
};

// ---- Members' strength and stiffness ----
// What DynamicFrame::setMemberFire takes: capacities in bending, tension and shear (strength) and the squash load
// (compression) as shares of cold, the stiffness's share (EA, EI, GJ and the buckling load), and the free thermal
// strain along the member.
struct MemberFire {
    double strength = 1, compression = 1, stiffness = 1, thermalStrain = 0;
};
// Steel at T (K): k_y for strength and compression, k_E, and the elongation.
DC_API MemberFire steelFire(double T);
// The faces of a rectangular section of `depth` along local y and `width` along local z: each face's profile
// (+y, -y, +z, -z), null where the face isn't exposed (at 20 C).
struct SectionFaces {
    const ThermalProfile* face[4] = {nullptr, nullptr, nullptr, nullptr};
};
// Temperature (K) at (u, v) in the section, u along local y and v along z from its centre.
DC_API double sectionTemperature(double depth, double width, const SectionFaces& f, double u, double v);
// Reinforced concrete: the 500 C isotherm method (EN 1992-1-2 B.1) for the concrete (concreteShare of the squash
// load, (Nc - Nt) / Nc of a Section), bars of equal share on the four faces at `cover` (to their centres) at their
// own temperatures; stiffness by the section's mean k_c eps_c1,20 / eps_c1,theta; thermal strain its mean.
DC_API MemberFire concreteSectionFire(double depth, double width, double cover, double concreteShare,
                                      const SectionFaces& f, bool siliceous = true);
// A slab of `thickness` heated from below by `profile` (whose spec's thickness is the slab's), bars `cover` up from
// its soffit: its strength in its own plane (the diaphragm struts of a floor).
DC_API MemberFire slabFire(double thickness, double cover, const ThermalProfile& profile);
// Clay brick masonry: masonry over 600 C is taken to carry nothing and the rest everything, an estimate after EN
// 1996-1-2 Annex C's residual cross-section; stiffness falls linearly from 100 C to a tenth at 800 C (estimate);
// thermal expansion 6e-6 /K.
DC_API MemberFire masonrySectionFire(double depth, double width, const SectionFaces& f);
// Timber: the reduced cross-section method (EN 1995-1-2 4.2.2), each face's char depth plus d0 = 7 mm (taken up
// over the first 20 min, k0), the section's bending (strength), area (compression) and second moment (stiffness)
// as shares of cold. charDepth per face as SectionFaces' order, < 0 for a face not exposed.
DC_API MemberFire timberSectionFire(double depth, double width, const double charDepth[4], double exposedSeconds);

}  // namespace dc::fire
