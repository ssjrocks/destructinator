// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// A fire's smoke plume (docs/effects.md, "Smoke"), for the game's burning buildings and fuel fires. A plume is far too
// big and too thin for the dust's coarse air grid: the 35 MW of a 10 m gasoline pool's convected heat rises some 200 m
// and drifts kilometres downwind, while the length that sets its entrainment (the fire's D* = (Q / rho c_p T g^0.5)^0.4,
// 4 m here) would need cells of under half a metre. So it is an integral plume model: the Lagrangian form of Lee &
// Cheung (1990, JETLAG), whose elements each carry mass, momentum, heat and soot, take in air
//   - along their axis at alpha times their speed through the air round them (Morton, Taylor & Turner 1956: a plume
//     in still air widens at 6 alpha / 5 of its height),
//   - across it at beta times the cross-flow (Briggs 1975: a bent-over plume rises 1.6 F^1/3 x^2/3 / U downwind),
//   - and by the surface layer's eddies once the plume's own motion has died down (the same K as the dust's mixing),
// are lifted by their own heat (exactly, for an ideal gas: g (T - T_a) / T_a), and keep their soot, which falls too
// slowly to matter (a 0.2 um agglomerate: micrometres a second).
//
// One element leaves the flames' tip every emitEvery seconds, in the state Morton, Taylor & Turner's plume from a
// point source has at that height above the fire's virtual origin (Heskestad), so the plume's look follows the fire
// as it grows and dies down, and what left earlier keeps going where the wind took it.
//
// Units: metres, kilograms, seconds, kelvin, watts; Z up; world axes as the game's (Unreal's, in metres).
#pragma once

#include "Core/Api.h"
#include "DcEigen.h"

#include <cstdint>
#include <vector>

namespace dc::effects {

// A fire, for its plume: the top of its flames, how wide it is, its heat release and the soot it makes.
struct PlumeSource {
    Eigen::Vector3d top = Eigen::Vector3d::Zero();  // where the flames end (the plume starts), m
    double diameter = 1;                            // of the fire (an equivalent circle), m
    double hrr = 0;                                 // heat release, W (0: no fire, no elements)
    double convective = 0.7;                        // of hrr carried up by the gases (the rest is radiated)
    double soot = 0;                                // kg/s
    double extraHeight = 0;  // m the plume has already risen as a plume at `top` (flames out of a window: 0)
};

struct PlumeSettings {
    double alpha = 0.12;   // along the axis; top-hat (0.085 for a Gaussian profile, times sqrt 2)
    double beta = 0.6;     // across it (Briggs)
    double emitEvery = 0.5;  // s
    double maxAge = 900;     // s an element is kept
    double ambient = 293.15; // K
    double roughness = 0.5;  // m, the wind profile's (as DustSettings)
    bool windProfile = true; // the wind grows with height (log law); false: the same at every height (tests)
    bool turbulence = true;  // the surface layer's eddies widen the plume (false: tests of the plume's own physics)
    // Light: flaming soot takes 8.7 m^2 out of the beam per gram (Mulholland & Croarkin 2000, 633 nm).
    double sootExtinction = 8700;  // m^2/kg
};

class DC_API SmokePlume {
public:
    struct Element {
        Eigen::Vector3d x = Eigen::Vector3d::Zero(), v = Eigen::Vector3d::Zero();  // centre, m; velocity, m/s
        double b = 0;       // radius, m (top hat; drawn as a Gaussian of the same cross-section)
        double h = 0;       // thickness along the axis, m
        double mass = 0;    // kg of gas
        double excess = 0;  // K over the air round it
        double soot = 0;    // kg
        double age = 0;     // s
        std::uint32_t chain = 0;  // elements of one unbroken run of the fire share it
    };
    // How an element leaves the flames.
    struct Release {
        double above = 0;   // m above the virtual origin
        double radius = 0, speed = 0, excess = 0;  // m, m/s (up), K
    };

    explicit SmokePlume(const PlumeSettings& s = {});

    void setSource(const PlumeSource& s) { src_ = s; }
    const PlumeSource& source() const { return src_; }
    const PlumeSettings& settings() const { return s_; }
    static Release release(const PlumeSource& src, const PlumeSettings& s);

    // dt seconds on; wind is the wind 10 m up (m/s, horizontal); groundZ: the ground's height (m).
    void step(double dt, const Eigen::Vector3d& wind, double groundZ);

    const std::vector<Element>& elements() const { return el_; }  // oldest first
    double airborne() const;                  // kg of soot in the elements
    double put() const { return put_; }       // kg of soot ever let go
    double dropped() const { return dropped_; }  // kg in elements past maxAge
    double time() const { return time_; }

    // Into a box of nx x ny x nz cells of `cell` m from `origin` (its lowest corner), DustField::bake's layout (4 floats a
    // cell): adds the soot's extinction (1/m) to the first float and takes the larger warmth (K) into the fourth.
    void splat(const Eigen::Vector3d& origin, double cell, int nx, int ny, int nz, std::vector<float>& out) const;
    // Where the smoke is: the corners of a box round the elements whose extinction at their axis is over minExtinction
    // (1/m), each out to 2 radii. False if there are none.
    bool bounds(Eigen::Vector3d& lo, Eigen::Vector3d& hi, double minExtinction = 1e-3) const;

private:
    Eigen::Vector3d windAt(const Eigen::Vector3d& wind10, double heightAboveGround) const;
    PlumeSettings s_;
    PlumeSource src_;
    std::vector<Element> el_;
    double clock_ = 0, time_ = 0, put_ = 0, dropped_ = 0;
    std::uint32_t chain_ = 0;
    bool burning_ = false;
};

}  // namespace dc::effects
