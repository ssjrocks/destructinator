// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Dust in the air over a collapse (docs/effects.md): a coarse grid of the air's own motion carrying airborne
// mineral dust, for the game's dust clouds. The air is incompressible, pushed by what falls through it, lifted by
// heat and pulled down by the weight of the dust in it (a dust-laden current is denser than clean air, so it runs
// along the ground), nudged toward the wind and held by the ground. Dust comes in two particle sizes that settle
// at their terminal speeds (Stokes' law with a drag correction), so a cloud drops its coarse dust in a few
// minutes and leaves a haze of fine dust that drifts away with the wind.
//
// The air's cells are twice the size of the dust's: the large motions decide where the dust goes, the dust's own
// cells what the cloud looks like. What is finer than a dust cell (the billows of a real cloud) is left to the
// renderer's noise; this is a resolution limit, like the debris' 10 cm (DESIGN.md section 3.2).
//
// Units: metres, kilograms, seconds, kelvin; Z up; world axes as the game's (Unreal's, in metres), like
// DebrisWorld. One field covers one box; the game keeps a few, one round each collapse.
#pragma once

#include "Core/Api.h"
#include "DcEigen.h"

#include <cstdint>
#include <vector>

namespace dc::effects {

// A size class of airborne dust: diameter and share of the mass put in; settling speed and extinction are worked
// out from them (DustField's constructor).
struct DustBin {
    double diameter = 30e-6;  // m
    double share = 1.0;       // of the dust put in, by mass
    double settling = 0;      // terminal speed in still air, m/s
    double extinction = 0;    // visible light, m^2 per kg of dust
};

struct DustSettings {
    Eigen::Vector3d origin = Eigen::Vector3d::Zero();  // the box's lowest corner, m; its floor is the ground
    double cell = 4.0;                                  // dust cells, m (the air's are twice that)
    int nx = 64, ny = 64, nz = 32;                      // dust cells (even numbers)
    // Crushed concrete and brick: quartz is 2650 kg/m^3, hydrated cement paste about 2000.
    double particleDensity = 2500;
    // Two sizes. Fine (10 um, PM10) hangs for an hour in still air (7.6 mm/s); coarse (50 um) settles at about
    // 0.17 m/s, out of a 30 m cloud in 3 minutes. The split is an estimate: demolition dust is mostly coarser than
    // PM10 by mass.
    DustBin bins[2] = {{10e-6, 0.3}, {50e-6, 0.7}};
    // How fast the air in the box follows the wind outside it, s: the large-scale flow the box is part of. Also
    // how long the push of a collapse lasts once it stops.
    double windTime = 30;
    double roughness = 0.5;  // m, the wind profile's roughness length (suburbs; city centres 1-2 m)
    double heatTime = 120;   // s: warm air mixing with the air round it beyond the box
    int pressureIterations = 40;
    // Mixing by eddies finer than the air cells, for dust and heat: the surface layer's own turbulence in the wind
    // and the shear of the flow in the box (see DustField::mix). Off only to test the transport without it.
    bool turbulence = true;
};

// The optical depths a volume is drawn with (DustField::bake's layout): `out` holds 4 floats a cell, x fastest then
// y then z, the cell's extinction (1/m) first; this fills the second (optical depth to the sun, toSun a unit vector
// toward it) and the third (to the sky straight above). Smoke boxes (Effects/Plume.h) use it too.
DC_API void bakeLight(std::vector<float>& out, int nx, int ny, int nz, double cell, const Eigen::Vector3d& toSun);

// Dust put into the air: kg of it, spread over a ball of `radius` m round `at`, and heat (J) given to the air there.
struct DustPuff {
    Eigen::Vector3d at = Eigen::Vector3d::Zero();
    double radius = 1, kg = 0, heat = 0;
};

// Momentum given to the air (N s) by something moving through it at `velocity` (m/s): debris falling through it
// drags the air along, never faster than itself.
struct AirPush {
    Eigen::Vector3d at = Eigen::Vector3d::Zero(), impulse = Eigen::Vector3d::Zero(), velocity = Eigen::Vector3d::Zero();
};

class DC_API DustField {
public:
    explicit DustField(const DustSettings& s);

    // Queued for the next step.
    void addDust(const DustPuff& p);
    void pushAir(const AirPush& p);
    // Advances dt seconds; wind is the wind 10 m above the ground (m/s, horizontal), which goes up with height
    // as a logarithmic profile.
    void step(double dt, const Eigen::Vector3d& wind);

    // For drawing, 4 floats a dust cell, x fastest then y then z: extinction (1/m), the optical depth from the
    // cell to the sun (toSun: unit vector toward it) and to the sky straight above, and the air's warmth (K over
    // the air round it).
    void bake(const Eigen::Vector3d& toSun, std::vector<float>& out) const;

    const DustSettings& settings() const { return s_; }
    bool contains(const Eigen::Vector3d& p, double margin = 0) const;
    Eigen::Vector3d extent() const;  // m
    double time() const { return time_; }

    // Totals, kg: in the air (each size), and settled on the ground since the start.
    double airborne(int bin) const;
    double airborne() const { return airborne(0) + airborne(1); }
    double deposited() const { return deposited_; }
    double put() const { return put_; }  // everything ever added
    double exited() const { return exited_; }  // carried out through the box's sides and top
    // The largest share by which a step's dust had to be scaled to keep the mass budget (semi-Lagrangian error).
    double worstCorrection() const { return correction_; }
    // Dust (kg/m^3, both sizes), air velocity (m/s) and warmth (K) at a point.
    double concentration(const Eigen::Vector3d& p) const;
    Eigen::Vector3d velocity(const Eigen::Vector3d& p) const;
    double warmth(const Eigen::Vector3d& p) const;
    // Where the cloud is, counting cells with extinction over minExtinction (1/m; 0.01 is 300 m of visibility):
    // its top, how far it reaches across the ground from centre (horizontal), its dust's centre of mass.
    // Also the bounds (m, cell edges) of every cell with any dust to see (over faint: 3e-4 /m is 0.3 of optical
    // depth across a kilometre), for the renderer to march only through those; lo > hi if there are none.
    struct Shape {
        double top = 0, reach = 0, maxExtinction = 0;
        Eigen::Vector3d centre = Eigen::Vector3d::Zero();
        int cells = 0;
        Eigen::Vector3d lo = Eigen::Vector3d::Constant(1e30), hi = Eigen::Vector3d::Constant(-1e30);
    };
    Shape shape(const Eigen::Vector3d& centre, double minExtinction = 0.01, double faint = 3e-4) const;
    // Moves the box di, dj air cells (2 dust cells each) along x and y, to keep a drifting cloud inside it: what
    // the box leaves behind is lost (counted as exited), what it moves into is clean air in the wind.
    void shift(int di, int dj, const Eigen::Vector3d& wind);
    double airCell() const { return H; }

private:
    // Air: a staggered (MAC) grid, faces normal to x, y, z; cell-centred potential and warmth.
    int NX, NY, NZ;
    double H;
    std::vector<float> u_, v_, w_, u0_, v0_, w0_, phi_, div_, heat_, heat0_, load_;
    // Dust, per size.
    std::vector<float> dust_[2], dust0_;
    DustSettings s_;
    double time_ = 0, deposited_ = 0, put_ = 0, exited_ = 0, correction_ = 0;
    std::vector<DustPuff> puffs_;
    std::vector<AirPush> pushes_;

    int iu(int i, int j, int k) const { return i + (NX + 1) * (j + NY * k); }
    int iv(int i, int j, int k) const { return i + NX * (j + (NY + 1) * k); }
    int iw(int i, int j, int k) const { return i + NX * (j + NY * k); }  // k from 0 (the ground) to NZ
    int ic(int i, int j, int k) const { return i + NX * (j + NY * k); }
    int id(int i, int j, int k) const { return i + s_.nx * (j + s_.ny * k); }
    double windAt(double z) const;  // wind speed factor at height z (m above the floor), times the 10 m wind
    Eigen::Vector3d air(const Eigen::Vector3d& local, const std::vector<float>& u, const std::vector<float>& v,
                        const std::vector<float>& w, const Eigen::Vector3d& wind) const;
    void applySources();
    void advectAir(double dt, const Eigen::Vector3d& wind);
    void forces(double dt, const Eigen::Vector3d& wind);
    void project();
    void advectHeat(double dt, const Eigen::Vector3d& wind);
    void advectDust(double dt, const Eigen::Vector3d& wind);
    void mix(double dt, const Eigen::Vector3d& wind);
    std::vector<float> eddy_;  // eddy diffusivity per air cell, m^2/s
};

}  // namespace dc::effects
