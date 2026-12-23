// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// A liquid spill on the ground, for the game's fuel physics (docs/fuel.md): the shallow-water equations on a grid over
// the terrain heightfield (finite volumes, HLL fluxes with Audusse's hydrostatic reconstruction, so a pool at rest
// stays at rest over any ground and depths never go negative), with friction (Manning's turbulent law or a laminar film's,
// whichever is larger). A film `residualDepth` thick stays where the liquid has been (TNO Yellow Book minimum pool
// thickness), so a spill on flat ground stops at its volume over that depth. Pools evaporate (Mackay & Matsugu) and, once
// lit, burn at the pool-fire rate for the size of the burning area; the flame runs across the wet ground at the fuel's
// spread speed. Volume is conserved: liquid only leaves by burning, evaporating, or off the grid's edge (counted).
#pragma once

#include "Core/Api.h"
#include "DcEigen.h"
#include "Fuel/FuelProducts.h"

#include <cstdint>
#include <vector>

namespace dc::fuel {

struct SpillSettings {
    double residualDepth = 0.005;  // m: TNO Yellow Book (CPR 14E) minimum pool thickness on flat concrete or asphalt
    double manning = 0.013;        // s/m^(1/3), smooth concrete or asphalt
    double cfl = 0.45;
    double windSpeed = 3.0;        // m/s at 10 m (evaporation, flame tilt)
    double ambient = kAmbient;     // K
    // The flame's speed across a pool above its flash point (m/s): an estimate, a few times the fuel's laminar burning
    // velocity (the vapour layer over the pool carries a premixed flame front). Below its flash point the flame only
    // creeps, heating the liquid ahead of it: 0.02 m/s, also an estimate.
    double spreadAboveFlash = 1.5;
    double spreadBelowFlash = 0.02;
};

class DC_API SpillGrid {
public:
    // nx x ny cells of `cell` m, the corner of cell (0, 0) at `origin` (x, y, m); flat ground at z = 0 to begin with.
    SpillGrid(int nx, int ny, double cell, const Eigen::Vector2d& origin, const Product& product,
              const SpillSettings& s = {});

    int nx() const { return nx_; }
    int ny() const { return ny_; }
    double cell() const { return dx_; }
    const Eigen::Vector2d& origin() const { return origin_; }
    const Product& product() const { return *product_; }
    SpillSettings& settings() { return s_; }

    void setGround(int i, int j, double z) { bed_[index(i, j)] = z; }
    double ground(int i, int j) const { return bed_[index(i, j)]; }
    double depth(int i, int j) const { return h_[index(i, j)]; }
    bool burning(int i, int j) const { return burning_[index(i, j)] != 0; }
    Eigen::Vector2d velocity(int i, int j) const;
    // The cell holding a point (false outside the grid).
    bool cellAt(const Eigen::Vector2d& p, int& i, int& j) const;
    Eigen::Vector2d cellCentre(int i, int j) const;

    // Pours `volume` m^3 into the cell under `at` (moving at `velocity`, m/s).
    void addVolume(const Eigen::Vector2d& at, double volume, const Eigen::Vector2d& velocity = Eigen::Vector2d::Zero());
    // Lights the wet cells within `radius` of `at`. A spark or a flash (flame false) lights only fuel above its flash
    // point. A lasting flame (a torch, a fire) held there for dt also heats fuel below it, and lights it after a second
    // for each kelvin it is below (an estimate: diesel at 20 C takes about 35 s). Returns the cells lit.
    int ignite(const Eigen::Vector2d& at, double radius, bool flame, double dt = 0.0);
    void extinguish();

    // Advances flow, burning, evaporation and flame spread by dt (substeps as the CFL limit needs).
    void step(double dt);

    double volume() const;           // m^3 of liquid on the grid
    double wetArea() const;          // m^2 deeper than a tenth of the residual film
    double burningArea() const;      // m^2
    double burntMass() const { return burnt_; }          // kg, so far
    double evaporatedMass() const { return evaporated_; }// kg, so far
    double lostVolume() const { return lost_; }          // m^3 that ran off the grid's edge
    // Vapour given off since the last call (kg), and where its mass centre was: for the vapour-cloud model.
    double takeVapour(Eigen::Vector2d& centre);

    // Each connected burning area, for the pool fires (centre, area, equivalent diameter, burning rate, heat release).
    struct Fire {
        Eigen::Vector2d centre = Eigen::Vector2d::Zero();
        double area = 0, diameter = 0, burnRate = 0, hrr = 0, groundZ = 0;
        Eigen::Vector2d lo = Eigen::Vector2d::Zero(), hi = Eigen::Vector2d::Zero();  // bounding box
    };
    const std::vector<Fire>& fires() const { return fires_; }
    double time() const { return t_; }

private:
    std::size_t index(int i, int j) const { return std::size_t(j) * nx_ + i; }
    double maxStep() const;
    void flow(double dt);
    void burnAndEvaporate(double dt);
    void spreadFlame();
    void findFires();

    int nx_, ny_;
    double dx_;
    Eigen::Vector2d origin_;
    const Product* product_;
    SpillSettings s_;
    std::vector<double> bed_, h_, hu_, hv_;
    std::vector<double> ignitionTime_;  // when each cell lights (infinity: not set to)
    std::vector<double> wetSince_;      // when each cell was wetted (a boiling pool's ground cools from then)
    std::vector<double> dose_;          // seconds a flame has been held on it
    int i0_ = 0, i1_ = -1, j0_ = 0, j1_ = -1;  // the wet cells' bounding box, one cell wider
    double poured_ = 0;                 // kg poured in
    std::vector<std::uint8_t> burning_;
    std::vector<int> label_;
    std::vector<Fire> fires_;
    double t_ = 0, burnt_ = 0, evaporated_ = 0, lost_ = 0;
    double vapour_ = 0;
    Eigen::Vector2d vapourMoment_ = Eigen::Vector2d::Zero();
    // Work arrays for the flux pass.
    std::vector<double> dh_, dhu_, dhv_;
};

}  // namespace dc::fuel
