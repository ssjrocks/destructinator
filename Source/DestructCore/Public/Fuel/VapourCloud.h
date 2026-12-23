// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Flammable vapour clouds for the game's fuel physics (docs/fuel.md): vapour from evaporating spills, relief valves and
// holed gas tanks drifts downwind as puffs; where a flame meets it inside its flammable limits it burns back through
// the connected flammable region as a flash fire, and the part of that region inside congested space (between
// buildings, in pipework, under a tank farm) explodes.
//
// Dispersion: Gaussian puffs reflected at the ground, with the Briggs (1973) open-country and urban plume sigmas
// (as tabulated in CCPS, "Guidelines for Chemical Process Quantitative Risk Analysis", 2nd ed. 2000, table 2.11, and
// Griffiths 1994). Plume sigmas are averages over about 10 minutes, so a puff here is a piece of a time-averaged plume,
// wider than one instantaneous puff. Clouds denser than air (propane, butane) first slump under gravity as a
// cylinder, a box model: front speed dR/dt = 1.07 sqrt(g' H) (A. P. van Ulden, "On the spreading of a heavy gas
// released near the ground", 1st Int. Loss Prevention Symp., 1974) and air entrained through the top at
// w = kappa u* / phi(Ri*), phi = 0.88 + 0.099 Ri*^1.04 (the HEGADAS top-entrainment law, H. W. M. Witlox, "The HEGADAS
// model for ground-level heavy-gas dispersion", Atmos. Environ. 28, 1994). The cloud turns into a passive puff when
// its slumping falls below the friction velocity. Puffs pass through buildings: there are no obstacles in the flow.
//
// Explosion: the TNT-equivalence method (CCPS, "Guidelines for Evaluating the Characteristics of Vapor Cloud
// Explosions, Flash Fires, and BLEVEs", 1994): W_TNT = eta m dHc / E_TNT, with the fuel mass counted only where the
// flammable cloud lies in congested space (the idea of the TNO multi-energy method: unconfined, uncongested clouds
// burn without a damaging blast). The yields per congestion level are estimates inside the 1-10 % range CCPS gives.
// TNT curves overstate the pressure inside the cloud (a deflagration peaks at about 1 bar in heavy congestion).
#pragma once

#include "Core/Api.h"
#include "DcEigen.h"
#include "Fuel/FuelProducts.h"

#include <vector>

namespace dc::fuel {

// Pasquill stability classes: A very unstable (sunny, light wind) .. D neutral (overcast or windy) .. F stable (night).
enum class Stability { A, B, C, D, E, F };
enum class Terrain { Open, Urban };

// Briggs (1973) plume sigmas (m) at distance x (m) downwind, open country or urban.
DC_API double sigmaY(Terrain terrain, Stability s, double x);
DC_API double sigmaZ(Terrain terrain, Stability s, double x);
// The distance at which sigmaY (or sigmaZ) reaches the given value: the virtual source of a puff that starts that big.
DC_API double sigmaYDistance(Terrain terrain, Stability s, double sigma);
DC_API double sigmaZDistance(Terrain terrain, Stability s, double sigma);
DC_API double roughnessLength(Terrain terrain);          // z0, m: 0.03 open grassland, 1 m city (estimates)
DC_API double frictionVelocity(double windAt10m, double z0);  // u* from the neutral log profile, m/s
DC_API double windAt(double windAt10m, double z0, double z);   // log profile, m/s

// Fraction of a three-dimensional Gaussian's mass inside the ellipsoid where it is at least `c`, for a peak `peak`:
// F(r) = erf(r / sqrt 2) - sqrt(2 / pi) r exp(-r^2 / 2), r = sqrt(2 ln(peak / c)). A puff reflected at the ground is
// half of such a Gaussian, so the same fraction holds for it.
DC_API double gaussianMassFraction(double peak, double c);
// Mass (kg) of a ground-level puff of `mass` kg and peak concentration `peak` (kg/m^3) between two concentrations.
DC_API double puffMassBetween(double mass, double peak, double lo, double hi);

// Mass concentration (kg/m^3) of fuel vapour at a volume fraction, at the given temperature (K) and pressure (Pa).
DC_API double massConcentration(const Product& p, double volumeFraction, double tempK = kAmbient, double pressure = kAtm);

enum class Congestion { None, Low, Medium, High };
// TNT-equivalence yield for a cloud burning in congestion of this level (estimates within CCPS's 1-10 % range).
DC_API double vceYield(Congestion level);

// A box of congested space: the game marks it (between buildings, inside a frame, pipework).
struct CongestedVolume {
    Eigen::Vector3d lo = Eigen::Vector3d::Zero(), hi = Eigen::Vector3d::Zero();
    Congestion level = Congestion::Medium;
};

struct CloudSettings {
    double windSpeed = 3.0;                                // m/s at 10 m
    Eigen::Vector2d windDir = Eigen::Vector2d(1, 0);       // the way the wind blows toward
    Stability stability = Stability::D;
    Terrain terrain = Terrain::Urban;
    double groundZ = 0.0;                                  // m
    double ambient = kAmbient;                             // K
    double pressure = kAtm;                                // Pa
    double dropBelowLfl = 0.05;                            // a puff whose peak falls below this share of LFL is dropped
                                                           // (dilution only lowers it, so it can't burn again)
};

struct Puff {
    Eigen::Vector3d centre = Eigen::Vector3d::Zero();      // ground position and release height (z) of the centre
    double mass = 0;                                       // kg of fuel
    // Passive phase: distance travelled plus virtual source distances for the two sigmas.
    double travel = 0, virtualY = 0, virtualZ = 0;
    double sy = 0, sz = 0;                                 // current sigmas, m
    // Dense phase: a cylinder of radius R, its fuel mixed with `air` kg of air.
    bool dense = false;
    double radius = 0, air = 0;
    double age = 0;
};

class DC_API VapourCloud {
public:
    explicit VapourCloud(ProductId product, const CloudSettings& settings = {});

    const Product& product() const { return product_; }
    CloudSettings& settings() { return settings_; }
    const CloudSettings& settings() const { return settings_; }

    // Adds kg of vapour at `at` (z = release height), occupying a sphere of `radius` m as it leaves the source (pure
    // vapour if radius is 0). A vapour denser than air at ground level starts as a slumping cylinder.
    void release(const Eigen::Vector3d& at, double kg, double radius = 0.0);

    // Moves and grows every puff by dt seconds.
    void step(double dt);

    double concentration(const Eigen::Vector3d& p) const;     // kg/m^3 of fuel
    double volumeFraction(const Eigen::Vector3d& p) const;    // of fuel vapour
    bool flammableAt(const Eigen::Vector3d& p) const;         // between LFL and UFL
    double mass() const;                                      // kg airborne
    // Mass (kg) between LFL and UFL: closed form for one puff, sampling on a grid (cells of `cell` m, 0 = automatic)
    // when there are several.
    double flammableMass(double cell = 0.0) const;
    // Bounding box of the region at or above LFL; false if there is none.
    bool flammableBounds(Eigen::Vector3d& lo, Eigen::Vector3d& hi) const;

    const std::vector<Puff>& puffs() const { return puffs_; }
    double time() const { return time_; }

    struct Explosion {
        Eigen::Vector3d centre = Eigen::Vector3d::Zero();  // mass centre of the congested flammable cloud
        double fuelMass = 0;                               // kg of fuel in the congested part, between LFL and UFL
        double tntEquivalent = 0;                          // kg of TNT in free air (a surface burst, x 1.8 in it)
        Congestion level = Congestion::None;
    };
    struct FlashFire {
        bool ignited = false;
        double burntMass = 0;                              // kg of fuel burnt in the flash
        double cell = 0;                                   // m, edge of the cells below
        std::vector<Eigen::Vector3d> cells;                // centres of the cells the flame went through
        std::vector<float> arrival;                        // s after ignition the flame front reached each cell
        double flameSpeed = 0;                             // m/s
        double duration = 0;                               // s until the last cell lit
        std::vector<Explosion> explosions;
    };
    // A flame of `radius` m at `at`: if it touches the flammable cloud, the connected flammable region burns (the
    // puffs whose centres lie in it are used up) and each congested volume with flammable cloud in it explodes.
    FlashFire ignite(const Eigen::Vector3d& at, double radius, const CongestedVolume* volumes = nullptr, int count = 0);

    // Visible flame-front speed through the cloud: the expansion ratio of a stoichiometric hydrocarbon flame (about 8)
    // times its laminar burning velocity, an estimate for an uncongested cloud.
    double flameSpeed() const;

private:
    struct Grid {
        Eigen::Vector3d lo = Eigen::Vector3d::Zero();
        double dxy = 0, dz = 0;
        int nx = 0, ny = 0, nz = 0;
        std::vector<float> c;
        int index(int i, int j, int k) const { return (k * ny + j) * nx + i; }
        Eigen::Vector3d centre(int i, int j, int k) const {
            return lo + Eigen::Vector3d((i + 0.5) * dxy, (j + 0.5) * dxy, (k + 0.5) * dz);
        }
    };
    // Sums every puff's concentration on a grid over the flammable region (cells of `cell` m, 0 = automatic).
    bool sample(double cell, Grid& g) const;
    // Cell index range a puff reaches down to concentration c; false if it reaches none.
    bool cellRange(const Puff& p, double c, const Grid& g, int range[6]) const;

    double stepDense(Puff& p, double dt) const;   // returns the time left once the cloud turned passive
    void stepPassive(Puff& p, double dt) const;
    void makePassive(Puff& p) const;
    void updateSigmas(Puff& p) const;
    double puffConcentration(const Puff& p, const Eigen::Vector3d& x) const;
    double peak(const Puff& p) const;
    // Box around the puff's region at or above concentration c; false if its peak is below c.
    bool box(const Puff& p, double c, Eigen::Vector3d& lo, Eigen::Vector3d& hi) const;
    double denseVolume(const Puff& p) const;
    double gPrime(const Puff& p) const;
    double frictionVelocity() const;
    Eigen::Vector2d windDirection() const;

    Product product_;
    CloudSettings settings_;
    double lflC_ = 0, uflC_ = 0;      // kg/m^3 at ambient
    double rhoAir_ = 0;
    std::vector<Puff> puffs_;
    double time_ = 0;
};

}  // namespace dc::fuel
