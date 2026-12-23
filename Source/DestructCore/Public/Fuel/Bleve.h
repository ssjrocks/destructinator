// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// A pressurised liquefied-gas tank (an LPG bullet or truck) caught in a fire, and its BLEVE, for the game's fuel physics
// (docs/fuel.md). The liquid and its vapour are one saturated mixture whose internal energy the fire raises through the
// wetted wall; the wall over the liquid has only vapour to cool it and heats toward the fire. The relief valve opens at
// its set pressure and vents vapour at the choked rate. The tank ruptures when the hoop stress P r / t reaches the
// strength of its hottest wall (EN 1993-1-2), and its contents flash: a fireball (CCPS correlations), a blast from the
// expansion energy of the flashing liquid and the vapour (CCPS, through the game's TNT blast curves), and fragments.
#pragma once

#include "Core/Api.h"
#include "DcEigen.h"
#include "Fuel/FuelProducts.h"
#include "Fuel/PoolFire.h"

#include <vector>

namespace dc::fuel {

// Steel at temperature, EN 1993-1-2: the effective yield strength's reduction k_y (Table 3.1) and the specific heat
// (3.4.1.2). The ultimate strength follows Annex A's strain-hardening rule with the steel's own fu / fy (1.25 there):
// fu / fy times f_y,theta below 300 C, falling linearly to f_y,theta at 400 C, f_y,theta above.
DC_API double steelYieldFactor(double tempC);
DC_API double steelUltimate(double fy, double fu, double tempC);
DC_API double steelHeatCapacity(double tempC);

struct PressureTankSpec {
    ProductId product = ProductId::Propane;
    double radius = 1.25;            // inside radius of the shell, m
    double length = 11.0;            // the cylindrical shell's length, m; 2:1 ellipsoidal heads close both ends
    double designPressure = 1.72e6;  // Pa gauge: 250 psig, NFPA 58's least for propane containers
    double wall = 0;                 // m; 0 designs it by ASME VIII-1 UG-27: t = P R / (S E - 0.6 P), E = 1
    double allowableStress = 138e6;  // ASME II-D allowable stress of SA-516 Grade 70 (20 ksi)
    double yield = 260e6, tensile = 485e6;  // SA-516 Grade 70 minimums
    double reliefSet = 0;            // start-to-discharge pressure, Pa gauge; 0: the design pressure
    double reliefArea = 0;           // m^2 effective; 0 sizes it to NFPA 58's rate for the tank's surface
    double fill = 0.85;              // the liquid's share of the volume at the start
    double temperature = kAmbient;   // K
};

struct BleveOutcome {
    double mass = 0;                 // kg in the tank when it fails
    double pressure = 0;             // Pa absolute
    double temperature = 0;          // K
    double fireballDiameter = 0;     // m
    double fireballDuration = 0;     // s
    double fireballHeight = 0;       // m, its centre at full size (0.75 D)
    double radiantFraction = 0;
    double fireballEmissivePower = 0;  // W/m^2
    double flashFraction = 0;        // of the liquid, isentropic flash to 1 atm
    double expansionEnergy = 0;      // J
    double tntEquivalent = 0;        // kg of TNT in free air for the blast (a surface burst: x 1.8, Blast.h)
    int fragments = 0;
    double fragmentMass = 0;         // kg each
    double fragmentSpeed = 0;        // m/s
};

class DC_API PressureTank {
public:
    explicit PressureTank(const PressureTankSpec& spec);

    // Advances the tank by dt in a fire: the exposure of the wall the liquid wets and of the wall over it.
    void step(double dt, const HeatExposure& wettedSide, const HeatExposure& vapourSide);
    // A hole in the wall (m^2) at a height up its side (0 the bottom, 1 the top): liquid leaves under its pressure where
    // the hole is below the level (Bernoulli, Cd 0.61), vapour at the choked rate above it.
    int addHole(double area, double heightShare);   // returns the hole's index
    void setHoleArea(int hole, double area);        // a hole being cut grows
    // A tool or charge that tears it open: it fails at once.
    void rupture() { ruptured_ = true; }
    // What has left through holes and the relief valve since the last call: liquid (kg, at the tank's temperature) and
    // vapour (kg).
    void takeReleased(double& liquidKg, double& vapourKg);

    const PressureTankSpec& spec() const { return spec_; }
    double volume() const { return volume_; }
    double outerArea() const { return shellArea_ + headArea_; }
    double wall() const { return wall_; }
    double pressure() const;                      // Pa absolute
    double gaugePressure() const { return pressure() - kAtm; }
    double temperature() const { return T_; }     // K, liquid and vapour
    double mass() const { return M_; }
    double liquidMass() const;
    double vapourMass() const { return M_ - liquidMass(); }
    double level() const;                         // m of liquid above the bottom
    // m to the top of the boiling liquid's froth: vapour rising through it swells it (DIERS churn-turbulent:
    // alpha = psi / (2 + 1.5 psi), psi = j_g / u_inf, u_inf = 1.53 (sigma g drho / rho_l^2)^(1/4); Fauske, Grolmes &
    // Leung for AIChE DIERS). The froth wets the wall it reaches, so a nearly full tank keeps its top wet.
    double swelledLevel() const;
    double wettedShare() const;                   // of the wall
    double wettedWallC() const { return wetWall_; }
    double vapourWallC() const { return vapWall_; }  // mean over the wall above the liquid
    double crownC() const { return crown_; }         // the top of the shell, the hottest wall
    double reliefFlow() const { return reliefFlow_; }  // kg/s now
    double relievedMass() const { return relieved_; }
    bool reliefOpen() const { return reliefOpen_; }
    double reliefSet() const { return reliefSet_; }
    double reliefArea() const { return reliefArea_; }
    double hoopStress() const;                     // Pa
    double crownStrength() const;                  // Pa, of the crown at its temperature
    bool ruptured() const { return ruptured_; }
    double time() const { return t_; }
    BleveOutcome outcome() const;                 // what a rupture now would release

private:
    struct Hole {
        double area, height;
    };
    double quality(double T) const;   // vapour share of the mass at T
    double energyAt(double T) const;  // internal energy of the contents at T, J
    void solveTemperature();

    PressureTankSpec spec_;
    const Product* p_;
    double volume_ = 0, shellArea_ = 0, headArea_ = 0, wall_ = 0, eqLength_ = 0;
    double reliefSet_ = 0, reliefArea_ = 0;
    double M_ = 0, U_ = 0, T_ = 0;
    double wetWall_ = 20, vapWall_ = 20, crown_ = 20;
    double vapArea_ = 0;
    bool reliefOpen_ = false, ruptured_ = false;
    double reliefFlow_ = 0, relieved_ = 0, t_ = 0;
    double outLiquid_ = 0, outVapour_ = 0;
    double boil_ = 0;  // kg/s of vapour that left the liquid, last substep
    double levelForVolume(double v) const;
    double frothVoid() const;  // mean void fraction of the boiling liquid (swell)
    std::vector<Hole> holes_;
};

// The CCPS fireball (Guidelines for evaluating the characteristics of vapor cloud explosions, flash fires and BLEVEs,
// 1994; 2nd ed. 2010): D = 5.8 M^(1/3) m, duration 0.45 M^(1/3) s below 30 t and 2.6 M^(1/6) above, centre 0.75 D up.
DC_API double fireballDiameter(double mass);
DC_API double fireballDuration(double mass);
// Share of the heat radiated: 0.27 P^0.32, P the tank's pressure at failure in MPa (Roberts 1981, as CCPS give it).
DC_API double fireballRadiantFraction(double pressurePa);
// Surface emissive power: f M dHc / (pi D^2 t), W/m^2.
DC_API double fireballEmissivePower(double mass, double heatOfCombustion, double pressurePa);
// The TNO Yellow Book's (CPR 14E) fireball, for comparison: D = 6.48 M^0.325, t = 0.852 M^0.26.
DC_API double fireballDiameterTno(double mass);
DC_API double fireballDurationTno(double mass);
// Radiation from a fireball (a sphere of diameter D, emissive power sep, centre c) on a small surface at p facing n,
// W/m^2: sep (R / L)^2 cos(angle to the centre) times the air's transmissivity, while it is all above the surface's plane.
DC_API double fireballIrradiance(double D, double sep, const Eigen::Vector3d& c, const Eigen::Vector3d& p,
                                 const Eigen::Vector3d& n, double relHumidity = 0.7);
// Isentropic flash of a saturated liquid at T1 to 1 atm: the vapour share, cp T2 ln(T1 / T2) / h_fg(T2).
DC_API double flashFraction(const Product& p, double T1);
// Expansion energy per kg of a saturated liquid at T1 flashing to 1 atm, u1 - u2 (CCPS 2010, after Prugh 1991), J/kg.
DC_API double flashingLiquidEnergy(const Product& p, double T1);
// Isentropic expansion energy of a gas at P1 filling V to P0: P1 V / (gamma - 1) (1 - (P0 / P1)^((gamma - 1) / gamma)).
DC_API double vapourExpansionEnergy(double P1, double V, double gamma, double P0 = kAtm);
// Choked flow of a gas through an opening, kg/s: Cd A sqrt(gamma P rho (2 / (gamma + 1))^((gamma + 1) / (gamma - 1))).
DC_API double chokedFlow(double area, double cd, double P, double rho, double gamma);

}  // namespace dc::fuel
