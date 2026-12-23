// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Pool fires, for the game's fuel physics (docs/fuel.md): how fast a pool burns, how tall its flame is, and the heat it
// radiates onto members, tanks and the player through the solid-flame model (the flame a cylinder of uniform surface
// emissive power, seen through the view factor and the air's transmissivity). Engulfed members take the gas
// temperature of EN 1991-1-2 Annex C (localised fires).
#pragma once

#include "Core/Api.h"
#include "DcEigen.h"
#include "Fuel/FuelProducts.h"

namespace dc::fuel {

// What heats a surface: the three numbers the fire session's member heating (EN 1993-1-2) takes. The net flux into a
// surface at theta_m (C) of emissivity eps_m is hc (gasTempC - theta_m) + eps_m (irradiance - sigma (theta_m + 273)^4),
// which is EN 1991-1-2 eq. 3.1-3.3 with Phi eps_f sigma T_r^4 written as the incident irradiance.
struct HeatExposure {
    double irradiance = 418.8;  // W/m^2 arriving at the surface (418.8: the sky and ground at 20 C)
    double gasTempC = 20.0;     // C, of the gas round it
    double hc = 10.0;           // W/(m^2 K), convection from that gas (EN 1991-1-2: 25 in a fire, 4-9 on a cool side)
};
DC_API double ambientIrradiance(double T = kAmbient);
DC_API double netHeatFlux(const HeatExposure& e, double surfaceC, double emissivity = 0.7);

struct PoolFire {
    Eigen::Vector3d base = Eigen::Vector3d::Zero();  // centre of the pool, on the ground
    double diameter = 0;       // m (a burning area that isn't round: sqrt(4 A / pi))
    double burnRate = 0;       // kg/(m^2 s)
    double hrr = 0;            // heat release rate, W
    double flameLength = 0;    // m along the flame
    double tilt = 0;           // rad from vertical (wind)
    Eigen::Vector3d tiltDir = Eigen::Vector3d::UnitX();  // horizontal, downwind
    double emissivePower = 0;  // surface emissive power of the solid flame, W/m^2
    double flameHeight() const;  // vertical height of its tip, m
};

// Mass burning rate of a pool D m across, kg/(m^2 s): m''_inf (1 - exp(-k beta D)) (Babrauskas 1983).
DC_API double burningRate(const Product& p, double D);
// Heskestad's mean flame height (SFPE Handbook): L = 0.235 Q^(2/5) - 1.02 D, Q in kW; the same as EN 1991-1-2 C.1.
DC_API double heskestadFlameLength(double hrrW, double D);
// Thomas (1963): L / D = 42 (m'' / (rho_a sqrt(g D)))^0.61 in still air; in wind 55 (...)^0.67 u*^-0.21.
DC_API double thomasFlameLength(double burnRate, double D, double windSpeed = 0.0, double vapourDensity = 0.0);
// The flame's tilt from vertical in wind (American Gas Association 1974, as in Mudan 1984): cos = 1 / sqrt(u*) for
// u* = u_w / (g m'' D / rho_v)^(1/3) above 1.
DC_API double flameTilt(double windSpeed, double burnRate, double D, double vapourDensity);
// Surface emissive power of a sooty hydrocarbon pool fire (Mudan & Croce, SFPE Handbook): 140 kW/m^2 of luminous flame
// hidden more and more by smoke (20 kW/m^2) as the pool grows: 140 exp(-0.12 D) + 20 (1 - exp(-0.12 D)) kW/m^2.
DC_API double mudanEmissivePower(double D);
// Shokri & Beyler (1989), for comparison: 58 x 10^(-0.00823 D) kW/m^2, fitted to measured flux with targets at ground.
DC_API double shokriBeylerEmissivePower(double D);
// Share of a pool fire's heat release given off as radiation, falling as smoke hides large fires: 0.35 exp(-0.05 D)
// (McGrattan, Baum & Hamins, "Thermal radiation from large pool fires", NISTIR 6546, 2000). makePoolFire caps the
// Mudan emissive power so the flame surface radiates no more than this share: small flames are optically thin and
// radiate far less than 140 kW/m^2 over their whole surface.
DC_API double radiantFraction(double D);
// Share of radiation that crosses `path` m of air (water vapour absorbs it): 2.02 (p_w x)^-0.09, p_w in Pa (Pietersen &
// Huerta 1985; TNO Yellow Book), at most 1.
DC_API double transmissivity(double path, double relHumidity = 0.7, double T = kAmbient);
// A pool fire of product p, D across, centred on base, in a wind (m/s, horizontal).
DC_API PoolFire makePoolFire(const Product& p, const Eigen::Vector3d& base, double D,
                             const Eigen::Vector3d& wind = Eigen::Vector3d::Zero());

// View factor from a small surface at p facing n to the flame: numerical integration over the flame's side (an oblique
// cylinder whose horizontal sections are its pool displaced downwind) and its top; the flame is convex, so every
// element facing p is seen. Detail 0 picks a resolution by distance.
DC_API double viewFactor(const PoolFire& f, const Eigen::Vector3d& p, const Eigen::Vector3d& n, int detail = 0);
// Closed forms for a vertical cylinder H high and R in radius, to a target at ground level X from its axis facing it
// (Mudan 1984, SFPE Handbook): a vertical target, a horizontal one. Used to check viewFactor().
DC_API double cylinderViewFactorVertical(double H, double R, double X);
DC_API double cylinderViewFactorHorizontal(double H, double R, double X);
// Radiation from the flame arriving at a small surface (W/m^2): emissive power x view factor x transmissivity.
DC_API double flameIrradiance(const PoolFire& f, const Eigen::Vector3d& p, const Eigen::Vector3d& n,
                              double relHumidity = 0.7);
DC_API bool insideFlame(const PoolFire& f, const Eigen::Vector3d& p);
// EN 1991-1-2 Annex C (C.2): gas temperature on a fire's axis z m above its source, C, at most 900:
// 20 + 0.25 Qc^(2/3) (z - z0)^(-5/3), Qc = 0.8 Q (W), z0 = -1.02 D + 0.00524 Q^(2/5).
DC_API double plumeTemperatureC(double hrrW, double D, double z);

// Exposure of a long member's section at p (its axis and local y given; outline `depth` along local y, `width` along
// local z), from every fire: flame radiation averaged over the outline (each face takes what faces it: the projected
// width toward each flame element over the perimeter), plus the ambient's for what the flames leave; inside a flame
// or its plume, the Annex C gas temperature and its radiation, with hc 50 in the flame (EN 1991-1-2 3.2.3: a
// hydrocarbon fire) and 25 in the plume above it.
DC_API HeatExposure sectionExposure(const PoolFire* fires, int count, const Eigen::Vector3d& p,
                                    const Eigen::Vector3d& axis, const Eigen::Vector3d& localY, double depth,
                                    double width, double ambientK = kAmbient, double relHumidity = 0.7);
// The worst of `samples` points along a member from a to b (lumped member temperatures follow the hottest part, as
// EN 1993-1-2 does for localised fires).
DC_API HeatExposure memberExposure(const PoolFire* fires, int count, const Eigen::Vector3d& a, const Eigen::Vector3d& b,
                                   const Eigen::Vector3d& localY, double depth, double width, int samples = 0,
                                   double ambientK = kAmbient, double relHumidity = 0.7);
// A small surface facing n (a tank's wall, the player): flame radiation plus ambient; inside a flame, Annex C.
DC_API HeatExposure surfaceExposure(const PoolFire* fires, int count, const Eigen::Vector3d& p,
                                    const Eigen::Vector3d& n, double ambientK = kAmbient, double relHumidity = 0.7);

}  // namespace dc::fuel
