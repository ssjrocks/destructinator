// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Compartment fires as zone models (game physics for Destructinator's burning buildings).
//
// Each compartment holds a hot upper layer of smoke over cooler air (two zones) until EN 1991-1-2 Annex D's
// conditions for one well-mixed zone: the layer past 500 C (flashover, when the compartment's own fire made it) or
// filling 80 % of the height. Gas moves through openings under the pressure differences that buoyancy and expansion
// set up: Bernoulli across each opening, integrated over its height through both sides' layers, with all the
// compartments' floor pressures solved together each step (Newton) so that each one's gas keeps its volume, as in
// CFAST (Peacock et al., NIST TN 1889) and OZone (Cadorin and Franssen, Fire Safety Journal 38, 2003). Fuel by
// occupancy from EN 1991-1-2 Annex E: t-squared growth, a most heat release per floor area, decay from 70 % burnt.
// A growing fire's plume draws air from the lower layer (Heskestad). Burning needs oxygen, 13.1 MJ per kg (Huggett
// 1980): fuel the air can't burn rides out with the smoke and burns where it meets air, in the next compartment or
// outside the window as flames sized by EN 1991-1-2 Annex B. After flashover the fuel's burning rate is capped by
// Law's correlation for ventilation-controlled fires (Annex B).
//
// Fire spreads to a compartment when its fuel's surface (thick wood) reaches piloted ignition, heated by its own
// smoke layer (flashover by hot gas from next door), or by flames radiating in through an opening: a burning
// neighbour, a hole in the floor, or the flames out of the window below once this window's glass has fallen out.
#pragma once

#include "Core/Api.h"
#include "Fire/FireCurves.h"
#include "Fire/MemberHeating.h"

#include <cstdint>
#include <vector>

namespace dc::fire {

enum class Occupancy : std::uint8_t { Dwelling, Hospital, Hotel, Library, Office, Classroom, Shopping, Theatre, Transport };

struct FuelSpec {
    double loadDensity = 420e6;        // J per m^2 of floor (EN 1991-1-2 Table E.4, average)
    double growthTime = 300.0;         // t_alpha: s for the fire to reach 1 MW (Table E.5)
    double rhrf = 250e3;               // W/m^2: the most a burning floor gives off (Table E.5)
    double combustionFactor = 0.8;     // m: the share of the fire load that burns (E.3)
    double heatOfCombustion = 17.5e6;  // J per kg of fuel gas, wood's (E.3)
    double sootYield = 0.03;           // kg of soot per kg of fuel burnt
    double fireArea = 0;               // m^2 the fire can cover before flashover (one item: a sofa, a car); 0: all
};
DC_API FuelSpec fuelFor(Occupancy use);

enum class VentKind : std::uint8_t { Open, Window, Door };
constexpr int kOutside = -1;

struct VentSpec {
    int a = 0, b = kOutside;         // the compartments it joins: b may be the outside
    VentKind kind = VentKind::Open;  // Open: always; Window: until its glass falls out; Door: shut until burnt through
    double width = 1, sill = 0, soffit = 2;  // m; sill and soffit as absolute heights
    double x = 0, y = 0;             // centre in plan, m
    double nx = 1, ny = 0;           // normal in plan, from a towards b
    double paneThickness = 0.006;    // Window: a single float pane
    double leafThickness = 0.006;    // Door: timber to char through (6 mm: a hollow-core leaf's faces)
    // Open: the fuel runs on through it at floor level (open plan between bays), so the flames spread across it.
    // Otherwise (a doorway) the room beyond is lit only by heat: its fuel ignited by the smoke or the flames.
    bool continuousFuel = false;
};

struct CompartmentSpec {
    double x0 = 0, y0 = 0, z0 = 0, x1 = 4, y1 = 4, z1 = 3;  // the box, m (z up)
    FuelSpec fuel;
    SolidSpec ceiling, floor, walls;  // the ceiling's profile is also the slab above, heated from below
    double wallArea = -1;             // m^2 of solid wall; below zero, the perimeter less the openings
    double leakage = 2e-4;            // m^2 of leaks per m^2 of wall (NFPA 92's average construction)
};

enum class FirePhase : std::uint8_t { None, Growing, Developed, Decay, Out };

// Per compartment, for effects (docs/fire.md) and members.
struct CompartmentState {
    FirePhase phase = FirePhase::None;
    bool oneZone = false;
    double hrr = 0;            // W burning inside
    double pyrolysis = 0;      // W of fuel gas given off
    double upperT = kAmbient;  // K: the smoke layer (the one zone)
    double lowerT = kAmbient;  // K
    double layerHeight = 0;    // m above the floor: the smoke layer's underside, 0 when one zone
    double upperO2 = 0.21;     // volume fraction in the smoke layer
    double lowerO2 = 0.21;     // and under it
    double extinction = 0;     // 1/m in the smoke layer, from soot (8.7 m^2/g, Mulholland and Croarkin 2000)
    double emissivity = 0;     // of the smoke layer
    double pressure = 0;       // Pa at floor level over the outside at that height
    double burnt = 0;          // share of the fire load given off
    double ignitionTime = -1;  // s of fire time
    double targetT = kAmbient; // the fuel's surface (the hotter of the room's and that by the openings), K
    double fireX = 0, fireY = 0;  // where it started, m
};

struct VentState {
    bool open = false;
    double outflow = 0, inflow = 0;  // kg/s from a to b, and from b to a
    double neutralPlane = 0;         // m, absolute height at which the flow turns round
    double flameHrr = 0;             // W burning outside the opening: flames out of a window
    double flameLength = 0;          // m above the soffit (EN 1991-1-2 B.4.1, no forced draught)
    double flameOut = 0;             // m from the facade to the flame's axis (B.4.1's L_H, a wall above the window)
    double flameDepth = 0;           // m from its near side to its far one (2/3 of the window's height); as wide as the window
    double flameT = kAmbient;        // K at the opening, theta_w
    double paneT = kAmbient;         // Window: the glass, K
};

class DC_API ZoneFire {
public:
    int addCompartment(const CompartmentSpec& s);
    int addVent(const VentSpec& v);
    int addHole(int below, int above, double area, double x, double y);  // a failed floor between two compartments
    void setHoleArea(int h, double area);
    void setVentOpen(int v, bool open);  // a window blown in, a door opened or shut
    // A fire outside the building on the outer face of vent v (a pool, a burning car, a fireball): held until set
    // again (ambientExposure() to clear). It heats the glass or the door; once the opening is open, its radiation
    // reaches the fuel just inside, and where its flames reach the opening (gas at 500 C or more) they light it.
    void setOutsideFire(int v, const Exposure& e);

    void ignite(int c, double x, double y);  // a fire starting at a point of compartment c, growing as t^2
    void step(double dt);                    // dt seconds of fire time

    int compartmentCount() const { return static_cast<int>(comps_.size()); }
    int ventCount() const { return static_cast<int>(vents_.size()); }
    const CompartmentSpec& spec(int c) const { return comps_[c].s; }
    const VentSpec& ventSpec(int v) const { return vents_[v].s; }
    bool isLeak(int v) const { return vents_[v].leak; }
    const CompartmentState& state(int c) const { return comps_[c].out; }
    const VentState& vent(int v) const { return vents_[v].out; }  // as of the last step
    bool ventOpen(int v) const { return vents_[v].open; }          // now, set since included
    bool alight(int c) const { return comps_[c].phase != FirePhase::None; }  // now, lit since included
    double time() const { return time_; }
    bool active() const { return started_; }

    // Exposures for members and slabs. At the ceiling: beams and the slab's underside. Over the height: columns and
    // walls. Local: EN 1991-1-2 Annex C's localised fire while the fire is still growing in two zones (Heskestad's
    // plume, Hasemi's flame under the ceiling, the flame's radiation), else the surroundings; combine() it with
    // the others.
    Exposure ceilingExposure(int c) const { return comps_[c].upExp; }
    Exposure heightExposure(int c) const { return comps_[c].wallExp; }
    Exposure localExposure(int c, double x, double y, double z) const;
    const ThermalProfile& ceilingProfile(int c) const { return comps_[c].ceiling; }

    // Tallies for tests, J: fuel gas given off, burnt in compartments, burnt outside the building, and unburnt
    // (in the smoke, or gone out cold). Air in, kg/s, into c from outside.
    struct Tally { double given = 0, inside = 0, outside = 0, unburnt = 0; };
    Tally tally() const;
    double airIn(int c) const;
    int lastIterations() const { return iterations_; }

private:
    struct Gas { double m = 0, T = kAmbient, o2 = 0, fuel = 0, soot = 0; };  // kg, K, kg, J to burn, kg
    struct Comp {
        CompartmentSpec s;
        double area = 0, height = 0, volume = 0, perimeter = 0, wallArea = 0, total = 0, load = 0;
        Gas up, lo;  // one zone: all in up
        bool oneZone = false, leak = false, flashed = false, pilot = false;
        FirePhase phase = FirePhase::None;
        double fireX = 0, fireY = 0, ignitedAt = -1, age = 0, burnt = 0, p70 = 0, t70 = 0, decayTime = 0;
        double pyro = 0, fuelRate = 0, qRad = 0, qGas = 0, heat = 0, hrr = 0, P = 0, hI = 0, eps = 0;
        double ext = 0, extX = 0, extY = 0, extGas = 0;  // flames through openings on the fuel there: W/m^2, where, gas K
        ThermalProfile ceiling, floor, walls, target, near;  // the fuel: all over, and by the openings
        Exposure upExp, loExp, wallExp;
        std::vector<int> vents, holes;
        CompartmentState out;
    };
    struct Vent {
        VentSpec s;
        bool leak = false, open = false;
        int above = -1;  // the window over this one, up the facade
        double paneT = kAmbient, flameNow = 0, flameHrr = 0, flameQ = 0, flameLL = 0, flameLf = 0, flameEps = 0;
        double flameTw = kAmbient, mab = 0, mba = 0, neutral = 0;
        ThermalProfile leaf;
        Exposure outside;   // on its outer face: the surroundings, or the flames from the window below
        Exposure external;  // a fire outside the building, as last set
        VentState out;
    };
    struct Hole { int below = 0, above = 0; double area = 0, x = 0, y = 0, mUp = 0, mDown = 0; };
    struct Slab { double zb, zt, ra, rb, h0, slope; bool aUp, bUp; };
    struct Trips { std::vector<int> r, c; std::vector<double> v; };
    struct Move { int from, fromLayer, to, vent; double rate; };  // fromLayer -1: the outside

    static Gas& layer(Comp& c, int upper) { return upper ? c.up : c.lo; }
    static const Gas& layer(const Comp& c, int upper) { return upper ? c.up : c.lo; }
    static int topLayer(const Comp& c) { return c.oneZone || c.up.m > 0 ? 1 : 0; }
    static int bottomLayer(const Comp& c) { return !c.oneZone && c.lo.m > 0 ? 0 : 1; }
    static bool burning(const Comp& c);
    void prepare();
    void substep(double h);
    void sources(double h);
    void cacheSlabs();
    void solvePressures();
    double head(const Comp& c, double z) const;
    double holeHead(const Hole& o) const;
    void residual(const std::vector<double>& P, std::vector<double>& F, Trips* J, std::vector<double>* scale) const;
    void transport(double h);
    void burnLayers(double h);
    void boundaries(double h);
    void normalise();
    void openings(double h);
    void litThrough(int from, int to, double w, double hgt, double x, double y);
    Exposure sideExposure(int c, const Vent& v) const;
    void phases();
    void publish();
    void startFire(Comp& c, bool developed, double x, double y);
    double lawCap(const Comp& c) const;

    std::vector<Comp> comps_;
    std::vector<Vent> vents_;
    std::vector<Hole> holes_;
    std::vector<Move> moves_;
    std::vector<Slab> slab_;
    std::vector<int> slabStart_, slabCount_;
    std::vector<double> P_, F_, scale_, Ptry_, Ftry_, outRate_;
    Trips J_;
    double time_ = 0, given_ = 0, inside_ = 0, outsideBurnt_ = 0, lostUnburnt_ = 0;
    bool started_ = false, dirty_ = true;
    int iterations_ = 0;
};

}  // namespace dc::fire
