// Compartment fires as zone models (game physics for Destructinator's burning buildings).
//
// Each compartment holds a hot upper layer of smoke over cooler air (two zones) until EN 1991-1-2 Annex D's
// conditions for one well-mixed zone: the layer above 500 C, the layer filling 80 % of the height, or flashover.
// Gas moves through openings under the pressure differences that buoyancy and expansion set up: Bernoulli across
// each opening, integrated over its height through both sides' layers, with every involved compartment's floor
// pressure solved together each step (Newton), as in CFAST (Peacock et al., NIST TN 1889) and OZone (Cadorin and
// Franssen, Fire Safety Journal 38, 2003). Fuel by occupancy from EN 1991-1-2 Annex E: t-squared growth, a maximum
// heat release rate per floor area, decay from 70 % burnt. Burning needs oxygen (13.1 MJ per kg, Huggett 1980): the
// fuel the incoming air can't burn leaves with the smoke and burns where it meets air, outside the building as
// flames from the windows, sized by EN 1991-1-2 Annex B. After flashover the fuel's burning rate is capped by Law's
// correlation for ventilation-controlled fires (Annex B, B.4.1).
//
// Fire spreads to a compartment when its fuel's surface (thick wood) reaches its piloted ignition temperature,
// heated by its own smoke layer (flashover; smoke and burning gas coming in through openings and failed floors) and by
// flames radiating in through an opening: a burning neighbour, a hole in the floor, or the flames out of the window
// below once this window's glass has fallen out.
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
    double heatOfCombustion = 17.5e6;  // J per kg of fuel gas: wood's (E.3)
    double sootYield = 0.03;           // kg of soot per kg of fuel
};
DC_API FuelSpec fuelFor(Occupancy use);

enum class VentKind : std::uint8_t { Open, Window, Door };
constexpr int kOutside = -1;

struct VentSpec {
    int a = 0, b = kOutside;         // the compartments it joins: b may be the outside
    VentKind kind = VentKind::Open;
    double width = 1, sill = 0, soffit = 2;  // m; sill and soffit as absolute heights
    double x = 0, y = 0;             // centre in plan, m
    double nx = 1, ny = 0;           // normal in plan, from a towards b
    double paneThickness = 0.006;    // Window: a single float pane, there until it falls out
    double leafThickness = 0.006;    // Door: timber to char through (6 mm: a hollow-core leaf's faces)
};

struct CompartmentSpec {
    double x0 = 0, y0 = 0, z0 = 0, x1 = 4, y1 = 4, z1 = 3;  // the box, m (z up)
    FuelSpec fuel;
    SolidSpec ceiling, floor, walls;  // the ceiling's profile is also the slab above heated from below
    double wallArea = -1;             // m^2 of solid wall; below zero, the whole perimeter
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
    double extinction = 0;     // 1/m in the smoke layer, from soot (8.7 m^2/g, Mulholland and Croarkin 2000)
    double emissivity = 0;     // of the smoke layer
    double pressure = 0;       // Pa at floor level over the outside at that height
    double burnt = 0;          // share of the fire load given off
    double ignitionTime = -1;  // s of fire time
    double targetT = kAmbient; // the fuel's surface, K
    double fireX = 0, fireY = 0;  // where it started, m
};

struct VentState {
    bool open = false;
    double outflow = 0, inflow = 0;  // kg/s from a to b, and from b to a
    double neutralPlane = 0;         // m, absolute height at which the flow turns round
    double flameHrr = 0;             // W burning beyond the opening on b's side: flames out of a window
    double flameLength = 0;          // m above the soffit, EN 1991-1-2 B.4.1 (outside only)
    double flameT = kAmbient;        // K at the opening, theta_w (outside only)
    double paneT = kAmbient;         // Window: the glass, K
};

class DC_API ZoneFire {
public:
    int addCompartment(const CompartmentSpec& s);
    int addVent(const VentSpec& v);
    int addHole(int below, int above, double area, double x, double y);  // a failed floor between two compartments
    void setHoleArea(int h, double area);

    void ignite(int c, double x, double y);  // a fire starting at a point of compartment c, growing as t^2
    void step(double dt);                    // dt seconds of fire time

    int compartmentCount() const { return static_cast<int>(comps_.size()); }
    int ventCount() const { return static_cast<int>(vents_.size()); }
    const CompartmentSpec& spec(int c) const { return comps_[c].s; }
    const VentSpec& ventSpec(int v) const { return vents_[v].s; }
    bool isLeak(int v) const { return vents_[v].leak; }
    const CompartmentState& state(int c) const { return comps_[c].out; }
    const VentState& vent(int v) const { return vents_[v].out; }
    double time() const { return time_; }
    bool active() const { return started_; }

    // Exposures for members and slabs, W/m^2 and K. At the ceiling: beams and the slab's underside. Over the
    // height: columns and walls. Local: EN 1991-1-2 Annex C's localised fire at a point while the fire is still
    // growing (Heskestad's plume, Hasemi's flames under the ceiling), else ambient.
    Exposure ceilingExposure(int c) const { return comps_[c].ceilExp; }
    Exposure heightExposure(int c) const { return comps_[c].wallExp; }
    Exposure localExposure(int c, double x, double y, double z) const;
    const ThermalProfile& ceilingProfile(int c) const { return comps_[c].ceiling; }

    // Tallies for tests: J of fuel gas given off, burnt inside, burnt beyond openings (into other compartments or
    // outside), and left unburnt (outside or still in the smoke). Inflow of air, kg/s, into c from outside.
    struct Tally { double given = 0, inside = 0, outside = 0, unburnt = 0; };
    Tally tally() const;
    double airIn(int c) const;
    int lastIterations() const { return iterations_; }

private:
    struct Gas { double m = 0, T = kAmbient, o2 = 0, fuel = 0, soot = 0; };
    struct Comp {
        CompartmentSpec s;
        double area = 0, height = 0, volume = 0, perimeter = 0, wallArea = 0, total = 0;
        Gas up, lo;
        bool oneZone = false, involved = false;
        FirePhase phase = FirePhase::None;
        double fireX = 0, fireY = 0, ignitedAt = -1, burnt = 0, p70 = 0, t70 = 0, decayTime = 0;
        double pyro = 0, fuelRate = 0, plume = 0, flameH = 0, qNet = 0, qRad = 0, hrr = 0, P = 0, hI = 0;
        double ext = 0, extX = 0, extY = 0;  // flames radiating in on the fuel, W/m^2, and from where
        double eps = 0, burntInside = 0, qGas = 0, extBest = 0;
        ThermalProfile ceiling, floor, walls, target, near;  // the fuel: all of it (flashover), and by the openings
        Exposure ceilExp, wallExp;
        std::vector<int> vents, holes;
        CompartmentState out;
    };
    struct Vent {
        VentSpec s;
        bool leak = false, broken = false, failed = false;
        int above = -1;
        double paneT = kAmbient, flameFuel = 0;
        ThermalProfile leaf;
        VentState out;
    };
    struct Hole { int below = 0, above = 0; double area = 0, x = 0, y = 0; };

    void substep(double h);
    void sources(double h);
    void solvePressures();
    struct Trips { std::vector<int> r, c; std::vector<double> v; };
    void residual(const std::vector<double>& P, std::vector<double>& F, Trips* J, std::vector<double>* scale) const;
    void transport(double h);
    void burnLayers(double h, const std::vector<char>& pilot);
    void boundaries(double h);
    void normalise();
    void openings(double h);
    void phases(double h);
    void publish();
    void startFire(Comp& c, bool developed, double x, double y);
    void mergeZones(Comp& c);
    double openFraction(const Vent& v) const;
    double lawCap(const Comp& c) const;
    void linkFacade();

    std::vector<Comp> comps_;
    std::vector<Vent> vents_;
    std::vector<Hole> holes_;
    std::vector<int> active_, index_;
    std::vector<Exposure> outsideExp_;  // per vent: what its outer face sees (flames from the window below)
    std::vector<double> flameRad_;      // per vent: those flames' radiation, W/m^2
    double time_ = 0, outsideFuel_ = 0, outsideBurnt_ = 0, beyondBurnt_ = 0;
    bool started_ = false, facadeLinked_ = false;
    int iterations_ = 0;
};

}  // namespace dc::fire
