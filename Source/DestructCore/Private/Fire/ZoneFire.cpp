// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Compartment zone fires (game physics for Destructinator): see ZoneFire.h.
#include "Fire/ZoneFire.h"

#include "DcEigenSparse.h"
#include "Fire/FireMaterials.h"

#include <algorithm>
#include <cmath>

namespace dc::fire {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kG = 9.81;
constexpr double kCp = 1005.0;      // J/kg K: air, and smoke (as CFAST takes it)
constexpr double kRgas = 287.05;    // J/kg K
constexpr double kP0 = 101325.0;    // Pa
constexpr double kRhoAmb = kP0 / (kRgas * kAmbient);
constexpr double kYO2 = 0.2315;     // O2's share of air by mass
constexpr double kHO2 = 13.1e6;     // J per kg of O2 burnt, nearly the same for all fuels (Huggett 1980)
constexpr double kCd = 0.7;         // discharge coefficient of an opening
constexpr double kChiR = 0.3;       // share of a flame's heat that it radiates (Heskestad's convective share, 0.7)
constexpr double kExtinction = 8700.0;   // m^2 per kg of soot (Mulholland and Croarkin 2000)
constexpr double kSootDensity = 1800.0;  // kg/m^3
constexpr double kFuelT = 600.0;    // K: pyrolysis gases leave the fuel at about this
constexpr double kX0 = 1e-4;        // Pa: the flow law turns linear below this, keeping the pressure solve smooth
constexpr double kHMax = 0.5;       // s: the longest substep
constexpr double kOneZone = 273.15 + 500.0;   // EN 1991-1-2 D.2: one zone once the upper layer is past 500 C
constexpr double kFlameGas = 273.15 + 600.0;  // smoke this hot burns where it meets air, with no flame to light it
constexpr double kPiloted = 273.15 + 350.0;   // wood's surface at piloted ignition (Babrauskas, Ignition Handbook)
constexpr double kUnpiloted = 273.15 + 500.0; // and with no flame near
constexpr double kGlassRhoC = 2500.0 * 840.0; // J/m^3 K, soda-lime float glass
constexpr double kGlassEps = 0.9;
// Float glass cracks once its heated part is about 60-80 K hotter than the edge the frame shades (Pagni and Joshi;
// Skelly, Roby and Beyler); a cracked single pane fell out with the gas against it at 450-600 C (Hassani, Shields
// and Silcock 1994/95), or once the glass itself is near softening, heated by flames nearby.
constexpr double kGlassCrack = 70.0;
constexpr double kGlassOut = 273.15 + 500.0;
constexpr double kGlassHot = 273.15 + 450.0;
constexpr double kMaxT = 2273.15;   // K: a cap against round-off in near-empty layers

double sq(double x) { return x * x; }
double pow4(double x) { return sq(sq(x)); }
double rho(double T) { return kP0 / (kRgas * T); }
double o2Share(double o2, double m) { return m > 0 ? o2 / m : kYO2; }

// The lower oxygen limit of flames in gas at T, by mass: 12 % by volume at 20 C (CFAST takes 15 %), falling as the
// gas is hotter (a flame needs its own temperature: Beyler's critical flame temperature) to nothing at 1000 K, as
// fully involved compartments burn their oxygen nearly to the end.
double o2Limit(double T) { return 0.1324 * std::clamp((1000.0 - T) / (1000.0 - kAmbient), 0.0, 1.0); }
// Oxygen a flame can use in gas holding o2 kg of it in m kg at T: all of it above the limit, none below, smoothed
// over 3 % by mass.
double usableO2(double o2, double m, double T) {
    if (m <= 0 || o2 <= 0) return 0;
    return o2 * std::clamp((o2 / m - o2Limit(T)) / 0.03, 0.0, 1.0);
}

// Convection from a compartment's gas to its surfaces: about 10 W/m^2 K in cool gas, 35 (EN 1991-1-2 3.3.1.1's for
// natural fires and zone models) once it is past 500 C.
double hcOf(double T) { return 10.0 + 25.0 * std::clamp((T - kAmbient) / 480.0, 0.0, 1.0); }

// The view factor from a small surface facing a w x h rectangle, at d on its axis.
double viewFactor(double w, double h, double d) {
    const double X = 0.5 * w / d, Y = 0.5 * h / d;
    const double ax = std::sqrt(1 + X * X), ay = std::sqrt(1 + Y * Y);
    return (2.0 / kPi) * (X / ax * std::atan(Y / ax) + Y / ay * std::atan(X / ay));
}

Exposure blend(const Exposure& a, const Exposure& b, double f) {  // f of a, the rest of b
    Exposure e;
    e.hc = f * a.hc + (1 - f) * b.hc;
    e.gasT = e.hc > 0 ? (f * a.hc * a.gasT + (1 - f) * b.hc * b.gasT) / e.hc : kAmbient;
    e.qInc = f * a.qInc + (1 - f) * b.qInc;
    return e;
}

// psi(x): the square root, linear below kX0, and its slope.
double psi(double x) { return x >= kX0 ? std::sqrt(x) : x / std::sqrt(kX0); }
double dpsi(double x) { return x >= kX0 ? 0.5 / std::sqrt(x) : 1.0 / std::sqrt(kX0); }

// Over s in [0, L] of a pressure difference x = A + B s: the integrals of psi(x) where x > 0 (ip) and of psi(-x)
// where x < 0 (in), and of their slopes (dp, dn). Exact, piece by piece between the kinks.
struct Flow { double ip = 0, in = 0, dp = 0, dn = 0; };
// A few cut points in order (std::sort on a small local array sets off GCC's -Warray-bounds).
void sortFew(double* v, int n) {
    for (int i = 1; i < n; ++i)
        for (int j = i; j > 0 && v[j] < v[j - 1]; --j) std::swap(v[j], v[j - 1]);
}

void slabFlow(double A, double B, double L, Flow& f) {
    if (L <= 0) return;
    double cut[5];
    int n = 0;
    cut[n++] = 0;
    if (std::abs(B) > 1e-12) {
        for (double c : {-kX0, 0.0, kX0}) {
            const double s = (c - A) / B;
            if (s > 0 && s < L) cut[n++] = s;
        }
    }
    cut[n++] = L;
    sortFew(cut, n);
    const double r0 = std::sqrt(kX0);
    for (int k = 0; k + 1 < n; ++k) {
        const double ds = cut[k + 1] - cut[k];
        if (ds <= 0) continue;
        const double x1 = A + B * cut[k], x2 = A + B * cut[k + 1], xm = 0.5 * (x1 + x2);
        const double a = std::abs(x1), b = std::abs(x2);
        double mean, dmean;
        if (std::abs(xm) >= kX0) {
            const double ra = std::sqrt(a), rb = std::sqrt(b);
            mean = (2.0 / 3.0) * (a + ra * rb + b) / (ra + rb);
            dmean = 1.0 / (ra + rb);
        } else {
            mean = 0.5 * (a + b) / r0;
            dmean = 1.0 / r0;
        }
        if (xm > 0) {
            f.ip += mean * ds;
            f.dp += dmean * ds;
        } else {
            f.in += mean * ds;
            f.dn += dmean * ds;
        }
    }
}

template <class G> G takeFrom(G& g, double dm) {
    G p;
    p.T = g.T;
    if (g.m <= 0 || dm <= 0) return p;
    dm = std::min(dm, g.m);
    const double f = dm / g.m;
    p.m = dm;
    p.o2 = g.o2 * f;
    p.fuel = g.fuel * f;
    p.soot = g.soot * f;
    g.m -= dm;
    g.o2 -= p.o2;
    g.fuel -= p.fuel;
    g.soot -= p.soot;
    if (g.m < 1e-12) g = G{0, g.T, 0, 0, 0};
    return p;
}
template <class G> void addTo(G& g, const G& p) {
    if (p.m <= 0) return;
    const double m = g.m + p.m;
    g.T = (g.m * g.T + p.m * p.T) / m;
    g.m = m;
    g.o2 += p.o2;
    g.fuel += p.fuel;
    g.soot += p.soot;
}
// Gas coming in goes to the layer it is nearer in temperature (it rises into the smoke if it's hot).
template <class C, class G> int intoLayer(const C& c, const G& p) {
    if (c.oneZone) return 1;
    if (c.up.m <= 1e-9) return p.T > c.lo.T + 1.0 ? 1 : 0;
    if (c.lo.m <= 1e-9) return p.T < c.up.T - 1.0 ? 0 : 1;
    return p.T > 0.5 * (c.lo.T + c.up.T) ? 1 : 0;
}

}  // namespace

FuelSpec fuelFor(Occupancy use) {
    // EN 1991-1-2 Table E.4 (average fire load density, MJ/m^2) and Table E.5 (growth rate: slow 600 s, medium
    // 300 s, fast 150 s; RHRf, kW/m^2).
    struct Row { double q, ta, rhrf; };
    static const Row rows[] = {
        {780, 300, 250},   // dwelling
        {230, 300, 250},   // hospital (room)
        {310, 300, 250},   // hotel (room)
        {1500, 150, 500},  // library
        {420, 300, 250},   // office
        {285, 300, 250},   // classroom of a school
        {600, 150, 250},   // shopping centre
        {300, 150, 500},   // theatre (cinema)
        {100, 600, 250},   // transport (public space)
    };
    const Row& r = rows[static_cast<int>(use)];
    FuelSpec f;
    f.loadDensity = r.q * 1e6;
    f.growthTime = r.ta;
    f.rhrf = r.rhrf * 1e3;
    return f;
}

bool ZoneFire::burning(const Comp& c) {
    return c.phase == FirePhase::Growing || c.phase == FirePhase::Developed || c.phase == FirePhase::Decay;
}

int ZoneFire::addCompartment(const CompartmentSpec& s) {
    Comp c;
    c.s = s;
    const double lx = s.x1 - s.x0, ly = s.y1 - s.y0;
    c.area = lx * ly;
    c.height = s.z1 - s.z0;
    c.volume = c.area * c.height;
    c.perimeter = 2 * (lx + ly);
    c.total = 2 * c.area + c.perimeter * c.height;
    c.load = s.fuel.loadDensity * s.fuel.combustionFactor * c.area;
    c.lo.m = kRhoAmb * c.volume;
    c.lo.o2 = kYO2 * c.lo.m;
    c.hI = c.height;
    c.ceiling = ThermalProfile(s.ceiling);
    c.floor = ThermalProfile(s.floor);
    c.walls = ThermalProfile(s.walls);
    // The fuel: thick softwood (furniture, boards), its surface heated by what it sees.
    SolidSpec wood;
    wood.kind = SolidKind::Timber;
    wood.thickness = 0.05;
    wood.dx = 0.002;
    wood.density = 450;
    wood.moisture = 0.12;
    wood.emissivity = kTimberEmissivity;
    c.target = ThermalProfile(wood);
    c.near = ThermalProfile(wood);
    c.upExp = c.loExp = c.wallExp = ambientExposure();
    c.fireX = 0.5 * (s.x0 + s.x1);
    c.fireY = 0.5 * (s.y0 + s.y1);
    comps_.push_back(std::move(c));
    dirty_ = true;
    return static_cast<int>(comps_.size()) - 1;
}

int ZoneFire::addVent(const VentSpec& in) {
    Vent v;
    v.s = in;
    if (v.s.a < 0) {
        std::swap(v.s.a, v.s.b);
        v.s.nx = -v.s.nx;
        v.s.ny = -v.s.ny;
    }
    v.open = v.s.kind == VentKind::Open;
    if (v.s.kind == VentKind::Door) {
        SolidSpec leaf;
        leaf.kind = SolidKind::Timber;
        leaf.thickness = v.s.leafThickness;
        leaf.dx = v.s.leafThickness / 8;
        leaf.density = 450;
        leaf.moisture = 0.12;
        leaf.backToAir = true;
        leaf.emissivity = kTimberEmissivity;
        v.leaf = ThermalProfile(leaf);
    }
    v.outside = v.external = ambientExposure();
    const int i = static_cast<int>(vents_.size());
    comps_[v.s.a].vents.push_back(i);
    if (v.s.b >= 0) comps_[v.s.b].vents.push_back(i);
    vents_.push_back(std::move(v));
    dirty_ = true;
    return i;
}

int ZoneFire::addHole(int below, int above, double area, double x, double y) {
    const int i = static_cast<int>(holes_.size());
    holes_.push_back({below, above, area, x, y, 0, 0});
    comps_[below].holes.push_back(i);
    comps_[above].holes.push_back(i);
    return i;
}

void ZoneFire::setHoleArea(int h, double area) { holes_[h].area = std::max(0.0, area); }
void ZoneFire::setVentOpen(int v, bool open) { vents_[v].open = open; }

void ZoneFire::setOutsideFire(int v, const Exposure& e) {
    vents_[v].external = e;
    // Heat on the building from outside: the model runs from now on, though nothing inside is alight.
    if (e.qInc > kSigma * pow4(kAmbient) + 1.0 || e.gasT > kAmbient + 1.0) started_ = true;
}

void ZoneFire::ignite(int c, double x, double y) {
    if (comps_[c].phase == FirePhase::None) startFire(comps_[c], false, x, y);
}

void ZoneFire::startFire(Comp& c, bool developed, double x, double y) {
    c.phase = developed ? FirePhase::Developed : FirePhase::Growing;
    c.ignitedAt = time_;
    c.age = 0;
    c.fireX = x;
    c.fireY = y;
    started_ = true;
}

void ZoneFire::prepare() {
    if (!dirty_) return;
    // Leaks through each compartment's walls, as a full-height slot to the outside.
    const int n = compartmentCount();
    for (int i = 0; i < n; ++i) {
        Comp& c = comps_[i];
        double open = 0;
        for (int v : c.vents)
            if (!vents_[v].leak) open += vents_[v].s.width * std::max(0.0, vents_[v].s.soffit - vents_[v].s.sill);
        c.wallArea = c.s.wallArea >= 0 ? c.s.wallArea : std::max(0.0, c.perimeter * c.height - open);
        if (c.leak) continue;
        c.leak = true;
        VentSpec l;
        l.a = i;
        l.b = kOutside;
        l.kind = VentKind::Open;
        l.sill = c.s.z0;
        l.soffit = c.s.z1;
        l.width = std::max(c.s.leakage * c.wallArea, 1e-3) / c.height;
        l.x = c.fireX;
        l.y = c.fireY;
        vents_[addVent(l)].leak = true;
    }
    // The window over each window, up the same facade: the lowest one above it, in line and in the same plane.
    const int nv = ventCount();
    for (int i = 0; i < nv; ++i) {
        Vent& v = vents_[i];
        v.above = -1;
        if (v.leak || v.s.b != kOutside) continue;
        double best = 1e9;
        for (int j = 0; j < nv; ++j) {
            const Vent& u = vents_[j];
            if (j == i || u.leak || u.s.b != kOutside || u.s.a == v.s.a) continue;
            if (u.s.nx * v.s.nx + u.s.ny * v.s.ny < 0.9) continue;
            const double dx = u.s.x - v.s.x, dy = u.s.y - v.s.y;
            const double along = std::abs(-v.s.ny * dx + v.s.nx * dy), across = std::abs(v.s.nx * dx + v.s.ny * dy);
            if (across > 0.5 || along > 0.5 * std::max(u.s.width, v.s.width)) continue;
            const double rise = u.s.sill - v.s.soffit;
            if (rise < 0 || rise >= best) continue;
            best = rise;
            v.above = j;
        }
    }
    dirty_ = false;
}

void ZoneFire::step(double dt) {
    if (!started_ || dt <= 0) return;
    prepare();
    const int n = std::max(1, static_cast<int>(std::ceil(dt / kHMax - 1e-9)));
    for (int i = 0; i < n; ++i) substep(dt / n);
    publish();
}

void ZoneFire::substep(double h) {
    sources(h);
    cacheSlabs();
    solvePressures();
    transport(h);
    burnLayers(h);
    boundaries(h);
    normalise();
    openings(h);
    phases();
    time_ += h;
}

// EN 1991-1-2 Annex B: Law's burning rate of a ventilation-controlled fire, Q = 3.15 (1 - e^(-0.036/O)) Av
// (heq/(D/W))^0.5 MW, over every opening the compartment breathes through (to the outside and to the next
// compartment), W being the width of the wall with the most opening.
double ZoneFire::lawCap(const Comp& c) const {
    double av = 0, avh = 0, ax = 0, ay = 0;
    for (int vi : c.vents) {
        const Vent& v = vents_[vi];
        if (!v.open) continue;
        const double hgt = std::max(0.0, std::min(v.s.soffit, c.s.z1) - std::max(v.s.sill, c.s.z0));
        const double a = v.s.width * hgt;
        av += a;
        avh += a * hgt;
        (std::abs(v.s.nx) > std::abs(v.s.ny) ? ax : ay) += a;
    }
    if (av <= 0) return 0;
    const double heq = avh / av;
    const double lx = c.s.x1 - c.s.x0, ly = c.s.y1 - c.s.y0;
    const double W = ax >= ay ? ly : lx, D = ax >= ay ? lx : ly;
    const double O = av * std::sqrt(heq) / c.total;
    return 3.15e6 * (1.0 - std::exp(-0.036 / O)) * av * std::sqrt(heq * W / D);
}

void ZoneFire::sources(double h) {
    for (Comp& c : comps_) {
        c.hrr = c.qRad = 0;
        if (!burning(c)) {
            c.pyro = c.fuelRate = 0;
            continue;
        }
        const FuelSpec& f = c.s.fuel;
        double pyro = 0;
        if (c.phase == FirePhase::Growing) {
            // The fire breathes the gas round its base: short of oxygen (near the limit for that gas) it dies down and
            // stops spreading.
            const Gas& g = c.oneZone ? c.up : c.lo;
            const double vit = std::clamp((o2Share(g.o2, g.m) - o2Limit(g.T)) / 0.04, 0.05, 1.0);
            const double area = f.fireArea > 0 ? std::min(f.fireArea, c.area) : c.area;
            pyro = std::min(1e6 * sq(c.age / f.growthTime), f.rhrf * area) * vit;
            c.age += h * vit;
        } else if (c.phase == FirePhase::Developed) {
            // EN 1991-1-2 Annex B's rate of burning: the fire load over a free-burning 1200 s, capped by Law's.
            // A fire covering a floor that has not flashed over (a big, well-aired space) burns as the fuel's surface
            // allows.
            const bool flashed = c.oneZone && c.up.T > kOneZone;
            pyro = std::min(flashed ? std::max(f.rhrf * c.area, c.load / 1200.0) : f.rhrf * c.area, lawCap(c));
        } else {
            pyro = std::min(c.p70 * std::max(0.0, 1.0 - (time_ - c.t70) / c.decayTime), lawCap(c));
        }
        pyro = std::min(pyro, std::max(0.0, (1.0 - c.burnt) * c.load / h));
        c.pyro = pyro;
        c.burnt += pyro * h / c.load;
        c.fuelRate = pyro / f.heatOfCombustion;
        given_ += pyro * h;
    }
}

// The gas's pressure at height z over the outside's at the same height, less its floor pressure P.
double ZoneFire::head(const Comp& c, double z) const {
    const double zr = std::clamp(z - c.s.z0, 0.0, c.height);
    const double low = std::min(zr, c.hI);
    return -kG * ((rho(c.lo.T) - kRhoAmb) * low + (rho(c.up.T) - kRhoAmb) * (zr - low));
}

// Across a hole, below over above, less the difference of their floor pressures: the lower compartment's head at its
// ceiling, and the buoyancy of the gas in the hole through the slab between them.
double ZoneFire::holeHead(const Hole& o) const {
    const Comp& B = comps_[o.below];
    const Comp& A = comps_[o.above];
    const double t = std::max(0.0, A.s.z0 - B.s.z1);
    const double r = 0.5 * (rho(layer(B, topLayer(B)).T) +
                            rho(layer(A, bottomLayer(A)).T));
    return head(B, B.s.z1) + (kRhoAmb - r) * kG * t;
}

// Each opening, cut where either side's layer changes: on each slab both densities are constant, and the pressure
// difference is linear in height.
void ZoneFire::cacheSlabs() {
    slab_.clear();
    slabStart_.assign(vents_.size(), 0);
    slabCount_.assign(vents_.size(), 0);
    for (int vi = 0; vi < ventCount(); ++vi) {
        const Vent& v = vents_[vi];
        slabStart_[vi] = static_cast<int>(slab_.size());
        if (!v.open) continue;
        const Comp& A = comps_[v.s.a];
        const Comp* B = v.s.b >= 0 ? &comps_[v.s.b] : nullptr;
        double lo = std::max(v.s.sill, A.s.z0), hi = std::min(v.s.soffit, A.s.z1);
        if (B) {
            lo = std::max(lo, B->s.z0);
            hi = std::min(hi, B->s.z1);
        }
        if (hi <= lo) continue;
        const double ia = A.s.z0 + A.hI, ib = B ? B->s.z0 + B->hI : lo;
        double z[4];
        int n = 0;
        z[n++] = lo;
        if (ia > lo && ia < hi) z[n++] = ia;
        if (B && ib > lo && ib < hi) z[n++] = ib;
        z[n++] = hi;
        sortFew(z, n);
        for (int k = 0; k + 1 < n; ++k) {
            if (z[k + 1] - z[k] < 1e-6) continue;
            const double zm = 0.5 * (z[k] + z[k + 1]);
            Slab s;
            s.zb = z[k];
            s.zt = z[k + 1];
            s.aUp = zm >= ia;
            s.ra = rho(s.aUp ? A.up.T : A.lo.T);
            s.bUp = B && zm >= ib;
            s.rb = B ? rho(s.bUp ? B->up.T : B->lo.T) : kRhoAmb;
            s.h0 = head(A, s.zb) - (B ? head(*B, s.zb) : 0.0);
            s.slope = kG * (s.rb - s.ra);
            slab_.push_back(s);
        }
        slabCount_[vi] = static_cast<int>(slab_.size()) - slabStart_[vi];
    }
}

// Each compartment's gas keeps its volume: what flows out (by volume, at the density it leaves with) less what
// flows in equals the gas's expansion, Q R / (cp p) for heat Q added at constant pressure, and the fuel gas given off.
void ZoneFire::residual(const std::vector<double>& P, std::vector<double>& F, Trips* J,
                        std::vector<double>* scale) const {
    const int n = compartmentCount();
    F.assign(n, 0.0);
    if (scale) scale->assign(n, 0.0);
    if (J) {
        J->r.clear();
        J->c.clear();
        J->v.clear();
    }
    auto jac = [&](int a, int b, double g) {
        J->r.push_back(a);
        J->c.push_back(a);
        J->v.push_back(g);
        if (b < 0) return;
        J->r.push_back(b);
        J->c.push_back(b);
        J->v.push_back(g);
        J->r.push_back(std::max(a, b));
        J->c.push_back(std::min(a, b));
        J->v.push_back(-g);
    };
    for (int i = 0; i < n; ++i) {
        const Comp& c = comps_[i];
        const double e = (kRgas / kP0) * (c.qGas / kCp + c.fuelRate * kFuelT);
        F[i] = -e;
        if (scale) (*scale)[i] = std::abs(e);
    }
    for (int vi = 0; vi < ventCount(); ++vi) {
        const int ns = slabCount_[vi];
        if (ns == 0) continue;
        const Vent& v = vents_[vi];
        const double d = P[v.s.a] - (v.s.b >= 0 ? P[v.s.b] : 0.0);
        double vol = 0, mag = 0, g = 0;
        for (int k = 0; k < ns; ++k) {
            const Slab& s = slab_[slabStart_[vi] + k];
            Flow f;
            slabFlow(d + s.h0, s.slope, s.zt - s.zb, f);
            const double ka = kCd * v.s.width * std::sqrt(2.0 / s.ra), kb = kCd * v.s.width * std::sqrt(2.0 / s.rb);
            vol += ka * f.ip - kb * f.in;
            mag += ka * f.ip + kb * f.in;
            g += ka * f.dp + kb * f.dn;
        }
        F[v.s.a] += vol;
        if (v.s.b >= 0) F[v.s.b] -= vol;
        if (scale) {
            (*scale)[v.s.a] += mag;
            if (v.s.b >= 0) (*scale)[v.s.b] += mag;
        }
        if (J) jac(v.s.a, v.s.b, g);
    }
    for (const Hole& o : holes_) {
        if (o.area <= 0) continue;
        const Comp& B = comps_[o.below];
        const Comp& A = comps_[o.above];
        const double d = P[o.below] + holeHead(o) - P[o.above];
        const double r = d > 0 ? rho(layer(B, topLayer(B)).T)
                               : rho(layer(A, bottomLayer(A)).T);
        const double k = kCd * o.area * std::sqrt(2.0 / r), x = std::abs(d);
        const double vol = (d >= 0 ? 1.0 : -1.0) * k * psi(x);
        F[o.below] += vol;
        F[o.above] -= vol;
        if (scale) {
            (*scale)[o.below] += std::abs(vol);
            (*scale)[o.above] += std::abs(vol);
        }
        if (J) jac(o.below, o.above, k * dpsi(x));
    }
}

void ZoneFire::solvePressures() {
    const int n = compartmentCount();
    P_.resize(n);
    for (int i = 0; i < n; ++i) P_[i] = comps_[i].P;
    residual(P_, F_, &J_, &scale_);
    auto norm = [&](const std::vector<double>& F) {
        double s = 0;
        for (int i = 0; i < n; ++i) s += sq(F[i] / (1e-3 * scale_[i] + 1e-9));
        return s;
    };
    Eigen::SparseMatrix<double> M(n, n);
    std::vector<Eigen::Triplet<double>> tr;
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>, Eigen::Lower> ldlt;
    Eigen::VectorXd rhs(n);
    iterations_ = 0;
    for (; iterations_ < 30; ++iterations_) {
        bool done = true;
        for (int i = 0; i < n && done; ++i) done = std::abs(F_[i]) <= 1e-3 * scale_[i] + 1e-9;
        if (done) break;
        tr.clear();
        for (std::size_t k = 0; k < J_.v.size(); ++k) tr.emplace_back(J_.r[k], J_.c[k], J_.v[k]);
        M.setFromTriplets(tr.begin(), tr.end());
        ldlt.compute(M);
        if (ldlt.info() != Eigen::Success) break;
        for (int i = 0; i < n; ++i) rhs[i] = -F_[i];
        const Eigen::VectorXd dx = ldlt.solve(rhs);
        const double n0 = norm(F_);
        double lambda = 1;
        Ptry_.resize(n);
        for (int ls = 0; ls < 8; ++ls) {
            for (int i = 0; i < n; ++i) Ptry_[i] = P_[i] + lambda * dx[i];
            residual(Ptry_, Ftry_, nullptr, nullptr);
            if (norm(Ftry_) < n0) break;
            lambda *= 0.5;
        }
        P_.swap(Ptry_);
        residual(P_, F_, &J_, &scale_);
    }
    for (int i = 0; i < n; ++i) comps_[i].P = P_[i];
}

void ZoneFire::transport(double h) {
    moves_.clear();
    for (int vi = 0; vi < ventCount(); ++vi) {
        Vent& v = vents_[vi];
        v.mab = v.mba = v.flameNow = 0;
        v.neutral = v.s.sill;
        const int ns = slabCount_[vi];
        if (ns == 0) continue;
        const double d = comps_[v.s.a].P - (v.s.b >= 0 ? comps_[v.s.b].P : 0.0);
        bool found = false;
        for (int k = 0; k < ns; ++k) {
            const Slab& s = slab_[slabStart_[vi] + k];
            Flow f;
            slabFlow(d + s.h0, s.slope, s.zt - s.zb, f);
            const double ab = kCd * v.s.width * std::sqrt(2.0 * s.ra) * f.ip;
            const double ba = kCd * v.s.width * std::sqrt(2.0 * s.rb) * f.in;
            if (ab > 0) moves_.push_back({v.s.a, s.aUp ? 1 : 0, v.s.b, vi, ab});
            if (ba > 0) moves_.push_back({v.s.b, v.s.b >= 0 ? (s.bUp ? 1 : 0) : -1, v.s.a, vi, ba});
            v.mab += ab;
            v.mba += ba;
            if (!found && std::abs(s.slope) > 1e-12) {
                const double zn = s.zb - (d + s.h0) / s.slope;
                if (zn >= s.zb && zn <= s.zt) {
                    v.neutral = zn;
                    found = true;
                }
            }
        }
        if (!found) v.neutral = v.mab >= v.mba ? v.s.sill : v.s.soffit;
    }
    for (int hi = 0; hi < static_cast<int>(holes_.size()); ++hi) {
        Hole& o = holes_[hi];
        o.mUp = o.mDown = 0;
        if (o.area <= 0) continue;
        const Comp& B = comps_[o.below];
        const Comp& A = comps_[o.above];
        const int lb = topLayer(B), la = bottomLayer(A);
        const double rb = rho(lb ? B.up.T : B.lo.T), ra = rho(la ? A.up.T : A.lo.T);
        const double d = B.P + holeHead(o) - A.P, x = std::abs(d);
        if (d > 0)
            o.mUp = kCd * o.area * std::sqrt(2.0 * rb) * psi(x);
        else
            o.mDown = kCd * o.area * std::sqrt(2.0 * ra) * psi(x);
        // Lighter gas below a hole swaps places with the heavier gas above (Cooper, NISTIR 89-4052), less as a
        // pressure difference pushes one way through it, none once it floods the hole.
        if (rb < ra) {
            const double D = std::sqrt(4.0 * o.area / kPi), rm = 0.5 * (ra + rb);
            const double v0 = 0.055 * std::sqrt(kG * (ra - rb) * std::pow(D, 5) / rm);
            const double flood = 0.5 * rm * sq(v0 / (kCd * o.area));
            const double vex = v0 * std::max(0.0, 1.0 - x / flood);
            o.mUp += rb * vex;
            o.mDown += ra * vex;
        }
        if (o.mUp > 0) moves_.push_back({o.below, lb, o.above, -1 - hi, o.mUp});
        if (o.mDown > 0) moves_.push_back({o.above, la, o.below, -1 - hi, o.mDown});
    }
    // No layer gives more than 80 % of itself in a substep.
    const int n = compartmentCount();
    outRate_.assign(2 * n, 0.0);
    for (const Move& m : moves_)
        if (m.fromLayer >= 0) outRate_[2 * m.from + m.fromLayer] += m.rate;
    for (int k = 0; k < 2 * n; ++k) {
        const double mass = layer(comps_[k / 2], k % 2).m;
        outRate_[k] = outRate_[k] > 0 ? std::min(1.0, 0.8 * mass / (outRate_[k] * h)) : 1.0;
    }
    for (const Move& m : moves_) {
        Gas p;
        if (m.fromLayer < 0) {
            p.m = m.rate * h;
            p.o2 = kYO2 * p.m;
            p.T = std::max(kAmbient, vents_[m.vent].outside.gasT);  // the flames from the window below, if in them
        } else {
            p = takeFrom(layer(comps_[m.from], m.fromLayer), m.rate * outRate_[2 * m.from + m.fromLayer] * h);
        }
        if (p.m <= 0) continue;
        if (m.to >= 0) {
            Comp& d = comps_[m.to];
            addTo(layer(d, intoLayer(d, p)), p);
            continue;
        }
        // Out of the building: unburnt fuel in hot smoke, or from a burning compartment, burns outside the window.
        if (p.fuel <= 0) continue;
        if (p.T >= kFlameGas - 200.0 || burning(comps_[m.from])) {
            vents_[m.vent].flameNow += p.fuel / h;
            outsideBurnt_ += p.fuel;
        } else {
            lostUnburnt_ += p.fuel;
        }
    }
    // The fires' own gases: into the one zone, or up a growing fire's plume, which draws air from the lower layer
    // (Heskestad, SFPE Handbook: kg/s, kW, m) and burns what fuel that air allows on the way up.
    for (Comp& c : comps_) {
        if (c.fuelRate <= 0) continue;
        Gas fuel;
        fuel.m = c.fuelRate * h;
        fuel.T = kFuelT;
        fuel.fuel = c.pyro * h;
        if (c.oneZone || c.hI < 0.01 || c.lo.m <= 0) {
            addTo(c.up, fuel);
            continue;
        }
        const double Q = c.pyro / 1e3, Qc = 0.7 * Q;
        const double D = std::sqrt(4.0 * std::min(c.area, c.pyro / c.s.fuel.rhrf) / kPi);
        const double L = std::max(0.01, 0.235 * std::pow(Q, 0.4) - 1.02 * D);
        const double z0 = 0.083 * std::pow(Q, 0.4) - 1.02 * D, z = c.hI;
        const double me = z > L ? 0.071 * std::cbrt(Qc) * std::pow(z - z0, 5.0 / 3.0) + 0.0018 * Qc
                                : 0.0056 * Qc * z / L;
        Gas p = takeFrom(c.lo, std::min(me * h, 0.5 * c.lo.m));
        addTo(p, fuel);
        const double q = std::min(p.fuel, usableO2(p.o2, p.m, c.lo.T) * kHO2);
        p.fuel -= q;
        p.o2 -= q / kHO2;
        p.soot += q / c.s.fuel.heatOfCombustion * c.s.fuel.sootYield;
        p.T = std::min(kMaxT, p.T + (1.0 - kChiR) * q / (p.m * kCp));
        c.qRad += kChiR * q / h;
        c.hrr += q / h;
        c.heat += (1.0 - kChiR) * q;
        inside_ += q;
        addTo(c.up, p);
    }
}

// Fuel in the smoke burns with the oxygen there where a flame lights it (the compartment's own fire in its upper layer
// or one zone, flames coming in through an opening) or where the gas is hot enough to burn without one.
void ZoneFire::burnLayers(double h) {
    for (Comp& c : comps_) {
        const bool fire = burning(c);
        for (int L = 0; L < 2; ++L) {
            Gas& g = layer(c, L);
            if (g.fuel <= 0 || g.o2 <= 0 || g.m <= 0) continue;
            if (!((fire && (L == 1 || c.oneZone)) || c.pilot || g.T >= kFlameGas)) continue;
            const double q = std::min(g.fuel, usableO2(g.o2, g.m, g.T) * kHO2);
            if (q <= 0) continue;
            g.fuel -= q;
            g.o2 -= q / kHO2;
            g.soot += q / c.s.fuel.heatOfCombustion * c.s.fuel.sootYield;
            g.T = std::min(kMaxT, g.T + q / (g.m * kCp));
            c.hrr += q / h;
            c.heat += q;
            inside_ += q;
        }
    }
}

void ZoneFire::boundaries(double h) {
    for (Comp& c : comps_) {
        const bool zone = c.oneZone || c.lo.m <= 0;
        const bool hasUp = zone || c.up.m > 0;
        Gas& U = hasUp ? c.up : c.lo;
        Gas& Lw = zone ? c.up : c.lo;
        const double Tu = U.T, Tl = Lw.T;
        const double Tc = c.ceiling.surface(), Tw = c.walls.surface(), Tf = c.floor.surface();
        const bool quiet = !burning(c) && std::abs(Tu - kAmbient) < 0.2 && std::abs(Tl - kAmbient) < 0.2 &&
                           Tc - kAmbient < 0.2 && Tw - kAmbient < 0.2 && c.ext <= 0 &&
                           c.target.surface() - kAmbient < 0.2 && c.near.surface() - kAmbient < 0.2;
        if (quiet) {
            c.qGas = c.heat / h;
            c.heat = 0;
            continue;
        }
        const double eu = hasUp ? c.eps : 0.0;
        const double A = c.area, Aw = c.wallArea;
        const double ec = c.ceiling.spec().emissivity, ew = c.walls.spec().emissivity, ef = c.floor.spec().emissivity;
        const double S4 = kSigma * (A * ec * pow4(Tc) + Aw * ew * pow4(Tw) + A * ef * pow4(Tf)) / (A * (ec + ef) + Aw * ew);
        const double fu = zone ? 1.0 : std::clamp((c.height - c.hI) / c.height, 0.0, 1.0);
        const double qp = c.qRad * (1.0 - 0.5 * eu) / (2 * A + Aw);  // the flame's radiation on each surface
        const double absorbed = 0.5 * eu * c.qRad;
        const double hu = hcOf(Tu), hl = hcOf(Tl);
        const double rad = eu * kSigma * pow4(Tu) + (1.0 - eu) * S4 + qp;
        c.upExp = {Tu, hu, rad};
        c.loExp = {Tl, hl, rad};
        c.wallExp = blend(c.upExp, c.loExp, fu);
        // What the gas loses to the surfaces (at their temperatures at the start of the substep) and out through
        // the openings to the outside.
        double lossU = A * hu * (Tu - Tc) + fu * Aw * hu * (Tu - Tw) +
                       eu * kSigma * (A * ec * (pow4(Tu) - pow4(Tc)) + Aw * ew * (pow4(Tu) - pow4(Tw)) +
                                      A * ef * (pow4(Tu) - pow4(Tf)));
        double lossL = A * hl * (Tl - Tf) + (1.0 - fu) * Aw * hl * (Tl - Tw);
        for (int vi : c.vents) {
            const Vent& v = vents_[vi];
            if (!v.open || v.leak || v.s.b != kOutside) continue;
            const double top = std::min(v.s.soffit, c.s.z1), bot = std::max(v.s.sill, c.s.z0);
            const double au = v.s.width * std::max(0.0, top - std::max(bot, c.s.z0 + c.hI));
            lossU += eu * kSigma * au * (pow4(Tu) - pow4(kAmbient));
        }
        const double Tm = std::pow(S4 / kSigma, 0.25);
        auto cool = [&](Gas& g, double watts) {
            if (g.m <= 0) return;
            const double T = g.T - watts * h / (g.m * kCp);
            g.T = std::clamp(watts > 0 ? std::max(T, std::min(g.T, Tm)) : T, 200.0, kMaxT);
        };
        if (zone) {
            cool(U, lossU + lossL - absorbed);
        } else {
            cool(U, lossU - absorbed);
            cool(c.lo, lossL);
        }
        c.heat += (absorbed - lossU - lossL) * h;
        c.qGas = c.heat / h;
        c.heat = 0;
        c.ceiling.step(c.upExp, h);
        c.floor.step(c.loExp, h);
        c.walls.step(c.wallExp, h);
        if (!burning(c)) {
            c.target.step(c.loExp, h);
            Exposure en = c.loExp;
            en.qInc += c.ext;
            if (c.extGas > en.gasT) {  // flame gas coming in through the window onto it
                en.gasT = c.extGas;
                en.hc = std::max(en.hc, 15.0);
            }
            c.near.step(en, h);
        }
    }
}

void ZoneFire::normalise() {
    for (Comp& c : comps_) {
        // What the substep's flows left over or short of the volume (the expansion was the last substep's) goes
        // out with the smoke or comes in as air.
        double vu = c.up.m * kRgas * c.up.T / kP0, vl = c.lo.m * kRgas * c.lo.T / kP0;
        const double s = vu + vl;
        if (s < c.volume) {
            Gas air{kRhoAmb * (c.volume - s), kAmbient, kYO2 * kRhoAmb * (c.volume - s), 0, 0};
            addTo(c.oneZone || c.lo.m <= 0 ? c.up : c.lo, air);
            (c.oneZone || c.lo.m <= 0 ? vu : vl) += c.volume - s;
        } else if (s > c.volume) {
            double extra = s - c.volume;
            for (int L = 1; L >= 0 && extra > 0; --L) {
                Gas& g = layer(c, L);
                double& v = L ? vu : vl;
                const double dv = std::min(extra, v);
                if (dv <= 0) continue;
                const Gas p = takeFrom(g, g.m * dv / v);
                (burning(c) || p.T >= kFlameGas - 200.0 ? outsideBurnt_ : lostUnburnt_) += p.fuel;
                v -= dv;
                extra -= dv;
            }
        }
        // An upper layer cooler than the gas under it doesn't stay up.
        if (!c.oneZone && c.up.m > 0 && c.lo.m > 0 && c.up.T < c.lo.T) {
            addTo(c.lo, c.up);
            c.up = Gas{0, c.lo.T, 0, 0, 0};
            vu = 0;
            vl = c.volume;
        }
        // EN 1991-1-2 D.2: one zone once the upper layer is past 500 C (flashover, if its own fire did it) or fills
        // 80 % of the height.
        if (!c.oneZone && c.up.m > 0 && (c.up.T > kOneZone || vl < 0.2 * c.volume)) {
            if (c.up.T > kOneZone && c.phase == FirePhase::Growing) c.flashed = true;
            addTo(c.up, c.lo);
            c.lo = Gas{0, c.up.T, 0, 0, 0};
            c.oneZone = true;
            vu = c.volume;
            vl = 0;
        }
        c.hI = c.oneZone ? 0.0 : std::clamp(vl / c.area, 0.0, c.height);
        // The smoke's emissivity: soot (kappa = 1862 fv T, 1/m: Tien, Lee and Stretton, SFPE Handbook) and the
        // burnt gases, over the layer's mean beam length.
        if (c.up.m > 0 && vu > 1e-9) {
            const double t = vu / c.area;
            const double Lm = 3.6 * vu / (2 * c.area + c.perimeter * t);
            const double fv = c.up.soot / vu / kSootDensity;
            const double burnt = std::clamp(1.0 - o2Share(c.up.o2, c.up.m) / kYO2, 0.0, 1.0);
            c.eps = 1.0 - std::exp(-(1862.0 * fv * c.up.T + 0.15 * burnt) * Lm);
        } else {
            c.eps = 0;
        }
    }
}

Exposure ZoneFire::sideExposure(int ci, const Vent& v) const {
    const Comp& c = comps_[ci];
    const double span = std::max(1e-6, v.s.soffit - v.s.sill);
    const double f = std::clamp((v.s.soffit - (c.s.z0 + c.hI)) / span, 0.0, 1.0);
    return blend(c.upExp, c.loExp, f);
}

// Flames in a burning compartment `from`, seen from the fuel 1 m inside `to` through an opening w x hgt centred at
// (x, y): they radiate onto it and, if fully involved, light it.
void ZoneFire::litThrough(int from, int to, double w, double hgt, double x, double y) {
    const Comp& f = comps_[from];
    Comp& t = comps_[to];
    if (!burning(f) || burning(t)) return;
    const double T = topLayer(f) ? f.up.T : f.lo.T;
    const double eps = f.phase == FirePhase::Developed ? 1.0 : f.eps;
    const double q = eps * kSigma * (pow4(T) - pow4(kAmbient)) * viewFactor(w, hgt, 1.0);
    if (q > t.ext) {
        t.ext = q;
        t.extX = x;
        t.extY = y;
    }
    if (f.phase == FirePhase::Developed || T >= kFlameGas) t.pilot = true;
}

void ZoneFire::openings(double h) {
    for (Comp& c : comps_) {
        c.ext = c.extGas = 0;
        c.pilot = false;
    }
    for (Vent& v : vents_) v.outside = v.external;
    // Flames out of each window (EN 1991-1-2 Annex B, no forced draught; Q in MW). Law's flames, from which B.4.1's
    // formulas come, are sized by the fuel's whole rate of burning, inside and out: once a compartment is fully
    // involved, its burning rate shared among its windows by Av sqrt(h); before that, what burns outside.
    for (Vent& v : vents_) {
        if (v.leak || v.s.b != kOutside) continue;
        v.flameHrr += (v.flameNow - v.flameHrr) * std::min(1.0, h / 5.0);
        v.flameQ = v.flameLL = v.flameLf = v.flameEps = 0;
        v.flameTw = kAmbient;
        if (!v.open) continue;
        const Comp& c = comps_[v.s.a];
        const double heq = v.s.soffit - v.s.sill, av = v.s.width * heq;
        double Q = v.flameHrr / 1e6;
        if (c.oneZone && (c.phase == FirePhase::Developed || c.phase == FirePhase::Decay)) {
            double all = 0;
            for (int vi : c.vents) {
                const Vent& u = vents_[vi];
                if (u.open && !u.leak && u.s.b == kOutside)
                    all += u.s.width * std::pow(std::max(0.0, u.s.soffit - u.s.sill), 1.5);
            }
            Q = std::max(Q, c.pyro / 1e6 * av * std::sqrt(heq) / all);
        }
        if (Q < 0.05) continue;
        const double LL = heq * (2.37 * std::pow(Q / (av * 0.45 * std::sqrt(kG * heq)), 2.0 / 3.0) - 1.0);
        if (LL <= 0) continue;
        v.flameQ = Q;
        v.flameLL = LL;
        v.flameLf = LL + 0.5 * heq;
        v.flameTw = fromC(520.0 / (1.0 - 0.4725 * std::min(1.0, v.flameLf * v.s.width / Q)) + 20.0);
        v.flameEps = 1.0 - std::exp(-0.3 * (2.0 / 3.0) * heq);
    }
    // Up the facade: the window above, where the flame from this one reaches its lower part (B.4.1: theta_z along
    // the flame's axis). Once it is open, the flame radiates on the fuel just inside and its gas comes in.
    for (Vent& v : vents_) {
        if (v.above < 0 || v.flameLf <= 0) continue;
        Vent& u = vents_[v.above];
        const double Lx = u.s.sill + 0.25 * (u.s.soffit - u.s.sill) - 0.5 * (v.s.sill + v.s.soffit);
        if (Lx >= v.flameLf) continue;
        const double tz =
            fromC((toC(v.flameTw) - 20.0) * std::max(0.0, 1.0 - 0.4725 * Lx * v.s.width / v.flameQ) + 20.0);
        const Exposure e{tz, 25.0, v.flameEps * kSigma * pow4(tz) + (1.0 - v.flameEps) * kSigma * pow4(kAmbient)};
        if (e.qInc > u.outside.qInc) u.outside = e;
        if (!u.open) continue;
        Comp& c = comps_[u.s.a];
        const double q = (e.qInc - kSigma * pow4(kAmbient)) * viewFactor(u.s.width, u.s.soffit - u.s.sill, 0.5);
        if (q > c.ext) {
            c.ext = q;
            c.extX = u.s.x - 0.5 * u.s.nx;
            c.extY = u.s.y - 0.5 * u.s.ny;
        }
        c.extGas = std::max(c.extGas, tz);
        c.pilot = true;
    }
    // Fires outside the building (setOutsideFire): through an open window or door their radiation falls on the fuel
    // just inside, as a window's flames do up the facade; where their flames reach the opening they light it.
    for (const Vent& v : vents_) {
        if (!v.open || v.leak || v.s.b != kOutside) continue;
        const Exposure& e = v.external;
        const double q = (e.qInc - kSigma * pow4(kAmbient)) * viewFactor(v.s.width, v.s.soffit - v.s.sill, 0.5);
        if (q <= 0 && e.gasT < kGlassOut) continue;
        Comp& c = comps_[v.s.a];
        if (q > c.ext) {
            c.ext = q;
            c.extX = v.s.x - 0.5 * v.s.nx;
            c.extY = v.s.y - 0.5 * v.s.ny;
        }
        c.extGas = std::max(c.extGas, e.gasT);
        if (e.gasT >= kGlassOut) c.pilot = true;
    }
    // Fire next door, through open doorways, and from below through holes in the floor.
    for (const Vent& v : vents_) {
        if (!v.open || v.leak || v.s.b < 0) continue;
        const double hgt = std::max(0.0, v.s.soffit - v.s.sill);
        litThrough(v.s.a, v.s.b, v.s.width, hgt, v.s.x + v.s.nx, v.s.y + v.s.ny);
        litThrough(v.s.b, v.s.a, v.s.width, hgt, v.s.x - v.s.nx, v.s.y - v.s.ny);
    }
    for (const Hole& o : holes_) {
        if (o.area <= 0) continue;
        const double side = std::sqrt(o.area);
        litThrough(o.below, o.above, side, side, o.x, o.y);
    }
    for (Comp& c : comps_)
        if (burning(c) || c.hrr > 0) c.pilot = true;
    // Glass heats until it falls out; a door chars through.
    for (Vent& v : vents_) {
        if (v.open || v.leak) continue;
        const double zm = 0.5 * (v.s.sill + v.s.soffit);
        Exposure ea = combine(sideExposure(v.s.a, v), localExposure(v.s.a, v.s.x, v.s.y, zm));
        Exposure eb = v.s.b >= 0 ? combine(sideExposure(v.s.b, v), localExposure(v.s.b, v.s.x, v.s.y, zm)) : v.outside;
        if (v.s.kind == VentKind::Window) {
            const double q = netFlux(ea, v.paneT, kGlassEps) + netFlux(eb, v.paneT, kGlassEps);
            v.paneT += q * h / (kGlassRhoC * v.s.paneThickness);
            if (v.paneT >= kAmbient + kGlassCrack && (std::max(ea.gasT, eb.gasT) >= kGlassOut || v.paneT >= kGlassHot))
                v.open = true;
        } else if (v.s.kind == VentKind::Door) {
            const Exposure& hot = adiabaticSurfaceTemperature(ea, kTimberEmissivity) >=
                                          adiabaticSurfaceTemperature(eb, kTimberEmissivity)
                                      ? ea
                                      : eb;
            v.leaf.step(hot, h);
            if (v.leaf.depthOf(fromC(kCharTemperature)) >= v.s.leafThickness - 1e-9) v.open = true;
        }
    }
}

void ZoneFire::phases() {
    for (Comp& c : comps_) {
        switch (c.phase) {
        case FirePhase::None: {
            const double tig = c.pilot ? kPiloted : kUnpiloted;
            if (c.target.surface() >= tig)
                startFire(c, true, 0.5 * (c.s.x0 + c.s.x1), 0.5 * (c.s.y0 + c.s.y1));  // lit all over by hot gas
            else if (c.near.surface() >= tig)
                startFire(c, false, c.extX, c.extY);  // lit by flames through an opening
            break;
        }
        case FirePhase::Growing:
            if (c.flashed || (c.oneZone && c.up.T > kOneZone) || c.pyro >= 0.999 * c.s.fuel.rhrf * c.area)
                c.phase = FirePhase::Developed;
            [[fallthrough]];
        case FirePhase::Developed:
            if (c.burnt >= 0.7) {
                // EN 1991-1-2 E.4: linear decay from 70 % burnt to burn-out.
                c.phase = FirePhase::Decay;
                c.p70 = c.pyro;
                c.t70 = time_;
                c.decayTime = 0.6 * c.load / std::max(c.pyro, 0.05 * c.s.fuel.rhrf * c.area);
            }
            break;
        case FirePhase::Decay:
            if (c.burnt >= 1.0 - 1e-9 || time_ - c.t70 >= c.decayTime) c.phase = FirePhase::Out;
            break;
        default:
            break;
        }
        c.flashed = false;
    }
    // Flame spread over a floor of fuel that runs on through an opening (open plan, the desks continuing past the
    // bay's line): once the burning area reaches the opening the compartment beyond is lit there. The t^2 fire's
    // area grows at about 5 mm/s of radius for a medium fire, within the 1.4-19 mm/s that travelling fires spread
    // at in tests (Stern-Gotfried and Rein 2012).
    for (const Vent& v : vents_) {
        if (v.leak || v.s.kind != VentKind::Open || !v.s.continuousFuel || v.s.b < 0) continue;
        for (int side = 0; side < 2; ++side) {
            const Comp& from = comps_[side ? v.s.b : v.s.a];
            Comp& to = comps_[side ? v.s.a : v.s.b];
            if (to.phase != FirePhase::None || from.phase == FirePhase::None || from.phase == FirePhase::Out) continue;
            if (std::abs(v.s.sill - from.s.z0) > 0.1 || std::abs(v.s.sill - to.s.z0) > 0.1) continue;
            const double tx = -v.s.ny, ty = v.s.nx;
            const double along = std::clamp((from.fireX - v.s.x) * tx + (from.fireY - v.s.y) * ty, -0.5 * v.s.width,
                                            0.5 * v.s.width);
            const double px = v.s.x + along * tx, py = v.s.y + along * ty;
            double reach = 1e30;
            if (from.phase == FirePhase::Growing) {
                double a = std::min(1e6 * sq(from.age / from.s.fuel.growthTime) / from.s.fuel.rhrf, from.area);
                if (from.s.fuel.fireArea > 0) a = std::min(a, from.s.fuel.fireArea);
                reach = std::sqrt(a / kPi);
            }
            if (std::hypot(px - from.fireX, py - from.fireY) <= reach) startFire(to, false, px, py);
        }
    }
}

Exposure ZoneFire::localExposure(int ci, double x, double y, double z) const {
    const Comp& c = comps_[ci];
    Exposure e{kAmbient, 0.0, kSigma * pow4(kAmbient)};
    if (c.phase != FirePhase::Growing || c.oneZone || c.pyro <= 0) return e;
    const double Q = c.pyro;  // W
    const double D = std::sqrt(4.0 * std::min(c.area, Q / c.s.fuel.rhrf) / kPi), H = c.height;
    const double r = std::hypot(x - c.fireX, y - c.fireY), zr = z - c.s.z0;
    const double Lf = -1.02 * D + 0.0148 * std::pow(Q, 0.4);  // EN 1991-1-2 (C.1)
    if (Lf >= H && zr >= H - 0.5) {
        // Hasemi: the flame spreads under the ceiling (C.3)-(C.6). Its flux h is what a surface at 20 C gets; for
        // one of emissivity 0.7 (steel, concrete) this exposure gives (C.7)'s net flux.
        const double QD = Q / (1.11e6 * std::pow(D, 2.5)), QH = Q / (1.11e6 * std::pow(H, 2.5));
        const double Lh = 2.9 * H * std::pow(QH, 0.33) - H;
        const double zp = QD < 1 ? 2.4 * D * (std::pow(QD, 0.4) - std::pow(QD, 2.0 / 3.0)) : 2.4 * D * (1 - std::pow(QD, 0.4));
        const double yy = (r + H + zp) / (Lh + H + zp);
        const double hf = yy <= 0.3 ? 100000.0 : yy < 1.0 ? 136300.0 - 121000.0 * yy : 15000.0 * std::pow(yy, -3.7);
        return {kAmbient, 35.0, kSigma * pow4(kAmbient) + hf / 0.7};
    }
    // The flame's radiation as from a point at half its height (Modak), and Heskestad's plume on its axis (C.2).
    const double zc = 0.5 * std::max(Lf, 0.0);
    const double R2 = r * r + sq(zr - zc) + 0.25 * D * D;
    e.qInc += kChiR * Q / (4.0 * kPi * R2);
    const double z0 = -1.02 * D + 0.00524 * std::pow(Q, 0.4), dz = zr - z0;
    if (Lf < H && dz > 0 && r <= std::max(0.5 * D, 0.15 * dz)) {
        const double th = std::min(900.0, 20.0 + 0.25 * std::pow(0.8 * Q, 2.0 / 3.0) * std::pow(dz, -5.0 / 3.0));
        e.gasT = fromC(th);
        e.hc = 35.0;
    }
    return e;
}

void ZoneFire::publish() {
    for (Comp& c : comps_) {
        CompartmentState& o = c.out;
        o.phase = c.phase;
        o.oneZone = c.oneZone;
        o.hrr = c.hrr;
        o.pyrolysis = c.pyro;
        const Gas& U = topLayer(c) ? c.up : c.lo;
        o.upperT = U.T;
        o.lowerT = c.oneZone || c.lo.m <= 0 ? c.up.T : c.lo.T;
        o.layerHeight = c.oneZone ? 0.0 : c.hI;
        o.upperO2 = o2Share(U.o2, U.m) * (28.96 / 32.0);
        const Gas& Lw = c.oneZone || c.lo.m <= 0 ? c.up : c.lo;
        o.lowerO2 = o2Share(Lw.o2, Lw.m) * (28.96 / 32.0);
        const double vu = c.oneZone ? c.volume : c.volume - c.hI * c.area;
        o.extinction = vu > 1e-9 ? kExtinction * c.up.soot / vu : 0.0;
        o.emissivity = c.eps;
        o.pressure = c.P;
        o.burnt = c.burnt;
        o.ignitionTime = c.ignitedAt;
        o.targetT = std::max(c.target.surface(), c.near.surface());
        o.fireX = c.fireX;
        o.fireY = c.fireY;
    }
    for (Vent& v : vents_) {
        VentState& o = v.out;
        o.open = v.open;
        o.outflow = v.mab;
        o.inflow = v.mba;
        o.neutralPlane = v.neutral;
        o.flameHrr = v.flameHrr;
        o.flameLength = v.flameLL;
        // B.4.1's shape, a wall above the window: a third of its height out, further for a window taller than 1.25 of its
        // width (the formula for one with no other window near; the one for windows side by side is within 5 % of it).
        const double heq = v.s.soffit - v.s.sill;
        const bool flames = v.flameLL > 0 && heq > 0 && v.s.width > 0;
        o.flameOut = !flames ? 0.0 : heq <= 1.25 * v.s.width ? heq / 3.0 : 0.3 * heq * std::pow(heq / v.s.width, 0.54);
        o.flameDepth = flames ? 2.0 / 3.0 * heq : 0.0;
        o.flameT = v.flameTw;
        o.paneT = v.paneT;
    }
}

ZoneFire::Tally ZoneFire::tally() const {
    Tally t;
    t.given = given_;
    t.inside = inside_;
    t.outside = outsideBurnt_;
    t.unburnt = lostUnburnt_;
    for (const Comp& c : comps_) t.unburnt += c.up.fuel + c.lo.fuel;
    return t;
}

double ZoneFire::airIn(int c) const {
    double m = 0;
    for (int vi : comps_[c].vents)
        if (vents_[vi].s.b == kOutside) m += vents_[vi].mba;
    return m;
}

}  // namespace dc::fire
