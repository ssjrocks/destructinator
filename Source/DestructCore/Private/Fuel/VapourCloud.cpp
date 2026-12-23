// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Flammable vapour clouds for the game's fuel physics: puffs, dense slumping, flash fires and vapour-cloud
// explosions. Sources in VapourCloud.h.
#include "Fuel/VapourCloud.h"

#include "Physics/Blast.h"

#include <algorithm>
#include <cmath>
#include <queue>

namespace dc::fuel {
namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kKarman = 0.41;
constexpr double kSlump = 1.07;           // van Ulden (1974), front speed over sqrt(g' H)
constexpr double kMinFriction = 0.05;     // m/s: air is never quite still (an estimate)
constexpr double kMinGrowthWind = 0.5;    // m/s: puffs still spread in a calm (an estimate)
constexpr double kExpansion = 8.0;        // a stoichiometric hydrocarbon flame's expansion ratio, about 8
constexpr int kMaxPuffs = 512;
constexpr double kMaxCells = 250000.0;
constexpr double kFar = 1.0e7;            // m: "never" for sigmas that level off

// Briggs (1973): sigma = a x (1 + b x)^p. Rows A..F.
struct Fit {
    double a, b, p;
};
constexpr Fit kOpenY[6] = {{0.22, 1e-4, -0.5}, {0.16, 1e-4, -0.5}, {0.11, 1e-4, -0.5},
                           {0.08, 1e-4, -0.5}, {0.06, 1e-4, -0.5}, {0.04, 1e-4, -0.5}};
constexpr Fit kOpenZ[6] = {{0.20, 0.0, 0.0},     {0.12, 0.0, 0.0},     {0.08, 2e-4, -0.5},
                           {0.06, 1.5e-3, -0.5}, {0.03, 3e-4, -1.0},   {0.016, 3e-4, -1.0}};
constexpr Fit kUrbanY[6] = {{0.32, 4e-4, -0.5}, {0.32, 4e-4, -0.5}, {0.22, 4e-4, -0.5},
                            {0.16, 4e-4, -0.5}, {0.11, 4e-4, -0.5}, {0.11, 4e-4, -0.5}};
constexpr Fit kUrbanZ[6] = {{0.24, 1e-3, 0.5},  {0.24, 1e-3, 0.5},     {0.20, 0.0, 0.0},
                            {0.14, 3e-4, -0.5}, {0.08, 1.5e-3, -0.5},  {0.08, 1.5e-3, -0.5}};

double fit(const Fit& f, double x) {
    x = std::max(x, 0.0);
    return f.b > 0 ? f.a * x * std::pow(1.0 + f.b * x, f.p) : f.a * x;
}

// x where the (increasing) fit reaches sigma; kFar if it never does.
double inverse(const Fit& f, double sigma) {
    if (sigma <= 0) return 0.0;
    if (fit(f, kFar) < sigma) return kFar;
    double lo = 0.0, hi = 1.0;
    while (fit(f, hi) < sigma) hi *= 2.0;
    for (int i = 0; i < 60; ++i) {
        const double mid = 0.5 * (lo + hi);
        (fit(f, mid) < sigma ? lo : hi) = mid;
    }
    return 0.5 * (lo + hi);
}

const Fit& yFit(Terrain t, Stability s) { return (t == Terrain::Open ? kOpenY : kUrbanY)[static_cast<int>(s)]; }
const Fit& zFit(Terrain t, Stability s) { return (t == Terrain::Open ? kOpenZ : kUrbanZ)[static_cast<int>(s)]; }

}  // namespace

double sigmaY(Terrain terrain, Stability s, double x) { return fit(yFit(terrain, s), x); }
double sigmaZ(Terrain terrain, Stability s, double x) { return fit(zFit(terrain, s), x); }
double sigmaYDistance(Terrain terrain, Stability s, double sigma) { return inverse(yFit(terrain, s), sigma); }
double sigmaZDistance(Terrain terrain, Stability s, double sigma) { return inverse(zFit(terrain, s), sigma); }

double roughnessLength(Terrain terrain) { return terrain == Terrain::Open ? 0.03 : 1.0; }

double frictionVelocity(double windAt10m, double z0) {
    return kKarman * std::max(windAt10m, 0.0) / std::log(10.0 / z0);
}

double windAt(double windAt10m, double z0, double z) {
    z = std::max(z, 1.5 * z0);
    return std::max(windAt10m, 0.0) * std::log(z / z0) / std::log(10.0 / z0);
}

double gaussianMassFraction(double peak, double c) {
    if (peak <= 0 || c >= peak) return 0.0;
    if (c <= 0) return 1.0;
    const double r = std::sqrt(2.0 * std::log(peak / c));
    return std::erf(r / std::sqrt(2.0)) - std::sqrt(2.0 / kPi) * r * std::exp(-0.5 * r * r);
}

double puffMassBetween(double mass, double peak, double lo, double hi) {
    return mass * std::max(0.0, gaussianMassFraction(peak, lo) - gaussianMassFraction(peak, hi));
}

double massConcentration(const Product& p, double volumeFraction, double tempK, double pressure) {
    return volumeFraction * pressure * p.vapourMolar / (kR * tempK);
}

double vceYield(Congestion level) {
    switch (level) {
        case Congestion::Low: return 0.01;
        case Congestion::Medium: return 0.03;
        case Congestion::High: return 0.10;
        default: return 0.0;
    }
}

VapourCloud::VapourCloud(ProductId product, const CloudSettings& settings)
    : product_(fuel::product(product)), settings_(settings) {
    lflC_ = massConcentration(product_, product_.lfl, settings_.ambient, settings_.pressure);
    uflC_ = massConcentration(product_, product_.ufl, settings_.ambient, settings_.pressure);
    rhoAir_ = settings_.pressure * kAirMolar / (kR * settings_.ambient);
}

double VapourCloud::flameSpeed() const { return kExpansion * product_.laminarSpeed; }

double VapourCloud::frictionVelocity() const {
    return std::max(fuel::frictionVelocity(settings_.windSpeed, roughnessLength(settings_.terrain)), kMinFriction);
}

Eigen::Vector2d VapourCloud::windDirection() const {
    const double n = settings_.windDir.norm();
    return n > 1e-9 ? Eigen::Vector2d(settings_.windDir / n) : Eigen::Vector2d(1, 0);
}

double VapourCloud::denseVolume(const Puff& p) const {
    const double moles = p.mass / product_.vapourMolar + p.air / kAirMolar;
    return moles * kR * settings_.ambient / settings_.pressure;
}

double VapourCloud::gPrime(const Puff& p) const {
    const double rho = (p.mass + p.air) / denseVolume(p);
    return kG * (rho - rhoAir_) / rhoAir_;
}

void VapourCloud::updateSigmas(Puff& p) const {
    p.sy = sigmaY(settings_.terrain, settings_.stability, p.virtualY + p.travel);
    p.sz = sigmaZ(settings_.terrain, settings_.stability, p.virtualZ + p.travel);
}

void VapourCloud::release(const Eigen::Vector3d& at, double kg, double radius) {
    if (kg <= 0) return;
    Puff p;
    p.centre = at;
    p.centre.z() = std::max(at.z(), settings_.groundZ);
    p.mass = kg;
    const double rhoV = settings_.pressure * product_.vapourMolar / (kR * settings_.ambient);
    const double vapour = kg / rhoV;
    const double r = radius > 0 ? radius : std::cbrt(3.0 * vapour / (4.0 * kPi));
    const double volume = std::max(4.0 / 3.0 * kPi * r * r * r, vapour);
    const bool heavy = product_.vapourMolar > 1.05 * kAirMolar;
    if (heavy && p.centre.z() - settings_.groundZ < 2.0 * r) {
        // A cylinder as tall as it is wide holding the vapour and the air it has mixed with.
        p.dense = true;
        p.radius = std::cbrt(volume / kPi);
        p.air = (volume - vapour) * rhoAir_;
        p.centre.z() = settings_.groundZ;
    } else {
        // A uniform sphere and a Gaussian with the same second moment: sigma = r / sqrt 5.
        const double s = r / std::sqrt(5.0);
        p.virtualY = sigmaYDistance(settings_.terrain, settings_.stability, s);
        p.virtualZ = sigmaZDistance(settings_.terrain, settings_.stability, s);
        updateSigmas(p);
    }
    puffs_.push_back(p);
    if (static_cast<int>(puffs_.size()) > kMaxPuffs) {
        // Too many: drop the weakest passive puff (it no longer matters for flammability).
        int weakest = -1;
        double low = 0;
        for (int i = 0; i < static_cast<int>(puffs_.size()); ++i) {
            if (puffs_[i].dense) continue;
            const double c = peak(puffs_[i]);
            if (weakest < 0 || c < low) weakest = i, low = c;
        }
        if (weakest >= 0) puffs_.erase(puffs_.begin() + weakest);
    }
}

void VapourCloud::makePassive(Puff& p) const {
    // The Gaussian with the cylinder's horizontal second moment (sigma = R / 2) and its concentration at the centre:
    // 2 m / ((2 pi)^1.5 sy^2 sz) = m / (pi R^2 H) gives sz = 8 pi H / (2 pi)^1.5.
    const double V = denseVolume(p);
    const double H = V / (kPi * p.radius * p.radius);
    const double sy = 0.5 * p.radius;
    const double sz = 8.0 * kPi * H / std::pow(2.0 * kPi, 1.5);
    p.virtualY = sigmaYDistance(settings_.terrain, settings_.stability, sy);
    p.virtualZ = sigmaZDistance(settings_.terrain, settings_.stability, sz);
    p.travel = 0;
    p.dense = false;
    p.centre.z() = settings_.groundZ;
    updateSigmas(p);
}

double VapourCloud::stepDense(Puff& p, double dt) const {
    const double us = frictionVelocity();
    const double z0 = roughnessLength(settings_.terrain);
    const Eigen::Vector2d dir = windDirection();
    double t = 0;
    while (t < dt) {
        const double V = denseVolume(p);
        const double H = V / (kPi * p.radius * p.radius);
        const double gp = gPrime(p);
        const double front = gp > 0 ? kSlump * std::sqrt(gp * H) : 0.0;
        if (front < us) {
            makePassive(p);
            return dt - t;
        }
        const double ri = gp * H / (us * us);
        const double we = kKarman * us / (0.88 + 0.099 * std::pow(ri, 1.04));
        const double area = kPi * p.radius * p.radius;
        // Substeps: the radius grows by at most 5 %, the air by at most 10 % of the cloud.
        double h = std::min(dt - t, 0.05 * p.radius / front);
        h = std::min(h, 0.1 * (p.mass + p.air) / std::max(rhoAir_ * we * area, 1e-12));
        h = std::max(h, 1e-4);
        p.radius += front * h;
        p.air += rhoAir_ * we * area * h;
        const double u = windAt(settings_.windSpeed, z0, 0.5 * H);
        p.centre.x() += dir.x() * u * h;
        p.centre.y() += dir.y() * u * h;
        t += h;
    }
    return 0.0;
}

void VapourCloud::stepPassive(Puff& p, double dt) const {
    const double z0 = roughnessLength(settings_.terrain);
    const double zc = std::max(p.centre.z() - settings_.groundZ, 0.8 * p.sz);  // centroid of a ground puff: 0.8 sz
    const double u = windAt(settings_.windSpeed, z0, zc);
    const Eigen::Vector2d dir = windDirection();
    p.centre.x() += dir.x() * u * dt;
    p.centre.y() += dir.y() * u * dt;
    p.travel += std::max(u, kMinGrowthWind) * dt;
    updateSigmas(p);
}

void VapourCloud::step(double dt) {
    if (dt <= 0) return;
    time_ += dt;
    for (Puff& p : puffs_) {
        p.age += dt;
        double rest = dt;
        if (p.dense) rest = stepDense(p, dt);
        if (!p.dense && rest > 0) stepPassive(p, rest);
    }
    const double floor = settings_.dropBelowLfl * lflC_;
    puffs_.erase(std::remove_if(puffs_.begin(), puffs_.end(),
                                [&](const Puff& p) { return p.mass <= 0 || peak(p) < floor; }),
                 puffs_.end());
}

double VapourCloud::peak(const Puff& p) const {
    if (p.dense) return p.mass / denseVolume(p);
    if (p.sy <= 0 || p.sz <= 0) return 0.0;
    const double h = p.centre.z() - settings_.groundZ;
    const double q = h / p.sz;
    const double vertical = std::max(2.0 * std::exp(-0.5 * q * q), 1.0 + std::exp(-2.0 * q * q));
    return p.mass / (std::pow(2.0 * kPi, 1.5) * p.sy * p.sy * p.sz) * vertical;
}

double VapourCloud::puffConcentration(const Puff& p, const Eigen::Vector3d& x) const {
    const double dz = x.z() - settings_.groundZ;
    if (dz < 0) return 0.0;
    const double dx = x.x() - p.centre.x(), dy = x.y() - p.centre.y();
    if (p.dense) {
        const double V = denseVolume(p);
        const double H = V / (kPi * p.radius * p.radius);
        return (dx * dx + dy * dy <= p.radius * p.radius && dz <= H) ? p.mass / V : 0.0;
    }
    if (p.sy <= 0 || p.sz <= 0) return 0.0;
    const double h = p.centre.z() - settings_.groundZ;
    const double a = p.mass / (std::pow(2.0 * kPi, 1.5) * p.sy * p.sy * p.sz);
    const double horiz = std::exp(-(dx * dx + dy * dy) / (2.0 * p.sy * p.sy));
    const double up = (dz - h) / p.sz, down = (dz + h) / p.sz;
    return a * horiz * (std::exp(-0.5 * up * up) + std::exp(-0.5 * down * down));
}

bool VapourCloud::box(const Puff& p, double c, Eigen::Vector3d& lo, Eigen::Vector3d& hi) const {
    const double g = settings_.groundZ;
    if (p.dense) {
        const double V = denseVolume(p);
        if (p.mass / V < c) return false;
        const double H = V / (kPi * p.radius * p.radius);
        lo = Eigen::Vector3d(p.centre.x() - p.radius, p.centre.y() - p.radius, g);
        hi = Eigen::Vector3d(p.centre.x() + p.radius, p.centre.y() + p.radius, g + H);
        return true;
    }
    const double top = peak(p);
    if (top <= c || c <= 0) return false;
    const double r = std::sqrt(2.0 * std::log(top / c));
    const double h = p.centre.z() - g;
    lo = Eigen::Vector3d(p.centre.x() - r * p.sy, p.centre.y() - r * p.sy, std::max(g, g + h - r * p.sz));
    hi = Eigen::Vector3d(p.centre.x() + r * p.sy, p.centre.y() + r * p.sy, g + h + r * p.sz);
    return true;
}

double VapourCloud::concentration(const Eigen::Vector3d& x) const {
    double c = 0;
    for (const Puff& p : puffs_) c += puffConcentration(p, x);
    return c;
}

double VapourCloud::volumeFraction(const Eigen::Vector3d& x) const {
    return concentration(x) * kR * settings_.ambient / (settings_.pressure * product_.vapourMolar);
}

bool VapourCloud::flammableAt(const Eigen::Vector3d& x) const {
    const double c = concentration(x);
    return c >= lflC_ && c <= uflC_;
}

double VapourCloud::mass() const {
    double m = 0;
    for (const Puff& p : puffs_) m += p.mass;
    return m;
}

bool VapourCloud::flammableBounds(Eigen::Vector3d& lo, Eigen::Vector3d& hi) const {
    // Each puff's box at half the LFL, so puffs that only reach LFL together are inside it too.
    bool any = false;
    for (const Puff& p : puffs_) {
        Eigen::Vector3d a, b;
        if (!box(p, 0.5 * lflC_, a, b)) continue;
        if (!any) lo = a, hi = b;
        else lo = lo.cwiseMin(a), hi = hi.cwiseMax(b);
        any = true;
    }
    return any;
}

bool VapourCloud::cellRange(const Puff& p, double c, const Grid& g, int range[6]) const {
    Eigen::Vector3d a, b;
    if (!box(p, c, a, b)) return false;
    const double d[3] = {g.dxy, g.dxy, g.dz};
    const int n[3] = {g.nx, g.ny, g.nz};
    for (int k = 0; k < 3; ++k) {
        range[2 * k] = std::max(0, static_cast<int>(std::floor((a[k] - g.lo[k]) / d[k])));
        range[2 * k + 1] = std::min(n[k] - 1, static_cast<int>(std::floor((b[k] - g.lo[k]) / d[k])));
        if (range[2 * k + 1] < range[2 * k]) return false;
    }
    return true;
}

bool VapourCloud::sample(double cell, Grid& g) const {
    Eigen::Vector3d lo, hi;
    if (lflC_ <= 0 || !flammableBounds(lo, hi)) return false;
    double dxy = cell, dz = cell;
    if (cell <= 0) {
        // A quarter of the smallest flammable puff across and up.
        double across = 1e30, up = 1e30;
        for (const Puff& p : puffs_) {
            Eigen::Vector3d a, b;
            if (!box(p, 0.5 * lflC_, a, b)) continue;
            across = std::min(across, b.x() - a.x());
            up = std::min(up, b.z() - a.z());
        }
        dxy = std::max(across / 8.0, 0.05);
        dz = std::max(up / 8.0, 0.02);
        const Eigen::Vector3d size = hi - lo;
        const double cells = std::ceil(size.x() / dxy) * std::ceil(size.y() / dxy) * std::ceil(size.z() / dz);
        if (cells > kMaxCells) {
            const double s = std::cbrt(cells / kMaxCells);
            dxy *= s;
            dz *= s;
        }
    }
    g.lo = lo;
    g.dxy = dxy;
    g.dz = dz;
    g.nx = std::max(1, static_cast<int>(std::ceil((hi.x() - lo.x()) / dxy)));
    g.ny = std::max(1, static_cast<int>(std::ceil((hi.y() - lo.y()) / dxy)));
    g.nz = std::max(1, static_cast<int>(std::ceil((hi.z() - lo.z()) / dz)));
    g.c.assign(static_cast<size_t>(g.nx) * g.ny * g.nz, 0.0f);
    for (const Puff& p : puffs_) {
        int r[6];
        if (!cellRange(p, 0.01 * lflC_, g, r)) continue;
        for (int k = r[4]; k <= r[5]; ++k)
            for (int j = r[2]; j <= r[3]; ++j)
                for (int i = r[0]; i <= r[1]; ++i)
                    g.c[g.index(i, j, k)] += static_cast<float>(puffConcentration(p, g.centre(i, j, k)));
    }
    return true;
}

double VapourCloud::flammableMass(double cell) const {
    if (puffs_.empty()) return 0.0;
    if (puffs_.size() == 1 && cell <= 0) {
        const Puff& p = puffs_.front();
        if (p.dense) {
            const double c = peak(p);
            return (c >= lflC_ && c <= uflC_) ? p.mass : 0.0;
        }
        // At the ground (reflected: half of a Gaussian of twice the mass) or high enough that the ground doesn't reflect it.
        const double h = p.centre.z() - settings_.groundZ;
        if (h <= 0.05 * p.sz || h >= 4.0 * p.sz) return puffMassBetween(p.mass, peak(p), lflC_, uflC_);
    }
    Grid g;
    if (!sample(cell, g)) return 0.0;
    const double vol = g.dxy * g.dxy * g.dz;
    double m = 0;
    for (float c : g.c)
        if (c >= lflC_ && c <= uflC_) m += c * vol;
    return m;
}

VapourCloud::FlashFire VapourCloud::ignite(const Eigen::Vector3d& at, double radius, const CongestedVolume* volumes,
                                           int count) {
    FlashFire out;
    out.flameSpeed = flameSpeed();
    Grid g;
    if (!sample(0.0, g)) return out;
    const int n = g.nx * g.ny * g.nz;
    const double diag = 0.5 * std::sqrt(2.0 * g.dxy * g.dxy + g.dz * g.dz);

    // Dijkstra from the cells the flame touches through every cell at or above LFL (the rich core burns as the flame
    // mixes it), with distances between cell centres.
    std::vector<double> dist(n, -1.0);
    using Entry = std::pair<double, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
    for (int k = 0; k < g.nz; ++k)
        for (int j = 0; j < g.ny; ++j)
            for (int i = 0; i < g.nx; ++i) {
                const int id = g.index(i, j, k);
                const double c = g.c[id];
                if (c < lflC_ || c > uflC_) continue;
                if ((g.centre(i, j, k) - at).norm() > radius + diag) continue;
                dist[id] = 0.0;
                open.push({0.0, id});
            }
    if (open.empty()) return out;
    while (!open.empty()) {
        const auto [d, id] = open.top();
        open.pop();
        if (d > dist[id]) continue;
        const int i = id % g.nx, j = (id / g.nx) % g.ny, k = id / (g.nx * g.ny);
        for (int dk = -1; dk <= 1; ++dk)
            for (int dj = -1; dj <= 1; ++dj)
                for (int di = -1; di <= 1; ++di) {
                    if (!di && !dj && !dk) continue;
                    const int a = i + di, b = j + dj, e = k + dk;
                    if (a < 0 || b < 0 || e < 0 || a >= g.nx || b >= g.ny || e >= g.nz) continue;
                    const int nb = g.index(a, b, e);
                    if (g.c[nb] < lflC_) continue;
                    const double step = std::sqrt((di * di + dj * dj) * g.dxy * g.dxy + dk * dk * g.dz * g.dz);
                    if (dist[nb] < 0 || d + step < dist[nb]) {
                        dist[nb] = d + step;
                        open.push({dist[nb], nb});
                    }
                }
    }

    out.ignited = true;
    out.cell = g.dxy;
    const double vol = g.dxy * g.dxy * g.dz;
    std::vector<double> volMass(std::max(count, 0), 0.0);
    std::vector<Eigen::Vector3d> volCentre(std::max(count, 0), Eigen::Vector3d::Zero());
    for (int k = 0; k < g.nz; ++k)
        for (int j = 0; j < g.ny; ++j)
            for (int i = 0; i < g.nx; ++i) {
                const int id = g.index(i, j, k);
                if (dist[id] < 0) continue;
                const Eigen::Vector3d x = g.centre(i, j, k);
                const float t = static_cast<float>(dist[id] / std::max(out.flameSpeed, 1e-3));
                out.cells.push_back(x);
                out.arrival.push_back(t);
                out.duration = std::max(out.duration, static_cast<double>(t));
                const double c = g.c[id];
                if (c > uflC_ || !volumes) continue;
                for (int v = 0; v < count; ++v) {
                    const CongestedVolume& cv = volumes[v];
                    if (cv.level == Congestion::None) continue;
                    if ((x.array() < cv.lo.array()).any() || (x.array() > cv.hi.array()).any()) continue;
                    volMass[v] += c * vol;
                    volCentre[v] += c * vol * x;
                    break;
                }
            }
    for (int v = 0; v < count; ++v) {
        if (volMass[v] <= 0) continue;
        Explosion e;
        e.fuelMass = volMass[v];
        e.centre = volCentre[v] / volMass[v];
        e.level = volumes[v].level;
        e.tntEquivalent =
            physics::kSurfaceBurst * vceYield(e.level) * e.fuelMass * product_.heatOfCombustion / kTntEnergy;
        out.explosions.push_back(e);
    }

    // Use up each puff by the share of its own mass that lay in the burnt cells.
    for (Puff& p : puffs_) {
        int r[6];
        if (!cellRange(p, 0.01 * lflC_, g, r)) continue;
        double all = 0, burnt = 0;
        for (int k = r[4]; k <= r[5]; ++k)
            for (int j = r[2]; j <= r[3]; ++j)
                for (int i = r[0]; i <= r[1]; ++i) {
                    const double c = puffConcentration(p, g.centre(i, j, k));
                    all += c;
                    if (dist[g.index(i, j, k)] >= 0) burnt += c;
                }
        if (all <= 0 || burnt <= 0) continue;
        double share = burnt / all;
        if (share > 0.9) share = 1.0;
        out.burntMass += p.mass * share;
        p.mass *= 1.0 - share;
    }
    puffs_.erase(std::remove_if(puffs_.begin(), puffs_.end(), [](const Puff& p) { return p.mass <= 1e-6; }),
                 puffs_.end());
    return out;
}

}  // namespace dc::fuel
