// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Shallow-water spill flow for the game's fuel physics. Finite volumes on a square grid: HLL fluxes (Harten, Lax & van
// Leer) with the hydrostatic reconstruction of Audusse, Bouchut, Bristeau, Klein & Perthame (SIAM J. Sci. Comput. 25,
// 2004), which keeps a pool at rest over any ground and depths non-negative under the CFL limit. The residual film is
// treated as part of the ground for the flow, so it never moves and the mobile layer above it flows as water does.
// Evaporation: D. Mackay & R. S. Matsugu, Can. J. Chem. Eng. 51 (1973), k_m = 0.0048 U^(7/9) Z^(-1/9) Sc^(-2/3) m/s.
// A boiling (liquefied-gas) pool takes its heat from the ground by conduction into a semi-infinite solid,
// q = k (Tg - Tb) / sqrt(pi alpha t) (Shaw & Briscoe 1980).
#include "Fuel/Spill.h"

#include "Fuel/PoolFire.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace dc::fuel {

namespace {
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kPi = 3.14159265358979323846;
constexpr double kSchmidt = 2.0;            // hydrocarbon vapours in air, about
constexpr double kGroundConductivity = 1.4; // W/(m K), concrete
constexpr double kGroundDiffusivity = 7e-7; // m^2/s, concrete

struct Flux {
    double m, un, ut;  // mass, normal momentum, tangential momentum
};

// HLL flux for the shallow-water equations, normal velocity un and tangential ut.
Flux hll(double hL, double uL, double vL, double hR, double uR, double vR) {
    if (hL <= 0 && hR <= 0) return {0, 0, 0};
    const double cL = std::sqrt(kG * hL), cR = std::sqrt(kG * hR);
    const double sL = std::min(uL - cL, uR - cR), sR = std::max(uL + cL, uR + cR);
    const Flux fL{hL * uL, hL * uL * uL + 0.5 * kG * hL * hL, hL * uL * vL};
    const Flux fR{hR * uR, hR * uR * uR + 0.5 * kG * hR * hR, hR * uR * vR};
    if (sL >= 0) return fL;
    if (sR <= 0) return fR;
    const double k = 1.0 / (sR - sL);
    return {(sR * fL.m - sL * fR.m + sL * sR * (hR - hL)) * k,
            (sR * fL.un - sL * fR.un + sL * sR * (hR * uR - hL * uL)) * k,
            (sR * fL.ut - sL * fR.ut + sL * sR * (hR * vR - hL * vL)) * k};
}

// Velocity from momentum over a depth, kept finite as the depth goes to nothing (Kurganov & Petrova 2007).
double speedOf(double q, double h) {
    constexpr double eps = 1e-5;
    if (h <= 1e-9) return 0.0;
    const double h4 = h * h * h * h;
    return std::sqrt(2.0) * h * q / std::sqrt(h4 + std::max(h4, eps * eps * eps * eps));
}
}  // namespace

SpillGrid::SpillGrid(int nx, int ny, double cell, const Eigen::Vector2d& origin, const Product& product,
                     const SpillSettings& s)
    : nx_(std::max(nx, 2)), ny_(std::max(ny, 2)), dx_(cell), origin_(origin), product_(&product), s_(s) {
    const std::size_t n = std::size_t(nx_) * ny_;
    bed_.assign(n, 0.0);
    h_.assign(n, 0.0);
    hu_.assign(n, 0.0);
    hv_.assign(n, 0.0);
    ignitionTime_.assign(n, kInf);
    wetSince_.assign(n, kInf);
    dose_.assign(n, 0.0);
    burning_.assign(n, 0);
    label_.assign(n, -1);
    dh_.assign(n, 0.0);
    dhu_.assign(n, 0.0);
    dhv_.assign(n, 0.0);
}

Eigen::Vector2d SpillGrid::velocity(int i, int j) const {
    const std::size_t k = index(i, j);
    const double m = std::max(0.0, h_[k] - s_.residualDepth);
    return {speedOf(hu_[k], m), speedOf(hv_[k], m)};
}

bool SpillGrid::cellAt(const Eigen::Vector2d& p, int& i, int& j) const {
    i = static_cast<int>(std::floor((p.x() - origin_.x()) / dx_));
    j = static_cast<int>(std::floor((p.y() - origin_.y()) / dx_));
    return i >= 0 && j >= 0 && i < nx_ && j < ny_;
}

Eigen::Vector2d SpillGrid::cellCentre(int i, int j) const {
    return origin_ + Eigen::Vector2d((i + 0.5) * dx_, (j + 0.5) * dx_);
}

void SpillGrid::addVolume(const Eigen::Vector2d& at, double volume, const Eigen::Vector2d& velocity) {
    int i, j;
    if (volume <= 0 || !cellAt(at, i, j)) return;
    const std::size_t k = index(i, j);
    const double dh = volume / (dx_ * dx_);
    if (h_[k] <= 0) wetSince_[k] = t_;
    h_[k] += dh;
    hu_[k] += dh * velocity.x();
    hv_[k] += dh * velocity.y();
    poured_ += volume * (product_->liquefiedGas ? liquidDensity(*product_, product_->boilingPoint) : product_->density);
    const int a0 = std::max(i - 1, 0), a1 = std::min(i + 1, nx_ - 1);
    const int b0 = std::max(j - 1, 0), b1 = std::min(j + 1, ny_ - 1);
    if (i1_ < i0_ || j1_ < j0_) {
        i0_ = a0, i1_ = a1, j0_ = b0, j1_ = b1;
    } else {
        i0_ = std::min(i0_, a0), i1_ = std::max(i1_, a1), j0_ = std::min(j0_, b0), j1_ = std::max(j1_, b1);
    }
}

int SpillGrid::ignite(const Eigen::Vector2d& at, double radius, bool flame, double dt) {
    const double wet = 0.1 * s_.residualDepth;
    const bool aboveFlash = s_.ambient >= product_->flashPoint;
    const double needed = std::max(0.0, product_->flashPoint - s_.ambient) * 1.0;
    int lit = 0;
    const int r = static_cast<int>(std::ceil(radius / dx_)) + 1;
    int ci, cj;
    cellAt(at, ci, cj);
    for (int j = std::max(cj - r, 0); j <= std::min(cj + r, ny_ - 1); ++j)
        for (int i = std::max(ci - r, 0); i <= std::min(ci + r, nx_ - 1); ++i) {
            const std::size_t k = index(i, j);
            if (burning_[k] || h_[k] <= wet) continue;
            if ((cellCentre(i, j) - at).norm() > radius + 0.5 * dx_) continue;
            bool light = aboveFlash;
            if (!light && flame) {
                dose_[k] += dt;
                light = dose_[k] >= needed;
            }
            if (light) {
                burning_[k] = 1;
                ignitionTime_[k] = t_;
                ++lit;
            }
        }
    if (lit) findFires();
    return lit;
}

void SpillGrid::extinguish() {
    std::fill(burning_.begin(), burning_.end(), 0);
    std::fill(ignitionTime_.begin(), ignitionTime_.end(), kInf);
    fires_.clear();
}

double SpillGrid::maxStep() const {
    double lam = 0;
    const double hr = s_.residualDepth;
    for (int j = j0_; j <= j1_; ++j)
        for (int i = i0_; i <= i1_; ++i) {
            const std::size_t k = index(i, j);
            const double m = std::max(0.0, h_[k] - hr);
            if (m <= 0) continue;
            const double c = std::sqrt(kG * m);
            lam = std::max(lam, std::abs(speedOf(hu_[k], m)) + std::abs(speedOf(hv_[k], m)) + 2.0 * c);
        }
    return lam > 0 ? s_.cfl * dx_ / lam : kInf;
}

void SpillGrid::flow(double dt) {
    if (i1_ < i0_) return;
    const double hr = s_.residualDepth, k = dt / dx_;
    for (int j = j0_; j <= j1_; ++j)
        for (int i = i0_; i <= i1_; ++i) dh_[index(i, j)] = dhu_[index(i, j)] = dhv_[index(i, j)] = 0.0;
    auto mobile = [&](std::size_t c) { return std::max(0.0, h_[c] - hr); };
    auto floorOf = [&](std::size_t c) { return bed_[c] + std::min(h_[c], hr); };
    // One face between cells a (left or below) and b; ghost cells (off the grid) copy their neighbour, so liquid runs
    // off the edge freely and a pool at rest against it stays.
    auto face = [&](int ia, int ja, int ib, int jb, bool xDir) {
        const bool ga = ia < 0 || ja < 0, gb = ib >= nx_ || jb >= ny_;
        const std::size_t a = ga ? index(ib, jb) : index(ia, ja), b = gb ? index(ia, ja) : index(ib, jb);
        const double mA = mobile(a), mB = mobile(b);
        if (mA <= 0 && mB <= 0) return;
        const double zA = floorOf(a), zB = floorOf(b);
        const double unA = speedOf(xDir ? hu_[a] : hv_[a], mA), utA = speedOf(xDir ? hv_[a] : hu_[a], mA);
        const double unB = speedOf(xDir ? hu_[b] : hv_[b], mB), utB = speedOf(xDir ? hv_[b] : hu_[b], mB);
        const double zs = std::max(zA, zB);
        const double mAs = std::max(0.0, zA + mA - zs), mBs = std::max(0.0, zB + mB - zs);
        const Flux f = hll(mAs, unA, utA, mBs, unB, utB);
        const double srcA = 0.5 * kG * (mA * mA - mAs * mAs), srcB = 0.5 * kG * (mB * mB - mBs * mBs);
        if (!ga) {
            dh_[a] -= k * f.m;
            (xDir ? dhu_[a] : dhv_[a]) -= k * (f.un + srcA);
            (xDir ? dhv_[a] : dhu_[a]) -= k * f.ut;
        } else {
            lost_ -= dt * dx_ * f.m;
        }
        if (!gb) {
            dh_[b] += k * f.m;
            (xDir ? dhu_[b] : dhv_[b]) += k * (f.un + srcB);
            (xDir ? dhv_[b] : dhu_[b]) += k * f.ut;
        } else {
            lost_ += dt * dx_ * f.m;
        }
    };
    for (int j = j0_; j <= j1_; ++j)
        for (int i = i0_ - 1; i <= i1_; ++i)
            if (!(i < 0 && i + 1 >= nx_)) face(i, j, i + 1, j, true);
    for (int j = j0_ - 1; j <= j1_; ++j)
        for (int i = i0_; i <= i1_; ++i) face(i, j, i, j + 1, false);

    const double n2 = s_.manning * s_.manning, nu = product_->viscosity;
    int ni0 = nx_, ni1 = -1, nj0 = ny_, nj1 = -1;
    for (int j = j0_; j <= j1_; ++j)
        for (int i = i0_; i <= i1_; ++i) {
            const std::size_t c = index(i, j);
            const bool wasDry = h_[c] <= 0;
            h_[c] += dh_[c];
            hu_[c] += dhu_[c];
            hv_[c] += dhv_[c];
            if (h_[c] < 1e-12) {
                h_[c] = hu_[c] = hv_[c] = 0.0;
                burning_[c] = 0;
                ignitionTime_[c] = kInf;
                wetSince_[c] = kInf;
                continue;
            }
            if (wasDry) wetSince_[c] = t_;
            const double m = mobile(c);
            if (m <= 1e-9) {
                hu_[c] = hv_[c] = 0.0;
            } else {
                // Friction, implicit: Manning's turbulent law or a laminar film's 3 nu / h^2, whichever is stronger.
                const double u = speedOf(hu_[c], m), v = speedOf(hv_[c], m), sp = std::hypot(u, v);
                const double h = h_[c];
                const double cf = std::max(kG * n2 * sp / std::pow(h, 4.0 / 3.0), 3.0 * nu / (h * h));
                const double scale = 1.0 / (1.0 + dt * cf);
                hu_[c] *= scale;
                hv_[c] *= scale;
            }
            ni0 = std::min(ni0, i), ni1 = std::max(ni1, i), nj0 = std::min(nj0, j), nj1 = std::max(nj1, j);
        }
    if (ni1 < ni0) {
        i0_ = 0, i1_ = -1, j0_ = 0, j1_ = -1;
        return;
    }
    i0_ = std::max(ni0 - 1, 0), i1_ = std::min(ni1 + 1, nx_ - 1);
    j0_ = std::max(nj0 - 1, 0), j1_ = std::min(nj1 + 1, ny_ - 1);
}

void SpillGrid::findFires() {
    fires_.clear();
    if (i1_ < i0_) return;
    for (int j = j0_; j <= j1_; ++j)
        for (int i = i0_; i <= i1_; ++i) label_[index(i, j)] = -1;
    std::vector<std::size_t> stack;
    for (int j = j0_; j <= j1_; ++j)
        for (int i = i0_; i <= i1_; ++i) {
            const std::size_t s = index(i, j);
            if (!burning_[s] || label_[s] >= 0) continue;
            const int id = static_cast<int>(fires_.size());
            Fire f;
            f.lo = f.hi = cellCentre(i, j);
            double n = 0, zsum = 0;
            Eigen::Vector2d csum = Eigen::Vector2d::Zero();
            stack.assign(1, s);
            label_[s] = id;
            while (!stack.empty()) {
                const std::size_t c = stack.back();
                stack.pop_back();
                const int ci = static_cast<int>(c % nx_), cj = static_cast<int>(c / nx_);
                const Eigen::Vector2d p = cellCentre(ci, cj);
                csum += p;
                zsum += bed_[c] + h_[c];
                n += 1;
                f.lo = f.lo.cwiseMin(p), f.hi = f.hi.cwiseMax(p);
                const int di[4] = {1, -1, 0, 0}, dj[4] = {0, 0, 1, -1};
                for (int q = 0; q < 4; ++q) {
                    const int a = ci + di[q], b = cj + dj[q];
                    if (a < i0_ || b < j0_ || a > i1_ || b > j1_) continue;
                    const std::size_t o = index(a, b);
                    if (burning_[o] && label_[o] < 0) label_[o] = id, stack.push_back(o);
                }
            }
            f.area = n * dx_ * dx_;
            f.centre = csum / n;
            f.groundZ = zsum / n;
            f.diameter = std::sqrt(4.0 * f.area / kPi);
            f.burnRate = burningRate(*product_, f.diameter);
            f.hrr = f.burnRate * f.area * product_->heatOfCombustion;
            f.lo -= Eigen::Vector2d::Constant(0.5 * dx_);
            f.hi += Eigen::Vector2d::Constant(0.5 * dx_);
            fires_.push_back(f);
        }
}

void SpillGrid::spreadFlame() {
    if (i1_ < i0_) return;
    const double wet = 0.1 * s_.residualDepth;
    const double v = s_.ambient >= product_->flashPoint ? s_.spreadAboveFlash : s_.spreadBelowFlash;
    if (v <= 0) return;
    using Item = std::pair<double, std::size_t>;
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> q;
    for (int j = j0_; j <= j1_; ++j)
        for (int i = i0_; i <= i1_; ++i) {
            const std::size_t c = index(i, j);
            if (burning_[c]) q.push({ignitionTime_[c], c});
        }
    const double diag = std::sqrt(2.0) * dx_;
    while (!q.empty()) {
        const auto [tc, c] = q.top();
        q.pop();
        if (tc > ignitionTime_[c]) continue;
        const int ci = static_cast<int>(c % nx_), cj = static_cast<int>(c / nx_);
        for (int b = cj - 1; b <= cj + 1; ++b)
            for (int a = ci - 1; a <= ci + 1; ++a) {
                if ((a == ci && b == cj) || a < 0 || b < 0 || a >= nx_ || b >= ny_) continue;
                const std::size_t o = index(a, b);
                if (burning_[o] || h_[o] <= wet) continue;
                // The flame reaches it at tn; a time set on an earlier step stands (it is lit once the clock passes it).
                const double tn = std::min(ignitionTime_[o], tc + (a != ci && b != cj ? diag : dx_) / v);
                ignitionTime_[o] = tn;
                if (tn <= t_) {
                    burning_[o] = 1;
                    q.push({tn, o});
                }
            }
    }
}

void SpillGrid::burnAndEvaporate(double dt) {
    if (i1_ < i0_) return;
    const Product& p = *product_;
    const double rho = p.liquefiedGas ? liquidDensity(p, p.boilingPoint) : p.density;
    const double area = dx_ * dx_;
    // Burning: each burning area at the rate for its size.
    for (int j = j0_; j <= j1_; ++j)
        for (int i = i0_; i <= i1_; ++i) {
            const std::size_t c = index(i, j);
            if (!burning_[c]) continue;
            const int id = label_[c];
            const double rate = id >= 0 && id < int(fires_.size()) ? fires_[id].burnRate : burningRate(p, dx_);
            const double dv = std::min(h_[c] * area, rate * dt * area / rho);
            h_[c] -= dv / area;
            burnt_ += dv * rho;
            if (h_[c] <= 1e-7) {
                h_[c] = hu_[c] = hv_[c] = 0.0;
                burning_[c] = 0;
                ignitionTime_[c] = kInf;
            }
        }
    // Evaporation from the wet ground that isn't burning.
    double wetCells = 0;
    for (int j = j0_; j <= j1_; ++j)
        for (int i = i0_; i <= i1_; ++i) {
            const std::size_t c = index(i, j);
            if (h_[c] > 0 && !burning_[c]) wetCells += 1;
        }
    if (wetCells <= 0) return;
    double flux = 0;  // kg/(m^2 s), for an ordinary liquid (same for every cell)
    if (!p.liquefiedGas) {
        if (evaporated_ >= p.evaporable * poured_) return;
        const double Z = std::sqrt(4.0 * wetCells * area / kPi);
        const double km = 0.0048 * std::pow(std::max(s_.windSpeed, 0.5), 7.0 / 9.0) * std::pow(std::max(Z, 0.1), -1.0 / 9.0) *
                          std::pow(kSchmidt, -2.0 / 3.0);
        flux = km * vapourPressure(p, s_.ambient) * p.vapourMolar / (kR * s_.ambient);
    }
    const double hfg = latentHeat(p, p.boilingPoint);
    for (int j = j0_; j <= j1_; ++j)
        for (int i = i0_; i <= i1_; ++i) {
            const std::size_t c = index(i, j);
            if (h_[c] <= 0 || burning_[c]) continue;
            double rate = flux;
            if (p.liquefiedGas) {
                const double since = std::max(t_ - wetSince_[c], 1.0);
                const double q = kGroundConductivity * std::max(s_.ambient - p.boilingPoint, 0.0) /
                                 std::sqrt(kPi * kGroundDiffusivity * since);
                rate = q / hfg;
            }
            const double dm = std::min(h_[c] * area * rho, rate * dt * area);
            h_[c] -= dm / (area * rho);
            evaporated_ += dm;
            vapour_ += dm;
            vapourMoment_ += dm * cellCentre(i, j);
            if (h_[c] <= 1e-9) h_[c] = hu_[c] = hv_[c] = 0.0;
        }
}

double SpillGrid::takeVapour(Eigen::Vector2d& centre) {
    const double m = vapour_;
    centre = m > 0 ? Eigen::Vector2d(vapourMoment_ / m) : Eigen::Vector2d::Zero();
    vapour_ = 0;
    vapourMoment_.setZero();
    return m;
}

void SpillGrid::step(double dt) {
    if (dt <= 0) return;
    double left = dt;
    int guard = 0;
    while (left > 1e-12 && guard++ < 20000) {
        const double h = std::min(left, maxStep());
        flow(h);
        left -= h;
    }
    t_ += dt;
    spreadFlame();
    findFires();
    burnAndEvaporate(dt);
}

double SpillGrid::volume() const {
    double v = 0;
    for (int j = j0_; j <= j1_; ++j)
        for (int i = i0_; i <= i1_; ++i) v += h_[index(i, j)];
    return v * dx_ * dx_;
}

double SpillGrid::wetArea() const {
    double n = 0;
    const double wet = 0.1 * s_.residualDepth;
    for (int j = j0_; j <= j1_; ++j)
        for (int i = i0_; i <= i1_; ++i) n += h_[index(i, j)] > wet ? 1 : 0;
    return n * dx_ * dx_;
}

double SpillGrid::burningArea() const {
    double a = 0;
    for (const Fire& f : fires_) a += f.area;
    return a;
}

}  // namespace dc::fuel
