// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Effects/Plume.h"

#include "Core/Parallel.h"

#include <algorithm>
#include <cmath>

namespace dc::effects {

namespace {
constexpr double kG = 9.81;
constexpr double kCp = 1005;      // J/kg K, air
constexpr double kAir = 287.05;   // J/kg K
constexpr double kPressure = 101325;
constexpr double kKarman = 0.41;
constexpr double kPi = 3.14159265358979323846;
constexpr double kHottest = 900;  // K over the air: no plume leaves its flames hotter (they end at 500-600 K over it)

double airDensity(double t) { return kPressure / (kAir * t); }
}  // namespace

SmokePlume::SmokePlume(const PlumeSettings& s) : s_(s) {}

SmokePlume::Release SmokePlume::release(const PlumeSource& src, const PlumeSettings& s) {
    Release r;
    const double qc = src.convective * src.hrr;
    if (qc <= 0) return r;
    const double ta = s.ambient, rhoA = airDensity(ta), a = s.alpha;
    // Buoyancy flux (top hat: g' w b^2, so without the pi).
    const double f = kG * qc / (kPi * rhoA * kCp * ta);
    // Height above the virtual origin at the flames' mean tip: Heskestad's flame height 0.235 Q^2/5 - 1.02 D less his
    // virtual origin 0.083 Q^2/5 - 1.02 D (Q in kW), so 0.152 Q^2/5 whatever the diameter.
    r.above = std::max(0.152 * std::pow(src.hrr / 1000.0, 0.4), 0.2) + std::max(src.extraHeight, 0.0);
    // Morton, Taylor & Turner's plume at that height: b = 6 alpha z / 5, w and g' from F.
    const double m = std::cbrt(0.9 * a * f);
    r.speed = 5.0 / (6.0 * a) * m / std::cbrt(r.above);
    const double gPrime = 5.0 * f / (6.0 * a) / m * std::pow(r.above, -5.0 / 3.0);
    r.excess = std::min(gPrime * ta / kG, kHottest);
    // The radius that carries the heat at that speed and temperature (wider than MTT's, which assumes small excess).
    const double rho = rhoA * ta / (ta + r.excess);
    r.radius = std::sqrt(qc / (kCp * r.excess * rho * kPi * r.speed));
    return r;
}

Eigen::Vector3d SmokePlume::windAt(const Eigen::Vector3d& wind10, double z) const {
    if (!s_.windProfile) return wind10;
    // The log law, from 1 m (or twice the roughness) to 300 m; above that the same.
    const double z0 = s_.roughness, zz = std::clamp(z, std::max(1.0, 2 * z0), 300.0);
    return wind10 * (std::log(zz / z0) / std::log(10.0 / z0));
}

void SmokePlume::step(double dt, const Eigen::Vector3d& wind, double groundZ) {
    if (dt <= 0) return;
    time_ += dt;
    const double ta = s_.ambient, rhoA = airDensity(ta);
    // New elements from the fire.
    const bool burning = src_.hrr > 0 && src_.convective > 0;
    if (!burning) {
        burning_ = false;
        clock_ = 0;
    } else {
        if (!burning_) {
            ++chain_;
            burning_ = true;
            clock_ = s_.emitEvery;  // the first at once
        } else {
            clock_ += dt;
        }
        const Release r = release(src_, s_);
        while (clock_ >= s_.emitEvery) {
            clock_ -= s_.emitEvery;
            Element e;
            e.x = src_.top;
            const Eigen::Vector3d u = windAt(wind, src_.top.z() - groundZ);
            e.v = Eigen::Vector3d(u.x(), u.y(), r.speed);
            e.excess = r.excess;
            e.mass = src_.convective * src_.hrr * s_.emitEvery / (kCp * r.excess);
            e.h = e.v.norm() * s_.emitEvery;
            e.b = std::sqrt(e.mass * (ta + e.excess) / (rhoA * ta) / (kPi * e.h));
            e.soot = src_.soot * s_.emitEvery;
            e.age = 0;
            e.chain = chain_;
            put_ += e.soot;
            el_.push_back(e);
        }
    }
    // Every element dt further: what it takes in, what lifts it, where it goes.
    const double ustar = kKarman * std::hypot(wind.x(), wind.y()) / std::log(10.0 / s_.roughness);
    const double a = s_.alpha, be = s_.beta;
    parallelFor(el_.size(), 64, [&](std::size_t i0, std::size_t i1) {
        for (std::size_t i = i0; i < i1; ++i) {
            Element& e = el_[i];
            double left = dt;
            for (int guard = 0; left > 1e-9 && guard < 200; ++guard) {
                const double z = std::max(e.x.z() - groundZ, 0.0);
                const Eigen::Vector3d u = windAt(wind, z);
                const Eigen::Vector3d rel = e.v - u;
                const double speed = e.v.norm();
                const Eigen::Vector3d axis = speed > 1e-6 ? Eigen::Vector3d(e.v / speed) : Eigen::Vector3d::UnitZ();
                const double along = std::abs(rel.dot(axis));
                const double across = (rel - rel.dot(axis) * axis).norm();
                // Entrainment, kg/s, through the element's side: alpha its speed along the axis, and beta the flow
                // across it (Briggs's line thermal: dr/dz = beta, with the plume's rise as the flow across it).
                double rate = rhoA * 2 * kPi * e.b * e.h * (a * along + be * across);
                if (s_.turbulence) {
                    // Eddies of the surface layer (as DustField::mix): d(b^2)/dt = 4 K for a Gaussian of e-folding
                    // radius b, taking in the air that widens it.
                    const double l = kKarman * std::max(z, 1.0) / (1 + kKarman * std::max(z, 1.0) / 40.0);
                    rate += rhoA * kPi * e.h * 4 * kKarman * ustar * l;
                }
                double sub = left;
                if (rate > 0) sub = std::min(sub, 0.05 * e.mass / rate);
                if (speed > 1e-6) sub = std::min(sub, 0.3 * e.b / speed);
                sub = std::max(sub, std::min(left, 1e-3));
                const double dm = rate * sub, m1 = e.mass + dm;
                const double excess = e.excess * e.mass / m1;
                Eigen::Vector3d v1 = (e.mass * e.v + dm * u) / m1;
                v1.z() += kG * excess / ta * sub;
                const double speed1 = v1.norm();
                const double h1 = std::max(speed > 1e-6 ? e.h * speed1 / speed : e.h, std::max(0.1, 0.02 * e.b));
                e.x += 0.5 * (e.v + v1) * sub;
                if (e.x.z() < groundZ) {
                    e.x.z() = groundZ;
                    v1.z() = std::max(v1.z(), 0.0);
                }
                e.v = v1;
                e.mass = m1;
                e.excess = excess;
                e.h = h1;
                e.b = std::sqrt(m1 * (ta + excess) / (rhoA * ta) / (kPi * h1));
                e.age += sub;
                left -= sub;
            }
        }
    });
    // Old smoke goes: by then it has spread thin and far.
    std::size_t keep = 0;
    for (std::size_t i = 0; i < el_.size(); ++i) {
        if (el_[i].age > s_.maxAge) {
            dropped_ += el_[i].soot;
            continue;
        }
        el_[keep++] = el_[i];
    }
    el_.resize(keep);
}

double SmokePlume::airborne() const {
    double kg = 0;
    for (const Element& e : el_) kg += e.soot;
    return kg;
}

bool SmokePlume::bounds(Eigen::Vector3d& lo, Eigen::Vector3d& hi, double minExtinction) const {
    bool any = false;
    for (const Element& e : el_) {
        if (s_.sootExtinction * e.soot / (kPi * e.b * e.b * e.h) < minExtinction) continue;
        const Eigen::Vector3d r = Eigen::Vector3d::Constant(2 * e.b);
        if (!any) lo = e.x - r, hi = e.x + r;
        lo = lo.cwiseMin(e.x - r);
        hi = hi.cwiseMax(e.x + r);
        any = true;
    }
    return any;
}

void SmokePlume::splat(const Eigen::Vector3d& origin, double cell, int nx, int ny, int nz, std::vector<float>& out) const {
    out.resize(4 * std::size_t(nx) * ny * nz, 0.f);
    // The elements of each chain as a line of segments, thinned so that each is at least half a radius (and a cell)
    // long: far downwind the elements are tens of metres wide and a few apart. A segment carries the soot of the
    // elements it stands for, spread evenly along it, and across it a Gaussian of the same cross-section as the
    // elements' top hat: C = lambda / (pi r^2) exp(-d^2 / r^2).
    struct Node {
        Eigen::Vector3d x;
        double b, excess, kg;  // kg: the soot of the segment that ends here (a chain's first: its own element's)
        bool first;
    };
    std::vector<Node> nodes;
    nodes.reserve(el_.size());
    double carry = 0;
    for (std::size_t i = 0; i < el_.size(); ++i) {
        const Element& e = el_[i];
        const bool first = i == 0 || el_[i - 1].chain != e.chain;
        const bool last = i + 1 == el_.size() || el_[i + 1].chain != e.chain;
        if (first) {
            nodes.push_back({e.x, e.b, e.excess, e.soot, true});
            carry = 0;
            continue;
        }
        carry += e.soot;
        if (last || (e.x - nodes.back().x).norm() >= std::max(0.5 * e.b, cell)) {
            nodes.push_back({e.x, e.b, e.excess, carry, false});
            carry = 0;
        }
    }
    // What to draw: segments, and balls (a chain of one element, or a segment shorter than half its radius).
    struct Piece {
        Eigen::Vector3d p0, p1;
        double b0, b1, t0, t1, kg;
        bool ball, cap0, cap1;  // cap: the piece ends its chain there, so it rounds off instead of handing over
        Eigen::Vector3d lo = Eigen::Vector3d::Zero(), hi = Eigen::Vector3d::Zero();
    };
    std::vector<Piece> pieces;
    for (std::size_t k = 0; k < nodes.size(); ++k) {
        const Node& n = nodes[k];
        const bool chainEnd = k + 1 == nodes.size() || nodes[k + 1].first;
        if (n.first) {
            if (chainEnd) pieces.push_back({n.x, n.x, n.b, n.b, n.excess, n.excess, n.kg, true, true, true});
            continue;
        }
        const Node& m = nodes[k - 1];
        const double kg = n.kg + (m.first ? m.kg : 0);
        const double len = (n.x - m.x).norm();
        if (len < 0.5 * std::min(m.b, n.b)) {
            pieces.push_back({0.5 * (m.x + n.x), 0.5 * (m.x + n.x), std::max(m.b, n.b), std::max(m.b, n.b), std::max(m.excess, n.excess),
                              std::max(m.excess, n.excess), kg, true, true, true});
            continue;
        }
        pieces.push_back({m.x, n.x, m.b, n.b, m.excess, n.excess, kg, false, m.first, chainEnd});
    }
    for (Piece& q : pieces) {
        const double r = 2 * std::max(q.b0, q.b1);
        q.lo = q.p0.cwiseMin(q.p1) - Eigen::Vector3d::Constant(r);
        q.hi = q.p0.cwiseMax(q.p1) + Eigen::Vector3d::Constant(r);
    }
    const float sigma = float(s_.sootExtinction);
    const double pi15 = std::pow(kPi, 1.5);
    auto cellOf = [&](double v, double o, int n) { return std::clamp(int(std::floor((v - o) / cell - 0.5)), 0, n - 1); };
    // By layers of the box, so that no two threads write the same cell.
    parallelFor(std::size_t(nz), 1, [&](std::size_t z0, std::size_t z1) {
        for (const Piece& q : pieces) {
            const int k0 = std::max(cellOf(q.lo.z(), origin.z(), nz), int(z0)), k1 = std::min(cellOf(q.hi.z(), origin.z(), nz) + 1, int(z1) - 1);
            if (q.hi.z() < origin.z() || q.lo.z() > origin.z() + nz * cell || k0 > k1) continue;
            if (q.hi.x() < origin.x() || q.lo.x() > origin.x() + nx * cell || q.hi.y() < origin.y() || q.lo.y() > origin.y() + ny * cell) continue;
            const int i0 = cellOf(q.lo.x(), origin.x(), nx), i1 = cellOf(q.hi.x(), origin.x(), nx) + 1;
            const int j0 = cellOf(q.lo.y(), origin.y(), ny), j1 = cellOf(q.hi.y(), origin.y(), ny) + 1;
            const Eigen::Vector3d d = q.p1 - q.p0;
            const double dd = d.squaredNorm();
            const double lambda = q.ball ? 0 : q.kg / std::sqrt(dd);
            for (int k = k0; k <= k1; ++k)
                for (int j = j0; j <= std::min(j1, ny - 1); ++j)
                    for (int i = i0; i <= std::min(i1, nx - 1); ++i) {
                        const Eigen::Vector3d p = origin + cell * Eigen::Vector3d(i + 0.5, j + 0.5, k + 0.5);
                        double t = 0;
                        if (!q.ball) {
                            t = (p - q.p0).dot(d) / dd;
                            // Inside a chain each segment draws only its own stretch, so joints aren't drawn twice.
                            if ((t < 0 && !q.cap0) || (t >= 1 && !q.cap1)) continue;
                            t = std::clamp(t, 0.0, 1.0);
                        }
                        const double rr = q.b0 + t * (q.b1 - q.b0);
                        const double d2 = (p - (q.p0 + t * d)).squaredNorm();
                        if (d2 > 4 * rr * rr) continue;
                        const double g = std::exp(-d2 / (rr * rr));
                        const double c = q.ball ? q.kg / (pi15 * rr * rr * rr) * g : lambda / (kPi * rr * rr) * g;
                        const std::size_t at = 4 * (std::size_t(i) + std::size_t(nx) * (std::size_t(j) + std::size_t(ny) * std::size_t(k)));
                        out[at] += sigma * float(c);
                        out[at + 3] = std::max(out[at + 3], float((q.t0 + t * (q.t1 - q.t0)) * g));
                    }
        }
    });
}

}  // namespace dc::effects
