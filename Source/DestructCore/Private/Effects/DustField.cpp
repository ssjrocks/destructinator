// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Effects/DustField.h"

#include "Core/Parallel.h"

#include <algorithm>
#include <cmath>

namespace dc::effects {

namespace {
constexpr double kG = 9.81;
constexpr double kAirDensity = 1.2;      // kg/m^3, near sea level at 15 C
constexpr double kAirViscosity = 1.81e-5;  // Pa s
constexpr double kAirHeat = 1005;        // J/(kg K)
constexpr double kAirTemp = 288;         // K
// Extinction efficiency of particles much larger than the wavelength (the extinction paradox: twice their
// cross-section, half of it diffraction into a narrow forward cone).
constexpr double kExtinctionEfficiency = 2.0;

// Terminal speed of a sphere settling in air: Stokes' law with the Schiller-Naumann drag correction
// (1 + 0.15 Re^0.687), which matters from about 40 um up.
double settlingSpeed(double d, double rho) {
    double v = (rho - kAirDensity) * kG * d * d / (18 * kAirViscosity);
    for (int i = 0; i < 30; ++i) {
        const double re = kAirDensity * v * d / kAirViscosity;
        v = (rho - kAirDensity) * kG * d * d / (18 * kAirViscosity * (1 + 0.15 * std::pow(re, 0.687)));
    }
    return v;
}

// Trilinear sample of a cell-centred field at continuous lattice coordinates (g = position / cell - 0.5), with
// zero outside the box (dust and warmth beyond it are not ours), held at the floor below the ground.
float sampleZeroPadded(const std::vector<float>& f, int nx, int ny, int nz, double gx, double gy, double gz) {
    gz = std::max(gz, 0.0);
    const int i0 = int(std::floor(gx)), j0 = int(std::floor(gy)), k0 = int(std::floor(gz));
    const float fx = float(gx - i0), fy = float(gy - j0), fz = float(gz - k0);
    float acc = 0;
    for (int dk = 0; dk < 2; ++dk) {
        const int k = k0 + dk;
        if (k < 0 || k >= nz) continue;
        const float wz = dk ? fz : 1 - fz;
        for (int dj = 0; dj < 2; ++dj) {
            const int j = j0 + dj;
            if (j < 0 || j >= ny) continue;
            const float wy = dj ? fy : 1 - fy;
            for (int di = 0; di < 2; ++di) {
                const int i = i0 + di;
                if (i < 0 || i >= nx) continue;
                acc += (di ? fx : 1 - fx) * wy * wz * f[std::size_t(i) + std::size_t(nx) * (j + std::size_t(ny) * k)];
            }
        }
    }
    return acc;
}

// Trilinear sample with the lattice held at its edges (velocities inside the box).
float sampleClamped(const std::vector<float>& f, int nx, int ny, int nz, double gx, double gy, double gz) {
    gx = std::clamp(gx, 0.0, double(nx - 1));
    gy = std::clamp(gy, 0.0, double(ny - 1));
    gz = std::clamp(gz, 0.0, double(nz - 1));
    const int i0 = std::min(int(gx), nx - 2 < 0 ? 0 : nx - 2), j0 = std::min(int(gy), ny - 2 < 0 ? 0 : ny - 2),
              k0 = std::min(int(gz), nz - 2 < 0 ? 0 : nz - 2);
    const int i1 = std::min(i0 + 1, nx - 1), j1 = std::min(j0 + 1, ny - 1), k1 = std::min(k0 + 1, nz - 1);
    const float fx = float(gx - i0), fy = float(gy - j0), fz = float(gz - k0);
    auto at = [&](int i, int j, int k) { return f[std::size_t(i) + std::size_t(nx) * (j + std::size_t(ny) * k)]; };
    const float c00 = at(i0, j0, k0) + fx * (at(i1, j0, k0) - at(i0, j0, k0));
    const float c10 = at(i0, j1, k0) + fx * (at(i1, j1, k0) - at(i0, j1, k0));
    const float c01 = at(i0, j0, k1) + fx * (at(i1, j0, k1) - at(i0, j0, k1));
    const float c11 = at(i0, j1, k1) + fx * (at(i1, j1, k1) - at(i0, j1, k1));
    const float c0 = c00 + fy * (c10 - c00), c1 = c01 + fy * (c11 - c01);
    return c0 + fz * (c1 - c0);
}

// Moves a face's velocity by delta, but no further than the source's own speed along it: debris drags air along,
// never past its own speed.
float pushed(float cur, float delta, float source) {
    if (delta > 0) return std::max(cur, std::min(cur + delta, source));
    if (delta < 0) return std::min(cur, std::max(cur + delta, source));
    return cur;
}
}  // namespace

DustField::DustField(const DustSettings& s) : s_(s) {
    s_.nx = std::max(2, s_.nx + (s_.nx & 1));
    s_.ny = std::max(2, s_.ny + (s_.ny & 1));
    s_.nz = std::max(2, s_.nz + (s_.nz & 1));
    NX = s_.nx / 2, NY = s_.ny / 2, NZ = s_.nz / 2;
    H = 2 * s_.cell;
    for (DustBin& b : s_.bins) {
        b.settling = settlingSpeed(b.diameter, s_.particleDensity);
        b.extinction = 3 * kExtinctionEfficiency / (2 * s_.particleDensity * b.diameter);
    }
    u_.assign(std::size_t(NX + 1) * NY * NZ, 0.f);
    v_.assign(std::size_t(NX) * (NY + 1) * NZ, 0.f);
    w_.assign(std::size_t(NX) * NY * (NZ + 1), 0.f);
    phi_.assign(std::size_t(NX) * NY * NZ, 0.f);
    div_ = heat_ = load_ = phi_;
    for (auto& d : dust_) d.assign(std::size_t(s_.nx) * s_.ny * s_.nz, 0.f);
}

bool DustField::contains(const Eigen::Vector3d& p, double margin) const {
    const Eigen::Vector3d l = p - s_.origin, e = extent();
    return l.x() >= margin && l.y() >= margin && l.x() <= e.x() - margin && l.y() <= e.y() - margin &&
           l.z() >= -margin && l.z() <= e.z() - margin;
}

Eigen::Vector3d DustField::extent() const { return Eigen::Vector3d(s_.nx, s_.ny, s_.nz) * s_.cell; }

double DustField::windAt(double z) const {
    // Logarithmic wind profile of the surface layer, scaled to 1 at 10 m.
    const double z0 = s_.roughness;
    return std::log(std::max(z, z0 * 1.01) / z0) / std::log(10.0 / z0);
}

double DustField::airborne(int bin) const {
    double sum = 0;
    for (const float c : dust_[bin]) sum += c;
    return sum * s_.cell * s_.cell * s_.cell;
}

void DustField::addDust(const DustPuff& p) {
    if (p.kg > 0 || p.heat > 0) puffs_.push_back(p);
}

void DustField::pushAir(const AirPush& p) { pushes_.push_back(p); }

Eigen::Vector3d DustField::air(const Eigen::Vector3d& l, const std::vector<float>& u, const std::vector<float>& v,
                               const std::vector<float>& w, const Eigen::Vector3d& wind) const {
    const Eigen::Vector3d e = extent();
    if (l.x() < 0 || l.y() < 0 || l.x() > e.x() || l.y() > e.y() || l.z() > e.z()) {
        const double f = windAt(std::clamp(l.z(), 0.0, e.z()));
        return Eigen::Vector3d(wind.x() * f, wind.y() * f, 0);
    }
    const double x = l.x() / H, y = l.y() / H, z = std::max(l.z(), 0.0) / H;
    return Eigen::Vector3d(sampleClamped(u, NX + 1, NY, NZ, x, y - 0.5, z - 0.5),
                           sampleClamped(v, NX, NY + 1, NZ, x - 0.5, y, z - 0.5),
                           sampleClamped(w, NX, NY, NZ + 1, x - 0.5, y - 0.5, z));
}

Eigen::Vector3d DustField::velocity(const Eigen::Vector3d& p) const { return air(p - s_.origin, u_, v_, w_, Eigen::Vector3d::Zero()); }

double DustField::concentration(const Eigen::Vector3d& p) const {
    const Eigen::Vector3d g = (p - s_.origin) / s_.cell - Eigen::Vector3d::Constant(0.5);
    double c = 0;
    for (const auto& d : dust_) c += sampleZeroPadded(d, s_.nx, s_.ny, s_.nz, g.x(), g.y(), g.z());
    return c;
}

double DustField::warmth(const Eigen::Vector3d& p) const {
    const Eigen::Vector3d g = (p - s_.origin) / H - Eigen::Vector3d::Constant(0.5);
    return sampleZeroPadded(heat_, NX, NY, NZ, g.x(), g.y(), g.z());
}

void DustField::applySources() {
    const double vol = s_.cell * s_.cell * s_.cell, airVol = H * H * H;
    const Eigen::Vector3d e = extent();
    for (const DustPuff& p : puffs_) {
        // Spread over the cells within its radius (at least most of a cell), weights falling to zero at the edge.
        const Eigen::Vector3d l = (p.at - s_.origin).cwiseMax(Eigen::Vector3d::Constant(1e-3)).cwiseMin(e - Eigen::Vector3d::Constant(1e-3));
        auto spread = [&](double cell, int nx, int ny, int nz, double radius, auto&& add) {
            const double r = std::max(radius, 0.75 * cell);
            const int i0 = std::max(0, int(std::floor((l.x() - r) / cell))), i1 = std::min(nx - 1, int(std::floor((l.x() + r) / cell)));
            const int j0 = std::max(0, int(std::floor((l.y() - r) / cell))), j1 = std::min(ny - 1, int(std::floor((l.y() + r) / cell)));
            const int k0 = std::max(0, int(std::floor((l.z() - r) / cell))), k1 = std::min(nz - 1, int(std::floor((l.z() + r) / cell)));
            double sum = 0;
            for (int pass = 0; pass < 2; ++pass)
                for (int k = k0; k <= k1; ++k)
                    for (int j = j0; j <= j1; ++j)
                        for (int i = i0; i <= i1; ++i) {
                            const Eigen::Vector3d c((i + 0.5) * cell, (j + 0.5) * cell, (k + 0.5) * cell);
                            const double wgt = std::max(0.0, 1.0 - (c - l).squaredNorm() / (r * r));
                            if (pass == 0) sum += wgt;
                            else if (wgt > 0) add(i, j, k, wgt / sum);
                        }
            if (sum <= 0) add(std::clamp(int(l.x() / cell), 0, nx - 1), std::clamp(int(l.y() / cell), 0, ny - 1),
                              std::clamp(int(l.z() / cell), 0, nz - 1), 1.0);
        };
        if (p.kg > 0) {
            spread(s_.cell, s_.nx, s_.ny, s_.nz, p.radius, [&](int i, int j, int k, double f) {
                for (int b = 0; b < 2; ++b) dust_[b][id(i, j, k)] += float(p.kg * s_.bins[b].share * f / vol);
            });
            put_ += p.kg;
        }
        if (p.heat > 0)
            spread(H, NX, NY, NZ, p.radius, [&](int i, int j, int k, double f) {
                heat_[ic(i, j, k)] += float(p.heat * f / (kAirDensity * kAirHeat * airVol));
            });
    }
    puffs_.clear();
    for (const AirPush& p : pushes_) {
        const Eigen::Vector3d l = p.at - s_.origin;
        const int i = int(std::floor(l.x() / H)), j = int(std::floor(l.y() / H)), k = int(std::floor(l.z() / H));
        if (i < 0 || j < 0 || k < 0 || i >= NX || j >= NY || k >= NZ) continue;
        const Eigen::Vector3d d = p.impulse / (kAirDensity * airVol);
        for (int f = 0; f < 2; ++f) {
            float& a = u_[iu(i + f, j, k)];
            a = pushed(a, float(d.x()), float(p.velocity.x()));
            float& b = v_[iv(i, j + f, k)];
            b = pushed(b, float(d.y()), float(p.velocity.y()));
            if (k + f > 0) {  // (the ground face stays shut)
                float& c = w_[iw(i, j, k + f)];
                c = pushed(c, float(d.z()), float(p.velocity.z()));
            }
        }
    }
    pushes_.clear();
}

void DustField::advectAir(double dt, const Eigen::Vector3d& wind) {
    u0_ = u_, v0_ = v_, w0_ = w_;
    // Semi-Lagrangian, traced back with the midpoint rule.
    auto back = [&](const Eigen::Vector3d& x) {
        const Eigen::Vector3d a = air(x, u0_, v0_, w0_, wind);
        const Eigen::Vector3d b = air(x - 0.5 * dt * a, u0_, v0_, w0_, wind);
        return Eigen::Vector3d(x - dt * b);
    };
    parallelFor(std::size_t(NZ) + 1, 1, [&](std::size_t k0, std::size_t k1) {
        for (int k = int(k0); k < int(k1); ++k)
            for (int j = 0; j <= NY; ++j)
                for (int i = 0; i <= NX; ++i) {
                    if (k < NZ && j < NY) u_[iu(i, j, k)] = float(air(back(Eigen::Vector3d(i * H, (j + 0.5) * H, (k + 0.5) * H)), u0_, v0_, w0_, wind).x());
                    if (k < NZ && i < NX) v_[iv(i, j, k)] = float(air(back(Eigen::Vector3d((i + 0.5) * H, j * H, (k + 0.5) * H)), u0_, v0_, w0_, wind).y());
                    if (k > 0 && i < NX && j < NY)
                        w_[iw(i, j, k)] = float(air(back(Eigen::Vector3d((i + 0.5) * H, (j + 0.5) * H, k * H)), u0_, v0_, w0_, wind).z());
                }
    });
}

void DustField::forces(double dt, const Eigen::Vector3d& wind) {
    // The dust's weight in the air, per air cell (kg/m^3), from the dust cells inside it.
    parallelFor(std::size_t(NZ), 1, [&](std::size_t k0, std::size_t k1) {
        for (int k = int(k0); k < int(k1); ++k)
            for (int j = 0; j < NY; ++j)
                for (int i = 0; i < NX; ++i) {
                    float sum = 0;
                    for (int c = 0; c < 8; ++c) {
                        const int di = 2 * i + (c & 1), dj = 2 * j + ((c >> 1) & 1), dk = 2 * k + (c >> 2);
                        sum += dust_[0][id(di, dj, dk)] + dust_[1][id(di, dj, dk)];
                    }
                    load_[ic(i, j, k)] = sum * 0.125f;
                }
    });
    // Buoyancy (Boussinesq): warm air rises by g dT / T; dust-laden air sinks by g c / rho_air, a dust load of 12 g/m^3
    // weighing as much as 3 K of warmth lifts.
    const float nudge = float(1 - std::exp(-dt / std::max(s_.windTime, 1e-3)));
    parallelFor(std::size_t(NZ) + 1, 1, [&](std::size_t k0, std::size_t k1) {
        for (int k = int(k0); k < int(k1); ++k)
            for (int j = 0; j <= NY; ++j)
                for (int i = 0; i <= NX; ++i) {
                    if (k < NZ && j < NY) {
                        float& a = u_[iu(i, j, k)];
                        a += nudge * (float(wind.x() * windAt((k + 0.5) * H)) - a);
                    }
                    if (k < NZ && i < NX) {
                        float& b = v_[iv(i, j, k)];
                        b += nudge * (float(wind.y() * windAt((k + 0.5) * H)) - b);
                    }
                    if (k > 0 && i < NX && j < NY) {
                        const int lo = ic(i, j, k - 1), hi = k < NZ ? ic(i, j, k) : lo;
                        const double t = 0.5 * (heat_[lo] + heat_[hi]), c = 0.5 * (load_[lo] + load_[hi]);
                        float& c3 = w_[iw(i, j, k)];
                        c3 += float(dt * kG * (t / kAirTemp - c / kAirDensity));
                        c3 -= nudge * c3;
                    }
                }
    });
}

void DustField::project() {
    // The air is incompressible: solve lap(phi) = div(u) by red-black over-relaxation, then u -= grad(phi). The ground
    // is shut (no flow through it); the sides and the top are open to the air round the box (phi = 0 beyond them).
    const float h2 = float(H * H), inv = float(1 / H);
    parallelFor(std::size_t(NZ), 1, [&](std::size_t k0, std::size_t k1) {
        for (int k = int(k0); k < int(k1); ++k)
            for (int j = 0; j < NY; ++j)
                for (int i = 0; i < NX; ++i)
                    div_[ic(i, j, k)] = (u_[iu(i + 1, j, k)] - u_[iu(i, j, k)] + v_[iv(i, j + 1, k)] - v_[iv(i, j, k)] +
                                         w_[iw(i, j, k + 1)] - w_[iw(i, j, k)]) * inv;
    });
    const float omega = 1.7f;
    for (int it = 0; it < s_.pressureIterations; ++it)
        for (int colour = 0; colour < 2; ++colour)
            parallelFor(std::size_t(NZ), 1, [&](std::size_t k0, std::size_t k1) {
                for (int k = int(k0); k < int(k1); ++k)
                    for (int j = 0; j < NY; ++j)
                        for (int i = (j + k + colour) & 1; i < NX; i += 2) {
                            float sum = 0, diag = 4;
                            if (i > 0) sum += phi_[ic(i - 1, j, k)];
                            if (i < NX - 1) sum += phi_[ic(i + 1, j, k)];
                            if (j > 0) sum += phi_[ic(i, j - 1, k)];
                            if (j < NY - 1) sum += phi_[ic(i, j + 1, k)];
                            if (k > 0) sum += phi_[ic(i, j, k - 1)], diag += 1;
                            if (k < NZ - 1) sum += phi_[ic(i, j, k + 1)];
                            diag += 1;  // above: a neighbour, or the open top
                            float& p = phi_[ic(i, j, k)];
                            p += omega * ((sum - div_[ic(i, j, k)] * h2) / diag - p);
                        }
            });
    auto phi = [&](int i, int j, int k) {
        return (i < 0 || j < 0 || i >= NX || j >= NY || k >= NZ) ? 0.f : phi_[ic(i, j, k)];
    };
    parallelFor(std::size_t(NZ) + 1, 1, [&](std::size_t k0, std::size_t k1) {
        for (int k = int(k0); k < int(k1); ++k)
            for (int j = 0; j <= NY; ++j)
                for (int i = 0; i <= NX; ++i) {
                    if (k < NZ && j < NY) u_[iu(i, j, k)] -= (phi(i, j, k) - phi(i - 1, j, k)) * inv;
                    if (k < NZ && i < NX) v_[iv(i, j, k)] -= (phi(i, j, k) - phi(i, j - 1, k)) * inv;
                    if (k > 0 && i < NX && j < NY) w_[iw(i, j, k)] -= (phi(i, j, k) - phi(i, j, k - 1)) * inv;
                }
    });
}

void DustField::advectHeat(double dt, const Eigen::Vector3d& wind) {
    heat0_ = heat_;
    const float keep = float(std::exp(-dt / std::max(s_.heatTime, 1e-3)));
    parallelFor(std::size_t(NZ), 1, [&](std::size_t k0, std::size_t k1) {
        for (int k = int(k0); k < int(k1); ++k)
            for (int j = 0; j < NY; ++j)
                for (int i = 0; i < NX; ++i) {
                    const Eigen::Vector3d x((i + 0.5) * H, (j + 0.5) * H, (k + 0.5) * H);
                    const Eigen::Vector3d b = (x - dt * air(x, u_, v_, w_, wind)) / H - Eigen::Vector3d::Constant(0.5);
                    heat_[ic(i, j, k)] = keep * sampleZeroPadded(heat0_, NX, NY, NZ, b.x(), b.y(), b.z());
                }
    });
}

void DustField::advectDust(double dt, const Eigen::Vector3d& wind) {
    const double c = s_.cell, area = c * c, vol = area * c;
    const int nx = s_.nx, ny = s_.ny, nz = s_.nz;
    for (int b = 0; b < 2; ++b) {
        const double fall = s_.bins[b].settling;
        std::vector<float>& d = dust_[b];
        // The step's budget, kg: what is in the air now, what settles onto the ground from the bottom cells, and what
        // the air carries out through the open sides and top (upwind: from the cells along them).
        double before = 0, floor = 0, out = 0;
        for (const float x : d) before += x;
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i) floor += d[id(i, j, 0)];
        auto leaving = [&](int i, int j, int k, const Eigen::Vector3d& outward) {
            const float x = d[id(i, j, k)];
            if (x <= 0) return;
            Eigen::Vector3d a = air(Eigen::Vector3d((i + 0.5) * c, (j + 0.5) * c, (k + 0.5) * c), u_, v_, w_, wind);
            a.z() -= fall;
            out += std::max(0.0, a.dot(outward)) * x;
        };
        for (int k = 0; k < nz; ++k) {
            for (int j = 0; j < ny; ++j) {
                leaving(0, j, k, -Eigen::Vector3d::UnitX());
                leaving(nx - 1, j, k, Eigen::Vector3d::UnitX());
            }
            for (int i = 0; i < nx; ++i) {
                leaving(i, 0, k, -Eigen::Vector3d::UnitY());
                leaving(i, ny - 1, k, Eigen::Vector3d::UnitY());
            }
        }
        for (int j = 0; j < ny; ++j)
            for (int i = 0; i < nx; ++i) leaving(i, j, nz - 1, Eigen::Vector3d::UnitZ());
        const double settled = floor * area * fall * dt, exited = out * area * dt;
        dust0_ = d;
        parallelFor(std::size_t(nz), 1, [&](std::size_t k0, std::size_t k1) {
            for (int k = int(k0); k < int(k1); ++k)
                for (int j = 0; j < ny; ++j)
                    for (int i = 0; i < nx; ++i) {
                        const Eigen::Vector3d x((i + 0.5) * c, (j + 0.5) * c, (k + 0.5) * c);
                        Eigen::Vector3d a = air(x, u_, v_, w_, wind);
                        a.z() -= fall;
                        const Eigen::Vector3d g = (x - dt * a) / c - Eigen::Vector3d::Constant(0.5);
                        d[id(i, j, k)] = sampleZeroPadded(dust0_, nx, ny, nz, g.x(), g.y(), g.z());
                    }
        });
        // Semi-Lagrangian steps don't keep mass exactly (by a fraction of a percent a step in a sheared flow): scale
        // the dust to what the budget says is left, so what is put in always equals what is in the air, settled or
        // gone out of the box.
        double after = 0;
        for (const float x : d) after += x;
        const double want = std::max(0.0, before * vol - settled - exited), have = after * vol;
        if (have > 1e-12) {
            const float scale = float(want / have);
            correction_ = std::max(correction_, std::abs(double(scale) - 1.0));
            if (scale != 1.f)
                parallelFor(d.size(), 4096, [&](std::size_t i0, std::size_t i1) {
                    for (std::size_t i = i0; i < i1; ++i) d[i] *= scale;
                });
        }
        deposited_ += settled;
        exited_ += exited;
    }
}

// Eddies finer than the air cells mix dust and heat down their gradients, as a diffusivity K (m^2/s) per air cell:
// - the surface layer's turbulence in the wind (neutral, Monin-Obukhov): K = kappa u* l, with the friction velocity
//   u* = kappa U10 / ln(10 / z0) of the logarithmic profile and Blackadar's mixing length l = kappa z / (1 + kappa z /
//   40 m) (Blackadar 1962; Stull, "An introduction to boundary layer meteorology", 1988, 6.4 and 9.7);
// - the shear the collapse stirs up in the box: Smagorinsky's eddy viscosity (C_s H)^2 |S|, C_s = 0.17 (Lilly 1967),
//   from the resolved strain rate S of the air cells.
// Both over a turbulent Schmidt number of 0.7. Explicit, in conservative (flux) form with no flux through the box's
// faces, so the dust's mass doesn't change; K is held below the explicit limit c^2 / (6 dt).
void DustField::mix(double dt, const Eigen::Vector3d& wind) {
    constexpr double kKarman = 0.4, kSmagorinsky = 0.17, kSchmidt = 0.7, kBlackadar = 40.0;
    const double ustar = kKarman * std::hypot(wind.x(), wind.y()) / std::log(10.0 / s_.roughness);
    eddy_.resize(std::size_t(NX) * NY * NZ);
    auto uc = [&](int i, int j, int k) {  // the air's velocity at a cell's centre (clamped at the box's faces)
        i = std::clamp(i, 0, NX - 1), j = std::clamp(j, 0, NY - 1), k = std::clamp(k, 0, NZ - 1);
        return Eigen::Vector3d(0.5 * (u_[iu(i, j, k)] + u_[iu(i + 1, j, k)]), 0.5 * (v_[iv(i, j, k)] + v_[iv(i, j + 1, k)]),
                               0.5 * (w_[iw(i, j, k)] + w_[iw(i, j, k + 1)]));
    };
    const double c = s_.cell, limit = 0.9 * c * c / (6 * dt);
    parallelFor(std::size_t(NZ), 1, [&](std::size_t k0, std::size_t k1) {
        for (int k = int(k0); k < int(k1); ++k) {
            const double z = (k + 0.5) * H, l = kKarman * z / (1 + kKarman * z / kBlackadar);
            for (int j = 0; j < NY; ++j)
                for (int i = 0; i < NX; ++i) {
                    const Eigen::Vector3d dx = (uc(i + 1, j, k) - uc(i - 1, j, k)) / (2 * H);
                    const Eigen::Vector3d dy = (uc(i, j + 1, k) - uc(i, j - 1, k)) / (2 * H);
                    const Eigen::Vector3d dz = (uc(i, j, k + 1) - uc(i, j, k - 1)) / (2 * H);
                    const double sxy = dy.x() + dx.y(), sxz = dz.x() + dx.z(), syz = dz.y() + dy.z();
                    const double s2 = 2 * (dx.x() * dx.x() + dy.y() * dy.y() + dz.z() * dz.z()) + sxy * sxy + sxz * sxz + syz * syz;
                    const double smag = kSmagorinsky * H * kSmagorinsky * H * std::sqrt(s2);
                    eddy_[ic(i, j, k)] = float(std::min((ustar * l + smag) / kSchmidt, limit));
                }
        }
    });
    // Dust (each size) on the dust grid, K from the air cell holding each dust cell; then heat on the air grid.
    auto diffuse = [&](std::vector<float>& f, std::vector<float>& tmp, int nx, int ny, int nz, double cell, auto&& at, auto&& Kof) {
        tmp = f;
        const double r = dt / (cell * cell);
        parallelFor(std::size_t(nz), 1, [&](std::size_t k0, std::size_t k1) {
            for (int k = int(k0); k < int(k1); ++k)
                for (int j = 0; j < ny; ++j)
                    for (int i = 0; i < nx; ++i) {
                        const std::size_t p = at(i, j, k);
                        const double kp = Kof(i, j, k), x = tmp[p];
                        double sum = 0;
                        auto face = [&](int a, int b, int e) {
                            if (a < 0 || b < 0 || e < 0 || a >= nx || b >= ny || e >= nz) return;
                            sum += 0.5 * (kp + Kof(a, b, e)) * (tmp[at(a, b, e)] - x);
                        };
                        face(i - 1, j, k), face(i + 1, j, k), face(i, j - 1, k), face(i, j + 1, k), face(i, j, k - 1), face(i, j, k + 1);
                        f[p] = float(x + r * sum);
                    }
        });
    };
    const double heatLimit = 0.9 * H * H / (6 * dt);
    for (int b = 0; b < 2; ++b)
        diffuse(dust_[b], dust0_, s_.nx, s_.ny, s_.nz, c, [&](int i, int j, int k) { return std::size_t(id(i, j, k)); },
                [&](int i, int j, int k) { return double(eddy_[ic(i / 2, j / 2, k / 2)]); });
    diffuse(heat_, heat0_, NX, NY, NZ, H, [&](int i, int j, int k) { return std::size_t(ic(i, j, k)); },
            [&](int i, int j, int k) { return std::min(double(eddy_[ic(i, j, k)]), heatLimit); });
}

void DustField::shift(int di, int dj, const Eigen::Vector3d& wind) {
    if (di == 0 && dj == 0) return;
    const int nx = s_.nx, ny = s_.ny, nz = s_.nz;
    auto inside = [](int i, int n) { return i >= 0 && i < n; };
    const double vol = s_.cell * s_.cell * s_.cell;
    for (int b = 0; b < 2; ++b) {
        dust0_ = dust_[b];
        double before = 0, after = 0;
        for (int k = 0; k < nz; ++k)
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    const int si = i + 2 * di, sj = j + 2 * dj;
                    const float x = inside(si, nx) && inside(sj, ny) ? dust0_[id(si, sj, k)] : 0.f;
                    dust_[b][id(i, j, k)] = x;
                    before += dust0_[id(i, j, k)];
                    after += x;
                }
        exited_ += (before - after) * vol;
    }
    heat0_ = heat_;
    u0_ = u_, v0_ = v_, w0_ = w_;
    phi_.assign(phi_.size(), 0.f);
    for (int k = 0; k < NZ; ++k) {
        const float f = float(windAt((k + 0.5) * H));
        for (int j = 0; j < NY; ++j)
            for (int i = 0; i < NX; ++i) {
                const int si = i + di, sj = j + dj;
                heat_[ic(i, j, k)] = inside(si, NX) && inside(sj, NY) ? heat0_[ic(si, sj, k)] : 0.f;
            }
        for (int j = 0; j < NY; ++j)
            for (int i = 0; i <= NX; ++i) {
                const int si = i + di, sj = j + dj;
                u_[iu(i, j, k)] = inside(si, NX + 1) && inside(sj, NY) ? u0_[iu(si, sj, k)] : float(wind.x()) * f;
            }
        for (int j = 0; j <= NY; ++j)
            for (int i = 0; i < NX; ++i) {
                const int si = i + di, sj = j + dj;
                v_[iv(i, j, k)] = inside(si, NX) && inside(sj, NY + 1) ? v0_[iv(si, sj, k)] : float(wind.y()) * f;
            }
    }
    for (int k = 0; k <= NZ; ++k)
        for (int j = 0; j < NY; ++j)
            for (int i = 0; i < NX; ++i) {
                const int si = i + di, sj = j + dj;
                w_[iw(i, j, k)] = inside(si, NX) && inside(sj, NY) ? w0_[iw(si, sj, k)] : 0.f;
            }
    s_.origin += Eigen::Vector3d(di * H, dj * H, 0);
}

void DustField::step(double dt, const Eigen::Vector3d& wind) {
    if (dt <= 0) return;
    if (time_ == 0) {
        // The box opens in air that is already moving with the wind.
        for (int k = 0; k < NZ; ++k) {
            const float f = float(windAt((k + 0.5) * H));
            for (int j = 0; j <= NY; ++j)
                for (int i = 0; i <= NX; ++i) {
                    if (j < NY) u_[iu(i, j, k)] = float(wind.x()) * f;
                    if (i < NX) v_[iv(i, j, k)] = float(wind.y()) * f;
                }
        }
    }
    applySources();
    advectAir(dt, wind);
    forces(dt, wind);
    project();
    advectHeat(dt, wind);
    if (s_.turbulence) mix(dt, wind);
    advectDust(dt, wind);
    time_ += dt;
}

void DustField::bake(const Eigen::Vector3d& toSun, std::vector<float>& out) const {
    const int nx = s_.nx, ny = s_.ny, nz = s_.nz;
    const std::size_t n = std::size_t(nx) * ny * nz;
    out.resize(4 * n);
    const float k0 = float(s_.bins[0].extinction), k1 = float(s_.bins[1].extinction);
    // Extinction, and the air's warmth from its cell.
    parallelFor(std::size_t(nz), 1, [&](std::size_t z0, std::size_t z1) {
        for (int k = int(z0); k < int(z1); ++k)
            for (int j = 0; j < ny; ++j)
                for (int i = 0; i < nx; ++i) {
                    const std::size_t d = std::size_t(id(i, j, k));
                    out[4 * d] = k0 * dust_[0][d] + k1 * dust_[1][d];
                    out[4 * d + 3] = heat_[std::size_t(ic(i / 2, j / 2, k / 2))];
                }
    });
    bakeLight(out, nx, ny, nz, s_.cell, toSun);
}

void bakeLight(std::vector<float>& out, int nx, int ny, int nz, double cell, const Eigen::Vector3d& toSun) {
    auto id = [nx, ny](int i, int j, int k) { return std::size_t(i) + std::size_t(nx) * (std::size_t(j) + std::size_t(ny) * std::size_t(k)); };
    const float c = float(cell);
    // Optical depth to the sky straight above.
    parallelFor(std::size_t(ny), 1, [&](std::size_t y0, std::size_t y1) {
        for (int j = int(y0); j < int(y1); ++j)
            for (int i = 0; i < nx; ++i) {
                float above = 0;
                for (int k = nz - 1; k >= 0; --k) {
                    const std::size_t d = std::size_t(id(i, j, k));
                    out[4 * d + 2] = above + 0.5f * out[4 * d] * c;
                    above += out[4 * d] * c;
                }
            }
    });
    // Optical depth to the sun: slice by slice along the axis the sun's direction is nearest, from its side. Each
    // cell's ray toward the sun crosses the next slice at a point whose depth is interpolated there.
    const Eigen::Vector3d s = toSun.normalized();
    int a = 0;
    for (int ax = 1; ax < 3; ++ax)
        if (std::abs(s[ax]) > std::abs(s[a])) a = ax;
    const int b = (a + 1) % 3, q = (a + 2) % 3;
    const int dims[3] = {nx, ny, nz};
    const std::size_t stride[3] = {1, std::size_t(nx), std::size_t(nx) * ny};
    const float path = float(cell / std::abs(s[a]));
    const double db = s[b] / std::abs(s[a]), dq = s[q] / std::abs(s[a]);
    const int dir = s[a] > 0 ? 1 : -1;  // where the sun is along a
    const int first = dir > 0 ? dims[a] - 1 : 0;
    for (int m = first; m >= 0 && m < dims[a]; m -= dir) {
        const int up = m + dir;
        parallelFor(std::size_t(dims[b]), 4, [&](std::size_t r0, std::size_t r1) {
            for (int r = int(r0); r < int(r1); ++r)
                for (int t = 0; t < dims[q]; ++t) {
                    const std::size_t d = m * stride[a] + r * stride[b] + t * stride[q];
                    float tauUp = 0, sigmaUp = 0;
                    if (up >= 0 && up < dims[a]) {
                        const double gr = r + db, gt = t + dq;
                        const int r0i = int(std::floor(gr)), t0i = int(std::floor(gt));
                        const float fr = float(gr - r0i), ft = float(gt - t0i);
                        for (int cr = 0; cr < 2; ++cr)
                            for (int ct = 0; ct < 2; ++ct) {
                                const int rr = r0i + cr, tt = t0i + ct;
                                if (rr < 0 || tt < 0 || rr >= dims[b] || tt >= dims[q]) continue;
                                const float wgt = (cr ? fr : 1 - fr) * (ct ? ft : 1 - ft);
                                const std::size_t e = up * stride[a] + rr * stride[b] + tt * stride[q];
                                tauUp += wgt * out[4 * e + 1];
                                sigmaUp += wgt * out[4 * e];
                            }
                    }
                    out[4 * d + 1] = tauUp + 0.5f * (out[4 * d] + sigmaUp) * path;
                }
        });
    }
}

DustField::Shape DustField::shape(const Eigen::Vector3d& centre, double minExtinction, double faint) const {
    Shape sh;
    double mass = 0;
    const double c = s_.cell;
    for (int k = 0; k < s_.nz; ++k)
        for (int j = 0; j < s_.ny; ++j)
            for (int i = 0; i < s_.nx; ++i) {
                const std::size_t d = std::size_t(id(i, j, k));
                const double sigma = s_.bins[0].extinction * dust_[0][d] + s_.bins[1].extinction * dust_[1][d];
                const double m = dust_[0][d] + dust_[1][d];
                const Eigen::Vector3d p = s_.origin + Eigen::Vector3d((i + 0.5) * c, (j + 0.5) * c, (k + 0.5) * c);
                mass += m;
                sh.centre += m * p;
                sh.maxExtinction = std::max(sh.maxExtinction, sigma);
                if (sigma >= faint) {
                    sh.lo = sh.lo.cwiseMin(p - Eigen::Vector3d::Constant(0.5 * c));
                    sh.hi = sh.hi.cwiseMax(p + Eigen::Vector3d::Constant(0.5 * c));
                }
                if (sigma < minExtinction) continue;
                ++sh.cells;
                sh.top = std::max(sh.top, p.z() + 0.5 * c);
                sh.reach = std::max(sh.reach, std::hypot(p.x() - centre.x(), p.y() - centre.y()));
            }
    if (mass > 0) sh.centre /= mass;
    return sh;
}

}  // namespace dc::effects
