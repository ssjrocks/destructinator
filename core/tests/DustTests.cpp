// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
// The dust field (Effects/DustField.h): settling speeds against Stokes' law, transport by the wind, warm air rising,
// a dust-laden downdraft spreading along the ground, and the optical depths the renderer shades with.
#include "TestHarness.h"

#include "Effects/DustField.h"

#include <chrono>
#include <cmath>
#include <cstdio>

#include "Core/Parallel.h"

using dc::effects::DustField;
using dc::effects::DustPuff;
using dc::effects::DustSettings;

namespace {
// Dust of one size only.
DustSettings oneSize(double diameter, int nx, int ny, int nz, double cell) {
    DustSettings s;
    s.nx = nx, s.ny = ny, s.nz = nz, s.cell = cell;
    s.bins[0] = {diameter, 1.0};
    s.bins[1] = {diameter, 0.0};
    return s;
}

double centreZ(const DustField& f) { return f.shape(Eigen::Vector3d::Zero()).centre.z(); }
}  // namespace

TEST(dust_settles_at_its_stokes_speed) {
    // Terminal speeds of mineral dust (2500 kg/m^3) in air: Stokes' law, v = rho_p g d^2 / (18 mu), corrected for drag
    // (Schiller-Naumann) from about 40 um: 7.5 mm/s at 10 um, 0.171 m/s at 50 um (Stokes alone gives 0.189).
    DustField f(DustSettings{});
    CHECK_REL(f.settings().bins[0].settling, 7.52e-3, 0.02);
    CHECK_REL(f.settings().bins[1].settling, 0.171, 0.03);
    // A thin layer of 50 um dust 25 m up in still air falls at that speed, keeping its mass.
    DustField g(oneSize(50e-6, 16, 16, 32, 1.0));
    for (int j = 0; j < 16; ++j)
        for (int i = 0; i < 16; ++i) g.addDust({Eigen::Vector3d(i + 0.5, j + 0.5, 25.5), 0.5, 1e-6});
    g.step(1e-3, Eigen::Vector3d::Zero());
    const double z0 = centreZ(g);
    for (int t = 0; t < 1200; ++t) g.step(0.05, Eigen::Vector3d::Zero());
    CHECK_NEAR(z0 - centreZ(g), 0.171 * 60, 0.171 * 60 * 0.1);
    CHECK_REL(g.airborne(), g.put(), 0.02);
    CHECK(g.deposited() < 0.01 * g.put());
}

TEST(dust_rides_the_wind) {
    // A puff of fine dust 10 m up moves with a 3 m/s wind (taken at 10 m) for 20 s: about 60 m downwind.
    DustField f(oneSize(1e-6, 64, 16, 16, 2.0));
    f.addDust({Eigen::Vector3d(20, 16, 10), 3, 1e-6});
    f.step(1e-3, Eigen::Vector3d(3, 0, 0));
    const Eigen::Vector3d c0 = f.shape(Eigen::Vector3d::Zero()).centre;
    for (int t = 0; t < 400; ++t) f.step(0.05, Eigen::Vector3d(3, 0, 0));
    const Eigen::Vector3d c1 = f.shape(Eigen::Vector3d::Zero()).centre;
    CHECK_NEAR(c1.x() - c0.x(), 60, 6);
    CHECK_NEAR(c1.y() - c0.y(), 0, 1);
}

TEST(dust_keeps_its_mass_in_still_air) {
    DustField f(oneSize(1e-6, 32, 32, 16, 2.0));
    f.addDust({Eigen::Vector3d(32, 32, 12), 6, 1e-6});  // (too little to sink: no current to run out of the box)
    for (int t = 0; t < 600; ++t) f.step(0.05, Eigen::Vector3d::Zero());
    CHECK_REL(f.airborne(), f.put(), 0.03);
}

TEST(warm_air_rises_with_its_dust) {
    // 50 MJ into the air round a puff 6 m up (about 10 K over a 10 m ball) lifts it.
    DustField f(oneSize(1e-6, 32, 32, 32, 2.0));
    f.addDust({Eigen::Vector3d(32, 32, 6), 6, 1e-6, 5e7});
    f.step(1e-3, Eigen::Vector3d::Zero());
    const double z0 = centreZ(f);
    for (int t = 0; t < 400; ++t) f.step(0.05, Eigen::Vector3d::Zero());
    CHECK(centreZ(f) - z0 > 5.0);
    // The same puff without the heat stays where it is.
    DustField g(oneSize(1e-6, 32, 32, 32, 2.0));
    g.addDust({Eigen::Vector3d(32, 32, 6), 6, 1e-6});
    g.step(1e-3, Eigen::Vector3d::Zero());
    const double g0 = centreZ(g);
    for (int t = 0; t < 400; ++t) g.step(0.05, Eigen::Vector3d::Zero());
    CHECK_NEAR(centreZ(g), g0, 0.5);
}

TEST(a_dusty_downdraft_spreads_along_the_ground) {
    // Air driven down at 15 m/s in a column 8 m across for 3 s (debris falling through it), with 50 kg of dust in it:
    // the ground turns it outward, and the dust runs along the ground far past the column, staying low.
    DustField f(oneSize(10e-6, 48, 48, 16, 2.0));
    const Eigen::Vector3d c(48, 48, 0);
    f.addDust({c + Eigen::Vector3d(0, 0, 14), 6, 50});
    for (int t = 0; t < 300; ++t) {
        if (t < 60)
            for (double z = 6; z < 30; z += 4)
                f.pushAir({c + Eigen::Vector3d(0, 0, z), Eigen::Vector3d(0, 0, -1e5), Eigen::Vector3d(0, 0, -15)});
        f.step(0.05, Eigen::Vector3d::Zero());
    }
    const DustField::Shape s = f.shape(c, 0.01);
    std::printf("    reach %.0f m, centre %.1f m up, top %.0f m\n", s.reach, s.centre.z(), s.top);
    CHECK(s.reach > 24.0);
    CHECK(s.centre.z() < 8.0);
    // The outflow's rolling head and the eddies lift a faint fringe (0.01 /m) above the column's middle, not to the
    // top of the box.
    CHECK(s.top < 28.0);
}

TEST(bake_gives_the_optical_depth_to_the_sun_and_the_sky) {
    // A ball of fine dust with an extinction of about 1 /m, the sun level along +x: the far side of the ball is in its
    // own shadow and the near side isn't; below it the sky is hidden, above it it isn't.
    DustField f(oneSize(10e-6, 16, 16, 16, 1.0));
    f.addDust({Eigen::Vector3d(8, 8, 8), 3, 1.0});
    f.step(1e-3, Eigen::Vector3d::Zero());  // (puffs go in with a step)
    std::vector<float> out;
    f.bake(Eigen::Vector3d(1, 0, 0), out);
    auto at = [&](int i, int j, int k, int c) { return out[4 * (i + 16 * (j + 16 * k)) + c]; };
    CHECK(at(8, 8, 8, 0) > 0.5);
    CHECK(at(4, 8, 8, 1) > 2.0);
    CHECK(at(12, 8, 8, 1) < 0.5);
    CHECK(at(15, 8, 8, 1) < 1e-3);
    CHECK(at(8, 8, 4, 2) > 2.0);
    CHECK(at(8, 8, 12, 2) < 0.5);
    // Along a slanted sun the shadow falls the other way, below and behind.
    f.bake(Eigen::Vector3d(-1, 0, 1).normalized(), out);
    CHECK(at(11, 8, 5, 1) > 1.0);
    CHECK(at(5, 8, 11, 1) < 0.5);
}

TEST(dust_budget_balances_in_a_collapse_like_cloud) {
    // A tower's worth of dust (800 kg, both sizes) and heat put in near the ground over 8 s while debris drives the air
    // down, in a 3 m/s wind, for a minute: everything put in is in the air, settled or gone out of the box, and the
    // semi-Lagrangian error the budget corrects stays small.
    DustSettings s;
    s.cell = 3.4, s.nx = 64, s.ny = 64, s.nz = 30;
    DustField f(s);
    const Eigen::Vector3d c(109, 109, 0), wind(3, 1.7, 0);
    for (int t = 0; t < 1200; ++t) {
        if (t < 160 && t % 4 == 0) {
            f.addDust({c + Eigen::Vector3d(20.0 * std::sin(t * 0.1), 8.0 * std::cos(t * 0.13), 4 + t % 20), 4, 20, 2e6});
            for (double z = 6; z < 40; z += 6)
                f.pushAir({c + Eigen::Vector3d(t % 30 - 15.0, 0, z), Eigen::Vector3d(2e4, 0, -1e5), Eigen::Vector3d(4, 0, -12)});
        }
        f.step(0.05, wind);
    }
    std::printf("    put %.0f kg: %.0f in the air, %.0f settled, %.0f out of the box; worst correction %.2f %%\n", f.put(),
                f.airborne(), f.deposited(), f.exited(), 100 * f.worstCorrection());
    CHECK_REL(f.airborne() + f.deposited() + f.exited(), f.put(), 1e-3);
    // A good part settles in the box; the eddies carry the rest up into the faster wind, out of this fixed box (in the
    // game the box follows its cloud).
    CHECK(f.deposited() > 0.2 * f.put());
    CHECK(f.worstCorrection() < 0.05);
}

TEST(dust_box_follows_its_cloud) {
    // Shifting the box along with a cloud keeps the cloud, where it is in the world, and the box's extent moves.
    DustField f(oneSize(10e-6, 32, 32, 16, 2.0));
    f.addDust({Eigen::Vector3d(40, 32, 8), 6, 10});
    f.step(0.05, Eigen::Vector3d(4, 0, 0));
    const double before = f.airborne();
    const Eigen::Vector3d at = f.shape(Eigen::Vector3d::Zero(), 1e-6).centre;
    f.shift(3, 0, Eigen::Vector3d(4, 0, 0));
    CHECK_NEAR(f.settings().origin.x(), 3 * f.airCell(), 1e-9);
    CHECK_REL(f.airborne(), before, 1e-6);
    CHECK_NEAR((f.shape(Eigen::Vector3d::Zero(), 1e-6).centre - at).norm(), 0.0, 1e-6);
    CHECK_NEAR(f.velocity(Eigen::Vector3d(62, 32, 8)).x(), 4 * std::log(8 / 0.5) / std::log(10 / 0.5), 0.3);
}

TEST(the_wind_s_turbulence_spreads_a_puff) {
    // A small puff of fine dust 32 m up in a 3 m/s wind, 30 s: the surface layer's eddies (K = kappa u* l / Sc, about
    // 5 m^2/s there) spread it vertically as a Gaussian plume does, sigma_z^2 growing by about 2 K t. Without them
    // only the grid's own numerical spreading is left, much less.
    auto spread = [](bool turbulence) {
        DustSettings s = oneSize(10e-6, 64, 16, 32, 2.0);
        s.turbulence = turbulence;
        DustField f(s);
        f.addDust({Eigen::Vector3d(20, 16, 32), 1.5, 1e-6});
        f.step(1e-3, Eigen::Vector3d(3, 0, 0));
        auto sigma2 = [&] {
            double m = 0, mz = 0, mzz = 0;
            for (int k = 0; k < 32; ++k)
                for (int j = 0; j < 16; ++j)
                    for (int i = 0; i < 64; ++i) {
                        const double z = 2.0 * (k + 0.5), c = f.concentration(Eigen::Vector3d(2.0 * (i + 0.5), 2.0 * (j + 0.5), z));
                        m += c, mz += c * z, mzz += c * z * z;
                    }
            return mzz / m - (mz / m) * (mz / m);
        };
        const double s0 = sigma2();
        for (int t = 0; t < 600; ++t) f.step(0.05, Eigen::Vector3d(3, 0, 0));
        return sigma2() - s0;
    };
    const double ustar = 0.4 * 3 / std::log(10 / 0.5), l = 0.4 * 32 / (1 + 0.4 * 32 / 40), K = ustar * l / 0.7;
    const double with = spread(true), without = spread(false);
    std::printf("    sigma_z^2 grew by %.0f m^2 with the eddies, %.0f without; 2 K t = %.0f m^2\n", with, without, 2 * K * 30);
    // Mixing-length (K) theory overstates a fresh puff's spread before the eddies' Lagrangian time (about 20 s here)
    // by up to 2x against Taylor's theory; Briggs' urban sigma_z for 90 m downwind, neutral (0.14 x / sqrt(1 + 3e-4 x),
    // Briggs 1973 in Hanna, Briggs and Hosker, "Handbook on atmospheric diffusion", 1982) is 12 m, 155 m^2.
    CHECK(with > 0.5 * 2 * K * 30 && with < 1.6 * 2 * K * 30);
    CHECK(without < 0.3 * with);
}

TEST(dust_field_step_cost_at_building_scale) {
    // A collapse's box: 64 x 64 x 32 dust cells of 4.5 m (288 x 288 x 144 m), a cloud in it. Printed for docs/effects.md;
    // the game steps it 20 times a second on a worker.
    DustSettings s;
    s.cell = 4.5;
    DustField f(s);
    f.addDust({Eigen::Vector3d(144, 144, 20), 30, 5000, 5e8});
    f.step(0.05, Eigen::Vector3d(3, 1, 0));
    std::vector<float> out;
    double ms = 1e9, all = 0;  // the quickest of 20: the rest show what else the machine was doing
    for (int t = 0; t < 20; ++t) {
        const auto t0 = std::chrono::steady_clock::now();
        f.step(0.05, Eigen::Vector3d(3, 1, 0));
        f.bake(Eigen::Vector3d(0.5, -0.6, 0.62).normalized(), out);
        const double one = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        ms = std::min(ms, one), all += one / 20;
    }
    std::printf("    step + bake %.2f ms at best, %.2f on average (%u threads)\n", ms, all, dc::threadCount());
    CHECK(ms < 50);
}
