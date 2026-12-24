// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
// The node-beam soft body and the vehicles built on it, all game physics: the solver's elastic, plastic and breaking
// beams; the sedan on its wheels (ride height, acceleration, braking, cornering); crash tests against published
// figures (the 56 km/h full-frontal rigid barrier, the 29 km/h side pole); the truck, tanker and bus; the coupling to
// the debris world's Jolt bodies; and the solver's time per frame. docs/vehicles.md has the sources.
#include "TestHarness.h"

#include "Physics/DebrisWorld.h"
#include "SoftBody/NodeBeam.h"
#include "SoftBody/Vehicle.h"
#include "SoftBody/VehicleDesigns.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

using namespace dc::softbody;
using dc::physics::DebrisSettings;
using dc::physics::DebrisWorld;
using dc::physics::SolidKind;
using Eigen::Quaterniond;

namespace {

constexpr double kG = 9.81, kH = 1.0 / 120.0, kPi = 3.14159265358979323846;

void ground(Vehicle& v, double friction = 0.6) {
    v.addFixedBox(Vec3(0, 0, -1), Quaterniond::Identity(), Vec3(3000, 3000, 1), friction);
}

void run(Vehicle& v, double seconds, double h = kH) {
    const int n = int(std::lround(seconds / h));
    for (int i = 0; i < n; ++i) v.advance(h);
}

double heading(const Vehicle& v) {
    const Vec3 f = v.forward();
    return std::atan2(f.y(), f.x());
}

double tyreLoads(const Vehicle& v) {
    double s = 0;
    for (int i = 0; i < v.wheelCount(); ++i) s += v.wheelLoad(i);
    return s;
}

// SAE J211-1's channel frequency class filter: a two-pole Butterworth run forward and then backward (four poles, no
// phase shift). T is the sample period, cls the class (60 for a vehicle's structural acceleration).
std::vector<double> cfc(const std::vector<double>& x, double T, double cls) {
    const double wd = 2 * kPi * cls * 2.0775, wa = std::sin(wd * T / 2) / std::cos(wd * T / 2);
    const double s2 = std::sqrt(2.0), den = 1 + s2 * wa + wa * wa;
    const double a0 = wa * wa / den, a1 = 2 * a0, a2 = a0;
    const double b1 = -2 * (wa * wa - 1) / den, b2 = (-1 + s2 * wa - wa * wa) / den;
    auto pass = [&](const std::vector<double>& in) {
        std::vector<double> y(in.size(), 0.0);
        for (std::size_t i = 0; i < in.size(); ++i) {
            const double x1 = in[i >= 1 ? i - 1 : 0], x2 = in[i >= 2 ? i - 2 : 0];
            const double y1 = i >= 1 ? y[i - 1] : in[0], y2 = i >= 2 ? y[i - 2] : in[0];
            y[i] = a0 * in[i] + a1 * x1 + a2 * x2 + b1 * y1 + b2 * y2;
        }
        return y;
    };
    std::vector<double> f = pass(x);
    std::reverse(f.begin(), f.end());
    f = pass(f);
    std::reverse(f.begin(), f.end());
    return f;
}

int nodeId(int station, int column, int row) { return (station * 3 + column) * 3 + row; }

struct Crash {
    double crush = 0;     // m, the cabin's travel after first contact (the barrier doesn't move): the dynamic crush
    double peakG = 0;     // the cabin's peak deceleration, CFC 60
    double tZero = 0;     // s from contact to the cabin stopping
    double rebound = 0;   // m/s back off the barrier
    double residual = 0;  // m, the crush left after it springs back
    double cell = 0;      // m, the most a cabin length changed (passenger cell)
    double plastic = 0;   // share of the car's energy taken by bending and crushing
    int broken = 0;
};

// The car at kmh square into a rigid wall, sampled at 2 kHz like the test's accelerometers at the sills by the
// B-pillar. Firewall and B-pillar stations, for the passenger cell.
Crash frontal(const VehicleSpec& spec, double kmh, int fire, int bPillar) {
    Vehicle car(spec, Vec3::Zero(), 0.0);
    ground(car);
    run(car, 1.0);
    double front = -1e9;
    for (int i : spec.front) front = std::max(front, car.body().x(i).x() + car.body().radius(i));
    car.addFixedBox(Vec3(front + 0.02 + 0.5, 0, 1.5), Quaterniond::Identity(), Vec3(0.5, 3, 1.5), 0.5);
    auto cellLength = [&] {
        double l = 0;
        for (int c : {0, 2})
            for (int r : {0, 1}) l += (car.body().x(nodeId(fire, c, r)) - car.body().x(nodeId(bPillar, c, r))).norm();
        return 0.25 * l;
    };
    const double cell0 = cellLength(), crush0 = car.frontCrush(), plastic0 = car.body().plasticWork();
    // Everything behind the firewall, as one body: a real car's cell is far stiffer than the lattice, so its sill
    // accelerometers read what this mean motion does.
    auto behind = [&](bool velocity) {
        double m = 0;
        Vec3 sum = Vec3::Zero();
        for (int i = 9 * (fire + 1); i < car.body().nodeCount(); ++i)
            m += car.body().mass(i), sum += car.body().mass(i) * (velocity ? car.body().v(i) : car.body().x(i));
        return Vec3(sum / m);
    };
    const double v0 = kmh / 3.6, dt = 1.0 / 2000;
    car.setVelocity(Vec3(v0, 0, 0));
    const double energy = 0.5 * car.spec().mass() * v0 * v0;
    std::vector<double> xs, vs;
    int contact = -1;
    Crash r;
    for (int i = 0; i < int(0.5 / dt); ++i) {
        const double xBefore = behind(false).x();
        car.advance(dt);
        if (contact < 0 && car.body().contactsLastStep() > 0) {
            contact = i;
            xs.push_back(xBefore);
            vs.push_back(v0);
        }
        if (contact >= 0) {
            xs.push_back(behind(false).x());
            vs.push_back(behind(true).x());
            r.cell = std::max(r.cell, std::abs(cellLength() - cell0));
        }
    }
    if (contact < 0) return r;
    std::vector<double> a(vs.size(), 0.0);
    for (std::size_t i = 1; i < vs.size(); ++i) a[i] = (vs[i] - vs[i - 1]) / dt;
    const std::vector<double> af = cfc(a, dt, 60);
    if (std::getenv("DC_DEBUG_FRONTAL"))
        for (std::size_t i = 0; i < af.size() && i < 240; i += 8)
            std::printf("    t %3.0f ms  v %5.2f  crush %.3f  a %6.1f g (raw %6.1f)\n", 1e3 * double(i) * dt, vs[i], xs[i] - xs[0],
                        -af[i] / kG, -a[i] / kG);
    std::size_t stop = vs.size();
    for (std::size_t i = 0; i < vs.size(); ++i)
        if (vs[i] <= 0) {
            stop = i;
            break;
        }
    r.tZero = double(stop) * dt;
    for (std::size_t i = 0; i < xs.size(); ++i) r.crush = std::max(r.crush, xs[i] - xs[0]);
    for (double g : af) r.peakG = std::max(r.peakG, -g / kG);
    for (std::size_t i = stop; i < vs.size() && double(i - stop) * dt < 0.15; ++i) r.rebound = std::max(r.rebound, -vs[i]);
    r.residual = car.frontCrush() - crush0;
    r.plastic = (car.body().plasticWork() - plastic0) / energy;
    r.broken = car.body().brokenCount();
    return r;
}

// The car sideways at kmh into a 254 mm pole at the driver's head (its left, -Y), on a low-friction platform as in
// the test: how far the struck side came in at the pole (the car's width there lost), at most and left after.
void sidePole(VehicleSpec spec, double kmh, double& dynamic, double& residual, double& peakG) {
    for (WheelSpec& w : spec.wheels) w.mu = 0.1;
    Vehicle car(spec, Vec3::Zero(), 0.0);
    ground(car, 0.1);
    run(car, 1.0);
    double side = 1e9;
    for (int i = 0; i < car.body().nodeCount(); ++i) side = std::min(side, car.body().x(i).y() - car.body().radius(i));
    const double xp = spec.seat.x(), half = 0.1, py = side - 0.02 - half * std::sqrt(2.0);
    car.addFixedBox(Vec3(xp, py, 1.5), Quaterniond::Identity(), Vec3(half, half, 1.5), 0.3);
    car.addFixedBox(Vec3(xp, py, 1.5), Quaterniond(Eigen::AngleAxisd(kPi / 4, Vec3::UnitZ())), Vec3(half, half, 1.5), 0.3);
    // The stations within 0.35 m of the pole, and their widths as they are now.
    std::vector<std::array<int, 2>> pairs;
    std::vector<double> w0;
    const int S = car.body().nodeCount() / 9;
    for (int s = 0; s < S; ++s)
        if (std::abs(car.body().x(nodeId(s, 0, 0)).x() - xp) < 0.35)
            for (int r = 0; r < 3; ++r) {
                pairs.push_back({nodeId(s, 0, r), nodeId(s, 2, r)});
                w0.push_back(std::abs(car.body().x(nodeId(s, 2, r)).y() - car.body().x(nodeId(s, 0, r)).y()));
            }
    auto lost = [&] {
        double m = 0;
        for (std::size_t k = 0; k < pairs.size(); ++k)
            m = std::max(m, w0[k] - std::abs(car.body().x(pairs[k][1]).y() - car.body().x(pairs[k][0]).y()));
        return m;
    };
    const double dt = 1.0 / 2000;
    car.setVelocity(Vec3(0, -kmh / 3.6, 0));
    std::vector<double> vs;
    dynamic = 0;
    for (int i = 0; i < int(0.4 / dt); ++i) {
        car.advance(dt);
        dynamic = std::max(dynamic, lost());
        if (std::getenv("DC_DEBUG_POLE") && i % 20 == 0) {
            double py2 = 1e9, cy = 0;
            for (int k = 0; k < car.body().nodeCount(); ++k)
                if (std::abs(car.body().x(k).x() - xp) < 0.2) py2 = std::min(py2, car.body().x(k).y());
            for (int k = 0; k < car.body().nodeCount(); ++k) cy += car.body().v(k).y() * car.body().mass(k);
            std::printf("    t %3d ms lost %.3f  minY near pole %.3f (pole face %.3f)  car vy %.2f  contacts %d\n", i / 2,
                        lost(), py2, py + half, cy / car.body().totalMass(), car.body().contactsLastStep());
        }
        vs.push_back(car.cabinVelocity().y());
    }
    std::vector<double> a(vs.size(), 0.0);
    for (std::size_t i = 1; i < vs.size(); ++i) a[i] = (vs[i] - vs[i - 1]) / dt;
    peakG = 0;
    for (double g : cfc(a, dt, 60)) peakG = std::max(peakG, g / kG);
    residual = lost();
}

DebrisSettings jolt() {
    DebrisSettings s;
    s.threads = 4;
    s.maxPieces = 256;
    s.maxSolids = 64;
    return s;
}

}  // namespace

TEST(SoftBodyBeamElastic) {
    // Two 1 kg masses on a 10 kN/m beam flying apart at 1 m/s each: they stretch it by v_rel / sqrt(k / mu) and the
    // energy stays (semi-implicit Euler keeps it within its step's error).
    NodeBeam nb;
    nb.addNode(Vec3(0, 0, 0), 1.0, 0.04, false);
    nb.addNode(Vec3(1, 0, 0), 1.0, 0.04, false);
    BeamSpec s;
    s.k = 1e4;
    s.dampingRatio = 0;
    nb.addBeam(0, 1, s);
    nb.v(0) = Vec3(-1, 0, 0);
    nb.v(1) = Vec3(1, 0, 0);
    const double e0 = nb.kineticEnergy();
    double maxL = 0, eMin = 1e9, eMax = 0;
    for (int i = 0; i < 10000; ++i) {
        nb.step(1e-4, Vec3::Zero(), nullptr);
        maxL = std::max(maxL, (nb.x(1) - nb.x(0)).norm());
        const double e = nb.kineticEnergy() + nb.elasticEnergy();
        eMin = std::min(eMin, e), eMax = std::max(eMax, e);
    }
    CHECK_REL(maxL - 1.0, 2.0 / std::sqrt(2e4), 0.02);
    CHECK(eMax - eMin < 0.02 * e0);
    CHECK_NEAR(nb.momentum().norm(), 0.0, 1e-9);
}

TEST(SoftBodyBeamPlastic) {
    // A 1 m beam squeezed to 0.9 m past a 1 kN yield takes a set (rest length 0.9 + 1 kN / k) and about 90 J; pulled
    // past its break strain it breaks. The far end is heavy so it moves as it is driven.
    NodeBeam nb;
    nb.addNode(Vec3(0, 0, 0), 1.0, 0.04, false);
    nb.addNode(Vec3(1, 0, 0), 1000.0, 0.04, false);
    BeamSpec s;
    s.k = 1e5;
    s.dampingRatio = 0.5;
    s.yieldCompression = 1e3;
    s.yieldTension = 2e3;
    s.breakStrain = 0.05;
    nb.addBeam(0, 1, s);
    auto drive = [&](double speed, double seconds) {
        const double dt = 1e-4;
        for (int i = 0; i < int(std::lround(seconds / dt)); ++i) {
            nb.x(0).setZero();
            nb.v(0).setZero();
            nb.v(1) = Vec3(speed, 0, 0);
            nb.step(dt, Vec3::Zero(), nullptr);
        }
    };
    drive(-0.5, 0.2);
    CHECK_NEAR(nb.restLength(0), 0.91, 0.003);
    CHECK_REL(nb.plasticWork(), 90.0, 0.1);
    CHECK(!nb.broken(0));
    drive(0.5, 0.25);
    CHECK(nb.broken(0));
    CHECK(nb.brokenCount() == 1);
}

TEST(SoftBodySedanSettles) {
    const VehicleSpec spec = sedan();
    Vehicle car(spec, Vec3::Zero(), 0.0);
    ground(car);
    std::printf("  sedan: %d nodes, %d beams, %.0f kg, stable step %.2f ms\n", car.body().nodeCount(),
                car.body().beamCount(), spec.mass(), 1e3 * car.body().stableStep());
    CHECK(car.body().stableStep() >= car.maxSubstep);
    CHECK_NEAR(spec.mass(), 1550.0, 60.0);
    run(car, 2.0);
    CHECK(car.wheelsOnGround() == 4);
    CHECK_REL(tyreLoads(car), spec.mass() * kG, 0.02);
    const double front = car.wheelLoad(0) + car.wheelLoad(1);
    std::printf("  front axle %.0f %%; struts %+.3f %+.3f %+.3f %+.3f m; plastic %.1f J\n", 100 * front / tyreLoads(car),
                car.suspension(0), car.suspension(1), car.suspension(2), car.suspension(3), car.body().plasticWork());
    CHECK(front / tyreLoads(car) > 0.55 && front / tyreLoads(car) < 0.66);  // a front-engined, front-driven car
    for (int i = 0; i < 4; ++i) CHECK(std::abs(car.suspension(i)) < 0.02);
    CHECK(car.cabinVelocity().norm() < 0.02);
    CHECK(car.body().brokenCount() == 0);
    double clear = 1e9;
    for (int i = 0; i < car.body().nodeCount(); ++i) clear = std::min(clear, car.body().x(i).z() - car.body().radius(i));
    CHECK(clear > 0.1);
    CHECK(car.body().contactsLastStep() == 0);
    CHECK(car.body().plasticWork() < 5.0);
}

TEST(SoftBodySedanDrives) {
    // Flat out from rest: a 1.55 t sedan with 250 N m and 150 kW reaches 100 km/h in 7-10 s (published 0-100 km/h
    // times of mid-size petrol sedans of that power), shifting up, in a straight line.
    Vehicle car(sedan(), Vec3::Zero(), 0.0);
    ground(car);
    run(car, 1.0);
    VehicleControls c;
    c.throttle = 1;
    car.setControls(c);
    double t = 0, t100 = -1;
    const Vec3 p0 = car.cabinPosition();
    while (t < 20 && t100 < 0) {
        car.advance(kH);
        t += kH;
        if (car.speed() >= 100 / 3.6) t100 = t;
    }
    const Vec3 d = car.cabinPosition() - p0;
    std::printf("  0-100 km/h %.1f s over %.0f m, gear %d at %.0f rpm, off line %.2f m\n", t100, d.x(), car.gear(),
                car.rpm(), d.y());
    CHECK(t100 > 7.0 && t100 < 10.0);
    CHECK(car.gear() >= 3);
    CHECK(std::abs(d.y()) < 0.5);
    CHECK(car.wheelsOnGround() == 4);
}

TEST(SoftBodySedanBrakes) {
    // Full brakes from 100 km/h on dry road: 35-40 m (published braking tests of mid-size cars, about 1 g), ABS
    // keeping it straight.
    Vehicle car(sedan(), Vec3::Zero(), 0.0);
    ground(car);
    run(car, 1.0);
    car.setVelocity(Vec3(100 / 3.6, 0, 0));
    VehicleControls c;
    c.throttle = -1;
    car.setControls(c);
    const Vec3 p0 = car.cabinPosition();
    double t = 0;
    while (t < 10 && car.speed() > 0.05) {
        car.advance(kH), t += kH;
        if (std::getenv("DC_DEBUG_BRAKE") && int(std::lround(t / kH)) % 30 == 0) {
            const Vec3 com = car.body().momentum() / car.body().totalMass();
            std::printf("    t %.2f speed %.2f com v %.2f loads/mg %.3f (front %.0f %%) spin %.1f %.1f %.1f %.1f gear %d\n", t,
                        car.speed(), com.x(), tyreLoads(car) / (car.spec().mass() * kG),
                        100 * (car.wheelLoad(0) + car.wheelLoad(1)) / tyreLoads(car), car.wheelSpin(0) * 0.32,
                        car.wheelSpin(1) * 0.32, car.wheelSpin(2) * 0.32, car.wheelSpin(3) * 0.32, car.gear());
        }
    }
    const Vec3 d = car.cabinPosition() - p0;
    std::printf("  100-0 km/h in %.1f m, %.2f s, off line %.2f m, heading %.1f deg\n", d.x(), t, d.y(),
                heading(car) * 180 / kPi);
    CHECK(d.x() > 33 && d.x() < 42);
    CHECK(std::abs(d.y()) < 0.5);
    CHECK(std::abs(heading(car)) < 0.05);
}

TEST(SoftBodySedanTurns) {
    // Half lock at 15 m/s asks for more grip than the tyres have: it turns toward +Y (steer +), understeering at
    // 0.8-1 g, all four wheels down.
    Vehicle car(sedan(), Vec3::Zero(), 0.0);
    ground(car);
    run(car, 1.0);
    car.setVelocity(Vec3(15, 0, 0));
    VehicleControls c;
    c.throttle = 0.25;
    c.steer = 0.5;
    car.setControls(c);
    run(car, 3.0);
    const double h0 = heading(car);
    run(car, 0.5);
    const double yawRate = (heading(car) - h0) / 0.5, lat = yawRate * car.speed();
    std::printf("  at %.1f m/s: yaw rate %.2f rad/s, lateral %.2f g, wheels down %d\n", car.speed(), yawRate, lat / kG,
                car.wheelsOnGround());
    CHECK(yawRate > 0);
    CHECK(lat / kG > 0.75 && lat / kG < 1.05);
    CHECK(car.wheelsOnGround() >= 3);
}

TEST(SoftBodyFullFrontal56) {
    // NCAP's full-frontal rigid barrier at 56 km/h. Published: 86 cars averaged a 28.7 g peak over a 120 ms pulse
    // (Glass 2002), and mid-size cars' peaks rose and pulses shortened through 2010 (Locey et al. 2012). The bounds
    // here (dynamic crush 0.55-0.75 m, a CFC 60 peak of 30-55 g on the cabin, stopped in 55-95 ms, some rebound, the
    // passenger cell keeping its shape) are estimates around those, not one car's test: docs/vehicles.md.
    const Crash r = frontal(sedan(), 56, 5, 9);
    std::printf("  crush %.2f m, peak %.1f g, stopped at %.0f ms, rebound %.1f m/s, left %.2f m, cell %.3f m, "
                "plastic %.0f %%, %d beams broken\n",
                r.crush, r.peakG, 1e3 * r.tZero, r.rebound, r.residual, r.cell, 100 * r.plastic, r.broken);
    CHECK(r.crush > 0.55 && r.crush < 0.75);
    CHECK(r.peakG > 30 && r.peakG < 55);
    CHECK(r.tZero > 0.055 && r.tZero < 0.095);
    CHECK(r.rebound > 0.5 && r.rebound < 4.0);
    CHECK(r.residual > 0.45 && r.residual < 0.8);
    CHECK(r.cell < 0.05);
    CHECK(r.plastic > 0.5);
}

TEST(SoftBodySidePole29) {
    // Euro NCAP's former pole test: 29 km/h sideways into a 254 mm pole at the driver's head. The bounds (0.25-0.5 m
    // left at the pole, the pole not reaching the far half of the car) are estimates, not checked against a published
    // test's intrusion: docs/vehicles.md.
    double dynamic = 0, residual = 0, peakG = 0;
    sidePole(sedan(), 29, dynamic, residual, peakG);
    std::printf("  pole: in %.2f m at most, %.2f m left, peak %.1f g\n", dynamic, residual, peakG);
    CHECK(residual > 0.25 && residual < 0.5);
    CHECK(dynamic >= residual && dynamic < 0.9);
}

TEST(SoftBodyTruckBusTanker) {
    for (int which = 0; which < 3; ++which) {
        const VehicleSpec spec = which == 0 ? truck() : which == 1 ? bus() : tanker();
        Vehicle car(spec, Vec3::Zero(), 0.0);
        ground(car);
        if (which == 2)
            for (int g = 0; g < 4; ++g) car.setPayload(g, 3500);  // 14 t of fuel: 16.5 m^3 of diesel, 25 t all up
        const double mass = car.body().totalMass() + (spec.mass() - [&] {
                                double m = 0;
                                for (double x : spec.nodeMass) m += x;
                                return m;
                            }());
        run(car, 2.0);
        std::printf("  %s: %d nodes, %d beams, %.1f t, stable step %.2f ms, struts %+.3f %+.3f m\n", spec.name.c_str(),
                    car.body().nodeCount(), car.body().beamCount(), mass / 1000, 1e3 * car.body().stableStep(),
                    car.suspension(0), car.suspension(car.wheelCount() - 1));
        CHECK(car.body().stableStep() >= car.maxSubstep);
        CHECK(car.wheelsOnGround() == car.wheelCount());
        CHECK_REL(tyreLoads(car), mass * kG, 0.03);
        // Its body clear of the road: only the tyres touch it.
        double clear = 1e9;
        int low = 0;
        for (int i = 0; i < car.body().nodeCount(); ++i)
            if (car.body().x(i).z() - car.body().radius(i) < clear) clear = car.body().x(i).z() - car.body().radius(i), low = i;
        std::printf("    lowest node %d (station %d, column %d, row %d) %.3f m clear, %d contacts\n", low, low / 9, (low / 3) % 3,
                    low % 3, clear, car.body().contactsLastStep());
        CHECK(car.body().contactsLastStep() == 0);
        CHECK(clear > 0.1);
        VehicleControls c;
        c.throttle = 1;
        car.setControls(c);
        double t = 0;
        while (t < 30 && car.speed() < 30 / 3.6) car.advance(kH), t += kH;
        std::printf("    0-30 km/h %.1f s\n", t);
        CHECK(t > 3 && t < 15);
        c.throttle = -1;
        car.setControls(c);
        const double x0 = car.cabinPosition().x();
        t = 0;
        while (t < 10 && car.speed() > 0.05) car.advance(kH), t += kH;
        std::printf("    30-0 km/h in %.1f m, %d beams broken\n", car.cabinPosition().x() - x0, car.body().brokenCount());
        CHECK(car.cabinPosition().x() - x0 < 9);
        run(car, 1.0);
        CHECK(car.wheelsOnGround() == car.wheelCount());
        CHECK(car.body().brokenCount() == 0);
    }
}

TEST(SoftBodyJoltDrivesAndPushes) {
    // In the debris world: it stands and drives on a ground solid, and shoves a 300 kg crate it runs into.
    DebrisWorld w(jolt());
    w.addSolid(Vec3(0, 0, -1), Quaterniond::Identity(), Vec3(1000, 1000, 1), SolidKind::Ground);
    Vehicle car(w, sedan(), Vec3::Zero(), 0.0);
    for (int i = 0; i < 120; ++i) w.advance(kH);
    CHECK(car.wheelsOnGround() == 4);
    CHECK_REL(tyreLoads(car), car.spec().mass() * kG, 0.03);
    const double front = car.body().x(car.spec().front[0]).x();
    const std::uint32_t crate = w.addPiece(Vec3(front + 3, 0, 0.4), Quaterniond::Identity(), Vec3(0.4, 0.4, 0.4), 300.0);
    car.setVelocity(Vec3(8, 0, 0));
    double crateV = 0;
    for (int i = 0; i < 240; ++i) {
        w.advance(kH);
        crateV = std::max(crateV, double(w.velocity(crate).x()));
    }
    std::printf("  crate up to %.1f m/s, car now %.1f m/s, %d boxes near it\n", crateV, car.speed(), car.obstacleCount());
    CHECK(crateV > 4.0 && crateV < 10.0);
    CHECK(car.speed() < 7.5);
}

TEST(SoftBodyJoltStrikesStructure) {
    // A structure solid takes the car's blows: at 10 m/s into a wall the impulses add up to its momentum and more
    // (it springs back a little).
    DebrisWorld w(jolt());
    w.addSolid(Vec3(0, 0, -1), Quaterniond::Identity(), Vec3(1000, 1000, 1), SolidKind::Ground);
    Vehicle car(w, sedan(), Vec3::Zero(), 0.0);
    for (int i = 0; i < 120; ++i) w.advance(kH);
    const double front = car.body().x(car.spec().front[0]).x();
    const std::uint32_t wall = w.addSolid(Vec3(front + 1.0, 0, 1.5), Quaterniond::Identity(), Vec3(0.5, 3, 1.5));
    car.setVelocity(Vec3(10, 0, 0));
    // Handed to the world between advances, they come out in its loads on the wall (as a Jolt vehicle's blows do).
    Vec3 sum = Vec3::Zero(), elsewhere = Vec3::Zero(), loads = Vec3::Zero();
    double handed = 0;
    for (int i = 0; i < 121; ++i) {
        w.advance(kH);
        for (const dc::physics::SolidLoad& l : w.solidLoads())
            if (l.solid == wall) loads += l.blow;
        if (i == 120) break;
        for (const Vehicle::Blow& b : car.blows()) (b.solid == wall ? sum : elsewhere) += b.impulse;
        handed += car.deliver();
    }
    const double p = car.spec().mass() * 10;
    std::printf("  wall took %.1f kN s (car had %.1f; in the world's loads %.1f), the ground %.1f\n", sum.x() / 1e3,
                p / 1e3, loads.x() / 1e3, elsewhere.norm() / 1e3);
    CHECK(sum.x() > 0.9 * p && sum.x() < 1.4 * p);
    CHECK(elsewhere.norm() < 0.2 * p);
    CHECK_REL(loads.x(), sum.x(), 0.01);
    CHECK(handed >= sum.norm() * 0.99);
}

TEST(SoftBodyJoltThawsFrozenDebris) {
    // A 300 kg crate left to settle freezes (Jolt holds it kinematic, immovable to the car); delivering between
    // advances thaws it as the car comes, and the car shoves it as it would a live one.
    for (int thaw = 0; thaw < 2; ++thaw) {
        DebrisSettings st = jolt();
        st.sleepTime = 1e6;  // (frozen, not asleep)
        DebrisWorld w(st);
        w.addSolid(Vec3(0, 0, -1), Quaterniond::Identity(), Vec3(1000, 1000, 1), SolidKind::Ground);
        Vehicle car(w, sedan(), Vec3::Zero(), 0.0);
        const double front = car.body().x(car.spec().front[0]).x();
        const std::uint32_t crate = w.addPiece(Vec3(front + 3, 0, 0.4), Quaterniond::Identity(), Vec3(0.4, 0.4, 0.4), 300.0);
        for (int i = 0; i < 480; ++i) w.advance(kH);
        CHECK(w.frozenPieces() == 1);
        car.setVelocity(Vec3(8, 0, 0));
        double crateV = 0;
        for (int i = 0; i < 240; ++i) {
            w.advance(kH);
            if (thaw) car.deliver();
            crateV = std::max(crateV, double(w.velocity(crate).x()));
        }
        std::printf("  %s: crate up to %.1f m/s, %u frozen, car %.1f m/s, front crushed %.2f m\n",
                    thaw ? "thawed" : "left frozen", crateV, w.frozenPieces(), car.speed(), car.frontCrush());
        if (thaw)
            CHECK(crateV > 4.0);
        else
            CHECK(crateV < 0.1);
    }
}

TEST(SoftBodyDrivesOnMeshGround) {
    // A city's streets are triangles (DebrisWorld::addMeshSolid). On a flat mesh of 2.5 m cells the sedan does what it
    // does on a flat box: stands on its wheels, and flat out for 5 s with some steering ends up in the same place. Then
    // the mesh has a 4 % climb and a wall across it: it climbs, and crashes into the wall instead of going through.
    const auto grid = [](int n, double cell, const auto& height, std::vector<Eigen::Vector3f>& v, std::vector<std::uint32_t>& i) {
        for (int y = 0; y <= n; ++y)
            for (int x = 0; x <= n; ++x) {
                const double px = (x - n / 2) * cell, py = (y - n / 2) * cell;
                v.push_back(Eigen::Vector3f(float(px), float(py), float(height(px))));
            }
        const auto at = [&](int x, int y) { return std::uint32_t(y * (n + 1) + x); };
        for (int y = 0; y < n; ++y)
            for (int x = 0; x < n; ++x)
                for (const std::uint32_t k : {at(x, y), at(x + 1, y), at(x + 1, y + 1), at(x, y), at(x + 1, y + 1), at(x, y + 1)}) i.push_back(k);
    };
    Vec3 end[2];
    double ms[2] = {0, 0};
    for (int mesh = 0; mesh < 2; ++mesh) {
        DebrisWorld w(jolt());
        std::vector<Eigen::Vector3f> v;
        std::vector<std::uint32_t> i;
        grid(100, 2.5, [](double) { return 0.0; }, v, i);
        if (mesh) CHECK(w.addMeshSolid(v, i) != UINT32_MAX);
        else w.addSolid(Vec3(0, 0, -1), Quaterniond::Identity(), Vec3(1000, 1000, 1), SolidKind::Ground);
        Vehicle car(w, sedan(), Vec3(-60, 0.7, 0), 0.0);
        for (int k = 0; k < 120; ++k) w.advance(kH);
        CHECK(car.wheelsOnGround() == 4);
        CHECK_REL(tyreLoads(car), car.spec().mass() * kG, 0.03);
        VehicleControls c;
        c.throttle = 1;
        c.steer = 0.05;
        car.setControls(c);
        for (int k = 0; k < 600; ++k) w.advance(kH), ms[mesh] += car.lastStepMs() / 600;
        end[mesh] = car.cabinPosition();
        CHECK(car.body().brokenCount() == 0);
    }
    std::printf("  after 5 s: (%.2f %.2f %.2f) on a box, (%.2f %.2f %.2f) on a mesh; %.3f and %.3f ms a frame\n", end[0].x(), end[0].y(),
                end[0].z(), end[1].x(), end[1].y(), end[1].z(), ms[0], ms[1]);
    CHECK(end[0].x() > -20);
    CHECK((end[1] - end[0]).norm() < 0.02 * (end[0] - Vec3(-60, 0.7, 0)).norm());

    DebrisWorld w(jolt());
    std::vector<Eigen::Vector3f> v;
    std::vector<std::uint32_t> i;
    const auto climb = [](double x) { return 0.04 * std::max(0.0, x + 40); };
    grid(80, 2.5, climb, v, i);
    CHECK(w.addMeshSolid(v, i) != UINT32_MAX);
    // The wall: facing the car, at x = 20.
    CHECK(w.addMeshSolid({{20, -30, 0}, {20, 30, 0}, {20, 30, 8}, {20, -30, 8}}, {0, 2, 1, 0, 3, 2}) != UINT32_MAX);
    Vehicle car(w, sedan(), Vec3(-60, 0, 0), 0.0);
    VehicleControls c;
    c.throttle = 1;
    for (int k = 0; k < 60; ++k) w.advance(kH);
    car.setControls(c);
    double top = 0, furthest = -100;
    for (int k = 0; k < 1200; ++k) {
        w.advance(kH);
        top = std::max(top, car.speed());
        for (int n = 0; n < car.body().nodeCount(); ++n) furthest = std::max(furthest, car.body().x(n).x());
    }
    const Vec3 at = car.cabinPosition();
    std::printf("  up the climb at up to %.1f m/s, then the wall at 20 m: furthest node at %.2f m, front crushed %.2f m, cabin at (%.2f %.2f %.2f)\n",
                top, furthest, car.frontCrush(), at.x(), at.y(), at.z());
    CHECK(top > 12);
    CHECK(furthest < 20.1 && furthest > 19.5);
    CHECK(car.frontCrush() > 0.1);
    CHECK(at.z() > climb(at.x()) + 0.3 && at.z() < climb(at.x()) + 1.6);
}

TEST(SoftBodyFrameTime) {
    // The solver's own time for one 120 Hz frame of a sedan driving (17 substeps of 0.49 ms), single-threaded.
    Vehicle car(sedan(), Vec3::Zero(), 0.0);
    ground(car);
    run(car, 0.5);
    VehicleControls c;
    c.throttle = 0.6;
    c.steer = 0.2;
    car.setControls(c);
    const int n = 600;
    const auto t0 = std::chrono::steady_clock::now();
    run(car, n * kH);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() / n;
    std::printf("  sedan: %.3f ms a frame (%d substeps)\n", ms, car.lastSubsteps());
    CHECK(car.lastSubsteps() == 17);
#if !defined(__SANITIZE_ADDRESS__)  // (that build is ten times slower)
    CHECK(ms < 1.0);
#endif
}
