// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "SoftBody/Vehicle.h"

#include "Physics/JoltAccess.h"

#if defined(DC_UNREAL) && DC_UNREAL
THIRD_PARTY_INCLUDES_START
#endif
#include <Jolt/Jolt.h>

#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseQuery.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/TransformedShape.h>
#if defined(DC_UNREAL) && DC_UNREAL
THIRD_PARTY_INCLUDES_END
#endif

#include <algorithm>
#include <chrono>
#include <cmath>

namespace dc::softbody {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRpm = 60.0 / (2.0 * kPi);  // rad/s to rpm
constexpr std::uint32_t kNoSolid = 0xFFFFFFFFu;

// The tyre's friction curve against combined slip s (1 at the peak): Pacejka's magic formula with C = 1.4 and E = 0.3,
// B set so that the peak falls at s = 1. Past it the force falls to sin(0.7 pi) = 0.81 of the peak when fully sliding.
constexpr double kC = 1.4, kE = 0.3, kB = 2.459;
constexpr double kSlope0 = kC * kB;  // its slope at 0
double curve(double s) {
    const double bs = kB * s;
    return std::sin(kC * std::atan(bs - kE * (bs - std::atan(bs))));
}

double torqueAt(const EngineSpec& e, double rpm) {
    const auto& t = e.torque;
    if (t.empty()) return 0;
    if (rpm <= t.front()[0]) return t.front()[1];
    for (std::size_t i = 1; i < t.size(); ++i)
        if (rpm <= t[i][0]) {
            const double a = (rpm - t[i - 1][0]) / (t[i][0] - t[i - 1][0]);
            return t[i - 1][1] + a * (t[i][1] - t[i - 1][1]);
        }
    return t.back()[1];
}

physics::Pose toPose(const Vec3& p, const Eigen::Quaterniond& q) {
    physics::Pose o;
    o.p = p.cast<float>();
    o.q = q.cast<float>();
    return o;
}

Vec3 toE(JPH::Vec3 v) { return Vec3(v.GetX(), v.GetY(), v.GetZ()); }
#ifdef JPH_DOUBLE_PRECISION
Vec3 toE(JPH::RVec3 v) { return Vec3(double(v.GetX()), double(v.GetY()), double(v.GetZ())); }
#endif
JPH::Vec3 toJ(const Vec3& v) { return JPH::Vec3(float(v.x()), float(v.y()), float(v.z())); }
Eigen::Quaterniond toE(JPH::Quat q) { return Eigen::Quaterniond(q.GetW(), q.GetX(), q.GetY(), q.GetZ()); }

}  // namespace

double VehicleSpec::mass() const {
    double m = 0;
    for (const double k : nodeMass) m += k;
    for (const WheelSpec& w : wheels) m += w.unsprungMass;
    return m;
}

Vehicle::Vehicle(const VehicleSpec& spec, const Vec3& at, double yaw) : spec_(spec) { build(at, yaw); }

Vehicle::Vehicle(physics::DebrisWorld& world, const VehicleSpec& spec, const Vec3& at, double yaw) : spec_(spec), world_(&world) {
    build(at, yaw);
    world.addActor(this);
}

Vehicle::~Vehicle() {
    if (world_) world_->removeActor(this);
}

void Vehicle::build(const Vec3& at, double yaw) {
    const Eigen::Matrix3d R0 = Eigen::AngleAxisd(yaw, Vec3::UnitZ()).toRotationMatrix();
    for (std::size_t i = 0; i < spec_.nodes.size(); ++i)
        body_.addNode(at + R0 * spec_.nodes[i], spec_.nodeMass[i], i < spec_.nodeRadius.size() ? spec_.nodeRadius[i] : 0.05);
    for (const VehicleSpec::BeamDef& b : spec_.beams) body_.addBeam(b.a, b.b, b.spec);
    // Skin contact points: the middle of each panel and of each panel edge, so thin things can't pass between nodes.
    {
        auto rad = [&](int i) { return std::size_t(i) < spec_.nodeRadius.size() ? spec_.nodeRadius[std::size_t(i)] : 0.05; };
        std::vector<std::pair<int, int>> edges;
        for (const Panel& p : spec_.panels) {
            const auto& q = p.node;
            body_.addSkinPoint({q[0], q[2], q[1], q[3]}, {0.25, 0.25, 0.25, 0.25},
                               0.25 * (rad(q[0]) + rad(q[1]) + rad(q[2]) + rad(q[3])));
            for (int e = 0; e < 4; ++e) {
                const int a = q[std::size_t(e)], b = q[std::size_t((e + 1) % 4)];
                edges.emplace_back(std::min(a, b), std::max(a, b));
            }
        }
        std::sort(edges.begin(), edges.end());
        edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
        for (const auto& [a, b] : edges) body_.addSkinPoint({a, b, a, b}, {0.5, 0.5, 0, 0}, 0.5 * (rad(a) + rad(b)));
    }
    baseMass_ = spec_.nodeMass;
    payload_.assign(spec_.payloadGroups.size(), 0.0);
    cabinIdx_ = spec_.cabin;

    // Static wheel loads by the lever rule between the steered (front) wheels and the rest, as built.
    double M = 0;
    Vec3 cg = Vec3::Zero();
    for (std::size_t i = 0; i < spec_.nodes.size(); ++i) M += spec_.nodeMass[i], cg += spec_.nodeMass[i] * spec_.nodes[i];
    for (const WheelSpec& w : spec_.wheels) M += w.unsprungMass, cg += w.unsprungMass * w.hub;
    cg /= M;
    double xf = 0, xr = 0;
    int nf = 0, nr = 0;
    for (const WheelSpec& w : spec_.wheels) (w.maxSteer > 0 ? (xf += w.hub.x(), ++nf) : (xr += w.hub.x(), ++nr));
    const double g = -gravity.z();
    std::vector<double> load(spec_.wheels.size(), M * g / std::max<std::size_t>(1, spec_.wheels.size()));
    if (nf > 0 && nr > 0) {
        xf /= nf, xr /= nr;
        const double front = M * g * std::clamp((cg.x() - xr) / (xf - xr), 0.0, 1.0);
        for (std::size_t i = 0; i < spec_.wheels.size(); ++i)
            load[i] = spec_.wheels[i].maxSteer > 0 ? front / nf : (M * g - front) / nr;
    }

    wheel_.assign(spec_.wheels.size(), Wheel{});
    for (std::size_t i = 0; i < spec_.wheels.size(); ++i) {
        const WheelSpec& s = spec_.wheels[i];
        Wheel& w = wheel_[i];
        w.ride = w.l = s.strut;
        w.free = s.strut + std::max(0.0, load[i] - s.unsprungMass * g) / s.springRate;
        w.y = s.hub.y();
        // The strut's top in the mount's own frame, as built.
        const Mount mt = mount(s);
        const Vec3 attach = at + R0 * (s.hub + Vec3(0, 0, s.strut));
        w.attachLocal = mt.R.transpose() * (attach - mt.c);
        w.hub = at + R0 * s.hub;
        w.frame = Eigen::Quaterniond(R0);
        w.prev = w.cur = toPose(w.hub, w.frame);
    }
    rpm_ = spec_.engine.idleRpm;
    cur_.resize(std::size_t(body_.nodeCount()));
    for (int i = 0; i < body_.nodeCount(); ++i) cur_[std::size_t(i)] = body_.x(i).cast<float>();
    prev_ = cur_;
    // The front face's mean distance ahead of the cabin, as built.
    Vec3 c;
    Eigen::Matrix3d R;
    frameOf(c, R);
    frontRef_ = 0;
    for (const int i : spec_.front) frontRef_ += (body_.x(i) - c).dot(R.col(0));
    if (!spec_.front.empty()) frontRef_ /= double(spec_.front.size());
}

Vehicle::Mount Vehicle::mount(const WheelSpec& s) const {
    Mount mt;
    Vec3 p[4], v[4];
    for (int k = 0; k < 4; ++k) p[k] = body_.x(s.mount[std::size_t(k)]), v[k] = body_.v(s.mount[std::size_t(k)]);
    mt.c = 0.25 * (p[0] + p[1] + p[2] + p[3]);
    mt.vc = 0.25 * (v[0] + v[1] + v[2] + v[3]);
    Vec3 f = p[2] - p[3];
    if (f.norm() < 1e-4) return mt;
    f.normalize();
    Vec3 u = p[1] - p[0];
    u -= u.dot(f) * f;
    if (u.norm() < 1e-4) return mt;
    u.normalize();
    const Vec3 y = u.cross(f);
    mt.R.col(0) = f;
    mt.R.col(1) = y;
    mt.R.col(2) = u;
    Eigen::Matrix3d J = Eigen::Matrix3d::Zero();
    Vec3 L = Vec3::Zero();
    for (int k = 0; k < 4; ++k) {
        const Vec3 r = p[k] - mt.c;
        J += r.squaredNorm() * Eigen::Matrix3d::Identity() - r * r.transpose();
        L += r.cross(v[k] - mt.vc);
    }
    if (std::abs(J.determinant()) < 1e-12) return mt;
    mt.Jinv = J.inverse();
    mt.w = mt.Jinv * L;
    mt.ok = true;
    return mt;
}

// A force at a point, shared by the four mount nodes so that their sum and moment about the mount's centre are its own.
void Vehicle::spread(const WheelSpec& s, const Mount& mt, const Vec3& f, const Vec3& at) {
    const Vec3 alpha = mt.Jinv * (at - mt.c).cross(f);
    for (int k = 0; k < 4; ++k) {
        const int n = s.mount[std::size_t(k)];
        body_.addForce(n, 0.25 * f + alpha.cross(body_.x(n) - mt.c));
    }
}

void Vehicle::frameOf(Vec3& c, Eigen::Matrix3d& R) const {
    const auto& f = spec_.frameNodes;
    const Vec3 fl = body_.x(f[0]), fr = body_.x(f[1]), rl = body_.x(f[2]), rr = body_.x(f[3]);
    c = 0.25 * (fl + fr + rl + rr);
    Vec3 x = (fl + fr - rl - rr);
    Vec3 y = (fr + rr - fl - rl);
    if (x.norm() < 1e-6 || y.norm() < 1e-6) {
        R.setIdentity();
        return;
    }
    x.normalize();
    Vec3 z = x.cross(y).normalized();
    y = z.cross(x);
    R.col(0) = x;
    R.col(1) = y;
    R.col(2) = z;
}

void Vehicle::addFixedBox(const Vec3& centre, const Eigen::Quaterniond& rot, const Vec3& half, double friction) {
    ObstacleBody b;
    b.com = centre;
    b.rot = rot.normalized();
    b.friction = friction;
    b.tag = fixedBodies_.size();
    ObstacleBox x;
    x.body = int(fixedBodies_.size());
    x.half = half;
    fixedBodies_.push_back(b);
    fixedBoxes_.push_back(x);
}

void Vehicle::decide(double h) {
    const double v = speed();
    const double th = std::clamp(controls_.throttle, -1.0, 1.0);
    drive_ = brake_ = 0;
    if (th > 0.02) {
        if (gear_ < 0 && v < -0.5) brake_ = th;
        else {
            if (gear_ <= 0) gear_ = 1;
            drive_ = th;
        }
    } else if (th < -0.02) {
        if (gear_ > 0 && v > 0.5) brake_ = -th;
        else {
            gear_ = -1;
            drive_ = -th;
        }
    } else if (std::abs(v) < 0.5) {
        brake_ = 0.3;  // standing: held on its brakes
    }
    double lock = 0;
    for (const WheelSpec& w : spec_.wheels) lock = std::max(lock, w.maxSteer);
    const double want = std::clamp(controls_.steer, -1.0, 1.0) * lock, rate = 1.2;  // rad/s at the wheels
    steer_ += std::clamp(want - steer_, -rate * h, rate * h);
    shiftTimer_ = std::max(0.0, shiftTimer_ - h);
    const GearboxSpec& gb = spec_.gearbox;
    if (gear_ >= 1 && shiftTimer_ <= 0) {
        if (rpm_ > gb.upRpm && gear_ < int(gb.ratios.size())) ++gear_, shiftTimer_ = gb.shiftTime;
        else if (rpm_ < gb.downRpm && gear_ > 1) --gear_, shiftTimer_ = 0.5 * gb.shiftTime;
    }
}

void Vehicle::drivetrain(double dt, std::vector<double>& torque, std::vector<double>& extraInertia) {
    const GearboxSpec& gb = spec_.gearbox;
    const EngineSpec& en = spec_.engine;
    const double ratio = gear_ > 0 ? gb.ratios[std::size_t(std::min<int>(gear_, int(gb.ratios.size())) - 1)]
                         : gear_ < 0 ? -gb.reverse
                                     : 0.0;
    const double total = ratio * gb.finalDrive;
    double shares = 0, omega = 0;
    for (std::size_t i = 0; i < spec_.wheels.size(); ++i) shares += spec_.wheels[i].driveShare, omega += spec_.wheels[i].driveShare * wheel_[i].omega;
    if (shares <= 0) return;
    omega /= shares;
    const double idle = en.idleRpm / kRpm, red = en.redlineRpm / kRpm;
    const double in = omega * total;
    const bool coupled = gear_ != 0 && std::abs(in) >= idle;
    const double we = gear_ != 0 ? std::max(idle, std::abs(in)) : idle;
    rpm_ = we * kRpm;
    double te = 0;
    if (shiftTimer_ > 0 && gear_ > 0) te = 0;  // the gearbox between gears
    else if (drive_ > 0) te = we < red ? drive_ * torqueAt(en, rpm_) : 0.0;
    else if (coupled) te = -en.braking * we / red;
    const double out = te * total * gb.efficiency;
    for (std::size_t i = 0; i < spec_.wheels.size(); ++i) {
        const double sh = spec_.wheels[i].driveShare / shares;
        torque[i] = out * sh;
        extraInertia[i] = coupled ? en.inertia * total * total * sh : 0.0;
    }
    (void)dt;
}

void Vehicle::wheels(double dt) {
    const std::size_t n = spec_.wheels.size();
    std::vector<double> torque(n, 0.0), extra(n, 0.0);
    drivetrain(dt, torque, extra);
    const double wb = std::max(0.5, spec_.wheelbase);
    // Each wheel's unsprung mass goes with its mount nodes in every direction but along the strut.
    for (const WheelSpec& s : spec_.wheels)
        for (const int k : s.mount) body_.setCrossMass(k, 0, Vec3::UnitZ());
    for (std::size_t i = 0; i < n; ++i) {
        const Mount mt = mount(spec_.wheels[i]);
        if (mt.ok)
            for (const int k : spec_.wheels[i].mount) body_.addCrossMass(k, 0.25 * spec_.wheels[i].unsprungMass, mt.R.col(2));
    }
    for (std::size_t i = 0; i < n; ++i) {
        const WheelSpec& s = spec_.wheels[i];
        Wheel& w = wheel_[i];
        const Mount mt = mount(s);
        if (!mt.ok) continue;
        const Vec3 fwd = mt.R.col(0), side = mt.R.col(1), up = mt.R.col(2), d = -up;
        const Vec3 attach = mt.c + mt.R * w.attachLocal;
        const Vec3 vA = mt.vc + mt.w.cross(attach - mt.c);
        const double ldot = w.uh - vA.dot(d);
        // The strut: spring, damper, and the stops at both ends of its travel.
        double P = s.springRate * (w.free - w.l) - s.damping * ldot;
        const double lmin = w.ride - s.bump, lmax = w.ride + s.droop;
        const double stopDamp = std::sqrt(s.stopRate * s.unsprungMass);
        if (w.l < lmin) P += s.stopRate * (lmin - w.l) - stopDamp * std::min(ldot, 0.0);
        if (w.l > lmax) P -= s.stopRate * (w.l - lmax) + stopDamp * std::max(ldot, 0.0);
        const Vec3 hub = attach + w.l * d;
        const Vec3 vHub = vA - vA.dot(d) * d + w.uh * d;
        // Steering, with Ackermann's geometry about the rear axle.
        double st = 0;
        if (s.maxSteer > 0 && std::abs(steer_) > 1e-5) {
            const double R0 = wb / std::tan(steer_);
            st = std::atan(wb / (R0 - w.y));
            if (st * steer_ < 0) st += steer_ > 0 ? kPi : -kPi;  // past the turning centre (never, at real locks)
        }
        const Vec3 fw = std::cos(st) * fwd + std::sin(st) * side;
        const double I = s.inertia + extra[i];
        double T = torque[i], kappa = 0, vx = 0;
        Vec3 Ft = Vec3::Zero();
        w.contact = false;
        w.load = 0;
        double t = 0;
        Vec3 nrm;
        int ob = -1;
        if (obstacles_.ray(hub, d, s.radius + 0.15, t, nrm, ob) && t < s.radius) {
            const Vec3 pc = hub + t * d;
            const Vec3 vg = obstacles_.velocityAt(ob, pc);
            const double N = std::max(0.0, s.tyreRate * (s.radius - t) + s.tyreDamping * (vHub - vg).dot(d));
            if (N > 0) {
                w.contact = true;
                w.load = N;
                Vec3 fc = fw - fw.dot(nrm) * nrm;
                fc = fc.norm() > 1e-6 ? Vec3(fc.normalized()) : fwd;
                const Vec3 lc = nrm.cross(fc);
                const Vec3 vrel = vHub + mt.w.cross(pc - hub) - vg;
                vx = vrel.dot(fc);
                const double vy = vrel.dot(lc);
                const double vref = std::max(std::abs(vx), 1.0);
                kappa = (w.omega * s.radius - vx) / vref;
                const double sx = kappa / s.slipPeak, sy = (vy / vref) / std::tan(s.anglePeak);
                const double sm = std::hypot(sx, sy);
                double Fx = 0, Fy = 0;
                if (sm > 1e-9) {
                    const double F = s.mu * N * curve(sm);
                    Fx = F * sx / sm;
                    Fy = -F * sy / sm;
                }
                const double Frr = -s.rollingResistance * N * std::tanh(vx / 0.3);
                // The wheel's spin, implicit in the tyre's slope (its secant, never more than the slope at zero slip):
                // the tyre is far stiffer on the wheel than a 2 kHz explicit step could hold.
                double slope = s.mu * N * kSlope0 / s.slipPeak;
                if (std::abs(kappa) > 1e-6) slope = std::min(slope, std::max(0.0, Fx / kappa));
                const double D = slope * s.radius / vref;
                w.omega += dt * (T - Fx * s.radius) / I / (1.0 + dt * s.radius * D / I);
                T = 0;
                Ft = N * nrm + (Fx + Frr) * fc + Fy * lc;
                obstacles_.push(ob, -dt * Ft, pc, false);
                spread(s, mt, Ft - Ft.dot(d) * d, pc);
            }
        }
        if (!w.contact) w.omega += dt * T / I;
        // Brakes, which can stop the wheel but not turn it back; ABS lets the service brake off while the tyre locks.
        double Tb = brake_ * s.brakeTorque;
        if (Tb > 0 && w.contact && kappa < -1.5 * s.slipPeak && std::abs(vx) > 1.0) Tb *= 0.1;
        if (controls_.handBrake) Tb += s.handBrakeTorque;
        const double dw = Tb * dt / I;
        w.omega = std::abs(w.omega) <= dw ? 0.0 : w.omega - std::copysign(dw, w.omega);
        // The hub along the strut, then what the strut and the unsprung weight across it do to the body.
        const double Fd = P + s.unsprungMass * gravity.dot(d) + Ft.dot(d);
        w.uh += dt * Fd / s.unsprungMass;
        w.l += dt * (w.uh - vA.dot(d));
        spread(s, mt, -P * d, attach);
        spread(s, mt, s.unsprungMass * (gravity - gravity.dot(d) * d), hub);
        w.angle = std::fmod(w.angle + w.omega * dt, 2.0 * kPi);
        w.slip = kappa;
        w.hub = attach + w.l * d;
        Eigen::Matrix3d F;
        F.col(0) = fw;
        F.col(1) = up.cross(fw);
        F.col(2) = up;
        w.frame = Eigen::Quaterniond(F) * Eigen::Quaterniond(Eigen::AngleAxisd(w.angle, Vec3::UnitY()));
    }
}

void Vehicle::substep(double dt) {
    body_.computeForces(gravity);
    // Air drag on the whole, 0.5 rho Cd A v^2, shared by mass (no moment).
    const double M = body_.totalMass();
    const Vec3 v = body_.momentum() / M;
    const Vec3 drag = -0.5 * 1.225 * spec_.dragArea * v.norm() * v;
    if (drag.squaredNorm() > 0)
        for (int i = 0; i < body_.nodeCount(); ++i) body_.addForce(i, (body_.mass(i) / M) * drag);
    wheels(dt);
    body_.integrate(dt, &obstacles_);
    obstacles_.advance(dt);
}

void Vehicle::advance(double h) {
    const auto t0 = std::chrono::steady_clock::now();
    obstacles_.clear();
    joltIds_.clear();
    obstacles_.bodies = fixedBodies_;
    obstacles_.boxes = fixedBoxes_;
    for (std::size_t i = 0; i < fixedBodies_.size(); ++i) joltIds_.push_back(std::uint64_t(kNoSolid) << 32 | 0xFFFFFFFFu);
    obstacles_.place();
    decide(h);
    prev_ = cur_;
    for (Wheel& w : wheel_) w.prev = w.cur;
    const int n = std::max(1, int(std::ceil(h / maxSubstep - 1e-9)));
    for (int k = 0; k < n; ++k) substep(h / n);
    lastSubsteps_ = n;
    blows_.clear();
    for (std::size_t i = 0; i < obstacles_.bodies.size(); ++i) {
        const ObstacleBody& b = obstacles_.bodies[i];
        if (b.touched && b.invMass == 0 && b.pointWeight > 0)
            blows_.push_back({std::uint32_t(i), b.struck, Vec3(b.pointSum / b.pointWeight)});
    }
    for (int i = 0; i < body_.nodeCount(); ++i) cur_[std::size_t(i)] = body_.x(i).cast<float>();
    for (Wheel& w : wheel_) w.cur = toPose(w.hub, w.frame);
    lastMs_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

void Vehicle::gather(double h) {
    obstacles_.clear();
    joltIds_.clear();
    obstacles_.bodies = fixedBodies_;
    obstacles_.boxes = fixedBoxes_;
    for (std::size_t i = 0; i < fixedBodies_.size(); ++i) joltIds_.push_back(std::uint64_t(kNoSolid) << 32 | 0xFFFFFFFFu);
    if (!world_) return;
    JPH::PhysicsSystem& sys = physics::JoltAccess::system(*world_);
    const JPH::BodyInterface& nl = sys.GetBodyInterfaceNoLock();
    Vec3 lo = body_.x(0), hi = lo;
    for (int i = 1; i < body_.nodeCount(); ++i) lo = lo.cwiseMin(body_.x(i)), hi = hi.cwiseMax(body_.x(i));
    for (const Wheel& w : wheel_) lo = lo.cwiseMin(w.hub), hi = hi.cwiseMax(w.hub);
    double reach = 0;
    for (const WheelSpec& s : spec_.wheels) reach = std::max(reach, s.radius);
    const double margin = reach + 0.3 + speed() * h * 1.5 + 0.2;
    const JPH::AABox box(toJ(lo - Vec3::Constant(margin)), toJ(hi + Vec3::Constant(margin)));
    JPH::AllHitCollisionCollector<JPH::CollideShapeBodyCollector> hits;
    sys.GetBroadPhaseQuery().CollideAABox(box, hits);
    struct Leaves final : JPH::TransformedShapeCollector {
        std::vector<JPH::TransformedShape> out;
        void AddHit(const JPH::TransformedShape& t) override { out.push_back(t); }
    } leaves;
    for (const JPH::BodyID id : hits.mHits) {
        const bool solid = nl.GetObjectLayer(id) != physics::JoltAccess::movingLayer();
        // The player's capsule and the wrecking ball share the vehicles' group: their contact is the game's.
        if (solid && nl.GetCollisionGroup(id).GetGroupID() == physics::JoltAccess::kVehicleGroup) continue;
        ObstacleBody ob;
        ob.com = toE(nl.GetCenterOfMassPosition(id));
        ob.rot = toE(nl.GetRotation(id)).normalized();
        ob.v = toE(nl.GetLinearVelocity(id));
        ob.w = toE(nl.GetAngularVelocity(id));
        ob.friction = 0.6;
        if (nl.GetMotionType(id) == JPH::EMotionType::Dynamic) {
            JPH::BodyLockRead lock(sys.GetBodyLockInterfaceNoLock(), id);
            if (lock.Succeeded()) ob.invMass = lock.GetBody().GetMotionProperties()->GetInverseMass();
            const JPH::Mat44 ii = nl.GetInverseInertia(id);
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c) ob.invInertia(r, c) = ii(JPH::uint(r), JPH::uint(c));
        }
        leaves.out.clear();
        nl.GetTransformedShape(id).CollectTransformedShapes(box, leaves);
        const int bi = int(obstacles_.bodies.size());
        const Eigen::Quaterniond inv = ob.rot.conjugate();
        int added = 0;
        for (const JPH::TransformedShape& t : leaves.out) {
            const JPH::Shape* sh = t.mShape.GetPtr();
            if (sh && sh->GetType() == JPH::EShapeType::Mesh) {  // a city's ground: its triangles near the vehicle
                JPH::Shape::GetTrianglesContext ctx;
                t.GetTrianglesStart(ctx, box, JPH::RVec3::sZero());
                constexpr int kMost = 4 * JPH::Shape::cGetTrianglesMinTrianglesRequested;
                JPH::Float3 tri[3 * kMost];
                for (int n; (n = t.GetTrianglesNext(ctx, kMost, tri)) > 0;)
                    for (int k = 0; k < n; ++k) {
                        const auto at = [&](int c) { return Vec3(tri[3 * k + c].x, tri[3 * k + c].y, tri[3 * k + c].z); };
                        const Vec3 a = at(0), b = at(1), c = at(2);
                        if ((a.cwiseMax(b).cwiseMax(c).array() < (lo.array() - margin)).any() ||
                            (a.cwiseMin(b).cwiseMin(c).array() > (hi.array() + margin)).any())
                            continue;
                        obstacles_.faces.push_back(ObstacleFace(bi, a, b, c));
                        ++added;
                    }
                continue;
            }
            if (!sh || sh->GetType() != JPH::EShapeType::Convex) continue;  // (a height field: the game makes none)
            const Vec3 scale = toE(t.GetShapeScale());
            const Vec3 pos = toE(t.mShapePositionCOM);
            const Eigen::Quaterniond rot = toE(t.mShapeRotation).normalized();
            ObstacleBox bx;
            bx.body = bi;
            if (sh->GetSubType() == JPH::EShapeSubType::Box) {
                bx.half = toE(static_cast<const JPH::BoxShape*>(sh)->GetHalfExtent()).cwiseProduct(scale.cwiseAbs());
                bx.offset = inv * (pos - ob.com);
            } else {
                const JPH::AABox lb = sh->GetLocalBounds();
                bx.half = toE(lb.GetExtent()).cwiseProduct(scale.cwiseAbs());
                bx.offset = inv * (pos + rot * toE(lb.GetCenter()).cwiseProduct(scale) - ob.com);
            }
            bx.rot = inv * rot;
            obstacles_.boxes.push_back(bx);
            ++added;
        }
        if (!added) continue;
        const std::uint64_t ud = nl.GetUserData(id);
        const std::uint32_t sid = solid ? std::uint32_t(ud & 0xFFFFFFFFu) : kNoSolid;
        joltIds_.push_back(std::uint64_t(sid) << 32 | id.GetIndexAndSequenceNumber());
        obstacles_.bodies.push_back(ob);
    }
    obstacles_.place();
}

void Vehicle::scatter() {
    blows_.clear();
    JPH::BodyInterface* bi = world_ ? &physics::JoltAccess::system(*world_).GetBodyInterface() : nullptr;
    for (std::size_t i = 0; i < obstacles_.bodies.size(); ++i) {
        const ObstacleBody& b = obstacles_.bodies[i];
        if (!b.touched) continue;
        const std::uint32_t low = std::uint32_t(joltIds_[i] & 0xFFFFFFFFu), sid = std::uint32_t(joltIds_[i] >> 32);
        if (b.invMass > 0) {
            if (bi && low != 0xFFFFFFFFu) {
                const JPH::BodyID id(low);
                bi->AddImpulse(id, toJ(b.impulse));
                bi->AddAngularImpulse(id, toJ(b.angular));
            }
        } else if (b.pointWeight > 0 && sid != kNoSolid) {  // only struck (not rolled on), and only a solid
            const Blow blow{sid, b.struck, Vec3(b.pointSum / b.pointWeight)};
            blows_.push_back(blow);
            // Kept for the world, summed per solid (the point weighted by impulse).
            auto it = std::find_if(pending_.begin(), pending_.end(), [&](const Blow& p) { return p.solid == sid; });
            if (it == pending_.end()) {
                pending_.push_back(blow);
            } else {
                const double a = it->impulse.norm(), c = blow.impulse.norm();
                if (a + c > 0) it->point = (a * it->point + c * blow.point) / (a + c);
                it->impulse += blow.impulse;
            }
        }
    }
}

double Vehicle::deliver() {
    if (!world_) return 0;
    double sum = 0;
    for (const Blow& b : pending_) {
        world_->addBlow(b.solid, b.impulse, b.point);
        sum += b.impulse.norm();
    }
    pending_.clear();
    // Frozen debris is immovable to the body (Jolt holds it kinematic): thaw what the vehicle could reach in the next
    // few steps while it moves, as a Jolt body thaws what it touches.
    const double v = speed();
    if (std::abs(v) > 0.3 || cabinVelocity().norm() > 0.3) {
        Vec3 lo = body_.x(0), hi = lo;
        for (int i = 1; i < body_.nodeCount(); ++i) lo = lo.cwiseMin(body_.x(i)), hi = hi.cwiseMax(body_.x(i));
        double reach = 0;
        for (const WheelSpec& s : spec_.wheels) reach = std::max(reach, s.radius);
        lo.z() -= reach;
        const double grow = 0.3 + std::max(std::abs(v), cabinVelocity().norm()) * 4 * world_->stepSeconds();
        world_->thawNear(0.5 * (lo + hi), Eigen::Quaterniond::Identity(), 0.5 * (hi - lo) + Vec3::Constant(grow));
    }
    return sum;
}

void Vehicle::beforeStep(double h) {
    const auto t0 = std::chrono::steady_clock::now();
    gather(h);
    decide(h);
    prev_ = cur_;
    for (Wheel& w : wheel_) w.prev = w.cur;
    const int n = std::max(1, int(std::ceil(h / maxSubstep - 1e-9)));
    for (int k = 0; k < n; ++k) substep(h / n);
    lastSubsteps_ = n;
    scatter();
    for (int i = 0; i < body_.nodeCount(); ++i) cur_[std::size_t(i)] = body_.x(i).cast<float>();
    for (Wheel& w : wheel_) w.cur = toPose(w.hub, w.frame);
    lastMs_ = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

void Vehicle::afterStep(double) {}

void Vehicle::place(const Vec3& at, double yaw) {
    Vec3 c;
    Eigen::Matrix3d R;
    frameOf(c, R);
    // Where the frame stood as built, relative to the ground point under the vehicle's middle.
    const auto& f = spec_.frameNodes;
    const Vec3 cb = 0.25 * (spec_.nodes[std::size_t(f[0])] + spec_.nodes[std::size_t(f[1])] + spec_.nodes[std::size_t(f[2])] +
                            spec_.nodes[std::size_t(f[3])]);
    const Eigen::Matrix3d Ry = Eigen::AngleAxisd(yaw, Vec3::UnitZ()).toRotationMatrix();
    const Vec3 ct = at + Ry * cb;
    const Eigen::Matrix3d T = Ry * R.transpose();
    for (int i = 0; i < body_.nodeCount(); ++i) {
        body_.x(i) = ct + T * (body_.x(i) - c);
        body_.v(i).setZero();
        cur_[std::size_t(i)] = body_.x(i).cast<float>();
    }
    prev_ = cur_;
    for (std::size_t i = 0; i < wheel_.size(); ++i) {
        Wheel& w = wheel_[i];
        w.l = w.ride;
        w.uh = w.omega = 0;
        const Mount mt = mount(spec_.wheels[i]);
        if (mt.ok) w.hub = mt.c + mt.R * w.attachLocal - w.l * mt.R.col(2);
        w.prev = w.cur = toPose(w.hub, Eigen::Quaterniond(Ry));
    }
    gear_ = 1;
    steer_ = 0;
}

void Vehicle::setVelocity(const Vec3& v) {
    for (int i = 0; i < body_.nodeCount(); ++i) body_.v(i) = v;
    for (std::size_t i = 0; i < wheel_.size(); ++i) {
        const Mount mt = mount(spec_.wheels[i]);
        if (!mt.ok) continue;
        wheel_[i].uh = v.dot(-mt.R.col(2));
        wheel_[i].omega = v.dot(mt.R.col(0)) / spec_.wheels[i].radius;
    }
}

void Vehicle::setPayload(int group, double kg) {
    if (group < 0 || std::size_t(group) >= spec_.payloadGroups.size()) return;
    const auto& g = spec_.payloadGroups[std::size_t(group)];
    if (g.empty()) return;
    payload_[std::size_t(group)] = std::max(0.0, kg);
    // Each node of the group: its own mass and its share of every group it is in.
    for (const int nidx : g) {
        double m = baseMass_[std::size_t(nidx)];
        for (std::size_t k = 0; k < spec_.payloadGroups.size(); ++k) {
            const auto& gk = spec_.payloadGroups[k];
            if (std::find(gk.begin(), gk.end(), nidx) != gk.end()) m += payload_[k] / double(gk.size());
        }
        body_.setMass(nidx, m);
    }
}

double Vehicle::speed() const { return cabinVelocity().dot(forward()); }

Vec3 Vehicle::forward() const {
    Vec3 c;
    Eigen::Matrix3d R;
    frameOf(c, R);
    return R.col(0);
}

Vec3 Vehicle::up() const {
    Vec3 c;
    Eigen::Matrix3d R;
    frameOf(c, R);
    return R.col(2);
}

Vec3 Vehicle::cabinPosition() const {
    double m = 0;
    Vec3 s = Vec3::Zero();
    for (const int i : cabinIdx_) m += body_.mass(i), s += body_.mass(i) * body_.x(i);
    return m > 0 ? Vec3(s / m) : body_.centreOfMass();
}

Vec3 Vehicle::cabinVelocity() const {
    double m = 0;
    Vec3 s = Vec3::Zero();
    for (const int i : cabinIdx_) m += body_.mass(i), s += body_.mass(i) * body_.v(i);
    return m > 0 ? Vec3(s / m) : Vec3(body_.momentum() / body_.totalMass());
}

int Vehicle::wheelsOnGround() const {
    int n = 0;
    for (const Wheel& w : wheel_) n += w.contact ? 1 : 0;
    return n;
}

double Vehicle::wheelLoad(int i) const { return wheel_[std::size_t(i)].load; }
double Vehicle::wheelSpin(int i) const { return wheel_[std::size_t(i)].omega; }
double Vehicle::suspension(int i) const { return wheel_[std::size_t(i)].l - wheel_[std::size_t(i)].ride; }

double Vehicle::frontCrush() const {
    if (spec_.front.empty()) return 0;
    Vec3 c;
    Eigen::Matrix3d R;
    frameOf(c, R);
    double now = 0;
    for (const int i : spec_.front) now += (body_.x(i) - c).dot(R.col(0));
    return frontRef_ - now / double(spec_.front.size());
}

void Vehicle::nodePositions(std::vector<Eigen::Vector3f>& out) const {
    const float a = world_ ? float(world_->stepFraction()) : 1.0f;
    out.resize(cur_.size());
    for (std::size_t i = 0; i < cur_.size(); ++i) out[i] = prev_[i] + a * (cur_[i] - prev_[i]);
}

physics::Pose Vehicle::wheelPose(int i) const {
    const Wheel& w = wheel_[std::size_t(std::clamp(i, 0, int(wheel_.size()) - 1))];
    const float a = world_ ? float(world_->stepFraction()) : 1.0f;
    physics::Pose o;
    o.p = w.prev.p + a * (w.cur.p - w.prev.p);
    o.q = w.prev.q.slerp(a, w.cur.q);
    return o;
}

physics::Pose Vehicle::framePose() const {
    const float a = world_ ? float(world_->stepFraction()) : 1.0f;
    const auto& f = spec_.frameNodes;
    auto at = [&](int k) {
        const std::size_t i = std::size_t(f[std::size_t(k)]);
        return Vec3((prev_[i] + a * (cur_[i] - prev_[i])).cast<double>());
    };
    const Vec3 fl = at(0), fr = at(1), rl = at(2), rr = at(3);
    Vec3 x = (fl + fr - rl - rr).normalized(), y = (fr + rr - fl - rl);
    const Vec3 z = x.cross(y).normalized();
    y = z.cross(x);
    Eigen::Matrix3d R;
    R.col(0) = x;
    R.col(1) = y;
    R.col(2) = z;
    return toPose(0.25 * (fl + fr + rl + rr), Eigen::Quaterniond(R));
}

}  // namespace dc::softbody
