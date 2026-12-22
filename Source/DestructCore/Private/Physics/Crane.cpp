// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Physics/Crane.h"

#include "Physics/JoltAccess.h"

#if defined(DC_UNREAL) && DC_UNREAL
THIRD_PARTY_INCLUDES_START
#endif
#include <Jolt/Jolt.h>

#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Body/BodyFilter.h>
#include <Jolt/Physics/Body/BodyLockMulti.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/NarrowPhaseQuery.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/MutableCompoundShape.h>
#include <Jolt/Physics/Collision/Shape/OffsetCenterOfMassShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Vehicle/VehicleCollisionTester.h>
#include <Jolt/Physics/Vehicle/VehicleConstraint.h>
#include <Jolt/Physics/Vehicle/WheeledVehicleController.h>
#if defined(DC_UNREAL) && DC_UNREAL
THIRD_PARTY_INCLUDES_END
#endif

#include <algorithm>
#include <cmath>
#include <vector>

namespace dc::physics {

namespace {

using JPH::Quat;
using JPH::Vec3;

Vec3 toJ(const Eigen::Vector3d& v) { return Vec3(float(v.x()), float(v.y()), float(v.z())); }
Eigen::Vector3d toE(Vec3 v) { return Eigen::Vector3d(v.GetX(), v.GetY(), v.GetZ()); }
#ifdef JPH_DOUBLE_PRECISION
Eigen::Vector3d toE(JPH::RVec3 v) { return Eigen::Vector3d(double(v.GetX()), double(v.GetY()), double(v.GetZ())); }
#endif

Pose toPose(JPH::RVec3 p, Quat q) {
    Pose o;
    o.p = Eigen::Vector3f(float(p.GetX()), float(p.GetY()), float(p.GetZ()));
    o.q = Eigen::Quaternionf(q.GetW(), q.GetX(), q.GetY(), q.GetZ());
    return o;
}

Pose lerp(const Pose& a, const Pose& b, float t) {
    Pose o;
    o.p = a.p + t * (b.p - a.p);
    o.q = a.q.slerp(t, b.q);
    return o;
}

// Mass and inertia (about their joint centre of mass, in the shape's axes) of solid boxes, each of its own mass.
struct Block {
    Vec3 centre, half;
    float mass;
};
JPH::MassProperties blocks(const std::vector<Block>& bs, Vec3& com) {
    float m = 0;
    com = Vec3::sZero();
    for (const Block& b : bs) m += b.mass, com += b.mass * b.centre;
    com /= m;
    JPH::Mat44 I = JPH::Mat44::sZero();
    for (const Block& b : bs) {
        const Vec3 s = 2.0f * b.half;
        const float ix = b.mass / 12.0f * (s.GetY() * s.GetY() + s.GetZ() * s.GetZ());
        const float iy = b.mass / 12.0f * (s.GetX() * s.GetX() + s.GetZ() * s.GetZ());
        const float iz = b.mass / 12.0f * (s.GetX() * s.GetX() + s.GetY() * s.GetY());
        const Vec3 d = b.centre - com;
        // Parallel axes: m (|d|^2 I - d d^T).
        JPH::Mat44 P = JPH::Mat44::sScale(b.mass * d.LengthSq()) - JPH::Mat44::sOuterProduct(b.mass * d, d);
        P.SetColumn4(3, JPH::Vec4(0, 0, 0, 0));
        I = I + JPH::Mat44::sScale(Vec3(ix, iy, iz)) + P;
    }
    I.SetColumn4(3, JPH::Vec4(0, 0, 0, 1));
    JPH::MassProperties mp;
    mp.mMass = m;
    mp.mInertia = I;
    return mp;
}

// Leaves out the crane's own parts and what shares their group (the ball, the player): the wheels and the pads
// meet the ground and debris only.
class NotOurs final : public JPH::BodyFilter {
public:
    bool ShouldCollideLocked(const JPH::Body& b) const override {
        return b.GetCollisionGroup().GetGroupID() != JoltAccess::kVehicleGroup;
    }
};

}  // namespace

struct Crane::Impl {
    DebrisWorld* world = nullptr;
    JPH::PhysicsSystem* sys = nullptr;
    JPH::BodyID carrier, upper, boom;
    JPH::Ref<JPH::MutableCompoundShape> carrierShape;
    std::array<JPH::uint, kPads> padIndex{};
    JPH::Ref<JPH::VehicleConstraint> vehicle;
    JPH::WheeledVehicleController* controller = nullptr;
    JPH::Ref<JPH::VehicleCollisionTester> tester;
    JPH::Ref<JPH::HingeConstraint> slew, luff;
    NotOurs notOurs;
    JPH::RefConst<JPH::Shape> padProbe;
    std::uint64_t id = 0;

    Pose prev[3], cur[3];
    std::array<Pose, kWheels> wheel;  // in the carrier's frame
    Eigen::Vector3d tipV = Eigen::Vector3d::Zero(), tipA = Eigen::Vector3d::Zero();
    int pads = 0;
    double appliedOutrigger = -1;
    bool slewHolding = false, luffHolding = false;
    double slewRate = 0, luffRate = 0;  // rad/s, ramping towards what is asked

    JPH::BodyInterface& bi() { return sys->GetBodyInterface(); }
    const JPH::BodyInterface& nl() const { return sys->GetBodyInterfaceNoLock(); }
    Eigen::Vector3d local(JPH::BodyID b, const Eigen::Vector3d& p) const {
        return toE(nl().GetWorldTransform(b) * toJ(p));
    }
};

Crane::Crane(DebrisWorld& world, const Eigen::Vector3d& at, double yaw, double boomAngle, const CraneSpec& s)
    : m(std::make_unique<Impl>()), spec_(s) {
    static std::uint64_t next = 0;
    m->id = next++;
    m->world = &world;
    m->sys = &JoltAccess::system(world);
    JPH::BodyInterface& bi = m->bi();
    const JPH::ObjectLayer layer = JoltAccess::movingLayer();
    const JPH::GroupFilterTable* groups = JoltAccess::groups(world);
    const float friction = JoltAccess::friction(world);
    const Quat yawQ = Quat::sRotation(Vec3::sAxisZ(), float(yaw));
    const float L = float(s.length), W = float(s.width), D = float(s.depth);
    const float h0 = float(s.rideHeight) + 0.5f * D;  // the chassis's centre above the ground
    const JPH::RVec3 origin = JPH::RVec3(at.x(), at.y(), at.z() + h0);

    // Carrier: chassis, the cab over the front axle, and the four outrigger pads (stowed inside the chassis).
    JPH::MutableCompoundShapeSettings cs;
    cs.AddShape(Vec3::sZero(), Quat::sIdentity(), new JPH::BoxShapeSettings(Vec3(0.5f * L, 0.5f * W, 0.5f * D)));
    cs.AddShape(Vec3(0.5f * L - 1.0f, 0, 0.5f * D + 0.8f), Quat::sIdentity(), new JPH::BoxShapeSettings(Vec3(1.0f, 0.5f * W, 0.8f)));
    for (int i = 0; i < kPads; ++i) {
        m->padIndex[std::size_t(i)] = cs.mSubShapes.size();
        cs.AddShape(toJ(padCentre(i)), Quat::sIdentity(), new JPH::BoxShapeSettings(Vec3(0.3f, 0.3f, 0.15f)));
    }
    JPH::Shape::ShapeResult made = cs.Create();
    m->carrierShape = static_cast<JPH::MutableCompoundShape*>(const_cast<JPH::Shape*>(made.Get().GetPtr()));
    // Its centre of mass low and a little forward (engine, axles, outrigger boxes), not at the boxes' centroid.
    const Vec3 com(0.3f, 0, -0.1f);
    JPH::Shape::ShapeResult carrierMade =
        JPH::OffsetCenterOfMassShapeSettings(com - m->carrierShape->GetCenterOfMass(), m->carrierShape.GetPtr()).Create();
    JPH::BodyCreationSettings cb(carrierMade.Get(), origin, yawQ, JPH::EMotionType::Dynamic, layer);
    cb.mOverrideMassProperties = JPH::EOverrideMassProperties::MassAndInertiaProvided;
    cb.mMassPropertiesOverride.SetMassAndInertiaOfSolidBox(Vec3(L, W, 1.6f), 1000.0f);
    cb.mMassPropertiesOverride.ScaleToMass(float(s.carrierMass));
    auto common = [&](JPH::BodyCreationSettings& b, JPH::CollisionGroup::SubGroupID sub) {
        b.mFriction = friction;
        b.mRestitution = 0.1f;
        b.mAllowSleeping = false;  // the ball's pull and the operator keep it going
        b.mLinearDamping = 0.0f;
        b.mAngularDamping = 0.0f;
        b.mNumVelocityStepsOverride = 30;
        b.mNumPositionStepsOverride = 10;
        b.mCollisionGroup = JPH::CollisionGroup(groups, JoltAccess::kVehicleGroup, sub);
        b.mUserData = JoltAccess::kVehicleBit | (m->id * 4 + sub);
    };
    common(cb, 0);
    m->carrier = bi.CreateAndAddBody(cb, JPH::EActivation::Activate);

    // Upper works: deck, counterweight behind the ring, cab beside the boom's foot; origin on the ring.
    const JPH::RVec3 ring = origin + yawQ * Vec3(float(s.slewX), 0, 0.5f * D);
    const Vec3 deckC(0.8f, 0, 0.6f), deckH(2.5f, 1.3f, 0.6f), cwC(float(s.counterweightX), 0, 0.9f), cwH(1.0f, 1.3f, 0.8f);
    JPH::StaticCompoundShapeSettings us;
    us.AddShape(deckC, Quat::sIdentity(), new JPH::BoxShapeSettings(deckH));
    us.AddShape(cwC, Quat::sIdentity(), new JPH::BoxShapeSettings(cwH));
    Vec3 ucom;
    const JPH::MassProperties ump = blocks({{deckC, deckH, float(s.deckMass)}, {cwC, cwH, float(s.counterweightMass)}}, ucom);
    JPH::Shape::ShapeResult uinner = us.Create();
    JPH::Shape::ShapeResult umade =
        JPH::OffsetCenterOfMassShapeSettings(ucom - uinner.Get()->GetCenterOfMass(), uinner.Get().GetPtr()).Create();
    JPH::BodyCreationSettings ub(umade.Get(), ring, yawQ, JPH::EMotionType::Dynamic, layer);
    ub.mOverrideMassProperties = JPH::EOverrideMassProperties::MassAndInertiaProvided;
    ub.mMassPropertiesOverride = ump;
    common(ub, 1);
    m->upper = bi.CreateAndAddBody(ub, JPH::EActivation::Activate);

    // Boom: a box from its foot to the tip, with the ball's mass at the tip (see Crane.h); origin at the foot.
    const float BL = float(s.boomLength);
    const JPH::RVec3 foot = ring + yawQ * Vec3(float(s.boomFootX), 0, float(s.boomFootZ));
    const Quat boomQ = yawQ * Quat::sRotation(Vec3::sAxisY(), -float(boomAngle));
    Vec3 bcom;
    const JPH::MassProperties bmp =
        blocks({{Vec3(0.5f * BL, 0, 0), Vec3(0.5f * BL, 0.6f, 0.5f), float(s.boomMass)},
                {Vec3(BL, 0, 0), Vec3(0.45f, 0.45f, 0.45f), float(s.ballMass)}},
               bcom);
    JPH::Shape::ShapeResult binner =
        JPH::RotatedTranslatedShapeSettings(Vec3(0.5f * BL, 0, 0), Quat::sIdentity(), new JPH::BoxShapeSettings(Vec3(0.5f * BL, 0.6f, 0.5f)))
            .Create();
    JPH::Shape::ShapeResult bmade =
        JPH::OffsetCenterOfMassShapeSettings(bcom - binner.Get()->GetCenterOfMass(), binner.Get().GetPtr()).Create();
    JPH::BodyCreationSettings bb(bmade.Get(), foot, boomQ, JPH::EMotionType::Dynamic, layer);
    bb.mOverrideMassProperties = JPH::EOverrideMassProperties::MassAndInertiaProvided;
    bb.mMassPropertiesOverride = bmp;
    common(bb, 2);
    m->boom = bi.CreateAndAddBody(bb, JPH::EActivation::Activate);

    // The slewing ring and the boom's foot: hinges, each with a motor that turns it at the rate asked and holds it
    // still otherwise, up to its torque (past that it slips).
    const JPH::BodyLockInterface& locks = m->sys->GetBodyLockInterface();
    {
        // (Named: the lock keeps the pointer and reads the ids again in GetBody; a temporary array is gone by then.)
        const std::array<JPH::BodyID, 3> ids{m->carrier, m->upper, m->boom};
        JPH::BodyLockMultiWrite lock(locks, ids.data(), 3);
        JPH::Body* c = lock.GetBody(0);
        JPH::Body* u = lock.GetBody(1);
        JPH::Body* b = lock.GetBody(2);
        JPH::HingeConstraintSettings hs;
        hs.mSpace = JPH::EConstraintSpace::WorldSpace;
        hs.mPoint1 = hs.mPoint2 = ring;
        hs.mHingeAxis1 = hs.mHingeAxis2 = yawQ * Vec3::sAxisZ();
        hs.mNormalAxis1 = hs.mNormalAxis2 = yawQ * Vec3::sAxisX();
        // Held still, a stiff spring (20 Hz): the boom sags well under a milliradian under its own weight.
        hs.mMotorSettings = JPH::MotorSettings(20.0f, 1.0f);
        hs.mMotorSettings.mMinTorqueLimit = -float(s.slewTorque);
        hs.mMotorSettings.mMaxTorqueLimit = float(s.slewTorque);
        hs.mNumVelocityStepsOverride = 30;
        hs.mNumPositionStepsOverride = 10;
        m->slew = static_cast<JPH::HingeConstraint*>(hs.Create(*c, *u));
        // Raising the boom turns it about the upper works' -Y (X towards Z).
        JPH::HingeConstraintSettings ls = hs;
        ls.mPoint1 = ls.mPoint2 = foot;
        ls.mHingeAxis1 = ls.mHingeAxis2 = yawQ * -Vec3::sAxisY();
        ls.mNormalAxis1 = ls.mNormalAxis2 = boomQ * Vec3::sAxisX();
        ls.mLimitsMin = float(s.minBoom - boomAngle);
        ls.mLimitsMax = float(s.maxBoom - boomAngle);
        ls.mMotorSettings = JPH::MotorSettings(20.0f, 1.0f);
        ls.mMotorSettings.mMinTorqueLimit = -float(s.luffTorque);
        ls.mMotorSettings.mMaxTorqueLimit = float(s.luffTorque);
        m->luff = static_cast<JPH::HingeConstraint*>(ls.Create(*u, *b));
    }
    m->sys->AddConstraint(m->slew);
    m->sys->AddConstraint(m->luff);

    // The carrier's wheels: Jolt's wheeled vehicle, in the carrier's axes (X forward, Y right, Z up). Each wheel's
    // spring carries its share of the whole crane, about 96 kN, 64 mm in from full droop.
    JPH::VehicleConstraintSettings vs;
    vs.mUp = Vec3::sAxisZ();
    vs.mForward = Vec3::sAxisX();
    vs.mMaxPitchRollAngle = JPH::JPH_PI;  // no help staying upright: it tips over as it would
    const float R = float(s.wheelRadius), maxLen = 0.5f;
    const float attachZ = -h0 + R + maxLen - 0.064f;
    for (int a = 0; a < 3; ++a)
        for (int side = 0; side < 2; ++side) {
            JPH::WheelSettingsWV* w = new JPH::WheelSettingsWV;
            w->mPosition = Vec3(float(s.axleX[std::size_t(a)]), (side ? 0.5f : -0.5f) * float(s.track), attachZ);
            w->mSuspensionDirection = -Vec3::sAxisZ();
            w->mSteeringAxis = Vec3::sAxisZ();
            w->mWheelUp = Vec3::sAxisZ();
            w->mWheelForward = Vec3::sAxisX();
            w->mSuspensionMaxLength = maxLen;
            w->mSuspensionMinLength = maxLen - float(s.suspensionTravel);
            const float k = float(s.suspensionStiffness);
            w->mSuspensionSpring = JPH::SpringSettings(JPH::ESpringMode::StiffnessAndDamping, k, 2.0f * 0.4f * std::sqrt(k * 1e4f));
            w->mRadius = R;
            w->mWidth = float(s.wheelWidth);
            w->mInertia = 0.5f * float(s.wheelMass) * R * R;
            w->mMaxSteerAngle = a == 0 ? float(s.maxSteer) : 0.0f;
            w->mMaxBrakeTorque = 60e3f;
            w->mMaxHandBrakeTorque = a == 0 ? 0.0f : 60e3f;
            vs.mWheels.push_back(w);
        }
    JPH::WheeledVehicleControllerSettings* ctl = new JPH::WheeledVehicleControllerSettings;
    ctl->mEngine.mMaxTorque = float(s.engineTorque);
    ctl->mEngine.mMinRPM = 600.0f;
    ctl->mEngine.mMaxRPM = float(s.engineMaxRpm);
    ctl->mEngine.mInertia = 3.0f;
    ctl->mTransmission.mGearRatios = {7.0f, 4.5f, 2.9f, 1.9f, 1.4f};
    ctl->mTransmission.mReverseGearRatios = {-7.0f};
    ctl->mTransmission.mShiftUpRPM = 0.85f * float(s.engineMaxRpm);
    ctl->mTransmission.mShiftDownRPM = 0.45f * float(s.engineMaxRpm);
    ctl->mTransmission.mClutchStrength = 40.0f;
    ctl->mDifferentials.resize(2);
    for (int d = 0; d < 2; ++d) {
        ctl->mDifferentials[std::size_t(d)].mLeftWheel = 2 + 2 * d;
        ctl->mDifferentials[std::size_t(d)].mRightWheel = 3 + 2 * d;
        ctl->mDifferentials[std::size_t(d)].mDifferentialRatio = 4.5f;
        ctl->mDifferentials[std::size_t(d)].mEngineTorqueRatio = 0.5f;
    }
    vs.mController = ctl;
    {
        JPH::BodyLockWrite lock(locks, m->carrier);
        m->vehicle = new JPH::VehicleConstraint(lock.GetBody(), vs);
    }
    JPH::VehicleCollisionTesterCastCylinder* tester = new JPH::VehicleCollisionTesterCastCylinder(layer, 0.05f);
    tester->SetBodyFilter(&m->notOurs);
    m->tester = tester;
    m->vehicle->SetVehicleCollisionTester(m->tester);
    m->controller = static_cast<JPH::WheeledVehicleController*>(m->vehicle->GetController());
    m->sys->AddConstraint(m->vehicle);
    m->sys->AddStepListener(m->vehicle);
    m->padProbe = JPH::BoxShapeSettings(Vec3(0.3f, 0.3f, 0.17f)).Create().Get();

    for (int k = 0; k < 3; ++k) {
        const JPH::BodyID b = k == 0 ? m->carrier : k == 1 ? m->upper : m->boom;
        m->cur[k] = m->prev[k] = toPose(m->nl().GetPosition(b), m->nl().GetRotation(b));
    }
    world.addActor(this);
    afterStep(world.stepSeconds());
    m->tipA.setZero();
}

Crane::~Crane() {
    m->world->removeActor(this);
    m->sys->RemoveStepListener(m->vehicle);
    m->sys->RemoveConstraint(m->vehicle);
    m->sys->RemoveConstraint(m->slew);
    m->sys->RemoveConstraint(m->luff);
    JPH::BodyInterface& bi = m->bi();
    for (const JPH::BodyID b : {m->boom, m->upper, m->carrier}) {
        bi.RemoveBody(b);
        bi.DestroyBody(b);
    }
}

Eigen::Vector3d Crane::padCentre(int i) const {
    // Beams out first (0 to 1), then the jacks down (1 to 2), each at its own speed.
    const double beam = std::clamp(outrigger_, 0.0, 1.0), jack = std::clamp(outrigger_ - 1.0, 0.0, 1.0);
    const double y = 0.9 + beam * (spec_.outriggerHalfWidth - 0.9);
    const double z = -0.5 * spec_.depth + 0.15 - jack * (spec_.rideHeight + spec_.padLift);
    return Eigen::Vector3d(i < 2 ? spec_.padFrontX : spec_.padRearX, (i % 2) ? y : -y, z);
}

void Crane::beforeStep(double h) {
    JPH::BodyInterface& bi = m->bi();
    for (int k = 0; k < 3; ++k) m->prev[k] = m->cur[k];
    const double v = speed();
    const bool stowed = outrigger_ <= 1e-6;

    // Outriggers: out and down, or up and in, one phase after the other.
    const double beamRate = spec_.beamSpeed / std::max(0.1, spec_.outriggerHalfWidth - 0.9);
    const double jackRate = spec_.jackSpeed / std::max(0.1, spec_.rideHeight + spec_.padLift);
    if (controls_.outriggers && outrigger_ < 2.0 && std::abs(v) < 0.5)
        outrigger_ = std::min(2.0, outrigger_ + h * (outrigger_ < 1.0 ? beamRate : jackRate));
    else if (!controls_.outriggers && outrigger_ > 0.0)
        outrigger_ = std::max(0.0, outrigger_ - h * (outrigger_ > 1.0 ? jackRate : beamRate));
    if (outrigger_ != m->appliedOutrigger) {
        std::array<Vec3, kPads> pos;
        std::array<Quat, kPads> rot;
        for (int i = 0; i < kPads; ++i) pos[std::size_t(i)] = toJ(padCentre(i)), rot[std::size_t(i)] = Quat::sIdentity();
        m->carrierShape->ModifyShapes(m->padIndex[0], kPads, pos.data(), rot.data());
        // The compound's centre of mass is left where it was (no AdjustCenterOfMass): only its bounds change.
        bi.NotifyShapeChanged(m->carrier, bi.GetShape(m->carrier)->GetCenterOfMass(), false, JPH::EActivation::Activate);
        m->appliedOutrigger = outrigger_;
    }

    // Driving: forward and reverse through the automatic gearbox, braking against the way it moves; parked (and
    // with the outriggers out) on its brakes. Jolt's + steering is to the left, which is -Y here.
    float forward = float(controls_.throttle), brake = 0, hand = controls_.handBrake ? 1.0f : 0.0f;
    if (forward < 0 && v > 0.3) brake = -forward, forward = 0;
    else if (forward > 0 && v < -0.3) brake = forward, forward = 0;
    if (!stowed || (std::abs(controls_.throttle) < 0.05 && std::abs(v) < 1.0)) forward = 0, hand = 1;
    // Off the throttle the gearbox goes to neutral: Jolt's automatic stays in gear with the clutch in, and the engine,
    // kept at its idling speed, would drive against the brakes.
    JPH::VehicleTransmission& gearbox = m->controller->GetTransmission();
    if (forward == 0) {
        gearbox.mMode = JPH::ETransmissionMode::Manual;
        gearbox.Set(0, 0.0f);
    } else {
        gearbox.mMode = JPH::ETransmissionMode::Auto;
    }
    m->controller->SetDriverInput(forward, -float(std::clamp(controls_.steer, -1.0, 1.0)), std::min(1.0f, brake), hand);

    // Slewing and luffing: turning at the rate asked, or held where they are.
    auto drive = [h](JPH::HingeConstraint& c, double input, double rate, double accel, double& now, bool& holding) {
        const double want = std::clamp(input, -1.0, 1.0) * rate;
        now += std::clamp(want - now, -accel * h, accel * h);
        if (std::abs(now) > 1e-6 || std::abs(want) > 1e-6) {
            c.SetMotorState(JPH::EMotorState::Velocity);
            c.SetTargetAngularVelocity(float(now));
            holding = false;
        } else if (!holding) {
            c.SetMotorState(JPH::EMotorState::Position);
            c.SetTargetAngle(c.GetCurrentAngle());
            holding = true;
        }
    };
    drive(*m->slew, controls_.slew, spec_.slewRate, spec_.slewAccel, m->slewRate, m->slewHolding);
    drive(*m->luff, controls_.luff, spec_.luffRate, spec_.luffAccel, m->luffRate, m->luffHolding);

    // The ball's cable on the tip, less what its mass fixed there already pulls (Crane.h), and the drag line.
    const Eigen::Vector3d g = toE(m->sys->GetGravity());
    const Eigen::Vector3d onTip = tipLoad_ - spec_.ballMass * (g - m->tipA);
    bi.AddForce(m->boom, toJ(onTip), JPH::RVec3(toJ(tip())));
    if (fairleadLoad_.squaredNorm() > 0) bi.AddForce(m->upper, toJ(fairleadLoad_), JPH::RVec3(toJ(fairlead())));
}

void Crane::afterStep(double h) {
    const JPH::BodyInterface& nl = m->nl();
    for (int k = 0; k < 3; ++k) {
        const JPH::BodyID b = k == 0 ? m->carrier : k == 1 ? m->upper : m->boom;
        m->cur[k] = toPose(nl.GetPosition(b), nl.GetRotation(b));
    }
    const Eigen::Vector3d v = toE(nl.GetPointVelocity(m->boom, JPH::RVec3(toJ(tip()))));
    m->tipA = h > 0 ? Eigen::Vector3d((v - m->tipV) / h) : Eigen::Vector3d::Zero();
    m->tipV = v;
    for (int i = 0; i < kWheels; ++i) {
        const JPH::Mat44 t = m->vehicle->GetWheelLocalTransform(JPH::uint(i), Vec3::sAxisY(), Vec3::sAxisZ());
        m->wheel[std::size_t(i)] = toPose(JPH::RVec3(t.GetTranslation()), t.GetQuaternion());
    }
    // Pads touching something: a probe a little below each.
    m->pads = 0;
    if (outrigger_ > 1.0) {
        const JPH::RMat44 ct = nl.GetWorldTransform(m->carrier);
        for (int i = 0; i < kPads; ++i) {
            const JPH::RVec3 c = ct * toJ(padCentre(i) - Eigen::Vector3d(0, 0, 0.03));
            JPH::AnyHitCollisionCollector<JPH::CollideShapeCollector> hit;
            m->sys->GetNarrowPhaseQuery().CollideShape(m->padProbe, Vec3::sOne(), JPH::RMat44::sRotationTranslation(ct.GetQuaternion(), c),
                                                      JPH::CollideShapeSettings(), JPH::RVec3::sZero(), hit, {}, {}, m->notOurs);
            if (hit.HadHit()) ++m->pads;
        }
    }
}

Eigen::Vector3d Crane::tip() const { return m->local(m->boom, Eigen::Vector3d(spec_.boomLength, 0, 0)); }
Eigen::Vector3d Crane::tipVelocity() const { return m->tipV; }
Eigen::Vector3d Crane::fairlead() const { return m->local(m->upper, Eigen::Vector3d(spec_.fairleadX, 0, spec_.fairleadZ)); }

double Crane::boomAngle() const {
    const Quat u = m->nl().GetRotation(m->upper), b = m->nl().GetRotation(m->boom);
    const Vec3 x = b * Vec3::sAxisX();
    return std::atan2(double(x.Dot(u * Vec3::sAxisZ())), double(x.Dot(u * Vec3::sAxisX())));
}

double Crane::slewAngle() const {
    const Quat c = m->nl().GetRotation(m->carrier), u = m->nl().GetRotation(m->upper);
    const Vec3 x = u * Vec3::sAxisX();
    return std::atan2(double(x.Dot(c * Vec3::sAxisY())), double(x.Dot(c * Vec3::sAxisX())));
}

double Crane::speed() const {
    const Quat c = m->nl().GetRotation(m->carrier);
    return double(m->nl().GetLinearVelocity(m->carrier).Dot(c * Vec3::sAxisX()));
}

double Crane::tilt() const {
    const Vec3 up = m->nl().GetRotation(m->carrier) * Vec3::sAxisZ();
    return std::acos(std::clamp(double(up.GetZ()), -1.0, 1.0));
}

int Crane::wheelsOnGround() const {
    int n = 0;
    for (int i = 0; i < kWheels; ++i) n += m->vehicle->GetWheel(JPH::uint(i))->HasContact() ? 1 : 0;
    return n;
}

int Crane::gear() const { return m->controller->GetTransmission().GetCurrentGear(); }
int Crane::padsOnGround() const { return m->pads; }

Pose Crane::carrierPose() const { return lerp(m->prev[0], m->cur[0], float(m->world->stepFraction())); }
Pose Crane::upperPose() const { return lerp(m->prev[1], m->cur[1], float(m->world->stepFraction())); }
Pose Crane::boomPose() const { return lerp(m->prev[2], m->cur[2], float(m->world->stepFraction())); }

Pose Crane::wheelPose(int i) const {
    const Pose c = carrierPose();
    const Pose& w = m->wheel[std::size_t(std::clamp(i, 0, kWheels - 1))];
    Pose o;
    o.p = c.p + c.q * w.p;
    o.q = c.q * w.q;
    return o;
}

void Crane::parts(double mass[3], Eigen::Vector3d com[3]) const {
    mass[0] = spec_.carrierMass;
    mass[1] = spec_.deckMass + spec_.counterweightMass;
    mass[2] = spec_.boomMass + spec_.ballMass;
    com[0] = toE(m->nl().GetCenterOfMassPosition(m->carrier));
    com[1] = toE(m->nl().GetCenterOfMassPosition(m->upper));
    com[2] = toE(m->nl().GetCenterOfMassPosition(m->boom));
}

void Crane::place(const Eigen::Vector3d& at, double yaw, bool rigged) {
    JPH::BodyInterface& bi = m->bi();
    // Rigged: the outriggers out and down, the pads on the ground and the wheels off it.
    outrigger_ = rigged ? 2.0 : 0.0;
    controls_.outriggers = rigged;
    const double lift = rigged ? spec_.padLift : 0.0;
    const JPH::RMat44 c0 = bi.GetWorldTransform(m->carrier);
    const JPH::RMat44 inv = c0.InversedRotationTranslation();
    const JPH::RMat44 c1 = JPH::RMat44::sRotationTranslation(
        Quat::sRotation(Vec3::sAxisZ(), float(yaw)),
        JPH::RVec3(at.x(), at.y(), at.z() + spec_.rideHeight + 0.5 * spec_.depth + lift));
    for (const JPH::BodyID b : {m->carrier, m->upper, m->boom}) {
        const JPH::RMat44 t = c1 * (inv * bi.GetWorldTransform(b));
        bi.SetPositionAndRotation(b, t.GetTranslation(), t.GetQuaternion().Normalized(), JPH::EActivation::Activate);
        bi.SetLinearAndAngularVelocity(b, Vec3::sZero(), Vec3::sZero());
    }
    for (int k = 0; k < 3; ++k) {
        const JPH::BodyID b = k == 0 ? m->carrier : k == 1 ? m->upper : m->boom;
        m->cur[k] = m->prev[k] = toPose(bi.GetPosition(b), bi.GetRotation(b));
    }
    m->tipV.setZero();
    m->tipA.setZero();
    m->slewRate = m->luffRate = 0;
    m->slewHolding = m->luffHolding = false;
}

}  // namespace dc::physics
