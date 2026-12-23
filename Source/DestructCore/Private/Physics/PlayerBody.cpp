// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "Physics/PlayerBody.h"

#include "Physics/JoltAccess.h"

#if defined(DC_UNREAL) && DC_UNREAL
THIRD_PARTY_INCLUDES_START
#endif
#include <Jolt/Jolt.h>

#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/CollisionDispatch.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/CapsuleShape.h>
#if defined(DC_UNREAL) && DC_UNREAL
THIRD_PARTY_INCLUDES_END
#endif

#include <algorithm>
#include <cmath>

namespace dc::physics {
namespace {

JPH::Vec3 toJ(const Eigen::Vector3d& v) { return JPH::Vec3(float(v.x()), float(v.y()), float(v.z())); }
Eigen::Vector3d toE(JPH::Vec3Arg v) { return Eigen::Vector3d(v.GetX(), v.GetY(), v.GetZ()); }
JPH::Quat toJ(const Eigen::Quaterniond& q) {
    const Eigen::Quaterniond n = q.normalized();
    return JPH::Quat(float(n.x()), float(n.y()), float(n.z()), float(n.w()));
}

// The capsule, upright, at the origin: everything is placed relative to its centre (single precision stays exact
// to well under a millimetre that way, however far from the map's origin the player is). Taller by `taller` (m) at
// the top, for finding a way out that isn't down.
struct Upright {
    JPH::CapsuleShape shape;
    JPH::Mat44 at;
    explicit Upright(const Capsule& c, double taller = 0)
        : shape(float(std::max(c.halfHeight + 0.5 * taller, 1e-3)), float(std::max(c.radius, 1e-3))),
          // Jolt's capsules lie along y: a quarter turn about x stands it up.
          at(JPH::Mat44::sRotationTranslation(JPH::Quat::sRotation(JPH::Vec3::sAxisX(), 0.5f * JPH::JPH_PI),
                                              JPH::Vec3(0, 0, float(0.5 * taller)))) {
        shape.SetEmbedded();
    }
};

struct Box {
    JPH::BoxShape shape;
    JPH::Mat44 at;
    Box(const NearPiece& p, const Eigen::Vector3d& origin)
        : shape(toJ(p.half.cwiseMax(Eigen::Vector3d::Constant(1e-3))),
                std::min(JPH::cDefaultConvexRadius, 0.5f * float(p.half.minCoeff()))),
          at(JPH::Mat44::sRotationTranslation(toJ(p.rot), toJ(p.centre - origin))) {
        shape.SetEmbedded();
    }
};

// Whether the piece's box can reach the capsule centred at `at` (their bounding spheres).
bool inReach(const Capsule& c, const Eigen::Vector3d& at, const NearPiece& p) {
    return (p.centre - at).norm() <= c.halfHeight + c.radius + p.half.norm() + 1e-3;
}

// How deep the capsule is inside the box (m; 0 or less if they are apart), the way out for the capsule, and the
// point on the box where they meet (both relative to the capsule's centre).
double depthIn(const Upright& u, const Box& b, Eigen::Vector3d& out, Eigen::Vector3d& point) {
    JPH::CollideShapeSettings s;
    JPH::ClosestHitCollisionCollector<JPH::CollideShapeCollector> hits;
    JPH::CollisionDispatch::sCollideShapeVsShape(&u.shape, &b.shape, JPH::Vec3::sOne(), JPH::Vec3::sOne(), u.at, b.at,
                                                 JPH::SubShapeIDCreator(), JPH::SubShapeIDCreator(), s, hits);
    if (!hits.HadHit()) return 0;
    const JPH::CollideShapeResult& r = hits.mHit;
    const float axis = r.mPenetrationAxis.Length();
    // The penetration axis moves the box out; the capsule goes the other way.
    out = axis > 1e-6f ? toE(-r.mPenetrationAxis / axis) : Eigen::Vector3d::UnitZ();
    point = toE(r.mContactPointOn2);
    return double(r.mPenetrationDepth);
}

constexpr double kInside = 1e-4;  // m: deeper than this the capsule is inside a piece, not touching it

}  // namespace

CapsulePush pushCapsule(const Capsule& c, const Eigen::Vector3d& velocity, double mass,
                        const std::vector<NearPiece>& pieces, bool grounded) {
    CapsulePush push;
    if (pieces.empty()) return push;
    JoltAccess::init();
    const Upright u(c), tall(c, 2.0);
    Eigen::Vector3d at = c.centre, v = velocity;
    std::vector<std::uint8_t> met(pieces.size(), 0);
    // Out of the deepest piece, then again from where that leaves it: a few rounds for a capsule among several.
    for (int round = 0; round < 4; ++round) {
        double deepest = kInside;
        Eigen::Vector3d way = Eigen::Vector3d::Zero();
        for (std::size_t i = 0; i < pieces.size(); ++i) {
            const NearPiece& p = pieces[i];
            if (!inReach(c, at, p)) continue;
            const Box b(p, at);
            Eigen::Vector3d out, point;
            double d = depthIn(u, b, out, point);
            if (d <= kInside) continue;
            // On the ground the player can't go down: from under a piece coming down on it, the shortest way out to
            // the side or up (a capsule 2 m taller can't get out downward).
            if (grounded && out.z() < -0.5) d = depthIn(tall, b, out, point);
            if (!met[i]) {
                // Its speed into the capsule, at the point they meet: the capsule takes mp / (mp + m) of it.
                met[i] = 1;
                ++push.pieces;
                const Eigen::Vector3d r = at + point - p.centre;
                const double closing = (p.velocity + p.angularVelocity.cross(r) - v).dot(out);
                if (closing > 0) v += p.mass / (p.mass + std::max(mass, 1e-6)) * closing * out;
            }
            if (d > deepest) deepest = d, way = out;
        }
        if (way.isZero()) break;
        at += (deepest + 1e-3) * way;  // a millimetre clear
    }
    push.out = at - c.centre;
    push.dv = v - velocity;
    return push;
}

}  // namespace dc::physics
