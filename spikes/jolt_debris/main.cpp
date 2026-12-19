// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
// Debris spike (docs/spikes/debris.md): drops N steel pieces (1.5 x 0.3 x 0.3 m, 100 kg; friction 0.7,
// restitution 0.3 like Unreal's default physical material) as the same ten-layer block that the game's
// `debris` script command drops, steps at a fixed rate and prints step times. Also times reading every
// moving body's position and rotation into an array, what handing them to instanced rendering would cost.
//   jolt_debris N [threads=24] [seconds=6] [hz=120]
#include <Jolt/Jolt.h>

#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

using namespace JPH;

namespace {

constexpr ObjectLayer kStatic = 0, kMoving = 1;
constexpr BroadPhaseLayer kBpStatic(0), kBpMoving(1);

class LayerPairs final : public ObjectLayerPairFilter {
public:
    bool ShouldCollide(ObjectLayer A, ObjectLayer B) const override { return A == kMoving || B == kMoving; }
};

class BroadPhaseLayers final : public BroadPhaseLayerInterface {
public:
    uint GetNumBroadPhaseLayers() const override { return 2; }
    BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer L) const override { return L == kStatic ? kBpStatic : kBpMoving; }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char *GetBroadPhaseLayerName(BroadPhaseLayer L) const override {
        return L == kBpStatic ? "static" : "moving";
    }
#endif
};

class ObjectVsBroadPhase final : public ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(ObjectLayer L, BroadPhaseLayer B) const override { return L == kMoving || B == kBpMoving; }
};

double pct(std::vector<double> v, double p) {
    std::sort(v.begin(), v.end());
    return v[std::min(v.size() - 1, size_t(p * double(v.size() - 1)))];
}

} // namespace

int main(int argc, char **argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: jolt_debris N [threads=24] [seconds=6] [hz=120]\n");
        return 2;
    }
    const int N = std::atoi(argv[1]);
    const int Threads = argc > 2 ? std::atoi(argv[2]) : 24;
    const double Seconds = argc > 3 ? std::atof(argv[3]) : 6.0;
    const double Hz = argc > 4 ? std::atof(argv[4]) : 120.0;

    RegisterDefaultAllocator();
    Factory::sInstance = new Factory();
    RegisterTypes();
    {
        TempAllocatorImpl Temp(512 * 1024 * 1024);
        JobSystemThreadPool Jobs(cMaxPhysicsJobs, cMaxPhysicsBarriers, Threads - 1);
        BroadPhaseLayers Bp;
        ObjectVsBroadPhase ObjBp;
        LayerPairs Pairs;
        PhysicsSystem Physics;
        // Up to 16 touching pairs and contacts per piece: a piece in a dense pile touches 6-10 others.
        const uint MaxContacts = uint(16 * N + 1024);
        Physics.Init(uint(N + 16), 0, MaxContacts, MaxContacts, Bp, ObjBp, Pairs);
        BodyInterface &Bodies = Physics.GetBodyInterface();

        // Jolt is Y-up: the game's X stays X, its Z (up) is Y here, its Y is Z.
        BodyCreationSettings Ground(new BoxShape(Vec3(1000, 1, 1000)), RVec3(0, -1, 0), Quat::sIdentity(),
                                    EMotionType::Static, kStatic);
        Ground.mFriction = 0.7f;
        Ground.mRestitution = 0.3f;
        Bodies.CreateAndAddBody(Ground, EActivation::DontActivate);

        const int Layers = 10;
        const int PerLayer = (N + Layers - 1) / Layers;
        const int Cols = std::max(1, int(std::ceil(std::sqrt(PerLayer / 3.0))));
        const int Rows = (PerLayer + Cols - 1) / Cols;
        RefConst<Shape> Piece = new BoxShape(Vec3(0.75f, 0.15f, 0.15f));
        std::mt19937 Rng(1234);
        std::uniform_real_distribution<float> Tilt(-10.0f, 10.0f);
        std::vector<BodyID> Ids;
        Ids.reserve(size_t(N));
        for (int I = 0; I < N; ++I) {
            const int Layer = I / PerLayer, K = I % PerLayer, Col = K % Cols, Row = K / Cols;
            const RVec3 P((Col - 0.5 * (Cols - 1)) * 1.8, 2.0 + Layer * 0.6, (Row - 0.5 * (Rows - 1)) * 0.6);
            const float D = JPH_PI / 180.0f;
            const Quat Q = Quat::sEulerAngles(Vec3(Tilt(Rng) * D, Tilt(Rng) * D, Tilt(Rng) * D));
            BodyCreationSettings S(Piece, P, Q, EMotionType::Dynamic, kMoving);
            S.mOverrideMassProperties = EOverrideMassProperties::CalculateInertia;
            S.mMassPropertiesOverride.mMass = 100.0f;
            S.mFriction = 0.7f;
            S.mRestitution = 0.3f;
            Ids.push_back(Bodies.CreateAndAddBody(S, EActivation::Activate));
        }
        Physics.OptimizeBroadPhase();

        const int Steps = int(Seconds * Hz);
        std::vector<double> StepMs, ReadMs;
        std::vector<float> Out(size_t(N) * 7);
        const BodyInterface &NoLock = Physics.GetBodyInterfaceNoLock();
        double SettledAt = -1;
        using Clock = std::chrono::steady_clock;
        for (int S = 0; S < Steps; ++S) {
            const auto T0 = Clock::now();
            Physics.Update(float(1.0 / Hz), 1, &Temp, &Jobs);
            const auto T1 = Clock::now();
            size_t K = 0;
            for (const BodyID &Id : Ids) {
                if (!NoLock.IsActive(Id))
                    continue;
                RVec3 P;
                Quat Q;
                NoLock.GetPositionAndRotation(Id, P, Q);
                float *O = &Out[K++ * 7];
                O[0] = float(P.GetX()), O[1] = float(P.GetY()), O[2] = float(P.GetZ());
                O[3] = Q.GetX(), O[4] = Q.GetY(), O[5] = Q.GetZ(), O[6] = Q.GetW();
            }
            const auto T2 = Clock::now();
            StepMs.push_back(std::chrono::duration<double, std::milli>(T1 - T0).count());
            ReadMs.push_back(std::chrono::duration<double, std::milli>(T2 - T1).count());
            if (SettledAt < 0 && Physics.GetNumActiveBodies(EBodyType::RigidBody) == 0)
                SettledAt = (S + 1) / Hz;
        }
        double MinY = 1e9;
        for (const BodyID &Id : Ids)
            MinY = std::min(MinY, double(Bodies.GetCenterOfMassPosition(Id).GetY()));
        std::printf("jolt N %d threads %d hz %.0f: step ms p50 %.2f p99 %.2f max %.2f; read-back ms p50 %.2f p99 %.2f; "
                    "active at end %u; all asleep at %s; lowest centre %.2f m\n",
                    N, Threads, Hz, pct(StepMs, 0.5), pct(StepMs, 0.99), pct(StepMs, 1.0), pct(ReadMs, 0.5),
                    pct(ReadMs, 0.99), Physics.GetNumActiveBodies(EBodyType::RigidBody),
                    SettledAt < 0 ? "never" : (std::to_string(SettledAt) + " s").c_str(), MinY);
    }
    UnregisterTypes();
    delete Factory::sInstance;
    Factory::sInstance = nullptr;
    return 0;
}
