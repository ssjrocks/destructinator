// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructDebris.h"

#include "Physics/DebrisWorld.h"

#include "Components/InstancedStaticMeshComponent.h"
#include "HAL/IConsoleManager.h"
#include "Engine/CollisionProfile.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Materials/MaterialInterface.h"
#include "UObject/ConstructorHelpers.h"

namespace {

using dc::physics::DebrisWorld;

constexpr int32 kCustomFloats = 5;  // as M_Structure reads them: RGB, metallic, roughness
const FTransform kHidden(FQuat::Identity, FVector(0, 0, -100000.0), FVector(1e-3));

TAutoConsoleVariable<int32> CVarDebrisLumen(
    TEXT("dc.Debris.Lumen"), 0,
    TEXT("1: debris pieces are part of Lumen's scene (they bounce and block indirect light); 0 (default): they are ")
    TEXT("lit and cast shadows, but Lumen ignores them. Lumen's surface-cache update for moving pieces cost 9 ms of ")
    TEXT("GPU time at 4000 pieces (docs/spikes/debris.md); the look differs little (screen traces still shade piles)."));

// Unreal transforms (cm, the unit cube scaled to the box's size in m) to the debris world's boxes (m).
void ToBox(const FTransform& T, Eigen::Vector3d& Centre, Eigen::Quaterniond& Rot, Eigen::Vector3d& Half) {
    const FVector L = T.GetLocation() / 100.0, S = T.GetScale3D().GetAbs() * 0.5;
    const FQuat Q = T.GetRotation();
    Centre = Eigen::Vector3d(L.X, L.Y, L.Z);
    Rot = Eigen::Quaterniond(Q.W, Q.X, Q.Y, Q.Z);
    Half = Eigen::Vector3d(FMath::Max(S.X, 0.005), FMath::Max(S.Y, 0.005), FMath::Max(S.Z, 0.005));
}

}  // namespace

ADestructDebris::ADestructDebris() {
    PrimaryActorTick.bCanEverTick = true;
    // After the buildings (pre-physics), so the members they moved this frame count in this frame's step.
    PrimaryActorTick.TickGroup = TG_PostPhysics;
    static ConstructorHelpers::FObjectFinder<UStaticMesh> CubeFinder(TEXT("/Engine/BasicShapes/Cube.Cube"));
    static ConstructorHelpers::FObjectFinder<UMaterialInterface> MaterialFinder(
        TEXT("/Game/Destruct/M_Structure.M_Structure"));
    Cube = CubeFinder.Object;
    Pieces = CreateDefaultSubobject<UInstancedStaticMeshComponent>(TEXT("Pieces"));
    RootComponent = Pieces;
    Pieces->SetMobility(EComponentMobility::Movable);
    Pieces->SetStaticMesh(Cube);
    if (MaterialFinder.Succeeded()) Pieces->SetMaterial(0, MaterialFinder.Object);
    Pieces->NumCustomDataFloats = kCustomFloats;
    // Collisions are Jolt's; the engine's scene doesn't need a body per piece.
    Pieces->SetCollisionProfileName(UCollisionProfile::NoCollision_ProfileName);
    Pieces->SetCanEverAffectNavigation(false);
    Pieces->bAffectDynamicIndirectLighting = false;  // dc.Debris.Lumen
    Pieces->bAffectDistanceFieldLighting = false;
}

dc::physics::DebrisWorld& ADestructDebris::W() {
    // Made on first use, not in the constructor: that also runs for the class default object, in the editor
    // and the cooker, which must not start Jolt's worker threads.
    if (!Sim) {
        dc::physics::DebrisSettings S;
        S.maxPieces = 32768;
        S.maxSolids = 65536;
        Sim = MakeShared<DebrisWorld>(S);
        // The ground: the test block's 2 km square, top at z = 0.
        Sim->addSolid(Eigen::Vector3d(0, 0, -1), Eigen::Quaterniond::Identity(), Eigen::Vector3d(1000, 1000, 1));
    }
    return *Sim;
}

ADestructDebris* ADestructDebris::Get(UWorld* World) {
    if (!World || !World->IsGameWorld()) return nullptr;
    if (TActorIterator<ADestructDebris> It(World); It) return *It;
    FActorSpawnParameters P;
    P.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    return World->SpawnActor<ADestructDebris>(FVector::ZeroVector, FRotator::ZeroRotator, P);
}

void ADestructDebris::AddPiece(const FTransform& World, double MassKg, const FVector& VelocityCmS,
                               TArrayView<const float> Look) {
    while (W().pieceCount() >= static_cast<uint32>(FMath::Max(1, MaxPieces)) && OrderHead < Order.Num()) {
        const uint32 Old = Order[OrderHead++];
        if (W().hasPiece(Old)) {
            W().removePiece(Old);
            Changed.Add(static_cast<int32>(Old));
        }
    }
    if (OrderHead > 4096 && OrderHead * 2 > Order.Num()) {
        Order.RemoveAt(0, OrderHead);
        OrderHead = 0;
    }
    Eigen::Vector3d C, H;
    Eigen::Quaterniond R;
    ToBox(World, C, R, H);
    const FVector V = VelocityCmS / 100.0;
    const uint32 Slot = W().addPiece(C, R, H, MassKg, Eigen::Vector3d(V.X, V.Y, V.Z));
    if (Slot == UINT32_MAX) return;
    const int32 S = static_cast<int32>(Slot);
    if (S >= Pieces->GetInstanceCount()) {
        TArray<FTransform> More;
        More.Init(kHidden, S + 1 - Pieces->GetInstanceCount());
        Pieces->AddInstances(More, false, true, false);
    }
    if (SlotSize.Num() <= S) SlotSize.SetNum(S + 1);
    SlotSize[S] = FVector3f(World.GetScale3D().GetAbs());
    if (Look.Num() >= kCustomFloats) Pieces->SetCustomData(S, Look.Left(kCustomFloats), false);
    Order.Add(Slot);
    Changed.Add(S);
}

void ADestructDebris::Clear() {
    for (uint32 S = 0; S < W().slotCount(); ++S)
        if (W().hasPiece(S)) {
            W().removePiece(S);
            Changed.Add(static_cast<int32>(S));
        }
    Order.Reset();
    OrderHead = 0;
}

int32 ADestructDebris::AddSolid(const FTransform& World) {
    Eigen::Vector3d C, H;
    Eigen::Quaterniond R;
    ToBox(World, C, R, H);
    const uint32 Id = W().addSolid(C, R, H);
    return Id == UINT32_MAX ? INDEX_NONE : static_cast<int32>(Id);
}

void ADestructDebris::MoveSolid(int32 Id, const FTransform& World) {
    if (Id == INDEX_NONE) return;
    Eigen::Vector3d C, H;
    Eigen::Quaterniond R;
    ToBox(World, C, R, H);
    W().moveSolid(static_cast<uint32>(Id), C, R);
}

void ADestructDebris::RemoveSolid(int32 Id) {
    if (Id != INDEX_NONE) W().removeSolid(static_cast<uint32>(Id));
}

void ADestructDebris::Optimize() { W().optimize(); }

int32 ADestructDebris::NumPieces() const { return Sim ? static_cast<int32>(Sim->pieceCount()) : 0; }
int32 ADestructDebris::NumActive() const { return Sim ? static_cast<int32>(Sim->activePieces()) : 0; }
double ADestructDebris::LastStepMs() const { return Sim ? Sim->lastAdvanceMs() : 0.0; }

void ADestructDebris::Tick(float DeltaSeconds) {
    Super::Tick(DeltaSeconds);
    const bool bLumen = CVarDebrisLumen.GetValueOnGameThread() != 0;
    if (bLumen != Pieces->bAffectDynamicIndirectLighting) {
        Pieces->bAffectDynamicIndirectLighting = bLumen;
        Pieces->bAffectDistanceFieldLighting = bLumen;
        Pieces->MarkRenderStateDirty();
    }
    if (!Sim) return;
    Sim->advance(DeltaSeconds);
    Redraw();
}

void ADestructDebris::Redraw() {
    // Every piece that moved in the last step is drawn between its last two poses (they change every frame
    // until it stops), plus pieces added or removed since the last frame.
    const std::vector<uint32>& Moved = W().movedSlots();
    if (Moved.empty() && Changed.IsEmpty()) return;
    int32 Lo = MAX_int32, Hi = -1;
    for (const uint32 S : Moved) Lo = FMath::Min(Lo, int32(S)), Hi = FMath::Max(Hi, int32(S));
    for (const int32 S : Changed) Lo = FMath::Min(Lo, S), Hi = FMath::Max(Hi, S);
    Hi = FMath::Min(Hi, Pieces->GetInstanceCount() - 1);
    auto Xf = [this](int32 S) {
        if (!W().hasPiece(static_cast<uint32>(S))) return kHidden;
        const dc::physics::Pose P = W().pose(static_cast<uint32>(S));
        return FTransform(FQuat(P.q.x(), P.q.y(), P.q.z(), P.q.w()), FVector(P.p.x(), P.p.y(), P.p.z()) * 100.0,
                          FVector(SlotSize[S]));
    };
    const int32 N = static_cast<int32>(Moved.size()) + Changed.Num();
    if (Hi >= Lo && N * 4 >= Hi - Lo + 1) {
        // Dense: rewrite the whole range in one call.
        TArray<FTransform> Range;
        Range.SetNumUninitialized(Hi - Lo + 1);
        for (int32 S = Lo; S <= Hi; ++S) Range[S - Lo] = Xf(S);
        Pieces->BatchUpdateInstancesTransforms(Lo, Range, true, true, false);
    } else {
        for (const uint32 S : Moved)
            if (int32(S) <= Hi) Pieces->UpdateInstanceTransform(int32(S), Xf(int32(S)), true, false, false);
        for (const int32 S : Changed)
            if (S <= Hi) Pieces->UpdateInstanceTransform(S, Xf(S), true, false, false);
        Pieces->MarkRenderStateDirty();
    }
    Changed.Reset();
}
