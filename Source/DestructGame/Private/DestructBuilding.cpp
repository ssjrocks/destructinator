// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructBuilding.h"

#include "DcConvert.h"
#include "DestructCrane.h"
#include "DestructDebris.h"
#include "HAL/IConsoleManager.h"
#include "Physics/DebrisWorld.h"
#include "Structure/DynamicFrame.h"
#include "Structure/FrameSolver.h"
#include "Structure/TowerDesigner.h"
#include "Structure/WalkupDesigner.h"

#include "Components/BoxComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/CollisionProfile.h"
#include "Engine/StaticMesh.h"
#include "Engine/StaticMeshActor.h"
#include "Engine/World.h"
#include "GameFramework/Pawn.h"
#include "HAL/PlatformTime.h"
#include "Kismet/GameplayStatics.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Math/RandomStream.h"
#include "Misc/ScopeExit.h"
#include "UObject/ConstructorHelpers.h"

using namespace dc::structure;
using dc::ue::ToUE;

DEFINE_LOG_CATEGORY_STATIC(LogDestructBuilding, Log, All);

namespace {

// Per-instance data the structure material reads: base colour (linear RGB), metallic, roughness.
constexpr int32 kCustomFloats = 5;
constexpr const TCHAR* kStructureMaterialPath = TEXT("/Game/Destruct/M_Structure.M_Structure");
constexpr double kConcreteDensity = 2400.0;  // kg/m^3, normal-weight reinforced concrete

struct FLook {
    float R, G, B, Metallic, Roughness;
};
// Linear albedo. New structural steel wears blue-grey mill scale (iron oxide: dark, part metallic); where a
// tool has been at it, it turns to heat-tinted bare metal. Cast concrete reflects about 30 % of daylight.
constexpr FLook kSteel{0.20f, 0.21f, 0.23f, 0.45f, 0.55f};
constexpr FLook kCutSteel{0.34f, 0.26f, 0.20f, 0.9f, 0.45f};
constexpr FLook kConcrete{0.33f, 0.32f, 0.30f, 0.f, 0.9f};
// Common red brick (sRGB about 160, 82, 62) and weathered yellow-pine boards and joists (about 170, 130, 80).
constexpr FLook kBrick{0.35f, 0.085f, 0.048f, 0.f, 0.9f};
constexpr FLook kTimber{0.40f, 0.22f, 0.08f, 0.f, 0.75f};

EDestructMaterial ToMaterial(MaterialKind K) {
    switch (K) {
        case MaterialKind::Steel: return EDestructMaterial::Steel;
        case MaterialKind::ReinforcedConcrete: return EDestructMaterial::Concrete;
        case MaterialKind::Masonry: return EDestructMaterial::Masonry;
        case MaterialKind::Timber: return EDestructMaterial::Timber;
    }
    return EDestructMaterial::Steel;
}

const FLook& LookOf(EDestructMaterial M) {
    switch (M) {
        case EDestructMaterial::Steel: return kSteel;
        case EDestructMaterial::Concrete: return kConcrete;
        case EDestructMaterial::Masonry: return kBrick;
        case EDestructMaterial::Timber: return kTimber;
    }
    return kSteel;
}

// A member standing up (within 45 degrees of vertical) in the designed model.
bool Upright(const Model& M, const dc::structure::Member& Mem) {
    const Eigen::Vector3d D = M.nodes[Mem.n1].pos - M.nodes[Mem.n0].pos;
    return std::abs(D.z()) > 0.7 * D.norm();
}

FLook Lerp(const FLook& A, const FLook& B, float T) {
    return {FMath::Lerp(A.R, B.R, T), FMath::Lerp(A.G, B.G, T), FMath::Lerp(A.B, B.B, T),
            FMath::Lerp(A.Metallic, B.Metallic, T), FMath::Lerp(A.Roughness, B.Roughness, T)};
}

// Inspect colours: blue (idle) through green and yellow to red (at capacity); magenta once it has failed.
FLook UtilisationLook(const DynamicMemberState& St) {
    if (St.buckled || St.released[0] || St.released[1]) return {0.8f, 0.05f, 0.9f, 0.f, 0.6f};
    static const float Stops[4][4] = {{0.0f, 0.10f, 0.30f, 1.00f},
                                      {0.5f, 0.10f, 0.90f, 0.20f},
                                      {0.8f, 1.00f, 0.90f, 0.10f},
                                      {1.0f, 1.00f, 0.10f, 0.05f}};
    const float U = FMath::Clamp(static_cast<float>(St.utilisation), 0.f, 1.f);
    int K = 0;
    while (K < 2 && U > Stops[K + 1][0]) ++K;
    const float T = (U - Stops[K][0]) / (Stops[K + 1][0] - Stops[K][0]);
    return {FMath::Lerp(Stops[K][1], Stops[K + 1][1], T), FMath::Lerp(Stops[K][2], Stops[K + 1][2], T),
            FMath::Lerp(Stops[K][3], Stops[K + 1][3], T), 0.f, 0.6f};
}

const FTransform kHidden(FQuat::Identity, FVector(0, 0, -100000.0), FVector(1e-3));

TAutoConsoleVariable<int32> CVarDebrisLoad(
    TEXT("dc.Debris.Load"), 3,
    TEXT("What debris does to buildings: 1 its mass rests on them, 2 landings strike them, 3 both, 0 nothing."));

}  // namespace

ADestructBuilding::ADestructBuilding() {
    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.TickGroup = TG_PrePhysics;
    RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
    RootComponent->SetMobility(EComponentMobility::Movable);

    static ConstructorHelpers::FObjectFinder<UStaticMesh> CubeFinder(TEXT("/Engine/BasicShapes/Cube.Cube"));
    static ConstructorHelpers::FObjectFinder<UMaterialInterface> MaterialFinder(
        kStructureMaterialPath);
    static ConstructorHelpers::FObjectFinder<UMaterialInterface> FallbackFinder(
        TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
    Cube = CubeFinder.Object;
    StructureMaterial = MaterialFinder.Succeeded() ? MaterialFinder.Object : FallbackFinder.Object;

    auto Make = [this](const TCHAR* Name) {
        UInstancedStaticMeshComponent* C = CreateDefaultSubobject<UInstancedStaticMeshComponent>(Name);
        C->SetupAttachment(RootComponent);
        C->SetMobility(EComponentMobility::Movable);
        C->SetStaticMesh(Cube);
        C->SetMaterial(0, StructureMaterial);
        C->NumCustomDataFloats = kCustomFloats;
        C->SetCollisionProfileName(UCollisionProfile::NoCollision_ProfileName);  // (UpdatePlayerCollision)
        C->SetCanEverAffectNavigation(false);
        return C;
    };
    Members = Make(TEXT("Members"));
    Slabs = Make(TEXT("Slabs"));
}

void ADestructBuilding::OnConstruction(const FTransform& Transform) {
    Super::OnConstruction(Transform);
    // In the editor, show the designed building as it stands unloaded; play rebuilds it in BeginPlay.
    const UWorld* World = GetWorld();
    if (World && !World->IsGameWorld()) {
        Design();
        CreateInstances();
    }
}

void ADestructBuilding::BeginPlay() {
    Super::BeginPlay();
    Design();
    // Start from the static equilibrium under its own weight and floor loads, then let the small
    // difference between the static and dynamic load models settle.
    const SolveResult Static = solveStatic(Frame->model());
    if (Static.ok) Frame->startFromStatic(Static);
    Frame->advance(0.2);
    Frame->takeEvents();
    CreateInstances();
}

void ADestructBuilding::Design() {
    Tower.Reset();
    WalkupDesign.Reset();
    const Model* Designed = nullptr;
    if (System == EDestructSystem::BrickWalkup) {
        WalkupSpec Spec;
        Spec.floors = Floors;
        WalkupDesign = MakeShared<dc::structure::Walkup>(designWalkup(Spec));
        Centre = FVector(Spec.width * 0.5, Spec.depth * 0.5, 0.0);
        Designed = &WalkupDesign->model;
    } else {
        const bool bConcrete = System == EDestructSystem::ConcreteFrame;
        TowerSpec Spec = bConcrete ? concreteTowerSpec() : TowerSpec{};
        Spec.baysX = BaysX;
        Spec.baysY = BaysY;
        Spec.floors = Floors;
        Spec.span = Span;
        Spec.storeyHeight = StoreyHeight;
        Tower = MakeShared<dc::structure::Tower>(bConcrete ? designConcreteTower(Spec) : designSteelTower(Spec));
        Centre = FVector(BaysX * Span * 0.5, BaysY * Span * 0.5, 0.0);
        Designed = &Tower->model;
    }
    DynamicSettings Settings;
    Settings.groundZ = 0.0;
    Settings.detachLoosePieces = true;  // loose members go on as Jolt debris
    if (const char* V = std::getenv("DC_ADDED_MASS_TIME")) Settings.addedMassTime = std::atof(V);  // diagnostics
    if (const char* V = std::getenv("DC_ADDED_MASS_RISE")) Settings.addedMassRise = std::atof(V);
    if (const char* V = std::getenv("DC_MASS_SCALING")) Settings.massScaling = std::atof(V);
    if (const char* V = std::getenv("DC_MASS_SCALING_BUDGET")) Settings.massScalingBudget = std::atof(V);
    Frame = MakeShared<DynamicFrame>(*Designed, Settings);
}

FVector ADestructBuilding::NodeLocal(uint32 Node) const {
    return ToUE(Frame->position(Node) - Eigen::Vector3d(Centre.X, Centre.Y, Centre.Z));
}

FVector ADestructBuilding::MemberCentre(int32 Member) const {
    if (!Frame || Member < 0 || Member >= static_cast<int32>(Frame->memberCount())) return GetActorLocation();
    Eigen::Vector3d A, B;
    Eigen::Matrix3d Axes;
    Frame->memberFrame(static_cast<uint32>(Member), A, B, Axes);
    const Eigen::Vector3d C(Centre.X, Centre.Y, Centre.Z);
    return GetActorTransform().TransformPosition(ToUE(0.5 * (A + B) - C));
}

FVector ADestructBuilding::NodeVelocity(uint32 Node) const {
    return dc::ue::DirToUE(Frame->velocity(Node)) * 100.0;
}

void ADestructBuilding::DrawnEnds(int32 Member, FVector& A, FVector& B) const {
    Eigen::Vector3d EA, EB;
    Eigen::Matrix3d Axes;
    Frame->memberFrame(static_cast<uint32>(Member), EA, EB, Axes);
    const Eigen::Vector3d C(Centre.X, Centre.Y, Centre.Z);
    A = ToUE(EA - C);
    B = ToUE(EB - C);
    const Model& M = Frame->model();
    const dc::structure::Member& Mem = M.members[Member];
    if (Mem.role != MemberRole::Wall || !BandDepth.IsValidIndex(int32(FMath::Max(Mem.n0, Mem.n1))) || !Upright(M, Mem))
        return;
    // The bands are drawn across the wall at the floors: the piece of wall between them is what's left.
    const double L = FVector::Dist(A, B);
    const double Cut0 = 50.0 * BandDepth[int32(Mem.n0)], Cut1 = 50.0 * BandDepth[int32(Mem.n1)];
    if (L < 1.0 || Cut0 + Cut1 > 0.9 * L) return;
    const FVector Dir = (B - A) / L;
    A += Dir * Cut0;
    B -= Dir * Cut1;
}

void ADestructBuilding::MemberTransforms(int32 Member, TArray<FTransform, TInlineAllocator<4>>& Out) const {
    Out.Reset();
    Eigen::Vector3d A, B;
    Eigen::Matrix3d Axes;
    Frame->memberFrame(static_cast<uint32>(Member), A, B, Axes);
    FVector UA, UB;
    DrawnEnds(Member, UA, UB);
    const FQuat Straight = dc::ue::AxesToUE(Axes);
    const Model& M = Frame->model();
    const Section& S = M.sections[M.members[Member].section];
    // The section's plates from P0 to P1, turned from the straight member's axes to lie along that line.
    auto Piece = [&](const FVector& P0, const FVector& P1) {
        const FVector Mid = 0.5 * (P0 + P1);
        const double L = FVector::Dist(P0, P1) / 100.0;  // the cube is 1 m, so scale is in metres
        const FVector Along = L > 1e-4 ? (P1 - P0) / (L * 100.0) : Straight.GetAxisX();
        const FQuat Q = FQuat::FindBetweenNormals(Straight.GetAxisX(), Along) * Straight;
        if (S.shape == SectionShape::I) {
            const FVector Off = Q.RotateVector(FVector(0, 0.5 * (S.depth - S.flange) * 100.0, 0));
            Out.Add(FTransform(Q, Mid, FVector(L, S.depth - 2.0 * S.flange, S.web)));
            Out.Add(FTransform(Q, Mid + Off, FVector(L, S.flange, S.width)));
            Out.Add(FTransform(Q, Mid - Off, FVector(L, S.flange, S.width)));
        } else if (S.pieces > 1) {
            // Joists side by side at their spacing, one box each.
            const int32 N = S.pieces;
            for (int32 K = 0; K < N; ++K) {
                const FVector Off = Q.RotateVector(FVector(0, 0, (K - 0.5 * (N - 1)) * S.pitch * 100.0));
                Out.Add(FTransform(Q, Mid + Off, FVector(L, S.depth, S.width)));
            }
        } else {
            Out.Add(FTransform(Q, Mid, FVector(L, S.depth, S.width)));
        }
    };
    Eigen::Vector3d Kink;
    if (Frame->memberKink(static_cast<uint32>(Member), Kink)) {
        const FVector UK = ToUE(Kink - Eigen::Vector3d(Centre.X, Centre.Y, Centre.Z));
        Piece(UA, UK);
        Piece(UK, UB);
    } else {
        Piece(UA, UB);
    }
}

bool ADestructBuilding::SlabTransform(int32 Panel, FTransform& Out) const {
    const Model& M = Frame->model();
    const auto& Corner = M.panels[Panel];
    FVector C[4];
    for (int K = 0; K < 4; ++K) C[K] = NodeLocal(Corner[K]);
    const FVector X = 0.5 * ((C[1] - C[0]) + (C[2] - C[3]));
    const FVector Y = 0.5 * ((C[3] - C[0]) + (C[2] - C[1]));
    const double LX = X.Size(), LY = Y.Size();
    if (LX < 1.0 || LY < 1.0) return false;
    // The panel's top is the face that was up as built, whichever way it now faces: turning the normal up
    // instead would flip the panel half a turn (to the same box) the moment it tilts past vertical, and its
    // debris solid would be spun round at Jolt's limit to follow, sweeping everything near it.
    FVector B[4];
    for (int K = 0; K < 4; ++K) B[K] = ToUE(M.nodes[Corner[K]].pos);
    const FVector BuiltZ = FVector::CrossProduct((B[1] - B[0]) + (B[2] - B[3]), (B[3] - B[0]) + (B[2] - B[1]));
    FVector Z = FVector::CrossProduct(X, Y);
    if (BuiltZ.Z < 0) Z = -Z;
    Z.Normalize();
    const FVector XN = X / LX;
    const FVector YN = FVector::CrossProduct(Z, XN);
    const FQuat Q = FMatrix(XN, YN, Z, FVector::ZeroVector).ToQuat();
    const FVector Mid = 0.25 * (C[0] + C[1] + C[2] + C[3]) + Z * (M.panelLift * 100.0);
    Out = FTransform(Q, Mid, FVector(LX / 100.0, LY / 100.0, M.panelThickness));
    return true;
}

void ADestructBuilding::CreateInstances() {
    if (!Frame) return;
    {
        const Model& M = Frame->model();
        JointWidth.Init(0.f, static_cast<int32>(M.nodes.size()));
        BandDepth.Init(0.f, static_cast<int32>(M.nodes.size()));
        for (const dc::structure::Member& Mem : M.members) {
            const Section& S = M.sections[Mem.section];
            if (Mem.role == MemberRole::Column) {
                const float W = static_cast<float>(FMath::Max(S.depth, S.width));
                for (const uint32 N : {Mem.n0, Mem.n1}) JointWidth[N] = FMath::Max(JointWidth[N], W);
            } else if (Mem.role == MemberRole::Wall) {
                // A slab ends at the wall's face; a band's depth is taken off the upright wall either side.
                const bool bUp = Upright(M, Mem);
                for (const uint32 N : {Mem.n0, Mem.n1}) {
                    if (bUp) JointWidth[N] = FMath::Max(JointWidth[N], static_cast<float>(S.width));
                    else BandDepth[N] = FMath::Max(BandDepth[N], static_cast<float>(S.depth));
                }
            }
        }
    }
    // The material reads each instance's colour from its custom data. Set it here as well as in the
    // constructor: a level saved while the class couldn't find the material would otherwise keep none.
    if (!StructureMaterial || StructureMaterial->GetPathName() != kStructureMaterialPath)
        if (UMaterialInterface* M = LoadObject<UMaterialInterface>(nullptr, kStructureMaterialPath)) StructureMaterial = M;
    Members->SetMaterial(0, StructureMaterial);
    Slabs->SetMaterial(0, StructureMaterial);
    Members->ClearInstances();
    Slabs->ClearInstances();
    Members->SetNumCustomDataFloats(kCustomFloats);
    Slabs->SetNumCustomDataFloats(kCustomFloats);
    const Model& M = Frame->model();
    const int32 NM = static_cast<int32>(M.members.size());
    MemberFirst.SetNum(NM);
    MemberCount.SetNum(NM);
    FoldFirst.Init(INDEX_NONE, NM);
    MemberHidden.Init(0, NM);
    SyncedEnds.SetNum(2 * NM);
    InstanceMember.Reset();
    TArray<FTransform> All;
    TArray<FTransform, TInlineAllocator<4>> X;
    for (int32 I = 0; I < NM; ++I) {
        MemberTransforms(I, X);
        MemberFirst[I] = All.Num();
        MemberCount[I] = static_cast<uint8>(X.Num());
        for (const FTransform& T : X) {
            All.Add(T);
            InstanceMember.Add(I);
        }
        SyncedEnds[2 * I] = FVector3f(NodeLocal(Frame->memberNode(I, 0)));
        SyncedEnds[2 * I + 1] = FVector3f(NodeLocal(Frame->memberNode(I, 1)));
    }
    Members->PreAllocateInstancesMemory(All.Num());
    Members->AddInstances(All, false, false, false);

    const int32 NP = static_cast<int32>(M.panels.size());
    SlabShown.Init(1, NP);
    SlabSynced.SetNum(NP);
    TArray<FTransform> SlabXf;
    for (int32 P = 0; P < NP; ++P) {
        FTransform T;
        if (!SlabTransform(P, T)) T = kHidden;
        SlabXf.Add(T);
        SlabSynced[P] = FVector3f(T.GetLocation());
    }
    Slabs->AddInstances(SlabXf, false, false, false);
    const FLook& SL = LookOf(ToMaterial(M.panelMaterial));
    const float Data[kCustomFloats] = {SL.R, SL.G, SL.B, SL.Metallic, SL.Roughness};
    for (int32 P = 0; P < NP; ++P) Slabs->SetCustomData(P, MakeArrayView(Data, kCustomFloats), false);
    Slabs->MarkRenderStateDirty();
    bColoursDirty = true;
    UpdateColours();

    // Every member plate and slab becomes a box that falling debris lands on.
    if (ADestructDebris* D = Debris()) {
        RemoveSolids();
        const FTransform& MW = Members->GetComponentTransform();
        InstanceSolid.SetNum(All.Num());
        for (int32 K = 0; K < All.Num(); ++K) InstanceSolid[K] = D->AddSolid(All[K] * MW, this, K);
        const FTransform& SW = Slabs->GetComponentTransform();
        SlabSolid.Init(INDEX_NONE, NP);
        for (int32 P = 0; P < NP; ++P)
            if (SlabShown[P] && !SlabXf[P].Equals(kHidden)) SlabSolid[P] = D->AddSolid(SlabXf[P] * SW, this, -1 - P);
        D->Optimize();
    }
}

ADestructDebris* ADestructBuilding::Debris() const {
    UWorld* W = GetWorld();
    return W && W->IsGameWorld() ? ADestructDebris::Get(W) : nullptr;
}

void ADestructBuilding::RemoveSolids() {
    if (ADestructDebris* D = Debris()) {
        for (const int32 Id : InstanceSolid) D->RemoveSolid(Id);
        for (const int32 Id : SlabSolid) D->RemoveSolid(Id);
    }
    InstanceSolid.Reset();
    SlabSolid.Reset();
}

void ADestructBuilding::DrawMember(int32 Instance, const FTransform& T) {
    if (bDrawLate) LateMembers.Emplace(Instance, T);
    else Members->UpdateInstanceTransform(Instance, T, false, false, true);
}

void ADestructBuilding::DrawSlab(int32 Panel, const FTransform& T) {
    if (bDrawLate) LateSlabs.Emplace(Panel, T);
    else Slabs->UpdateInstanceTransform(Panel, T, false, false, true);
}

void ADestructBuilding::DrawLate() {
    for (const auto& [In, T] : LateMembers) Members->UpdateInstanceTransform(In, T, false, false, true);
    for (const auto& [P, T] : LateSlabs) Slabs->UpdateInstanceTransform(P, T, false, false, true);
    LateMembers.Reset();
    LateSlabs.Reset();
}

void ADestructBuilding::SyncInstances(bool bAll) {
    TArray<FTransform, TInlineAllocator<4>> X;
    ADestructDebris* D = InstanceSolid.Num() ? Debris() : nullptr;
    const ADestructDebris* Drawn = Debris();
    bDrawLate = !bAll && Drawn && Drawn->StepsAlongside();
    const FTransform& MW = Members->GetComponentTransform();
    const FTransform& SW = Slabs->GetComponentTransform();
    const int32 NM = MemberFirst.Num();
    constexpr float MinMove2 = 0.3f * 0.3f;  // cm^2: closer than 3 mm isn't worth a transform update
    for (int32 I = 0; I < NM; ++I) {
        if (MemberHidden[I]) continue;
        const DynamicMemberState& St = Frame->member(static_cast<uint32>(I));
        if (St.failed) {
            for (int32 K = 0; K < DrawnCount(I); ++K) {
                const int32 In = InstanceOf(I, K);
                DrawMember(In, kHidden);
                if (D) {
                    D->RemoveSolid(InstanceSolid[In]);
                    InstanceSolid[In] = INDEX_NONE;
                }
            }
            MemberHidden[I] = 1;
            continue;
        }
        const FVector3f A(NodeLocal(Frame->memberNode(I, 0))), B(NodeLocal(Frame->memberNode(I, 1)));
        if (!bAll && (A - SyncedEnds[2 * I]).SizeSquared() < MinMove2 && (B - SyncedEnds[2 * I + 1]).SizeSquared() < MinMove2)
            continue;
        MemberTransforms(I, X);
        if (X.Num() > MemberCount[I] && FoldFirst[I] == INDEX_NONE) {
            // Just folded: its second piece gets instances (and solids) of its own at the end.
            FoldFirst[I] = Members->GetInstanceCount();
            for (int32 K = MemberCount[I]; K < X.Num(); ++K) {
                const int32 In = Members->AddInstance(X[K], false);
                InstanceMember.Add(I);
                if (InstanceSolid.Num()) InstanceSolid.Add(D ? D->AddSolid(X[K] * MW, this, In) : INDEX_NONE);
            }
            bColoursDirty = true;
        }
        for (int32 K = 0; K < FMath::Min(X.Num(), DrawnCount(I)); ++K) {
            DrawMember(InstanceOf(I, K), X[K]);
            if (D) D->MoveSolid(InstanceSolid[InstanceOf(I, K)], X[K] * MW);
        }
        SyncedEnds[2 * I] = A;
        SyncedEnds[2 * I + 1] = B;
    }
    for (int32 P = 0; P < SlabShown.Num(); ++P) {
        if (!SlabShown[P]) continue;
        if (!Frame->panelActive(P)) {
            const double B0 = FPlatformTime::Seconds();
            BreakSlab(P);
            BreakMs += (FPlatformTime::Seconds() - B0) * 1e3;
            ++SlabsBroken;
            continue;
        }
        FTransform T;
        if (!SlabTransform(P, T)) continue;
        const FVector3f L(T.GetLocation());
        if (!bAll && (L - SlabSynced[P]).SizeSquared() < MinMove2) continue;
        DrawSlab(P, T);
        if (D && SlabSolid.IsValidIndex(P)) D->MoveSolid(SlabSolid[P], T * SW);
        SlabSynced[P] = L;
    }
    bDrawLate = false;
    // (No MarkRenderStateDirty: the instance updates go to the renderer as they are, at the end of the frame. Making
    // the render state again re-adds the whole mesh to Lumen's scene, and Lumen captures every card of every instance
    // again: in the 30-storey drop that was its whole budget, 20 ms of GPU a frame, for as long as anything moved.)
}

void ADestructBuilding::BreakSlab(int32 Panel) {
    SlabShown[Panel] = 0;
    FTransform T;
    const bool bOk = SlabTransform(Panel, T);
    DrawSlab(Panel, kHidden);
    if (SlabSolid.IsValidIndex(Panel)) {
        if (ADestructDebris* D = Debris()) D->RemoveSolid(SlabSolid[Panel]);
        SlabSolid[Panel] = INDEX_NONE;
    }
    if (!bOk) return;
    // The slab breaks away at the faces of the columns at its corners and cracks along its middle both ways
    // (where its sagging moment peaks): four pieces, with the speed its corners had.
    const auto& Corner = Frame->model().panels[Panel];
    FVector Vel = FVector::ZeroVector;
    float Gap = 0;  // m
    for (uint32 N : Corner) {
        Vel += 0.25 * NodeVelocity(N);
        if (JointWidth.IsValidIndex(int32(N))) Gap = FMath::Max(Gap, JointWidth[int32(N)]);
    }
    const FTransform& ToWorld = Slabs->GetComponentTransform();
    Vel = ToWorld.TransformVectorNoScale(Vel);
    const FVector S = T.GetScale3D();
    const double PX = FMath::Max(0.5 * (S.X - Gap), 0.25 * S.X), PY = FMath::Max(0.5 * (S.Y - Gap), 0.25 * S.Y);
    const FQuat Q = T.GetRotation();
    const Model& M = Frame->model();
    const double Mass = PX * PY * S.Z * (M.panelDensity > 0 ? M.panelDensity : kConcreteDensity);
    for (int DX : {-1, 1})
        for (int DY : {-1, 1}) {
            const FVector Off = Q.RotateVector(FVector(DX * PX * 50.0, DY * PY * 50.0, 0));
            const FTransform Piece(Q, T.GetLocation() + Off, FVector(PX, PY, S.Z));
            SpawnDebris(Piece * ToWorld, Mass, Vel, ToMaterial(M.panelMaterial));
        }
}

void ADestructBuilding::SpawnMemberDebris(int32 Member, const DynamicEvent& Ev) {
    // A member taken out (cut through, blown) falls as two halves; one that came loose whole goes on whole, as it
    // was moving and turning. Brickwork breaks up as it goes: into pieces of about 0.8 m.
    const bool bWhole = Ev.kind == DynamicEvent::Kind::Detached;
    Eigen::Vector3d A, B;
    Eigen::Matrix3d Axes;
    Frame->memberFrame(static_cast<uint32>(Member), A, B, Axes);
    FVector UA, UB;
    DrawnEnds(Member, UA, UB);
    double L = FVector::Dist(UA, UB) / 100.0;
    if (L < 0.05) return;
    const Model& M = Frame->model();
    const dc::structure::Member& Mem = M.members[Member];
    const Section& S = M.sections[Mem.section];
    const EDestructMaterial Mat = ToMaterial(M.materials[Mem.material].kind);
    // The member's own mass (a wall's share of the brickwork may be drawn shorter than the member).
    const double Kg = S.massPerLength * (M.nodes[Mem.n1].pos - M.nodes[Mem.n0].pos).norm();
    if ((Mem.role == MemberRole::Beam || Mem.role == MemberRole::Brace) &&
        (Mat == EDestructMaterial::Steel || Mat == EDestructMaterial::Concrete) &&
        JointWidth.IsValidIndex(int32(FMath::Max(Mem.n0, Mem.n1)))) {
        // A beam's ends inside the columns' width are part of the joints: it runs from face to face.
        const double Cut0 = 0.5 * JointWidth[int32(Mem.n0)], Cut1 = 0.5 * JointWidth[int32(Mem.n1)];
        const double Keep = FMath::Max(L - Cut0 - Cut1, 0.5 * L);
        const FVector Dir = (UB - UA) / (L * 100.0);
        const double Start = (Cut0 / FMath::Max(Cut0 + Cut1, 1e-9)) * (L - Keep);
        UA += Dir * (Start * 100.0);
        UB = UA + Dir * (Keep * 100.0);
        L = Keep;
    }
    const FQuat Q = dc::ue::AxesToUE(Axes);
    const FTransform& ToWorld = Members->GetComponentTransform();
    const FVector VA = dc::ue::DirToUE(Ev.velocity[0]) * 100.0, VB = dc::ue::DirToUE(Ev.velocity[1]) * 100.0;
    const FVector Vel = ToWorld.TransformVectorNoScale(0.5 * (VA + VB));
    const FVector Mid = 0.5 * (UA + UB);
    if (Mat == EDestructMaterial::Masonry) {
        // Each piece moves as its part of the wall did (the ends' speeds, shared out along it).
        const int32 NL = FMath::Max(1, FMath::RoundToInt(L / 0.8)), ND = FMath::Max(1, FMath::RoundToInt(S.depth / 0.8));
        const double PL = L / NL, PD = S.depth / ND;
        for (int32 I = 0; I < NL; ++I) {
            const double T = (I + 0.5) / NL;
            const FVector V = ToWorld.TransformVectorNoScale(FMath::Lerp(VA, VB, T));
            for (int32 J = 0; J < ND; ++J) {
                const FVector Off = Q.RotateVector(FVector((T - 0.5) * L * 100.0, ((J + 0.5) / ND - 0.5) * S.depth * 100.0, 0));
                SpawnDebris(FTransform(Q, Mid + Off, FVector(PL, PD, S.width)) * ToWorld, Kg / (NL * ND), V, Mat);
            }
        }
        return;
    }
    // Joists side by side go as separate pieces.
    const int32 NP = FMath::Max(1, S.pieces);
    const double PieceKg = (Mat == EDestructMaterial::Timber ? Kg : S.massPerLength * L) / NP;
    for (int32 K = 0; K < NP; ++K) {
        const FVector Side = NP > 1 ? Q.RotateVector(FVector(0, 0, (K - 0.5 * (NP - 1)) * S.pitch * 100.0)) : FVector::ZeroVector;
        if (bWhole) {
            // Spin across its length from the ends' velocities (v = w x r), in the same axes as the positions.
            const FVector Along = UB - UA;
            const FVector Spin = ToWorld.TransformVectorNoScale(FVector::CrossProduct(Along, VB - VA) / Along.SizeSquared());
            SpawnDebris(FTransform(Q, Mid + Side, FVector(L, S.depth, S.width)) * ToWorld, PieceKg, Vel, Mat, Spin);
            continue;
        }
        const FVector Off = Q.RotateVector(FVector(L * 25.0, 0, 0));
        for (int Dir : {-1, 1}) {
            const FTransform Piece(Q, Mid + Side + Dir * Off, FVector(0.5 * L, S.depth, S.width));
            SpawnDebris(Piece * ToWorld, 0.5 * PieceKg, Vel, Mat);
        }
    }
}

void ADestructBuilding::SpawnDebris(const FTransform& World, double MassKg, const FVector& Velocity,
                                    EDestructMaterial Material, const FVector& Spin) {
    ADestructDebris* D = Debris();
    if (!D) return;
    const FLook& L = LookOf(Material);
    const float Look[kCustomFloats] = {L.R, L.G, L.B, L.Metallic, L.Roughness};
    D->AddPiece(World, MassKg, Velocity, MakeArrayView(Look, kCustomFloats), Spin);
}

void ADestructBuilding::SetDebrisLoads(TArrayView<const FDebrisLoad> Loads, double Seconds) {
    // Debris resting on members and slabs becomes mass on their nodes (it moves with them and weighs on them);
    // then what landed this step strikes, node and debris together.
    if (!Frame) return;
    const int32 Load = CVarDebrisLoad.GetValueOnGameThread();
    const FTransform& MW = Members->GetComponentTransform();
    const Eigen::Vector3d C(Centre.X, Centre.Y, Centre.Z);
    const Model& M = Frame->model();
    TMap<uint32, double> Mass;
    TArray<TPair<uint32, Eigen::Vector3d>, TInlineAllocator<64>> Blows;
    for (const FDebrisLoad& L : Loads) {
        const Eigen::Vector3d J = dc::ue::DirToCore(MW.InverseTransformVectorNoScale(L.Blow));
        const Eigen::Vector3d P = dc::ue::ToCore(MW.InverseTransformPosition(L.Point)) + C;
        uint32 Nodes[4];
        double Wt[4];
        int32 Count = 0;
        if (L.Tag >= 0) {
            // A member: shared between its end nodes by where along it the load is.
            if (!InstanceMember.IsValidIndex(L.Tag)) continue;
            const uint32 I = static_cast<uint32>(InstanceMember[L.Tag]);
            if (Frame->member(I).failed) continue;
            Nodes[0] = Frame->memberNode(I, 0);
            Nodes[1] = Frame->memberNode(I, 1);
            const Eigen::Vector3d A = Frame->position(Nodes[0]), B = Frame->position(Nodes[1]);
            const double T = FMath::Clamp((P - A).dot(B - A) / FMath::Max(1e-9, (B - A).squaredNorm()), 0.0, 1.0);
            Wt[0] = 1.0 - T;
            Wt[1] = T;
            Count = 2;
        } else {
            // A slab: shared among its corners, the nearer the more.
            const int32 Panel = -1 - L.Tag;
            if (Panel < 0 || Panel >= static_cast<int32>(M.panels.size())) continue;
            double Sum = 0;
            for (int K = 0; K < 4; ++K) {
                Nodes[K] = M.panels[Panel][K];
                Sum += Wt[K] = 1.0 / (0.25 + (Frame->position(Nodes[K]) - P).norm());
            }
            for (int K = 0; K < 4; ++K) Wt[K] /= Sum;
            Count = 4;
        }
        for (int32 K = 0; K < Count; ++K) {
            if (Frame->nodeMass(Nodes[K]) <= 0) continue;
            if (Load & 1) Mass.FindOrAdd(Nodes[K], 0.0) += Wt[K] * L.Mass;
            if ((Load & 2) && J.squaredNorm() > 0) Blows.Add({Nodes[K], Wt[K] * J});
        }
    }
    for (const uint32 N : DebrisNodes)
        if (!Mass.Contains(N)) Frame->setNodeAddedMass(N, 0.0);
    DebrisNodes.Reset();
    DebrisMass = 0;
    for (const auto& [N, Kg] : Mass) {
        Frame->setNodeAddedMass(N, Kg);
        DebrisNodes.Add(N);
        DebrisMass += Kg;
    }
    for (const auto& [N, J] : Blows) Frame->applyImpulse(N, J);
}

void ADestructBuilding::SetRubble(const std::vector<dc::physics::FrozenBox>& Frozen, const std::vector<uint32>& Gone, bool bAll) {
    if (!Frame) return;
    if (!bRubble) {
        Eigen::Vector3d Lo = Eigen::Vector3d::Constant(1e300), Hi = Eigen::Vector3d::Constant(-1e300);
        for (const dc::structure::Node& N : Frame->model().nodes) Lo = Lo.cwiseMin(N.pos), Hi = Hi.cwiseMax(N.pos);
        const double Grow = FMath::Max(0.0, Hi.z() - Lo.z()) + 5.0;
        RubbleLo = FVector(Lo.x() - Grow, Lo.y() - Grow, Lo.z() - 5.0);
        RubbleHi = FVector(Hi.x() + Grow, Hi.y() + Grow, Hi.z() + 5.0);
        bRubble = true;
    }
    const FTransform& MW = Members->GetComponentTransform();
    const Eigen::Vector3d C(Centre.X, Centre.Y, Centre.Z);
    std::vector<std::pair<std::uint32_t, DynamicFrame::RubbleBox>> Added;
    std::vector<std::uint32_t> Removed(Gone.begin(), Gone.end());
    Added.reserve(Frozen.size());
    auto Axis = [&MW](const FVector& A) { return dc::ue::DirToCore(MW.InverseTransformVectorNoScale(A)); };
    for (const dc::physics::FrozenBox& B : Frozen) {
        const Eigen::Vector3d X =
            dc::ue::ToCore(MW.InverseTransformPosition(FVector(B.centre.x(), B.centre.y(), B.centre.z()) * 100.0)) + C;
        if (X.x() < RubbleLo.X || X.y() < RubbleLo.Y || X.z() < RubbleLo.Z || X.x() > RubbleHi.X || X.y() > RubbleHi.Y ||
            X.z() > RubbleHi.Z) {
            if (!bAll) Removed.push_back(B.slot);  // (a slot this frame held may have frozen again out of reach)
            continue;
        }
        const FQuat Q(B.rot.x(), B.rot.y(), B.rot.z(), B.rot.w());
        DynamicFrame::RubbleBox R;
        R.centre = X;
        R.axes.col(0) = Axis(Q.GetAxisX());
        R.axes.col(1) = Axis(Q.GetAxisY());
        R.axes.col(2) = Axis(Q.GetAxisZ());
        R.half = B.half.cast<double>();
        Added.push_back({B.slot, R});
    }
    Frame->updateRubble(Added, Removed);
}

void ADestructBuilding::DropTestDebris(int32 N, const FVector& Where) {
    ADestructDebris* D = Debris();
    if (!D) return;
    D->Clear();
    D->MaxPieces = FMath::Max(D->MaxPieces, N);
    if (N <= 0) return;
    // Ten layers 0.6 m apart; in each, columns 1.8 m apart along X and rows 0.6 m apart along Y, as square as
    // that allows. Small random tilts so the pile doesn't stack perfectly.
    constexpr int32 Layers = 10;
    const int32 PerLayer = FMath::DivideAndRoundUp(N, Layers);
    const int32 Cols = FMath::Max(1, FMath::CeilToInt(FMath::Sqrt(PerLayer / 3.0)));
    const int32 Rows = FMath::DivideAndRoundUp(PerLayer, Cols);
    FRandomStream Rng(1234);
    const double T0 = FPlatformTime::Seconds();
    ON_SCOPE_EXIT {
        UE_LOG(LogDestructBuilding, Log, TEXT("Test debris: %d pieces spawned in %.1f ms"), N,
               (FPlatformTime::Seconds() - T0) * 1e3);
    };
    for (int32 I = 0; I < N; ++I) {
        const int32 Layer = I / PerLayer, K = I % PerLayer, Col = K % Cols, Row = K / Cols;
        const FVector P = Where + FVector((Col - 0.5 * (Cols - 1)) * 180.0, (Row - 0.5 * (Rows - 1)) * 60.0,
                                          200.0 + Layer * 60.0);
        const FRotator R(Rng.FRandRange(-10.0, 10.0), Rng.FRandRange(-10.0, 10.0), Rng.FRandRange(-10.0, 10.0));
        SpawnDebris(FTransform(R, P, FVector(1.5, 0.3, 0.3)), 100.0, FVector::ZeroVector, EDestructMaterial::Steel);
    }
}

void ADestructBuilding::UpdateColours() {
    if (!Frame) return;
    bColoursDirty = false;
    ColourTimer = 0;
    const Model& M = Frame->model();
    for (int32 I = 0; I < MemberFirst.Num(); ++I) {
        const DynamicMemberState& St = Frame->member(static_cast<uint32>(I));
        FLook L;
        if (bShowUtilisation) {
            L = UtilisationLook(St);
        } else {
            const EDestructMaterial Mat = ToMaterial(M.materials[M.members[I].material].kind);
            L = Mat == EDestructMaterial::Steel ? Lerp(kSteel, kCutSteel, static_cast<float>(1.0 - St.remaining)) : LookOf(Mat);
        }
        const float Data[kCustomFloats] = {L.R, L.G, L.B, L.Metallic, L.Roughness};
        for (int32 K = 0; K < DrawnCount(I); ++K)
            Members->SetCustomData(InstanceOf(I, K), MakeArrayView(Data, kCustomFloats), false);
    }
    // (Sent as instance changes, without making the render state again: see SyncInstances.)
}

void ADestructBuilding::TraceStep() {
    static const double After = [] {
        const char* V = std::getenv("DC_TRACE_AFTER");
        return V ? std::atof(V) : -1.0;
    }();
    if (After < 0 || bTraceDone) return;
    if (TraceNode == INDEX_NONE) {
        if (Frame->time() < After) return;
        // The fastest node, once one is faster than DC_TRACE_MIN (m/s; default: at once).
        static const double Min = [] {
            const char* V = std::getenv("DC_TRACE_MIN");
            return V ? std::atof(V) : 0.0;
        }();
        double Fastest = Min;
        for (uint32 N = 0; N < Frame->nodeCount(); ++N)
            if (Frame->nodeMass(N) > 0 && Frame->velocity(N).norm() > Fastest) Fastest = Frame->velocity(N).norm(), TraceNode = int32(N);
        // Or the awake node furthest out of balance (DC_TRACE_WHAT=unbalanced).
        const char* What = std::getenv("DC_TRACE_WHAT");
        if (What && FCStringAnsi::Strcmp(What, "unbalanced") == 0) TraceNode = int32(Frame->awakeSummary().worstNode);
        if (TraceNode == INDEX_NONE) return;
        // It and the nodes at the far ends of its members.
        std::vector<uint32> Nodes{uint32(TraceNode)};
        FString On;
        for (uint32 I = 0; I < Frame->memberCount(); ++I)
            if (!Frame->member(I).failed && (Frame->memberNode(I, 0) == uint32(TraceNode) || Frame->memberNode(I, 1) == uint32(TraceNode))) {
                On += FString::Printf(TEXT(" %u (%u-%u)"), I, Frame->memberNode(I, 0), Frame->memberNode(I, 1));
                Nodes.push_back(Frame->memberNode(I, 0) == uint32(TraceNode) ? Frame->memberNode(I, 1) : Frame->memberNode(I, 0));
            }
        // And the nodes resting on slabs it is a corner of (wait a moment for one, as they come and go).
        if (What && FCStringAnsi::Strcmp(What, "unbalanced") == 0)
            for (const uint32 N : Frame->nodesOnPanelsOf(uint32(TraceNode))) {
                Nodes.push_back(N);
                On += FString::Printf(TEXT(" [on its slab: node %u]"), N);
            }
        for (const uint32 N : Nodes)
            if (N != uint32(TraceNode))
                UE_LOG(LogDestructBuilding, Log, TEXT("%s: and node %u (%.0f kg, radius %.2f m, %d members)"), *GetName(), N,
                       Frame->nodeMass(N), Frame->nodeRadius(N), Frame->nodeMemberCount(N));
        Frame->traceNodes(Nodes);
        UE_LOG(LogDestructBuilding, Log, TEXT("%s: tracing node %d (%.0f kg, radius %.2f m), members%s"), *GetName(), TraceNode,
               Frame->nodeMass(uint32(TraceNode)), Frame->nodeRadius(uint32(TraceNode)), *On);
        return;
    }
    for (const DynamicFrame::TraceSample& S : Frame->takeTrace())
        UE_LOG(LogDestructBuilding, Log,
               TEXT("trace %u %.4f x (%.3f %.3f %.5f) v (%.4f %.4f %.4f) w (%.4f %.4f %.4f) debris %.0f kg (to %.0f) contact (%.0f %.0f %.0f) "
                    "loads (%.0f %.0f %.0f) ground (%.0f %.0f %.0f, spring %.0f) member damping (%.0f %.0f %.0f) imbalance %.3f%s%s%s"),
               S.node, S.t, S.x.x(), S.x.y(), S.x.z(), S.v.x(), S.v.y(), S.v.z(), S.w.x(), S.w.y(), S.w.z(), S.added, S.target,
               S.contact.x(), S.contact.y(), S.contact.z(), S.loads.x(), S.loads.y(), S.loads.z(), S.ground.x(), S.ground.y(),
               S.ground.z(), S.groundStatic, S.memberDamp.x(), S.memberDamp.y(), S.memberDamp.z(), S.imbalance,
               S.panel ? TEXT(" on a slab") : TEXT(""), S.asleep ? TEXT(" asleep") : TEXT(""), S.damped ? TEXT(" damped") : TEXT(""));
    // What touches the traced node's members, at the start and the end.
    static const double For = [] {
        const char* V = std::getenv("DC_TRACE_FOR");
        return V ? std::atof(V) : 3.0;
    }();
    if (TraceStart < 0) TraceStart = Frame->time();
    const bool Last = Frame->time() > TraceStart + For;
    if (ADestructDebris* D = Debris(); D && (Last || !bTraceShown)) {
        bTraceShown = true;
        for (uint32 I = 0; I < Frame->memberCount(); ++I)
            if (!Frame->member(I).failed && (Frame->memberNode(I, 0) == uint32(TraceNode) || Frame->memberNode(I, 1) == uint32(TraceNode)))
                for (int32 K = 0; K < DrawnCount(int32(I)); ++K) {
                    const int32 Id = InstanceSolid[InstanceOf(int32(I), K)];
                    UE_LOG(LogDestructBuilding, Log, TEXT("%s: node %d at (%.2f %.2f %.2f), member %u: %s"), *GetName(), TraceNode,
                           Frame->position(uint32(TraceNode)).x(), Frame->position(uint32(TraceNode)).y(),
                           Frame->position(uint32(TraceNode)).z(), I, *D->DescribeSolid(Id));
                }
    }
    if (Last) {
        Frame->traceNodes({});
        bTraceDone = true;
    }
}

void ADestructBuilding::Tick(float DeltaSeconds) {
    Super::Tick(DeltaSeconds);
    if (!Frame) return;
    DrawLate();  // last frame's moves, drawn with the debris as last frame's step left it
    ColourTimer += DeltaSeconds;
    const double TC = FPlatformTime::Seconds();
    if (bColoursDirty || (bShowUtilisation && ColourTimer > 0.1)) UpdateColours();
    const double ColoursMs = (FPlatformTime::Seconds() - TC) * 1e3;
    // A wrecking ball no other building has stepped this frame: the frame steps it whenever it may touch it.
    ADestructCrane* Crane = bSimulate ? ADestructCrane::Get(GetWorld()) : nullptr;
    if (Crane && (!Crane->IsPresent() || Crane->CarriedThisFrame())) Crane = nullptr;
    // At rest, the debris on it still settles: a lasting change of its weight wakes the frame.
    if (bSimulate) Frame->idle(FMath::Min<double>(DeltaSeconds, MaxSimPerFrame));
    if (const DynamicFrame::WakeStats& WS = Frame->wakeStats(); WS.mass != LoggedMassWakes) {
        LoggedMassWakes = WS.mass;
        const Eigen::Vector3d X = Frame->position(WS.massNode);
        UE_LOG(LogDestructBuilding, Log,
               TEXT("%s: woken at rest by node %u's debris (at %.2f %.2f %.2f, %.0f kg): %.1f kg as it rested, averaging %.1f, ")
                   TEXT("heading for %.1f"),
               *GetName(), WS.massNode, X.x(), X.y(), X.z(), Frame->nodeMass(WS.massNode), WS.massRested, WS.massAverage,
               WS.massTarget);
    }
    if (!bSimulate || (Frame->atRest() && !Crane)) {
        LastSimMs = 0;
        LastSteps = 0;
        UpdatePlayerCollision();
        return;
    }
    const double T0 = FPlatformTime::Seconds();
    const double Seconds = FMath::Min<double>(DeltaSeconds, MaxSimPerFrame);
    if (Crane) {
        // The ball in the frame's coordinates (core axes, metres, about the building's centre), and back.
        const FTransform& ToWorld = Members->GetComponentTransform();
        const Eigen::Vector3d C(Centre.X, Centre.Y, Centre.Z);
        // (Explicit return types: deduced, they would be Eigen expressions referring to temporaries gone by then.)
        auto PointIn = [&](const Eigen::Vector3d& M) -> Eigen::Vector3d {
            return dc::ue::ToCore(ToWorld.InverseTransformPosition(FVector(M.x(), M.y(), M.z()) * 100.0)) + C;
        };
        auto DirIn = [&](const Eigen::Vector3d& D) -> Eigen::Vector3d {
            return dc::ue::DirToCore(ToWorld.InverseTransformVectorNoScale(FVector(D.x(), D.y(), D.z())));
        };
        auto PointOut = [&](const Eigen::Vector3d& M) -> Eigen::Vector3d {
            const FVector X = ToWorld.TransformPosition(dc::ue::ToUE(M - C)) / 100.0;
            return Eigen::Vector3d(X.X, X.Y, X.Z);
        };
        auto DirOut = [&](const Eigen::Vector3d& D) -> Eigen::Vector3d {
            const FVector V = ToWorld.TransformVectorNoScale(dc::ue::DirToUE(D));
            return Eigen::Vector3d(V.X, V.Y, V.Z);
        };
        const dc::structure::Striker& Hung = Crane->Ball();
        dc::structure::Striker S = Hung;
        S.x = PointIn(Hung.x);
        S.v = DirIn(Hung.v);
        S.anchor = PointIn(Hung.anchor);
        S.anchorV = DirIn(Hung.anchorV);
        S.pull = DirIn(Hung.pull);
        S.cableImpulse = DirIn(Hung.cableImpulse);
        S.groundZ = PointIn(Eigen::Vector3d(0, 0, Hung.groundZ)).z();
        LastSteps = Frame->advance(Seconds, S);
        if (S.carried) {
            // Everything it carries comes back (the cable paid out, the brake slipped, the impulses on the tip).
            dc::structure::Striker Back = S;
            Back.x = PointOut(S.x);
            Back.v = DirOut(S.v);
            Back.anchor = PointOut(S.anchor);
            Back.anchorV = DirOut(S.anchorV);
            Back.pull = DirOut(S.pull);
            Back.cableImpulse = DirOut(S.cableImpulse);
            Back.groundZ = Hung.groundZ;
            Crane->TakeBall(Back);
        }
        if (LastSteps == 0) {
            LastSimMs = 0;
            return;
        }
    } else {
        LastSteps = Frame->advance(Seconds);
    }
    const double T1 = FPlatformTime::Seconds();
    LastSimMs = (T1 - T0) * 1e3;
    int32 Pieces = 0;
    for (const DynamicEvent& Ev : Frame->takeEvents()) {
        ++EventCount;
        if (Ev.kind == DynamicEvent::Kind::Removed || Ev.kind == DynamicEvent::Kind::Detached) {
            SpawnMemberDebris(static_cast<int32>(Ev.member), Ev);
            ++Pieces;
        } else if (Ev.kind == DynamicEvent::Kind::Folded) {
            UE_LOG(LogDestructBuilding, Log, TEXT("%s: member %u folded by the wrecking ball, %.0f mm deep so far, %.0f %% along it"),
                   *GetName(), Ev.member, 1e3 * Frame->member(Ev.member).foldDepth, 100.0 * Frame->member(Ev.member).foldAt);
        }
    }
    const double T2 = FPlatformTime::Seconds();
    TraceStep();
    SyncInstances(false);
    UpdatePlayerCollision();
    const double T3 = FPlatformTime::Seconds();
    // Hitch hunting: say where the time went whenever this tick costs more than a 120 fps frame.
    const double TotalMs = (T3 - TC) * 1e3;
    const DynamicFrame::StepTimes& St = Frame->stepTimes();
    if (TotalMs > 8.0 && St.steps > 0) {
        // And the solver's steps (microseconds each): members, topology, slab grid and search, nodes.
        const double Us = 1e6 / double(St.steps);
        int32 Awake = 0;
        for (uint32 N = 0; N < uint32(Frame->nodeCount()); ++N) Awake += !Frame->asleep(N);
        UE_LOG(LogDestructBuilding, Log,
               TEXT("%s: slow tick %.1f ms: colours %.1f, solver %.1f (%d steps: members %.0f us, topology %.0f, slab grid %.0f, "
                    "slab search %.0f, nodes %.0f, rest %.0f; slab tests a step %.0f, %.0f near their boxes, %.0f near their planes, "
                    "%.0f over one; %d nodes, %d awake), debris %.1f (%d members), sync %.1f (slabs broken %d in %.1f)"),
               *GetName(), TotalMs, ColoursMs, LastSimMs, LastSteps, St.members * Us, St.topology * Us, St.panelGrid * Us,
               St.panelSearch * Us, St.nodes * Us,
               (St.rest + St.pending + St.panelCorners) * Us, double(St.candidates) / double(St.steps),
               double(St.nearBox) / double(St.steps), double(St.nearPlane) / double(St.steps), double(St.over) / double(St.steps),
               int32(Frame->nodeCount()), Awake,
               (T2 - T1) * 1e3, Pieces, (T3 - T2) * 1e3, SlabsBroken, BreakMs);
    }
    Frame->resetStepTimes();
    SlabsBroken = 0;
    BreakMs = 0;
}

int32 ADestructBuilding::MemberFromHit(const FHitResult& Hit) const {
    if (Hit.GetComponent() != Members || !InstanceMember.IsValidIndex(Hit.Item)) return INDEX_NONE;
    return InstanceMember[Hit.Item];
}

FHitResult ADestructBuilding::HitFromSolid(int32 Tag, const FVector& Start, const FVector& End, const FVector& Point,
                                           const FVector& Normal) const {
    FHitResult Hit(const_cast<ADestructBuilding*>(this), Tag >= 0 ? Members.Get() : Slabs.Get(), Point, Normal);
    Hit.Item = Tag >= 0 ? Tag : -1 - Tag;
    Hit.TraceStart = Start;
    Hit.TraceEnd = End;
    Hit.Distance = FVector::Dist(Start, Point);
    Hit.Time = Hit.Distance / FMath::Max(1e-3, FVector::Dist(Start, End));
    return Hit;
}

void ADestructBuilding::UpdatePlayerCollision() {
    // The members and slabs within 6 m of the player, measured to their boxes, the nearest first, at most 512 (6 m is
    // far more than the player, or a member falling at 40 m/s, moves in a frame).
    constexpr double Reach = 600.0;  // cm
    constexpr int32 MaxBoxes = 512;
    TArray<TPair<double, int32>, TInlineAllocator<256>> Near;  // distance, tag
    const APawn* Player = UGameplayStatics::GetPlayerPawn(this, 0);
    const UPrimitiveComponent* Body = Player ? Cast<UPrimitiveComponent>(Player->GetRootComponent()) : nullptr;
    if (Body && Body->GetCollisionEnabled() != ECollisionEnabled::NoCollision && Frame) {
        const FVector World = Player->GetActorLocation();
        const FVector3f At(Members->GetComponentTransform().InverseTransformPosition(World));
        auto Consider = [&](int32 Tag) {
            FTransform T;
            const bool bOk = Tag >= 0 ? Members->GetInstanceTransform(Tag, T, true) : Slabs->GetInstanceTransform(-1 - Tag, T, true);
            if (!bOk || T.GetScale3D().GetMin() < 0.01) return;  // (hidden)
            // The nearest point of its box (the engine's 1 m cube, scaled), in its own axes.
            const FVector L = T.InverseTransformPosition(World);
            const FVector C(FMath::Clamp(L.X, -50.0, 50.0), FMath::Clamp(L.Y, -50.0, 50.0), FMath::Clamp(L.Z, -50.0, 50.0));
            const double D = FVector::Dist(T.TransformPosition(C), World);
            if (D < Reach) Near.Add({D, Tag});
        };
        const int32 NM = MemberFirst.Num();
        for (int32 I = 0; I < NM; ++I) {
            if (MemberHidden[I]) continue;
            const FVector3f A = SyncedEnds[2 * I], AB = SyncedEnds[2 * I + 1] - A;
            const float T = FMath::Clamp(FVector3f::DotProduct(At - A, AB) / FMath::Max(1e-3f, AB.SizeSquared()), 0.f, 1.f);
            if ((A + T * AB - At).SizeSquared() > FMath::Square(Reach + 200.0)) continue;  // (its axis; its section is narrower)
            for (int32 K = 0; K < DrawnCount(I); ++K) Consider(InstanceOf(I, K));
        }
        for (int32 P = 0; P < SlabShown.Num(); ++P)
            if (SlabShown[P] && (SlabSynced[P] - At).SizeSquared() < FMath::Square(Reach + 800.0)) Consider(-1 - P);  // (half a 9 m panel's diagonal)
        Near.Sort([](const TPair<double, int32>& A, const TPair<double, int32>& B) { return A.Key < B.Key; });
        if (Near.Num() > MaxBoxes) Near.SetNum(MaxBoxes);
    }
    TArray<int32, TInlineAllocator<256>> Want;
    for (const TPair<double, int32>& N : Near) Want.Add(N.Value);
    // Boxes no longer wanted go free; the rest follow their instances. (Free isn't INDEX_NONE: that is slab 0's tag.)
    constexpr int32 Free = MIN_int32;
    TSet<int32> Wanted(Want);
    for (int32 B = 0; B < NearBoxes.Num(); ++B)
        if (NearBoxTag[B] != Free && !Wanted.Contains(NearBoxTag[B])) {
            NearBoxOf.Remove(NearBoxTag[B]);
            NearBoxTag[B] = Free;
            NearBoxes[B]->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        }
    for (const int32 Tag : Want) {
        FTransform T;
        const bool bOk = Tag >= 0 ? Members->GetInstanceTransform(Tag, T, true) : Slabs->GetInstanceTransform(-1 - Tag, T, true);
        if (!bOk || T.GetScale3D().GetMin() < 0.01) continue;  // (hidden)
        int32* Has = NearBoxOf.Find(Tag);
        int32 B = Has ? *Has : NearBoxTag.Find(Free);
        if (B == INDEX_NONE) {
            UBoxComponent* Box = NewObject<UBoxComponent>(this);
            Box->SetupAttachment(RootComponent);
            Box->SetMobility(EComponentMobility::Movable);
            Box->SetCanEverAffectNavigation(false);
            Box->SetGenerateOverlapEvents(false);
            Box->SetHiddenInGame(true);
            Box->RegisterComponent();
            B = NearBoxes.Add(Box);
            NearBoxTag.Add(Free);
            NearBoxPlaced.Add(FTransform::Identity);
        }
        UBoxComponent* Box = NearBoxes[B];
        if (!Has) {
            NearBoxTag[B] = Tag;
            NearBoxOf.Add(Tag, B);
            Box->SetCollisionProfileName(UCollisionProfile::BlockAll_ProfileName);
            NearBoxPlaced[B].SetScale3D(FVector::ZeroVector);  // placed below
        }
        if (NearBoxPlaced[B].Equals(T, 0.1)) continue;
        Box->SetBoxExtent(T.GetScale3D() * 50.0, false);  // (the engine's 1 m cube, scaled)
        Box->SetWorldLocationAndRotation(T.GetLocation(), T.GetRotation(), false, nullptr, ETeleportType::TeleportPhysics);
        NearBoxPlaced[B] = T;
    }
}

int32 ADestructBuilding::NumMembers() const { return Frame ? static_cast<int32>(Frame->memberCount()) : 0; }

bool ADestructBuilding::IsMemberGone(int32 Member) const {
    return !Frame || Frame->member(static_cast<uint32>(Member)).failed;
}

double ADestructBuilding::MemberRemaining(int32 Member) const {
    if (!Frame) return 0;
    const DynamicMemberState& St = Frame->member(static_cast<uint32>(Member));
    return St.failed ? 0.0 : St.remaining;
}

double ADestructBuilding::MemberArea(int32 Member) const {
    const Model& M = Frame->model();
    return M.sections[M.members[Member].section].A;
}

double ADestructBuilding::MemberDepth(int32 Member) const {
    const Model& M = Frame->model();
    return M.sections[M.members[Member].section].depth;
}

double ADestructBuilding::MemberWidth(int32 Member) const {
    const Model& M = Frame->model();
    return M.sections[M.members[Member].section].width;
}

EDestructMaterial ADestructBuilding::MemberMaterial(int32 Member) const {
    const Model& M = Frame->model();
    return ToMaterial(M.materials[M.members[Member].material].kind);
}

void ADestructBuilding::SetMemberRemaining(int32 Member, double Remaining) {
    if (!Frame || Member < 0 || Member >= NumMembers()) return;
    Frame->setMemberRemaining(static_cast<uint32>(Member), Remaining);
    bColoursDirty = true;
}

void ADestructBuilding::ApplyImpulse(const FVector& WorldLocation, const FVector& Impulse) {
    if (!Frame) return;
    const FTransform& ToWorld = Members->GetComponentTransform();
    const Eigen::Vector3d P =
        dc::ue::ToCore(ToWorld.InverseTransformPosition(WorldLocation)) + Eigen::Vector3d(Centre.X, Centre.Y, Centre.Z);
    const uint32 Node = Frame->nearestNode(P);
    Frame->applyImpulse(Node, dc::ue::DirToCore(ToWorld.InverseTransformVectorNoScale(Impulse)));
}

int32 ADestructBuilding::Column(int32 I, int32 J, int32 Storey) const {
    if (WalkupDesign) {
        const dc::structure::Walkup& W = *WalkupDesign;
        if (I < 0 || I > 3 || J < 0 || J >= W.wallCount(I) || Storey < 0 || Storey >= W.spec.floors) return INDEX_NONE;
        const uint32 M = W.wall(I, J, Storey);
        return M == dc::structure::Walkup::kNone ? INDEX_NONE : static_cast<int32>(M);
    }
    if (!Tower || I < 0 || J < 0 || Storey < 0 || I > Tower->spec.baysX || J > Tower->spec.baysY ||
        Storey >= Tower->spec.floors)
        return INDEX_NONE;
    return static_cast<int32>(Tower->column(I, J, Storey));
}

void ADestructBuilding::SetShowUtilisation(bool bShow) {
    if (bShowUtilisation == bShow) return;
    bShowUtilisation = bShow;
    bColoursDirty = true;
}

bool ADestructBuilding::IsAtRest() const { return !Frame || Frame->atRest(); }

int32 ADestructBuilding::LevelOf(double Z) const {
    if (WalkupDesign) {
        const WalkupSpec& S = WalkupDesign->spec;
        return Z < 0.5 * S.groundStorey ? 0 : 1 + FMath::RoundToInt((Z - S.groundStorey) / S.storeyHeight);
    }
    return FMath::RoundToInt(Z / StoreyHeight);
}

double ADestructBuilding::TotalMassTonnes() const { return Frame ? Frame->totalMass() / 1000.0 : 0.0; }

FString ADestructBuilding::DescribeMotion() const {
    if (!Frame) return TEXT("no frame");
    double Fastest = 0, Highest = -1e300;
    uint32 FastNode = 0;
    for (uint32 N = 0; N < Frame->nodeCount(); ++N) {
        if (Frame->nodeMass(N) <= 0) continue;
        if (Frame->velocity(N).norm() > Fastest) Fastest = Frame->velocity(N).norm(), FastNode = N;
        Highest = FMath::Max(Highest, Frame->position(N).z());
    }
    if (Fastest > 20.0 || (Fastest > 0 && !Frame->atRest())) {
        const Eigen::Vector3d V = Frame->velocity(FastNode), X = Frame->position(FastNode);
        FString On;
        for (uint32 I = 0; I < Frame->memberCount(); ++I) {
            const DynamicMemberState& St = Frame->member(I);
            if (St.failed || (Frame->memberNode(I, 0) != FastNode && Frame->memberNode(I, 1) != FastNode)) continue;
            const int End = Frame->memberNode(I, 0) == FastNode ? 0 : 1;
            On += FString::Printf(TEXT(" [member %u %s, N %.0f kN, hinge %.3f rad%s%s]"), I,
                                  Frame->model().members[I].role == MemberRole::Column ? TEXT("column") : TEXT("beam"),
                                  St.axial / 1e3, FMath::Sqrt(St.hinge[End].y * St.hinge[End].y + St.hinge[End].z * St.hinge[End].z),
                                  St.released[1 - End] ? TEXT(", far end free") : TEXT(""), St.buckled ? TEXT(", buckled") : TEXT(""));
        }
        UE_LOG(LogDestructBuilding, Log,
               TEXT("%s: fastest node %u: v (%.3f %.3f %.3f) at (%.2f %.2f %.2f), mass %.0f kg + %.0f kg debris, %s;%s"),
               *GetName(), FastNode, V.x(), V.y(), V.z(), X.x(), X.y(), X.z(), Frame->nodeMass(FastNode),
               Frame->nodeAddedMass(FastNode), Frame->nodeSupported(FastNode) ? TEXT("supported") : TEXT("loose"), *On);
    }
    const DynamicFrame::WakeStats& WS = Frame->wakeStats();
    // Folded steel members, by the wrecking ball: how many, and the deepest fold.
    int32 Folds = 0;
    double Deepest = 0;
    for (uint32 I = 0; I < Frame->memberCount(); ++I)
        if (Frame->member(I).folded && !Frame->member(I).failed) ++Folds, Deepest = FMath::Max(Deepest, Frame->member(I).foldDepth);
    const FString Folded = Folds ? FString::Printf(TEXT(", %d folded (deepest %.0f mm)"), Folds, 1e3 * Deepest) : FString();
    int32 Live = 0;
    for (uint32 N = 0; N < Frame->nodeCount(); ++N) Live += Frame->nodeMass(N) > 0;
    // Node wakes since the last report, by cause.
    const DynamicFrame::NodeWakes& NW = Frame->nodeWakes();
    const uint64 Now[15] = {NW.mass, NW.force, NW.slab, NW.other, NW.sleeps, NW.massBins[0], NW.massBins[1], NW.massBins[2],
                            NW.massBins[3], NW.massBack, NW.forceBins[0], NW.forceBins[1], NW.forceBins[2], NW.forceBins[3], NW.forceSoon};
    uint64 D[15];
    for (int32 K = 0; K < 15; ++K) D[K] = Now[K] - LastWakes[K], LastWakes[K] = Now[K];
    const DynamicFrame::AwakeSummary AS = Frame->awakeSummary();
    const FString Awake = FString::Printf(TEXT("; awake now: %u over 0.1 m/s, %u 0.01-0.1, %u rest speed-0.01, slower %u in balance (%u not quiet "
                                               "long enough, %u debris coming more than 2 %% off, %u on average) and %u "
                                               "not (%u partly fixed, %u on the ground, %u on a slab, %u supported, %u none of these; %u over 1 m/s2; "
                                               "the worst node %u at %.2f m/s2: fixed %u, at (%.2f %.2f %.3f), v %.4f, %.0f kg + %.0f kg debris, %d members%s)"),
                                          AS.fast, AS.medium, AS.slow, AS.restingBalanced, AS.balancedNotQuiet, AS.balancedTarget,
                                          AS.balancedAverage, AS.restingUnbalanced, AS.unFixed, AS.unGround,
                                          AS.unSlab, AS.unSupported, AS.unFree, AS.unOver1, AS.worstNode, AS.worstAcceleration, uint32(Frame->model().nodes[AS.worstNode].fixed),
                                          Frame->position(AS.worstNode).x(), Frame->position(AS.worstNode).y(), Frame->position(AS.worstNode).z(),
                                          Frame->velocity(AS.worstNode).norm(), Frame->nodeMass(AS.worstNode), Frame->nodeAddedMass(AS.worstNode),
                                          Frame->nodeMemberCount(AS.worstNode), Frame->nodeSupported(AS.worstNode) ? TEXT(", supported") : TEXT(""));
    const FString Wakes = FString::Printf(TEXT("; since the last report %llu nodes woken by debris weight (sleeping nodes' debris changed by 2-5 %% "
                                               "%llu times, 5-20 %% %llu, 20-100 %% %llu, more %llu; %llu back within 0.5 s), %llu by forces (under 0.3 m/s2 "
                                               "%llu, 0.3-1 %llu, 1-3 %llu, more %llu; %llu within 5 ms of falling asleep), %llu by the slab "
                                               "under them, %llu by the frame changing or blows, and %llu fell asleep"),
                                          D[0], D[5], D[6], D[7], D[8], D[9], D[1], D[10], D[11], D[12], D[13], D[14], D[2], D[3], D[4]);
    // The nodes that woke most since the last report: how far they went, and what woke them last.
    FString Often;
    {
        const auto& Tally = Frame->wakeTally();
        LastTally.SetNum(int32(Tally.size()));
        LastReportPos.SetNum(int32(Tally.size()));
        TArray<TPair<uint32, uint32>> By;
        for (int32 N = 0; N < int32(Tally.size()); ++N)
            if (Tally[size_t(N)].count > LastTally[N]) By.Add({Tally[size_t(N)].count - LastTally[N], uint32(N)});
        By.Sort([](const TPair<uint32, uint32>& A, const TPair<uint32, uint32>& B) { return A.Key > B.Key; });
        static const TCHAR* Causes[] = {TEXT("?"), TEXT("debris weight"), TEXT("forces"), TEXT("slab under it"), TEXT("frame or blow")};
        Often = FString::Printf(TEXT("; %d nodes woke, the most often:"), By.Num());
        for (int32 K = 0; K < By.Num() && K < 8; ++K) {
            const uint32 N = By[K].Value;
            const auto& T = Tally[N];
            const Eigen::Vector3d X = Frame->position(N);
            const FVector& P = LastReportPos[int32(N)];
            const bool bHad = !P.IsZero();
            Often += FString::Printf(TEXT(" node %u %u times (last by %s%s), at (%.2f %.2f %.3f) moved (%.1f %.1f %.1f) mm, %.0f kg + %.0f kg debris, %d members%s%s;"),
                                     N, By[K].Key, Causes[FMath::Min<int32>(T.cause, 4)],
                                     T.cause == 2 ? *FString::Printf(TEXT(" %.2f m/s2"), T.acceleration) : TEXT(""), X.x(), X.y(), X.z(),
                                     bHad ? 1e3 * (X.x() - P.X) : 0.0, bHad ? 1e3 * (X.y() - P.Y) : 0.0, bHad ? 1e3 * (X.z() - P.Z) : 0.0,
                                     Frame->nodeMass(N), Frame->nodeAddedMass(N), Frame->nodeMemberCount(N),
                                     Frame->nodeSupported(N) ? TEXT(", supported") : TEXT(""), Frame->asleep(N) ? TEXT(", asleep") : TEXT(""));
        }
        for (int32 N = 0; N < int32(Tally.size()); ++N) {
            LastTally[N] = Tally[size_t(N)].count;
            const Eigen::Vector3d X = Frame->position(uint32(N));
            LastReportPos[N] = FVector(X.x(), X.y(), X.z());
        }
    }
    const uint32 Limit = Frame->stepLimitNode();
    const Eigen::Vector3d LX = Limit < Frame->nodeCount() ? Frame->position(Limit) : Eigen::Vector3d::Zero();
    const FString Step = Limit < Frame->nodeCount()
                             ? FString::Printf(TEXT("; step %.3f ms, set by node %u (%s) at (%.2f %.2f %.2f), %.0f kg + %.0f kg scaled, %d members; "
                                                    "%.0f kg scaled in all"),
                                               1e3 * Frame->stableStep(), Limit, Limit < uint32(Frame->model().nodes.size()) ? TEXT("a joint") : TEXT("a copy"),
                                               LX.x(), LX.y(), LX.z(), Frame->nodeMass(Limit), Frame->scaledMass(Limit),
                                               Frame->nodeMemberCount(Limit), Frame->scaledMassTotal())
                             : FString();
    // (tools/test_game.sh reads the fields up to "t of debris" by their order: add new ones at the end.)
    return FString::Printf(TEXT("%s: fastest node %.2f m/s, highest %.1f m%s, %.1f t of debris on %d nodes%s (woken by debris force %llu, "
                                "mass %llu, blows %llu; quiet broken %llu times, last node %u at %.4f m/s); %.1f s simulated, "
                                "%d of %d nodes asleep%s%s%s"),
                           *GetName(), Fastest, Highest, *Folded, DebrisMass / 1000.0, DebrisNodes.Num(),
                           Frame->atRest() ? TEXT(", at rest") : TEXT(""), WS.force, WS.mass, WS.impulse, WS.quietBroken,
                           WS.lastNode, WS.lastSpeed, Frame->time(), int32(Frame->sleepingNodes()), Live, *Wakes, *(Awake + Often), *Step) +
           (bRubble ? FString::Printf(TEXT("; on rubble: %d nodes, of %d boxes; woken %llu times by rubble going; %llu ")
                                          TEXT("contacts begun, %llu against a box frozen into the node (held there, ")
                                          TEXT("deepest %.0f mm), the strongest push %.1f times the node's weight"),
                                      int32(Frame->nodesOnRubble()), int32(Frame->rubbleCount()), WS.rubble,
                                      Frame->rubbleStats().starts, Frame->rubbleStats().overlapping,
                                      1e3 * Frame->rubbleStats().deepest, Frame->rubbleStats().pushed)
                    : FString());
}

FString ADestructBuilding::DescribeMember(int32 Member) const {
    if (!Frame || Member < 0 || Member >= NumMembers()) return FString();
    const Model& M = Frame->model();
    const dc::structure::Member& Mem = M.members[Member];
    const Section& S = M.sections[Mem.section];
    const Material& Mat = M.materials[Mem.material];
    const DynamicMemberState& St = Frame->member(static_cast<uint32>(Member));
    const double ZLow = FMath::Min(M.nodes[Mem.n0].pos.z(), M.nodes[Mem.n1].pos.z());
    const int32 Level = LevelOf(ZLow);
    const bool bUp = Upright(M, Mem);

    FString What;
    switch (Mem.role) {
        case MemberRole::Column: What = FString::Printf(TEXT("Column, storey %d"), Level + 1); break;
        case MemberRole::Beam:
            What = Mat.kind == MaterialKind::Timber ? FString::Printf(TEXT("Floor joists, floor %d"), Level)
                                                    : FString::Printf(TEXT("Floor beam, floor %d"), Level);
            break;
        case MemberRole::Wall:
            What = bUp ? FString::Printf(TEXT("Brick wall, storey %d"), Level + 1)
                       : FString::Printf(TEXT("Brick wall over the windows and floor, floor %d"), Level);
            break;
        case MemberRole::Brace: What = FString::Printf(TEXT("Wall anchor, floor %d"), Level); break;
        default: What = TEXT("Member"); break;
    }
    FString Shape;
    if (S.pieces > 1)
        Shape = FString::Printf(TEXT("%d joists %.0f x %.0f mm, %.0f mm apart"), S.pieces, S.width * 1e3, S.depth * 1e3,
                                S.pitch * 1e3);
    else switch (S.shape) {
        case SectionShape::I:
            Shape = FString::Printf(TEXT("I %.0f x %.0f mm (web %.1f, flanges %.1f)"), S.depth * 1e3, S.width * 1e3,
                                    S.web * 1e3, S.flange * 1e3);
            break;
        case SectionShape::Box:
            Shape = FString::Printf(TEXT("box %.0f x %.0f x %.1f mm"), S.depth * 1e3, S.width * 1e3, S.web * 1e3);
            break;
        default: Shape = FString::Printf(TEXT("%.0f x %.0f mm"), S.depth * 1e3, S.width * 1e3); break;
    }
    FString Grade;
    switch (Mat.kind) {
        case MaterialKind::Steel: Grade = FString::Printf(TEXT("steel, fy %.0f MPa"), Mat.fy / 1e6); break;
        case MaterialKind::ReinforcedConcrete: Grade = FString::Printf(TEXT("f'c %.0f MPa"), Mat.fc / 1e6); break;
        case MaterialKind::Masonry: Grade = FString::Printf(TEXT("brick in lime mortar, f'm %.1f MPa"), Mat.fc / 1e6); break;
        case MaterialKind::Timber: Grade = FString::Printf(TEXT("longleaf pine, %.0f MPa in bending"), Mat.fy / 1e6); break;
    }
    const double Mmax = FMath::Max(FMath::Max(FMath::Abs(St.my[0]), FMath::Abs(St.mz[0])),
                                   FMath::Max(FMath::Abs(St.my[1]), FMath::Abs(St.mz[1])));
    const double Hinge = FMath::Max(FMath::Sqrt(St.hinge[0].y * St.hinge[0].y + St.hinge[0].z * St.hinge[0].z),
                                    FMath::Sqrt(St.hinge[1].y * St.hinge[1].y + St.hinge[1].z * St.hinge[1].z));
    FString State;
    if (St.failed) State = TEXT("removed");
    else if (St.released[0] && St.released[1]) State = St.buckled ? TEXT("crushed, fallen free") : TEXT("fallen free");
    else if (St.released[0] || St.released[1])
        State = FString::Printf(TEXT("connection let go at one end (%s)"), ANSI_TO_TCHAR(toString(St.failure)));
    else if (St.buckled) State = TEXT("buckled, folding at 30 % of its buckling load");
    else if (St.hinge[0].yielding || St.hinge[1].yielding) State = FString::Printf(TEXT("yielding, hinge %.0f mrad"), Hinge * 1e3);
    else if (Hinge > 1e-4) State = FString::Printf(TEXT("bent, hinge %.0f mrad"), Hinge * 1e3);
    else State = TEXT("intact");
    return FString::Printf(TEXT("%s\n%s, %s\naxial %.0f kN %s, moment %.0f kN m, utilisation %.0f %%\nsection left %.0f %%, %s"),
                           *What, *Shape, *Grade, FMath::Abs(St.axial) / 1e3,
                           St.axial >= 0 ? TEXT("tension") : TEXT("compression"), Mmax / 1e3, St.utilisation * 100.0,
                           St.remaining * 100.0, *State);
}
