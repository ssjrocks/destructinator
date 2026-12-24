// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructBuilding.h"
#include "Physics/Blast.h"

#include "DcConvert.h"
#include "DestructCrane.h"
#include "DestructDebris.h"
#include "DestructFacade.h"
#include "DestructFront.h"
#include "DestructKit.h"
#include "DestructEffects.h"
#include "DestructFire.h"
#include "HAL/IConsoleManager.h"
#include "Map/BuildingRecord.h"
#include "Physics/DebrisWorld.h"
#include "Structure/ArchetypeDesigner.h"
#include "Structure/BlockDesigner.h"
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

// Per-instance data the kit's material reads (FKitLook, DestructKit.h): base colour (linear RGB), metallic, roughness,
// surface and its pattern's frame. M_Structure, drawn when the kit hasn't been made, reads the first five.
constexpr int32 kCustomFloats = kKitFloats;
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
// Inside a cut or a break: bare steel; concrete's paler broken face and aggregate; brick's paler body; clean wood.
constexpr FLook kFreshConcrete{0.45f, 0.44f, 0.41f, 0.f, 0.95f};
constexpr FLook kFreshBrick{0.42f, 0.14f, 0.08f, 0.f, 0.95f};
constexpr FLook kFreshTimber{0.55f, 0.36f, 0.16f, 0.f, 0.8f};

EDestructMaterial ToMaterial(MaterialKind K) {
    switch (K) {
        case MaterialKind::Steel: return EDestructMaterial::Steel;
        case MaterialKind::ReinforcedConcrete: return EDestructMaterial::Concrete;
        case MaterialKind::Masonry: return EDestructMaterial::Masonry;
        case MaterialKind::Timber: return EDestructMaterial::Timber;
    }
    return EDestructMaterial::Steel;
}

EKitSurface SurfaceOf(EDestructMaterial M) {
    switch (M) {
        case EDestructMaterial::Steel: return EKitSurface::Steel;
        case EDestructMaterial::Concrete: return EKitSurface::Concrete;
        case EDestructMaterial::Masonry: return EKitSurface::Brick;
        case EDestructMaterial::Timber: return EKitSurface::Wood;
    }
    return EKitSurface::Plain;
}

// A look in the kit's terms: colour and surface, the pattern's frame from Box (component space; DestructKit::SetFrame).
FKitLook KitLook(const FLook& L, EKitSurface Surface, const FTransform& Box) {
    FKitLook K;
    K.R = L.R, K.G = L.G, K.B = L.B, K.Metallic = L.Metallic, K.Roughness = L.Roughness;
    K.Surface = Surface;
    DestructKit::SetFrame(K, Box);
    return K;
}

FLook ColourOf(const FKitLook& K) { return {K.R, K.G, K.B, K.Metallic, K.Roughness}; }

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

    // The kit's box and material (docs/kit.md); the engine's cube and M_Structure until the kit is made.
    static ConstructorHelpers::FObjectFinder<UStaticMesh> CubeFinder(TEXT("/Engine/BasicShapes/Cube.Cube"));
    static ConstructorHelpers::FObjectFinder<UMaterialInterface> MaterialFinder(
        kStructureMaterialPath);
    static ConstructorHelpers::FObjectFinder<UMaterialInterface> FallbackFinder(
        TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
    Cube = CubeFinder.Object;
    StructureMaterial = MaterialFinder.Succeeded() ? MaterialFinder.Object : FallbackFinder.Object;
    if (DestructKit::IsMade()) {
        Cube = DestructKit::Mesh(EKitMesh::Box);
        StructureMaterial = DestructKit::Material();
    }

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
    NotchParts = Make(TEXT("NotchParts"));
    for (int32 K = 0; K < FDestructFacadeLayout::kNumMeshes; ++K) {
        UInstancedStaticMeshComponent* C = Make(*FString::Printf(TEXT("Facade%s"), DestructKit::MeshName(FDestructFacadeLayout::kMeshes[K])));
        if (DestructKit::IsMade()) C->SetStaticMesh(DestructKit::Mesh(FDestructFacadeLayout::kMeshes[K]));
        FacadeParts.Add(C);
    }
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
    if (PreparedFrame) {
        Frame = PreparedFrame;  // set up on the city's design thread (PrepareFrame)
        PreparedFrame.Reset();
    } else {
        Settle(*Frame);
    }
    CreateInstances();
}

void ADestructBuilding::Settle(DynamicFrame& F) {
    // Start from the static equilibrium under its own weight and floor loads, then let the small
    // difference between the static and dynamic load models settle.
    const SolveResult Static = solveStatic(F.model());
    if (Static.ok) F.startFromStatic(Static);
    F.advance(0.2);
    F.takeEvents();
}

DynamicSettings ADestructBuilding::FrameSettings() {
    DynamicSettings Settings;
    Settings.groundZ = 0.0;
    Settings.detachLoosePieces = true;  // loose members go on as Jolt debris
    if (const char* V = std::getenv("DC_ADDED_MASS_TIME")) Settings.addedMassTime = std::atof(V);  // diagnostics
    if (const char* V = std::getenv("DC_MASS_SCALING")) Settings.massScaling = std::atof(V);
    if (const char* V = std::getenv("DC_MASS_SCALING_BUDGET")) Settings.massScalingBudget = std::atof(V);
    return Settings;
}

TSharedPtr<DynamicFrame> ADestructBuilding::PrepareFrame(const dc::structure::ArchetypeBuilding& Design) {
    if (Design.model.members.empty()) return nullptr;
    TSharedPtr<DynamicFrame> F = MakeShared<DynamicFrame>(Design.model, FrameSettings());
    Settle(*F);
    return F;
}

bool ADestructBuilding::SetBuildingRecord(const dc::map::BuildingRecord& Record) {
    auto Building = MakeShared<dc::structure::ArchetypeBuilding>(dc::structure::designArchetype(Record));
    if (!SetArchetypeDesign(Building)) {
        UE_LOG(LogDestructBuilding, Warning, TEXT("Building record %u: no archetype structure: %s"), Record.id,
               UTF8_TO_TCHAR(Building->summary.c_str()));
        return false;
    }
    return true;
}

TSharedPtr<FDestructFacadeLayout> ADestructBuilding::PrepareFacade(const dc::structure::ArchetypeBuilding& Design, const DynamicFrame& Prepared,
                                                                   const TArray<DestructFront::FNear>& Near) {
    auto L = MakeShared<FDestructFacadeLayout>();
    const FBuildingFront Look = DestructFront::Of(Design.choice, Design.seed);
    // (Centre is zero for these: the model's own axes are the actor's.)
    L->LayOut({Prepared.model(), [&Prepared](uint32 N) { return ToUE(Prepared.position(N)); }, Look.Style, nullptr, nullptr, nullptr, &Design, &Look, &Near});
    return L;
}

bool ADestructBuilding::SetArchetypeDesign(TSharedPtr<dc::structure::ArchetypeBuilding> Design,
                                           TSharedPtr<DynamicFrame> Prepared, TSharedPtr<FDestructFacadeLayout> LaidOut) {
    if (!Design || Design->model.members.empty() || Design->designUtilisation <= 0) return false;
    ArchetypeDesign = Design;
    PreparedFrame = Prepared;
    PreparedFacade = LaidOut;
    Front = MakeShared<FBuildingFront>(DestructFront::Of(Design->choice, Design->seed));
    return true;
}

FTransform ADestructBuilding::ArchetypeTransform() const {
    if (!ArchetypeDesign) return FTransform::Identity;
    // Core frames are right-handed and UE's left-handed (ToUE flips y), so a counter-clockwise yaw is a negative UE yaw.
    return FTransform(FRotator(0.0, -FMath::RadiansToDegrees(ArchetypeDesign->yaw), 0.0), ToUE(ArchetypeDesign->origin));
}

bool ADestructBuilding::RunCommand(UWorld* World, const TArray<FString>& A) {
    if (!World || A.Num() == 0) return false;
    auto F = [&A](int32 I) { return FCString::Atod(*A[I]); };
    if (A[0] == TEXT("archetype") && (A.Num() == 9 || A.Num() == 10)) {
        // As the map builder will: a record, a deferred spawn, the design, then the actor finished where it stands.
        dc::map::BuildingRecord R;
        static uint32 NextId = 1;
        R.id = NextId++;
        const double Yaw = A.Num() == 10 ? FMath::DegreesToRadians(F(9)) : 0.0, C = FMath::Cos(Yaw), S = FMath::Sin(Yaw);
        for (const Eigen::Vector2d& P : {Eigen::Vector2d(0, 0), Eigen::Vector2d(F(3), 0), Eigen::Vector2d(F(3), F(4)), Eigen::Vector2d(0, F(4))})
            R.outer.emplace_back(F(1) + C * P.x() - S * P.y(), F(2) + S * P.x() + C * P.y());
        R.floors = FCString::Atoi(*A[5]);
        R.height = F(6);
        R.yearBuilt = FCString::Atoi(*A[7]);
        R.bldgClass = TCHAR_TO_UTF8(*A[8]);
        const double T0 = FPlatformTime::Seconds();
        ADestructBuilding* B = World->SpawnActorDeferred<ADestructBuilding>(ADestructBuilding::StaticClass(), FTransform::Identity);
        if (!B) return false;
        if (!B->SetBuildingRecord(R)) {
            B->Destroy();
            UE_LOG(LogDestructBuilding, Log, TEXT("DcScript: archetype %u: not designed"), R.id);
            return true;
        }
        const double DesignS = FPlatformTime::Seconds() - T0;
        B->FinishSpawning(B->ArchetypeTransform());
        UE_LOG(LogDestructBuilding, Log, TEXT("DcScript: archetype %u: designed in %.2f s: %s"), R.id, DesignS, *B->ArchetypeSummary());
        return true;
    }
    if (A[0] == TEXT("archetypeinfo")) {
        // Each one's state: members gone, the most any node has dropped from where it was designed, and rest.
        TArray<AActor*> All;
        UGameplayStatics::GetAllActorsOfClass(World, ADestructBuilding::StaticClass(), All);
        for (AActor* Actor : All) {
            const ADestructBuilding* B = Cast<ADestructBuilding>(Actor);
            if (!B || !B->ArchetypeDesign || !B->Frame) continue;
            const Model& M = B->ArchetypeDesign->model;
            int32 Gone = 0;
            for (int32 I = 0; I < B->NumMembers(); ++I) Gone += B->IsMemberGone(I) ? 1 : 0;
            double Drop = 0;
            const uint32 N = static_cast<uint32>(FMath::Min<std::size_t>(M.nodes.size(), B->Frame->nodeCount()));
            for (uint32 I = 0; I < N; ++I) Drop = FMath::Max(Drop, M.nodes[I].pos.z() - B->Frame->position(I).z());
            // Where it stands: the middle of its ground nodes' extent in its own frame (a rectangle's centre), in the
            // map's metres (x east, y north).
            Eigen::Vector2d Lo(1e30, 1e30), Hi(-1e30, -1e30);
            for (uint32 I = 0; I < N; ++I)
                if (M.nodes[I].pos.z() < 1e-6) Lo = Lo.cwiseMin(M.nodes[I].pos.head<2>()), Hi = Hi.cwiseMax(M.nodes[I].pos.head<2>());
            const Eigen::Vector2d Mid = 0.5 * (Lo + Hi);
            const FVector Base = B->Members->GetComponentTransform().TransformPosition(
                ToUE(Eigen::Vector3d(Mid.x(), Mid.y(), 0.0) - Eigen::Vector3d(B->Centre.X, B->Centre.Y, B->Centre.Z)));
            UE_LOG(LogDestructBuilding, Log,
                   TEXT("DcScript: archetype %s: %d members, %d gone, dropped %.3f m at most, %s, %.0f t, base centre at map (%.2f, %.2f) m; %s"),
                   *B->GetActorNameOrLabel(), B->NumMembers(), Gone, Drop, B->IsAtRest() ? TEXT("at rest") : TEXT("moving"),
                   B->TotalMassTonnes(), Base.X / 100.0, -Base.Y / 100.0, *B->ArchetypeSummary());
        }
        return true;
    }
    return false;
}

FString ADestructBuilding::ArchetypeSummary() const {
    return ArchetypeDesign ? FString(UTF8_TO_TCHAR(ArchetypeDesign->summary.c_str())) : FString();
}

void ADestructBuilding::Design() {
    Tower.Reset();
    WalkupDesign.Reset();
    BlockDesign.Reset();
    const Model* Designed = nullptr;
    if (ArchetypeDesign) {
        // Building-local metres from the grid's corner, where the actor stands (SetBuildingRecord).
        Centre = FVector::ZeroVector;
        Designed = &ArchetypeDesign->model;
    } else if (System == EDestructSystem::ConcreteBlock) {
        dc::structure::BlockSpec Spec;
        Spec.bays = BaysX;
        Spec.floors = Floors;
        BlockDesign = MakeShared<dc::structure::Block>(dc::structure::designBlock(Spec));
        Centre = FVector(Spec.bays * Spec.bay * 0.5, Spec.depth * 0.5, 0.0);
        Designed = &BlockDesign->model;
    } else if (System == EDestructSystem::BrickWalkup) {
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
    // A frame set up on another thread takes this one's place in BeginPlay.
    if (!PreparedFrame) Frame = MakeShared<DynamicFrame>(*Designed, FrameSettings());
}

FVector ADestructBuilding::NodeLocal(uint32 Node) const {
    return ToUE(Frame->position(Node) - Eigen::Vector3d(Centre.X, Centre.Y, Centre.Z));
}

FVector ADestructBuilding::ModelToWorld(const FVector& M) const {
    const FTransform& T = Members ? Members->GetComponentTransform() : GetActorTransform();
    return T.TransformPosition(ToUE(Eigen::Vector3d(M.X - Centre.X, M.Y - Centre.Y, M.Z - Centre.Z)));
}

FVector ADestructBuilding::WorldToModel(const FVector& W) const {
    const FTransform& T = Members ? Members->GetComponentTransform() : GetActorTransform();
    const Eigen::Vector3d M = dc::ue::ToCore(T.InverseTransformPosition(W));
    return FVector(M.x() + Centre.X, M.y() + Centre.Y, M.z() + Centre.Z);
}

FVector ADestructBuilding::MemberCentre(int32 Member) const {
    if (!Frame || Member < 0 || Member >= static_cast<int32>(Frame->memberCount())) return GetActorLocation();
    Eigen::Vector3d A, B;
    Eigen::Matrix3d Axes;
    Frame->memberFrame(static_cast<uint32>(Member), A, B, Axes);
    const Eigen::Vector3d C(Centre.X, Centre.Y, Centre.Z);
    return GetActorTransform().TransformPosition(ToUE(0.5 * (A + B) - C));
}

bool ADestructBuilding::MemberEnds(int32 Member, FVector& A, FVector& B, FVector& LocalY) const {
    if (!Frame || Member < 0 || Member >= static_cast<int32>(Frame->memberCount())) return false;
    Eigen::Vector3d EA, EB;
    Eigen::Matrix3d Axes;
    Frame->memberFrame(static_cast<uint32>(Member), EA, EB, Axes);
    const Eigen::Vector3d C(Centre.X, Centre.Y, Centre.Z);
    const FTransform& T = GetActorTransform();
    A = T.TransformPosition(ToUE(EA - C));
    B = T.TransformPosition(ToUE(EB - C));
    LocalY = T.TransformVectorNoScale(dc::ue::DirToUE(Axes.col(1))).GetSafeNormal();
    return true;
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
    // The bands are drawn across the wall at the floors: the piece of wall between them is what's left (the bands
    // in its own plane: a cross wall's end is not cut back by the deeper spandrels of the wall it meets).
    const double L = FVector::Dist(A, B);
    const bool bAlongX = FMath::Abs(Mem.upHint.x()) > FMath::Abs(Mem.upHint.y());
    auto Band = [&](uint32 N) { return bAlongX ? BandDepth[int32(N)].X : BandDepth[int32(N)].Y; };
    const double Cut0 = 50.0 * Band(Mem.n0), Cut1 = 50.0 * Band(Mem.n1);
    if (L < 1.0 || Cut0 + Cut1 > 0.9 * L) return;
    const FVector Dir = (B - A) / L;
    A += Dir * Cut0;
    B -= Dir * Cut1;
}

void ADestructBuilding::MemberTransforms(int32 Member, TArray<FTransform, TInlineAllocator<4>>& Out) const {
    Out.Reset();
    // A slab's own members (its strength in its plane, Member::panel) are the slab, which is drawn as itself.
    if (Frame->model().members[Member].panel >= 0) return;
    Eigen::Vector3d A, B;
    Eigen::Matrix3d Axes;
    Frame->memberFrame(static_cast<uint32>(Member), A, B, Axes);
    FVector UA, UB;
    DrawnEnds(Member, UA, UB);
    const FQuat Straight = dc::ue::AxesToUE(Axes);
    const Model& M = Frame->model();
    const Section& S = M.sections[M.members[Member].section];
    // (The outline's offset along the section's local y, taken over in core axes: Unreal's y is the core's mirrored.)
    const FVector Offset = dc::ue::DirToUE(Eigen::Vector3d(Axes.col(1) * S.offset)) * 100.0;
    // The section's plates from P0 to P1, turned from the straight member's axes to lie along that line.
    auto Piece = [&](const FVector& P0, const FVector& P1) {
        const FVector Mid = 0.5 * (P0 + P1) + Offset;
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
        BandDepth.Init(FVector2f::ZeroVector, static_cast<int32>(M.nodes.size()));
        for (const dc::structure::Member& Mem : M.members) {
            const Section& S = M.sections[Mem.section];
            if (Mem.role == MemberRole::Column) {
                const float W = static_cast<float>(FMath::Max(S.depth, S.width));
                for (const uint32 N : {Mem.n0, Mem.n1}) JointWidth[N] = FMath::Max(JointWidth[N], W);
            } else if (Mem.role == MemberRole::Wall) {
                // A slab ends at the wall's face; a band's depth is taken off the upright wall either side.
                const bool bUp = Upright(M, Mem);
                const Eigen::Vector3d Along = M.nodes[Mem.n1].pos - M.nodes[Mem.n0].pos;
                const bool bAlongX = FMath::Abs(Along.x()) > FMath::Abs(Along.y());
                for (const uint32 N : {Mem.n0, Mem.n1}) {
                    if (bUp) {
                        JointWidth[N] = FMath::Max(JointWidth[N], static_cast<float>(S.width));
                    } else {
                        float& D = bAlongX ? BandDepth[N].X : BandDepth[N].Y;
                        D = FMath::Max(D, static_cast<float>(S.depth));
                    }
                }
            }
        }
    }
    // The material reads each instance's colour from its custom data. Set it here as well as in the
    // constructor: a level saved while the class couldn't find the material would otherwise keep none.
    if (DestructKit::IsMade()) {
        StructureMaterial = DestructKit::Material();
        Cube = DestructKit::Mesh(EKitMesh::Box);
    } else if (!StructureMaterial || StructureMaterial->GetPathName() != kStructureMaterialPath) {
        if (UMaterialInterface* M = LoadObject<UMaterialInterface>(nullptr, kStructureMaterialPath)) StructureMaterial = M;
    }
    for (UInstancedStaticMeshComponent* C : {Members.Get(), Slabs.Get(), NotchParts.Get()}) {
        if (Cube && C->GetStaticMesh() != Cube) C->SetStaticMesh(Cube);
        C->SetMaterial(0, StructureMaterial);
    }
    Members->ClearInstances();
    Slabs->ClearInstances();
    NotchParts->ClearInstances();
    Notches.Reset();
    NotchFull.Reset();
    Members->SetNumCustomDataFloats(kCustomFloats);
    Slabs->SetNumCustomDataFloats(kCustomFloats);
    NotchParts->SetNumCustomDataFloats(kCustomFloats);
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
    InstanceLook.SetNum(All.Num());
    for (int32 K = 0; K < All.Num(); ++K) InstanceLook[K] = KitLook(FLook{}, MemberSurface(InstanceMember[K]), All[K]);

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
    const EDestructMaterial SM = ToMaterial(M.panelMaterial);
    for (int32 P = 0; P < NP; ++P) WriteLook(Slabs, P, KitLook(LookOf(SM), SurfaceOf(SM), SlabXf[P]));
    Slabs->MarkRenderStateDirty();
    bColoursDirty = true;
    UpdateColours();
    // The facade, on the frame as it now stands.
    Facades = MakeShared<FDestructFacade>(*this);
    Facades->Create(PreparedFacade);
    PreparedFacade.Reset();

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

void ADestructBuilding::EndPlay(const EEndPlayReason::Type Reason) {
    if (Reason == EEndPlayReason::Destroyed) RemoveSolids();
    Super::EndPlay(Reason);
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

void ADestructBuilding::DrawNotchPart(int32 Instance, const FTransform& T) {
    if (bDrawLate) LateNotchParts.Emplace(Instance, T);
    else NotchParts->UpdateInstanceTransform(Instance, T, false, false, true);
}

void ADestructBuilding::DrawLate() {
    for (const auto& [In, T] : LateMembers) Members->UpdateInstanceTransform(In, T, false, false, true);
    for (const auto& [P, T] : LateSlabs) Slabs->UpdateInstanceTransform(P, T, false, false, true);
    for (const auto& [In, T] : LateNotchParts) NotchParts->UpdateInstanceTransform(In, T, false, false, true);
    LateMembers.Reset();
    LateSlabs.Reset();
    LateNotchParts.Reset();
    if (Facades) Facades->DrawLate();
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
            if (const FNotch* N = Notches.Find(I); N && N->First != INDEX_NONE)
                for (int32 K = 0; K < 2 * MemberCount[I]; ++K) DrawNotchPart(N->First + K, kHidden);
            for (int32 K = 0; K < DrawnCount(I); ++K) {
                const int32 In = InstanceOf(I, K);
                NotchFull.Remove(In);
                DrawMember(In, kHidden);
                if (D) {
                    D->RemoveSolid(InstanceSolid[In]);
                    InstanceSolid[In] = INDEX_NONE;
                }
            }
            MemberHidden[I] = 1;
            if (Facades) Facades->MemberGone(I);  // the glass and cladding it carried come down
            continue;
        }
        const FVector3f A(NodeLocal(Frame->memberNode(I, 0))), B(NodeLocal(Frame->memberNode(I, 1)));
        if (!bAll && (A - SyncedEnds[2 * I]).SizeSquared() < MinMove2 && (B - SyncedEnds[2 * I + 1]).SizeSquared() < MinMove2 &&
            !(bNotchesDirty && Notches.Contains(I)))
            continue;
        MemberTransforms(I, X);
        if (X.Num() > MemberCount[I] && FoldFirst[I] == INDEX_NONE) {
            // Just folded: its second piece gets instances (and solids) of its own at the end.
            FoldFirst[I] = Members->GetInstanceCount();
            for (int32 K = MemberCount[I]; K < X.Num(); ++K) {
                const int32 In = Members->AddInstance(X[K], false);
                InstanceMember.Add(I);
                InstanceLook.Add(KitLook(FLook{}, MemberSurface(I), X[K]));
                if (InstanceSolid.Num()) InstanceSolid.Add(D ? D->AddSolid(X[K] * MW, this, In) : INDEX_NONE);
            }
            bColoursDirty = true;
        }
        const bool bNotched = Notches.Contains(I) && DrawNotched(I, X);
        for (int32 K = 0; K < FMath::Min(X.Num(), DrawnCount(I)); ++K) {
            if (!bNotched) DrawMember(InstanceOf(I, K), X[K]);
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
        FVector3f L(T.GetLocation());
        const DynamicFrame::PanelSag* Sag = Frame->panelSag(static_cast<std::size_t>(P));
        if (Sag && Sag->depth < 0.01) Sag = nullptr;
        if (Sag) L.Z -= static_cast<float>(Sag->depth * 100.0);
        if (!bAll && (L - SlabSynced[P]).SizeSquared() < MinMove2) continue;
        if (Sag) {
            FSlabHole& H = SlabHoles.FindOrAdd(P);
            H.Depth = Sag->depth, H.Speed = Sag->speed, H.Reach = Sag->reach, H.FreeEdges = Sag->freeEdges;
            AddStrips(P, T, H);
        }
        if (const FSlabHole* H = SlabHoles.Find(P); H && H->First != INDEX_NONE) {
            DrawStrips(P, T);
        } else {
            DrawSlab(P, T);
            if (D && SlabSolid.IsValidIndex(P)) D->MoveSolid(SlabSolid[P], T * SW);
        }
        SlabSynced[P] = L;
    }
    if (Facades) Facades->Sync(bAll);
    bDrawLate = false;
    bNotchesDirty = false;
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
        if (ADestructDebris* D = Debris(); D && SlabSolid[Panel] != INDEX_NONE) D->RemoveSolid(SlabSolid[Panel]);
        SlabSolid[Panel] = INDEX_NONE;
    }
    const FSlabHole* H = SlabHoles.Find(Panel);
    const bool bStrips = H && H->First != INDEX_NONE;
    if (bStrips) {
        ADestructDebris* D = Debris();
        for (int K = 0; K < 4; ++K) {
            const int32 In = H->First + K;
            DrawSlab(In, kHidden);
            int32& Solid = StripSolid[In - SlabShown.Num()];
            if (D && Solid != INDEX_NONE) D->RemoveSolid(Solid);
            Solid = INDEX_NONE;
        }
    }
    if (!bOk) return;
    if (bStrips) {
        // A holed panel falls as the strips that were left round its hole, one that sagged as its quarters.
        FVector Vel = FVector::ZeroVector;
        for (uint32 N : Frame->model().panels[Panel]) Vel += 0.25 * NodeVelocity(N);
        const FTransform& ToWorld = Slabs->GetComponentTransform();
        Vel = ToWorld.TransformVectorNoScale(Vel);
        const Model& M = Frame->model();
        FTransform Strips[4];
        if (H->Hole.bIsValid) {
            StripTransforms(T, H->Hole, Strips);
        } else {
            SagTransforms(Panel, T, *H, Strips);
            Vel.Z -= 50.0 * H->Speed;  // (a quarter's middle goes half as fast as the sag)
        }
        for (const FTransform& Piece : Strips) {
            if (Piece.Equals(kHidden)) continue;
            const FVector S = Piece.GetScale3D();
            const EDestructMaterial SM = ToMaterial(M.panelMaterial);
            SpawnDebris(Piece * ToWorld, S.X * S.Y * S.Z * (M.panelDensity > 0 ? M.panelDensity : kConcreteDensity), Vel,
                        KitLook(LookOf(SM), SurfaceOf(SM), Piece), EKitMesh::SlabEdge);
        }
        return;
    }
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
            // The kit's slab piece is broken along +X and +Y: turned so that its broken edges are the crack's.
            FTransform Piece(Q, T.GetLocation() + Off, FVector(PX, PY, S.Z));
            if (DX > 0 && DY > 0) Piece = DestructKit::HalfTurn(Piece, 2);
            else if (DX > 0) Piece = DestructKit::HalfTurn(Piece, 1);
            else if (DY > 0) Piece = DestructKit::HalfTurn(Piece, 0);
            const EDestructMaterial SM = ToMaterial(M.panelMaterial);
            SpawnDebris(Piece * ToWorld, Mass, Vel, KitLook(LookOf(SM), SurfaceOf(SM), Piece), EKitMesh::SlabEdge);
        }
}

int32 ADestructBuilding::HandleEvents() {
    int32 Pieces = 0;
    for (const DynamicEvent& Ev : Frame->takeEvents()) {
        ++EventCount;
        if (Frame->model().members[Ev.member].panel >= 0) continue;  // a slab's own: the slab falls as itself
        if (Ev.kind == DynamicEvent::Kind::Removed || Ev.kind == DynamicEvent::Kind::Detached) {
            SpawnMemberDebris(static_cast<int32>(Ev.member), Ev);
            ++Pieces;
        } else if (Ev.kind == DynamicEvent::Kind::Folded) {
            UE_LOG(LogDestructBuilding, Log, TEXT("%s: member %u folded by the wrecking ball, %.0f mm deep so far, %.0f %% along it"),
                   *GetName(), Ev.member, 1e3 * Frame->member(Ev.member).foldDepth, 100.0 * Frame->member(Ev.member).foldAt);
        }
    }
    return Pieces;
}

void ADestructBuilding::FlushCuts(const FVector& BreachAt, double BreachM, double ChargeKg, TArray<uint32>* Fragments) {
    if (!Frame) return;
    Breach = FBreach();
    if (BreachM > 0 && ChargeKg > 0) {
        Breach.At = Members->GetComponentTransform().InverseTransformPosition(BreachAt);
        Breach.RadiusCm = BreachM * 100.0;
        Breach.ChargeKg = ChargeKg;
        Breach.Fragments = Fragments;
    }
    HandleEvents();
    Breach = FBreach();
    bColoursDirty = true;
}

FLinearColor ADestructBuilding::MaterialColour(EDestructMaterial Material) {
    const FLook& L = LookOf(Material);
    return FLinearColor(L.R, L.G, L.B, 1.0f);
}

double ADestructBuilding::MemberDensity(int32 Member) const {
    const Model& M = Frame->model();
    const Section& S = M.sections[M.members[Member].section];
    return S.A > 0 ? S.massPerLength / S.A : 0.0;
}

double ADestructBuilding::MemberLength(int32 Member) const {
    const Model& M = Frame->model();
    const dc::structure::Member& Mem = M.members[Member];
    return (M.nodes[Mem.n1].pos - M.nodes[Mem.n0].pos).norm();
}

double ADestructBuilding::ApplyBlast(const FVector& WorldLocation, double KgTnt) {
    if (!Frame) return 0;
    const FTransform& ToWorld = Members->GetComponentTransform();
    const Eigen::Vector3d P =
        dc::ue::ToCore(ToWorld.InverseTransformPosition(WorldLocation)) + Eigen::Vector3d(Centre.X, Centre.Y, Centre.Z);
    if (Facades) Facades->ApplyBlast(WorldLocation, KgTnt);
    const double Impulse = Frame->applyBlast(P, KgTnt);
    UDestructFire::OnBlast(this, WorldLocation, KgTnt);  // the windows its overpressure breaks (docs/fire.md)
    return Impulse;
}

void ADestructBuilding::MembersNear(const FVector& WorldLocation, double RadiusM, TArray<TPair<int32, double>>& Out) const {
    Out.Reset();
    if (!Frame) return;
    const FTransform& ToWorld = Members->GetComponentTransform();
    const Eigen::Vector3d P =
        dc::ue::ToCore(ToWorld.InverseTransformPosition(WorldLocation)) + Eigen::Vector3d(Centre.X, Centre.Y, Centre.Z);
    std::vector<std::pair<uint32, double>> Near;
    Frame->membersNear(P, RadiusM, Near);
    for (const auto& [M, D] : Near) Out.Add({static_cast<int32>(M), D});
}

bool ADestructBuilding::SpawnBreached(const FTransform& Piece, double Kg, const FVector& Vel, EDestructMaterial Mat, int32 UpIdx,
                                      const FKitLook* Wall) {
    // The piece (component space, its scale its size in m) in cells of about 25 cm; those whose centre lies within
    // the breach fly out from the charge, the rest lie loose where they were (for the blast to push).
    if (Breach.RadiusCm <= 0) return false;
    const FVector Size = Piece.GetScale3D().GetAbs();
    const FVector Half = Size * 50.0;  // cm
    const FQuat Q = Piece.GetRotation();
    const FVector Local = Q.UnrotateVector(Breach.At - Piece.GetLocation());
    const FVector Nearest(FMath::Clamp(Local.X, -Half.X, Half.X), FMath::Clamp(Local.Y, -Half.Y, Half.Y),
                          FMath::Clamp(Local.Z, -Half.Z, Half.Z));
    if (FVector::Dist(Nearest, Local) > Breach.RadiusCm) return false;
    const int32 NX = FMath::Max(1, FMath::RoundToInt(Size.X / 0.25)), NY = FMath::Max(1, FMath::RoundToInt(Size.Y / 0.25)),
                NZ = FMath::Max(1, FMath::RoundToInt(Size.Z / 0.25));
    const FVector Cell(Size.X / NX, Size.Y / NY, Size.Z / NZ);
    const double CellKg = Kg / (NX * NY * NZ);
    const FTransform& ToWorld = Members->GetComponentTransform();
    for (int32 I = 0; I < NX; ++I)
        for (int32 J = 0; J < NY; ++J)
            for (int32 K = 0; K < NZ; ++K) {
                const FVector C = FVector((I + 0.5) * Cell.X, (J + 0.5) * Cell.Y, (K + 0.5) * Cell.Z) * 100.0 - Half;
                const FVector Off = C - Local;
                const bool bOut = Off.Size() <= Breach.RadiusCm;
                FVector V = Vel, Spin = FVector::ZeroVector;
                if (bOut) {
                    // Out along the line from the charge, as fast as its share of the charge's push makes it, tumbling
                    // (a hash of the cell, so a run repeats).
                    const uint32 H = HashCombine(GetTypeHash(I * 7919 + J * 104729 + K), GetTypeHash(Piece.GetLocation()));
                    const Eigen::Vector3d HalfCell(0.5 * Cell.X, 0.5 * Cell.Y, 0.5 * Cell.Z);
                    const Eigen::Vector3d Toward(Off.X / 100.0, Off.Y / 100.0, Off.Z / 100.0);
                    const double Area = dc::physics::boxFacingArea(HalfCell, Eigen::Quaterniond::Identity(), Toward);
                    const double Speed = dc::physics::breachFragmentSpeed(Breach.ChargeKg, Toward.norm(), Area, CellKg);
                    const FVector Dir = ToWorld.TransformVectorNoScale(Q.RotateVector(Off.GetSafeNormal(1e-3, FVector::UpVector)));
                    V = Vel + Dir.GetSafeNormal() * Speed * 100.0;
                    Spin = FVector(double(H % 13) - 6.0, double((H / 13) % 13) - 6.0, double((H / 169) % 13) - 6.0);
                }
                const FTransform Frag(Q, Piece.GetLocation() + Q.RotateVector(C), Cell);
                // Brickwork comes away as a few bricks still bedded together, concrete as broken lumps.
                const bool bBrick = Mat == EDestructMaterial::Masonry;
                const FTransform Drawn = bBrick ? DestructKit::WithUpAxis(Frag, UpIdx) : Frag;
                const int32 Slot = SpawnDebris(Drawn * ToWorld, CellKg, V, KitLook(Wall ? ColourOf(*Wall) : LookOf(Mat), Wall ? Wall->Surface : SurfaceOf(Mat), Drawn),
                                               bBrick ? EKitMesh::BrickFew : EKitMesh::Chunk, Spin);
                if (bOut && Slot != INDEX_NONE && Breach.Fragments) Breach.Fragments->Add(static_cast<uint32>(Slot));
            }
    return true;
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
    const FVector Mid = 0.5 * (UA + UB) + dc::ue::DirToUE(Eigen::Vector3d(Axes.col(1) * S.offset)) * 100.0;
    if (Mat == EDestructMaterial::Masonry) {
        // Each piece moves as its part of the wall did (the ends' speeds, shared out along it). Its courses run across
        // the member's axis in a pier, along it in a band (whose depth, local y, is its height).
        const int32 Up = Upright(M, Mem) ? 0 : 1;
        const int32 NL = FMath::Max(1, FMath::RoundToInt(L / 0.8)), ND = FMath::Max(1, FMath::RoundToInt(S.depth / 0.8));
        const double PL = L / NL, PD = S.depth / ND;
        const FKitLook* Wall = OuterWall(Member);
        for (int32 I = 0; I < NL; ++I) {
            const double T = (I + 0.5) / NL;
            const FVector V = ToWorld.TransformVectorNoScale(FMath::Lerp(VA, VB, T));
            for (int32 J = 0; J < ND; ++J) {
                const FVector Off = Q.RotateVector(FVector((T - 0.5) * L * 100.0, ((J + 0.5) / ND - 0.5) * S.depth * 100.0, 0));
                const FTransform Piece(Q, Mid + Off, FVector(PL, PD, S.width));
                if (SpawnBreached(Piece, Kg / (NL * ND), V, Mat, Up, Wall)) continue;
                // Bricks still bedded together, with their courses level as the wall was built.
                const FTransform Drawn = DestructKit::WithUpAxis(Piece, Up);
                SpawnDebris(Drawn * ToWorld, Kg / (NL * ND), V,
                            KitLook(Wall ? ColourOf(*Wall) : LookOf(Mat), Wall ? Wall->Surface : EKitSurface::Brick, Drawn), EKitMesh::BrickCluster);
            }
        }
        return;
    }
    if (Mat == EDestructMaterial::Concrete && !bWhole && Breach.RadiusCm > 0) {
        // Blown: in lengths of about 0.8 m, those the breach reaches broken up and thrown.
        const int32 NL = FMath::Max(1, FMath::RoundToInt(L / 0.8));
        const double PieceKg = S.massPerLength * L / NL;
        for (int32 I = 0; I < NL; ++I) {
            const FTransform Piece(Q, Mid + Q.RotateVector(FVector(((I + 0.5) / NL - 0.5) * L * 100.0, 0, 0)),
                                   FVector(L / NL, S.depth, S.width));
            if (SpawnBreached(Piece, PieceKg, Vel, Mat)) continue;
            // Broken off at both ends: one end shown broken with its bars, which one by the piece's place.
            const FTransform Drawn = I % 2 ? DestructKit::HalfTurn(Piece, 2) : Piece;
            SpawnDebris(Drawn * ToWorld, PieceKg, Vel, KitLook(LookOf(Mat), SurfaceOf(Mat), Drawn), EKitMesh::ConcreteEnd);
        }
        return;
    }
    // What a broken end looks like: torn steel (an I or a box), concrete broken round its bars, splintered timber.
    const EKitMesh Shape = Mat == EDestructMaterial::Steel ? (S.shape == SectionShape::I     ? EKitMesh::SteelI
                                                              : S.shape == SectionShape::Box ? EKitMesh::SteelBox
                                                                                             : EKitMesh::Box)
                           : Mat == EDestructMaterial::Concrete ? EKitMesh::ConcreteEnd
                           : Mat == EDestructMaterial::Timber   ? EKitMesh::TimberEnd
                                                                : EKitMesh::Box;
    const FLook& ML = LookOf(Mat);
    const EKitSurface MS = MemberSurface(Member);
    // Joists side by side go as separate pieces.
    const int32 NP = FMath::Max(1, S.pieces);
    const double PieceKg = (Mat == EDestructMaterial::Timber ? Kg : S.massPerLength * L) / NP;
    for (int32 K = 0; K < NP; ++K) {
        const FVector Side = NP > 1 ? Q.RotateVector(FVector(0, 0, (K - 0.5 * (NP - 1)) * S.pitch * 100.0)) : FVector::ZeroVector;
        if (bWhole) {
            // Spin across its length from the ends' velocities (v = w x r), in the same axes as the positions.
            const FVector Along = UB - UA;
            const FVector Spin = ToWorld.TransformVectorNoScale(FVector::CrossProduct(Along, VB - VA) / Along.SizeSquared());
            const FTransform Piece(Q, Mid + Side, FVector(L, S.depth, S.width));
            SpawnDebris(Piece * ToWorld, PieceKg, Vel, KitLook(ML, MS, Piece), Shape, Spin);
            continue;
        }
        const FVector Off = Q.RotateVector(FVector(L * 25.0, 0, 0));
        for (int Dir : {-1, 1}) {
            // The kit's broken ends are at local +X: the half beyond the cut is turned to show its end at the cut.
            const FTransform Piece(Q, Mid + Side + Dir * Off, FVector(0.5 * L, S.depth, S.width));
            const FTransform Drawn = Dir > 0 ? DestructKit::HalfTurn(Piece, 2) : Piece;
            SpawnDebris(Drawn * ToWorld, 0.5 * PieceKg, Vel, KitLook(ML, MS, Drawn), Shape);
        }
    }
}

int32 ADestructBuilding::SpawnDebris(const FTransform& World, double MassKg, const FVector& Velocity,
                                     EDestructMaterial Material, const FVector& Spin) {
    return SpawnDebris(World, MassKg, Velocity, KitLook(LookOf(Material), SurfaceOf(Material), World), EKitMesh::Box, Spin);
}

int32 ADestructBuilding::SpawnDebris(const FTransform& World, double MassKg, const FVector& Velocity, const FKitLook& Look,
                                     EKitMesh Shape, const FVector& Spin) {
    ADestructDebris* D = Debris();
    if (!D) return INDEX_NONE;
    // Nothing in a building falls faster than about 30 m/s (a fall from its roof); a piece made faster had it from the
    // frame's nodes.
    if (Velocity.Size() > 2500.0) {
        const FVector P = World.GetLocation() / 100.0, S = World.GetScale3D(), V = Velocity / 100.0;
        UE_LOG(LogDestructBuilding, Warning,
               TEXT("%s: a debris piece made moving %.1f m/s (%.1f, %.1f, %.1f) at (%.2f, %.2f, %.2f) m, %.2f x %.2f x %.2f m, %.0f kg"),
               *GetName(), V.Size(), V.X, V.Y, V.Z, P.X, P.Y, P.Z, S.X, S.Y, S.Z, MassKg);
    }
    if (ADestructEffects* FX = ADestructEffects::Get(GetWorld()))  // dust and grit off the fracture
        FX->Broke(World.GetLocation(), Velocity, MassKg, FLinearColor(Look.R, Look.G, Look.B), DestructKit::IsBrittle(Look.Surface),
                  100.f * float(World.GetScale3D().GetMax()));
    float Data[kCustomFloats];
    Look.Write(Data);
    return D->AddPiece(World, MassKg, Velocity, MakeArrayView(Data, kCustomFloats), Spin, static_cast<int32>(Shape));
}

void ADestructBuilding::SpawnDebrisLater(const FTransform& World, double MassKg, const FVector& Velocity, const FKitLook& Look,
                                         EKitMesh Shape, const FVector& Spin, float LifeS) {
    if (ADestructDebris* D = Debris()) {
        // Cladding breaking off puffs dust as members do; glass and metal frames don't.
        if (DestructKit::IsBrittle(Look.Surface))
            if (ADestructEffects* FX = ADestructEffects::Get(GetWorld()))
                FX->Broke(World.GetLocation(), Velocity, MassKg, FLinearColor(Look.R, Look.G, Look.B), true,
                          100.f * float(World.GetScale3D().GetMax()));
        float Data[kCustomFloats];
        Look.Write(Data);
        D->AddPieceLater(World, MassKg, Velocity, MakeArrayView(Data, kCustomFloats), Spin, static_cast<int32>(Shape), LifeS);
    }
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
            const int32 Panel = PanelOfInstance(-1 - L.Tag);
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
    for (const auto& [N, J] : Blows) Frame->applyLandingBlow(N, J);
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

void ADestructBuilding::DropTestDebris(int32 N, const FVector& Where, double PieceKg) {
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
        SpawnDebris(FTransform(R, P, FVector(1.5, 0.3, 0.3)), PieceKg, FVector::ZeroVector, EDestructMaterial::Steel);
    }
}

void ADestructBuilding::UpdateColours() {
    if (!Frame) return;
    bColoursDirty = false;
    ColourTimer = 0;
    for (int32 I = 0; I < MemberFirst.Num(); ++I) {
        float Data[kCustomFloats];
        MemberLook(I, false, Data);
        for (int32 K = 0; K < DrawnCount(I); ++K) {
            const int32 In = InstanceOf(I, K);
            WriteLook(Members, In, WithColour(InstanceLook.IsValidIndex(In) ? InstanceLook[In] : FKitLook(), Data));
        }
    }
    bNotchesDirty |= Notches.Num() > 0;  // (their parts take the same colours)
    // (Sent as instance changes, without making the render state again: see SyncInstances.)
}

void ADestructBuilding::MemberLook(int32 I, bool bFresh, float* Out) const {
    const Model& M = Frame->model();
    const DynamicMemberState& St = Frame->member(static_cast<uint32>(I));
    const EDestructMaterial Mat = ToMaterial(M.materials[M.members[I].material].kind);
    FLook L;
    if (bShowUtilisation) L = UtilisationLook(St);
    else if (bFresh) L = Mat == EDestructMaterial::Steel ? kCutSteel : Mat == EDestructMaterial::Concrete ? kFreshConcrete
                         : Mat == EDestructMaterial::Masonry ? kFreshBrick : kFreshTimber;
    else if (const FKitLook* Wall = OuterWall(I)) L = ColourOf(*Wall);
    else L = Mat == EDestructMaterial::Steel ? Lerp(kSteel, kCutSteel, static_cast<float>(1.0 - St.remaining)) : LookOf(Mat);
    Out[0] = L.R, Out[1] = L.G, Out[2] = L.B, Out[3] = L.Metallic, Out[4] = L.Roughness;
    Out[5] = bShowUtilisation ? 0.f : -1.f;  // (WithColour: a plain surface, or the instance's own)
}

FKitLook ADestructBuilding::WithColour(const FKitLook& Frame, const float* Colour) {
    FKitLook K = Frame;
    K.R = Colour[0], K.G = Colour[1], K.B = Colour[2], K.Metallic = Colour[3], K.Roughness = Colour[4];
    if (Colour[5] >= 0.f) K.Surface = static_cast<EKitSurface>(FMath::RoundToInt(Colour[5]));
    return K;
}

void ADestructBuilding::WriteLook(UInstancedStaticMeshComponent* C, int32 Instance, const FKitLook& Look) const {
    float Data[kCustomFloats];
    Look.Write(Data);
    C->SetCustomData(Instance, MakeArrayView(Data, kCustomFloats), false);
}

EKitSurface ADestructBuilding::MemberSurface(int32 Member) const {
    const Model& M = Frame->model();
    // A block of flats' front and back walls are precast panels of exposed aggregate (docs/kit.md).
    if (BlockDesign && BlockDesign->facade.size() > size_t(Member) && BlockDesign->facade[Member] &&
        FacadeStyle() == EDestructFacade::Precast1970s)
        return EKitSurface::Precast;
    if (const FKitLook* Wall = OuterWall(Member)) return Wall->Surface;
    return SurfaceOf(ToMaterial(M.materials[M.members[Member].material].kind));
}

EDestructFacade ADestructBuilding::FacadeStyle() const {
    if (Facade != EDestructFacade::Auto) return Facade;
    if (Front) return Front->Style;
    switch (System) {
        case EDestructSystem::BrickWalkup: return EDestructFacade::Tenement1900;
        case EDestructSystem::SteelFrame: return Floors >= 20 ? EDestructFacade::Masonry1930s : EDestructFacade::CurtainWall1960s;
        case EDestructSystem::ConcreteFrame: return EDestructFacade::GlassModern;
        case EDestructSystem::ConcreteBlock: return EDestructFacade::Precast1970s;
    }
    return EDestructFacade::None;
}

int32 ADestructBuilding::NumFacadeParts() const { return Facades ? Facades->Standing() : 0; }

FString ADestructBuilding::DescribeFacade() const {
    if (!Facades || Facades->NumPanels() == 0) return TEXT("no facade");
    return FString::Printf(TEXT("facade %s: %d panels, %d without glass, %d gone; %d of %d parts"),
                           *StaticEnum<EDestructFacade>()->GetNameStringByValue(int64(FacadeStyle())), Facades->NumPanels(),
                           Facades->PanelsWithoutGlass(), Facades->PanelsGone(), Facades->Standing(), Facades->NumParts());
}

const FKitLook* ADestructBuilding::OuterWall(int32 Member) const {
    if (!Front || !ArchetypeDesign || Facade == EDestructFacade::None || ArchetypeDesign->choice.archetype != dc::structure::Archetype::BrickJoist) return nullptr;
    const auto& Parts = ArchetypeDesign->parts;
    if (Member < 0 || size_t(Member) >= Parts.size() || Parts[Member] != dc::structure::ArchetypeBuilding::Part::Facade) return nullptr;
    return &DestructFront::WallLook(Front->Wall);
}

void ADestructBuilding::MarkDamage(int32 Member, const FVector& WorldPoint, const FVector& WorldNormal, float WidthCm) {
    if (!Frame || Member < 0 || Member >= NumMembers() || Frame->member(static_cast<uint32>(Member)).failed) return;
    if (FNotch* Has = Notches.Find(Member)) {
        Has->WidthCm = FMath::Max(Has->WidthCm, WidthCm);
        bNotchesDirty = true;
        return;
    }
    TArray<FTransform, TInlineAllocator<4>> X;
    MemberTransforms(Member, X);
    if (X.Num() != MemberCount[Member]) return;  // folded: drawn whole
    // Where along the member's drawn length the point is, and the worked face's direction in the member's axes.
    const FTransform& ToWorld = Members->GetComponentTransform();
    const FVector P = ToWorld.InverseTransformPosition(WorldPoint);
    const FVector Nrm = ToWorld.InverseTransformVectorNoScale(WorldNormal).GetSafeNormal();
    FVector Mid = FVector::ZeroVector;
    for (const FTransform& T : X) Mid += T.GetLocation() / X.Num();
    const FQuat Q = X[0].GetRotation();
    const double L = 100.0 * X[0].GetScale3D().X;
    FNotch N;
    N.T = static_cast<float>(FMath::Clamp(FVector::DotProduct(P - Mid, Q.GetAxisX()) / FMath::Max(L, 1.0) + 0.5, 0.0, 1.0));
    const FVector Side = Q.UnrotateVector(Nrm);
    N.Side = FVector3f(0.f, static_cast<float>(Side.Y), static_cast<float>(Side.Z)).GetSafeNormal(1e-4f, FVector3f(0, 1, 0));
    N.WidthCm = WidthCm;
    Notches.Add(Member, N);
    bNotchesDirty = true;
    UE_LOG(LogDestructBuilding, Log, TEXT("%s: member %d notched %.0f %% along it, worked from (%.2f %.2f) across it, %.1f cm wide"),
           *GetName(), Member, 100.0 * N.T, N.Side.Y, N.Side.Z, WidthCm);
}

bool ADestructBuilding::DrawNotched(int32 I, const TArray<FTransform, TInlineAllocator<4>>& X) {
    FNotch& N = Notches[I];
    const int32 NP = MemberCount[I];
    if (N.First == INDEX_NONE) {
        N.First = NotchParts->GetInstanceCount();
        TArray<FTransform> Init;
        Init.Init(kHidden, 2 * NP);
        NotchParts->AddInstances(Init, false, false, false);
    }
    const DynamicMemberState& St = Frame->member(static_cast<uint32>(I));
    const double Cut = FMath::Clamp(1.0 - St.remaining, 0.0, 1.0);
    if (St.failed || X.Num() != NP || Cut <= 1e-4) {
        // Gone, folded (drawn whole, in two pieces), or nothing taken yet: no notch to show.
        for (int32 K = 0; K < 2 * NP; ++K) DrawNotchPart(N.First + K, kHidden);
        for (int32 K = 0; K < NP; ++K) NotchFull.Remove(InstanceOf(I, K));
        return false;
    }
    // The section's middle, the axis across it the cut goes along (the one the worked face looks along), and the
    // plane the cut has reached: the whole section's depth that way, taken in from the worked face by the share
    // of the section gone.
    FVector Mid = FVector::ZeroVector;
    for (const FTransform& T : X) Mid += T.GetLocation() / NP;
    const FQuat Q = X[0].GetRotation();
    const int32 Axis = FMath::Abs(N.Side.Y) >= FMath::Abs(N.Side.Z) ? 1 : 2;
    const double Sign = (Axis == 1 ? N.Side.Y : N.Side.Z) >= 0.f ? 1.0 : -1.0;
    const FVector AxisDir = Axis == 1 ? Q.GetAxisY() : Q.GetAxisZ();
    double Half = 0;
    for (const FTransform& T : X)
        Half = FMath::Max(Half, FMath::Abs(FVector::DotProduct(T.GetLocation() - Mid, AxisDir)) + 50.0 * T.GetScale3D()[Axis]);
    const double Plane = Sign * (Half - Cut * 2.0 * Half);
    float Look[kCustomFloats], Fresh[kCustomFloats];  // (colours: MemberLook)
    MemberLook(I, false, Look);
    MemberLook(I, true, Fresh);
    for (int32 K = 0; K < NP; ++K) {
        const FTransform& T = X[K];
        const FVector S = T.GetScale3D();
        const FQuat R = T.GetRotation();
        const double L = 100.0 * S.X;
        const double At = (N.T - 0.5) * L, H = FMath::Min(0.5 * N.WidthCm, 0.45 * L);
        const double N0 = FMath::Max(At - H, -0.5 * L), N1 = FMath::Min(At + H, 0.5 * L);  // the notch, within the piece
        // A length of the piece from X0 to X1 (cm along it from its middle), its section scaled as given.
        auto Length = [&](double X0, double X1, const FVector& Shift, const FVector& Section) {
            if (X1 - X0 < 0.1) return kHidden;
            return FTransform(R, T.GetLocation() + R.RotateVector(FVector(0.5 * (X0 + X1), 0, 0)) + Shift,
                              FVector((X1 - X0) / 100.0, Section.Y, Section.Z));
        };
        const FTransform Before = Length(-0.5 * L, N0, FVector::ZeroVector, S);
        const FTransform After = Length(N1, 0.5 * L, FVector::ZeroVector, S);
        // In the notch, what of this plate lies on the far side of the cut's plane.
        const double Off = FVector::DotProduct(T.GetLocation() - Mid, AxisDir), E = 100.0 * S[Axis];
        double Lo = Off - 0.5 * E, Hi = Off + 0.5 * E;
        if (Sign > 0) Hi = FMath::Min(Hi, Plane);
        else Lo = FMath::Max(Lo, Plane);
        FTransform Neck = kHidden;
        if (Hi - Lo > 0.1) {
            FVector Section = S;
            Section[Axis] = (Hi - Lo) / 100.0;
            Neck = Length(N0, N1, AxisDir * (0.5 * (Lo + Hi) - Off), Section);
        }
        const int32 In = InstanceOf(I, K);
        DrawMember(In, Before);
        NotchFull.Add(In, T);
        DrawNotchPart(N.First + 2 * K, After);
        DrawNotchPart(N.First + 2 * K + 1, Neck);
        // The parts carry on the piece's pattern: the frame it was built with, moved to where each part starts.
        const FKitLook Built = InstanceLook.IsValidIndex(In) ? InstanceLook[In] : FKitLook();
        FKitLook AfterLook = WithColour(Built, Look), NeckLook = WithColour(Built, Fresh);
        DestructKit::Shift(AfterLook, 0, static_cast<float>((N1 + 0.5 * L) / 100.0));
        DestructKit::Shift(NeckLook, 0, static_cast<float>((N0 + 0.5 * L) / 100.0));
        DestructKit::Shift(NeckLook, Axis, static_cast<float>((Lo - (Off - 0.5 * E)) / 100.0));
        WriteLook(NotchParts, N.First + 2 * K, AfterLook);
        WriteLook(NotchParts, N.First + 2 * K + 1, NeckLook);
    }
    return true;
}

void ADestructBuilding::RedrawNotches() {
    TArray<FTransform, TInlineAllocator<4>> X;
    for (const auto& [I, N] : Notches) {
        if (MemberHidden[I]) continue;
        MemberTransforms(I, X);
        if (!DrawNotched(I, X))
            for (int32 K = 0; K < FMath::Min(X.Num(), DrawnCount(I)); ++K) DrawMember(InstanceOf(I, K), X[K]);
    }
    bNotchesDirty = false;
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
    if (Facades) Facades->Tick();  // panes a blast's wave reaches now, and breaks last frame had no debris left for
    ColourTimer += DeltaSeconds;
    const double TC = FPlatformTime::Seconds();
    if (bColoursDirty || (bShowUtilisation && ColourTimer > 0.1)) UpdateColours();
    if (bNotchesDirty) RedrawNotches();  // (moving ones are drawn again in SyncInstances too)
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
    const int32 Pieces = HandleEvents();
    if (ADestructEffects* FX = ADestructEffects::Get(GetWorld())) FX->BuildingStepped(*this);  // dust of its blows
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

int32 ADestructBuilding::PanelOfInstance(int32 Instance) const {
    const int32 NP = SlabShown.Num();
    if (Instance < 0) return INDEX_NONE;
    if (Instance < NP) return Instance;
    return StripPanel.IsValidIndex(Instance - NP) ? StripPanel[Instance - NP] : INDEX_NONE;
}

int32 ADestructBuilding::SlabFromHit(const FHitResult& Hit) const {
    if (Hit.GetComponent() != Slabs) return INDEX_NONE;
    const int32 P = PanelOfInstance(Hit.Item);
    return P != INDEX_NONE && SlabShown[P] ? P : INDEX_NONE;
}

EDestructMaterial ADestructBuilding::SlabMaterial() const {
    return Frame ? ToMaterial(Frame->model().panelMaterial) : EDestructMaterial::Concrete;
}

double ADestructBuilding::SlabThickness() const { return Frame ? Frame->model().panelThickness : 0.0; }

void ADestructBuilding::StripTransforms(const FTransform& T, const FBox2D& H, FTransform Out[4]) const {
    // In front of the hole and behind it the panel's full width, beside it as long as the hole.
    const FVector S = T.GetScale3D();
    const double HX = 0.5 * S.X, HY = 0.5 * S.Y;
    const FBox2D Parts[4] = {FBox2D(FVector2D(-HX, -HY), FVector2D(HX, H.Min.Y)), FBox2D(FVector2D(-HX, H.Max.Y), FVector2D(HX, HY)),
                             FBox2D(FVector2D(-HX, H.Min.Y), FVector2D(H.Min.X, H.Max.Y)),
                             FBox2D(FVector2D(H.Max.X, H.Min.Y), FVector2D(HX, H.Max.Y))};
    for (int K = 0; K < 4; ++K) {
        const FVector2D C = Parts[K].GetCenter(), E = Parts[K].GetSize();
        Out[K] = E.X < 0.01 || E.Y < 0.01
                     ? kHidden
                     : FTransform(T.GetRotation(), T.GetLocation() + T.GetRotation().RotateVector(FVector(C.X, C.Y, 0.0) * 100.0),
                                  FVector(E.X, E.Y, S.Z));
    }
}

void ADestructBuilding::SagTransforms(int32 Panel, const FTransform& T, const FSlabHole& Sag, FTransform Out[4]) const {
    // Flat plates from the two edges it hangs from to its lowest line, halfway between them, as the frame has it. With its
    // far edge still held, it hangs less toward that: each half is cut in two there too, each at its own middle's depth.
    const FVector S = T.GetScale3D();
    const bool bAlongX = (Sag.FreeEdges & 5) != 0;  // it spans along the panel's X, free along an edge at its -Y or +Y
    const double Half = 0.5 * (bAlongX ? S.X : S.Y), Across = bAlongX ? S.Y : S.X;
    // The free edge's side: edge 1 is at +X, 3 at -X, 2 on the side of corner 3 and 0 opposite (Unreal's axes mirror the
    // frame's, so that can be either way along the transform's Y).
    const auto& Corner = Frame->model().panels[Panel];
    const double Up = FVector::DotProduct(T.GetRotation().GetAxisY(), NodeLocal(Corner[3]) - NodeLocal(Corner[0])) < 0 ? -1.0 : 1.0;
    const double Free = bAlongX ? ((Sag.FreeEdges & 1) ? -Up : Up) : ((Sag.FreeEdges & 8) ? -1.0 : 1.0);
    for (int K = 0; K < 4; ++K) {
        const double Side = (K & 1) ? 1.0 : -1.0, Near = (K & 2) ? 1.0 : -1.0;  // which half; its free side or the far one
        const double FromFar = (0.5 + 0.25 * Near) * Across;
        const double Down = Sag.Depth * (Sag.Reach > 0 ? FMath::Min(1.0, FromFar / Sag.Reach) : 1.0);
        const double Off = 0.25 * Near * Free * Across;
        const FVector Rise(0, 0, Side * Down), Mid(0, 0, -0.5 * Down);
        FQuat Q;
        FVector At, Size;
        if (bAlongX) {
            Q = FRotationMatrix::MakeFromXY(FVector(Half, 0, 0) + Rise, FVector::YAxisVector).ToQuat();
            At = FVector(0.5 * Side * Half, Off, 0) + Mid;
            Size = FVector(FMath::Sqrt(Half * Half + Down * Down), 0.5 * Across, S.Z);
        } else {
            Q = FRotationMatrix::MakeFromYX(FVector(0, Half, 0) + Rise, FVector::XAxisVector).ToQuat();
            At = FVector(Off, 0.5 * Side * Half, 0) + Mid;
            Size = FVector(0.5 * Across, FMath::Sqrt(Half * Half + Down * Down), S.Z);
        }
        Out[K] = FTransform(T.GetRotation() * Q, T.GetLocation() + T.GetRotation().RotateVector(At * 100.0), Size);
    }
}

void ADestructBuilding::AddStrips(int32 Panel, const FTransform& T, FSlabHole& H) {
    if (H.First != INDEX_NONE) return;
    H.First = Slabs->GetInstanceCount();
    TArray<FTransform> Hidden;
    Hidden.Init(kHidden, 4);
    Slabs->AddInstances(Hidden, false, false, false);
    const EDestructMaterial SM = ToMaterial(Frame->model().panelMaterial);
    FTransform Strips[4];
    if (H.Hole.bIsValid) StripTransforms(T, H.Hole, Strips);
    else SagTransforms(Panel, T, H, Strips);
    for (int K = 0; K < 4; ++K) {
        WriteLook(Slabs, H.First + K, KitLook(LookOf(SM), SurfaceOf(SM), Strips[K].Equals(kHidden) ? T : Strips[K]));
        StripPanel.Add(Panel);
        StripSolid.Add(INDEX_NONE);
    }
    DrawSlab(Panel, kHidden);
    if (ADestructDebris* D = Debris(); D && SlabSolid.IsValidIndex(Panel) && SlabSolid[Panel] != INDEX_NONE) {
        D->RemoveSolid(SlabSolid[Panel]);
        SlabSolid[Panel] = INDEX_NONE;
    }
}

void ADestructBuilding::DrawStrips(int32 Panel, const FTransform& T) {
    const FSlabHole* H = SlabHoles.Find(Panel);
    if (!H || H->First == INDEX_NONE) return;
    FTransform Strips[4];
    if (H->Hole.bIsValid) StripTransforms(T, H->Hole, Strips);
    else SagTransforms(Panel, T, *H, Strips);
    ADestructDebris* D = Debris();
    const FTransform& SW = Slabs->GetComponentTransform();
    const int32 NP = SlabShown.Num();
    for (int K = 0; K < 4; ++K) {
        const int32 In = H->First + K;
        DrawSlab(In, Strips[K]);
        if (!D) continue;
        int32& Solid = StripSolid[In - NP];
        const bool bShown = !Strips[K].Equals(kHidden);
        if (bShown && Solid == INDEX_NONE) {
            Solid = D->AddSolid(Strips[K] * SW, this, -1 - In);
        } else if (bShown) {
            D->MoveSolid(Solid, Strips[K] * SW);
        } else if (Solid != INDEX_NONE) {
            D->RemoveSolid(Solid);
            Solid = INDEX_NONE;
        }
    }
}

bool ADestructBuilding::BreachSlab(int32 Panel, const FVector& WorldAt, double RadiusM, double ChargeKg, TArray<uint32>* Fragments) {
    if (!Frame || !SlabShown.IsValidIndex(Panel) || !SlabShown[Panel] || !Frame->panelActive(Panel)) return false;
    const Model& M = Frame->model();
    if (RadiusM < M.panelThickness) return false;
    FTransform T;
    if (!SlabTransform(Panel, T)) return false;
    const FVector S = T.GetScale3D();
    const double HX = 0.5 * S.X, HY = 0.5 * S.Y;
    const FVector L =
        T.GetRotation().UnrotateVector(Slabs->GetComponentTransform().InverseTransformPosition(WorldAt) - T.GetLocation()) / 100.0;
    const double Half = 0.5 * RadiusM * FMath::Sqrt(UE_DOUBLE_PI);  // a square as large as the round breach
    const FBox2D New(FVector2D(FMath::Max(-HX, L.X - Half), FMath::Max(-HY, L.Y - Half)),
                     FVector2D(FMath::Min(HX, L.X + Half), FMath::Min(HY, L.Y + Half)));
    if (New.Min.X >= New.Max.X || New.Min.Y >= New.Max.Y) return false;
    // The concrete in the hole is thrown out, as a member's breached piece is (FlushCuts).
    FVector Vel = FVector::ZeroVector;
    for (uint32 N : M.panels[Panel]) Vel += 0.25 * NodeVelocity(N);
    Breach.At = Members->GetComponentTransform().InverseTransformPosition(WorldAt);
    Breach.RadiusCm = RadiusM * 100.0;
    Breach.ChargeKg = ChargeKg;
    Breach.Fragments = Fragments;
    const FVector2D C = New.GetCenter(), E = New.GetSize();
    const FTransform Patch(T.GetRotation(), T.GetLocation() + T.GetRotation().RotateVector(FVector(C.X, C.Y, 0.0) * 100.0),
                           FVector(E.X, E.Y, S.Z));
    const double Density = M.panelDensity > 0 ? M.panelDensity : kConcreteDensity;
    SpawnBreached(Patch, E.X * E.Y * S.Z * Density, Vel, ToMaterial(M.panelMaterial));
    Breach = FBreach();
    FSlabHole& H = SlabHoles.FindOrAdd(Panel);
    H.Hole = H.Hole.bIsValid ? H.Hole + New : New;
    UE_LOG(LogDestructBuilding, Log, TEXT("%s: slab %d holed, %.1f x %.1f m (%.0f %% of it)"), *GetName(), Panel,
           H.Hole.GetSize().X, H.Hole.GetSize().Y, 100.0 * H.Hole.GetArea() / (S.X * S.Y));
    // Too little left round the hole to span between its beams: it falls (SyncInstances breaks it).
    if (H.Hole.GetArea() > 0.4 * S.X * S.Y) {
        Frame->breakPanel(static_cast<std::size_t>(Panel));
        return true;
    }
    // Otherwise the hole takes its share of the slab's strength in its plane (its diaphragm struts).
    const double Left = 1.0 - H.Hole.GetArea() / (S.X * S.Y);
    for (const uint32 Strut : Frame->panelMembers(static_cast<std::size_t>(Panel)))
        if (!Frame->member(Strut).failed && Frame->member(Strut).remaining > Left) Frame->setMemberRemaining(Strut, Left);
    AddStrips(Panel, T, H);
    DrawStrips(Panel, T);
    return true;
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
            if (const FTransform* Whole = Tag >= 0 ? NotchFull.Find(Tag) : nullptr) T = *Whole * Members->GetComponentTransform();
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
            if (SlabShown[P] && (SlabSynced[P] - At).SizeSquared() < FMath::Square(Reach + 800.0)) {  // (half a 9 m panel's diagonal)
                if (const FSlabHole* H = SlabHoles.Find(P); H && H->First != INDEX_NONE)
                    for (int K = 0; K < 4; ++K) Consider(-1 - (H->First + K));
                else
                    Consider(-1 - P);
            }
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
        if (const FTransform* Whole = Tag >= 0 ? NotchFull.Find(Tag) : nullptr) T = *Whole * Members->GetComponentTransform();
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

double ADestructBuilding::MemberPlate(int32 Member) const {
    const Model& M = Frame->model();
    const Section& S = M.sections[M.members[Member].section];
    const double T = FMath::Max(S.web, S.flange);
    return T > 0 ? T : FMath::Min(S.depth, S.width);
}

bool ADestructBuilding::MemberIsWall(int32 Member) const {
    return Frame->model().members[Member].role == MemberRole::Wall;
}

EDestructMaterial ADestructBuilding::MemberMaterial(int32 Member) const {
    const Model& M = Frame->model();
    return ToMaterial(M.materials[M.members[Member].material].kind);
}

void ADestructBuilding::SetMemberRemaining(int32 Member, double Remaining) {
    if (!Frame || Member < 0 || Member >= NumMembers()) return;
    Frame->setMemberRemaining(static_cast<uint32>(Member), Remaining);
    bColoursDirty = true;
    bNotchesDirty |= Notches.Contains(Member);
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
    if (BlockDesign) {
        // I: the cross wall (0 to BaysX), BaysX + 1 the front wall, + 2 the back; J: its strip or pier.
        const uint32 M = BlockDesign->wall(I, J, Storey);
        return M == dc::structure::Block::kNone ? INDEX_NONE : static_cast<int32>(M);
    }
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

int32 ADestructBuilding::Beam(int32 I, int32 J, int32 Level, bool bAlongJ) const {
    if (!Tower || !Frame) return INDEX_NONE;
    const int32 I1 = I + (bAlongJ ? 0 : 1), J1 = J + (bAlongJ ? 1 : 0);
    if (I < 0 || J < 0 || Level < 1 || I1 > Tower->spec.baysX || J1 > Tower->spec.baysY || Level > Tower->spec.floors) return INDEX_NONE;
    const uint32 A = Tower->node(I, J, Level), C = Tower->node(I1, J1, Level);
    for (const uint32 M : Tower->beams) {
        const dc::structure::Member& Mem = Frame->model().members[M];
        if ((Mem.n0 == A && Mem.n1 == C) || (Mem.n0 == C && Mem.n1 == A)) return static_cast<int32>(M);
    }
    return INDEX_NONE;
}

FString ADestructBuilding::DescribeSlabs() const {
    if (!Frame) return TEXT("no frame");
    int32 Whole = 0, Sagging = 0, Hanging = 0, Drawn = 0, Deepest = INDEX_NONE;
    double Most = 0, Below = 0;
    for (int32 P = 0; P < SlabShown.Num(); ++P) {
        if (!Frame->panelActive(P)) continue;
        ++Whole;
        const DynamicFrame::PanelSag* S = Frame->panelSag(P);
        if (!S || S->depth < 0.01) continue;
        ++Sagging;
        Hanging += S->hangs;
        // As drawn: how far the lowest corner of its quarters' undersides is below the flat slab's.
        const FSlabHole* H = SlabHoles.Find(P);
        FTransform T;
        double Low = 0;
        if (H && H->First != INDEX_NONE && SlabTransform(P, T)) {
            for (int32 K = 0; K < 4; ++K) {
                FTransform X;
                if (!Slabs->GetInstanceTransform(H->First + K, X)) continue;
                for (int32 C = 0; C < 4; ++C) {
                    const FVector At = X.TransformPosition(FVector((C & 1) ? 50 : -50, (C & 2) ? 50 : -50, -50));
                    const FVector Rel = T.GetRotation().UnrotateVector(At - T.GetLocation()) / 100.0;
                    Low = FMath::Max(Low, -Rel.Z - 0.5 * T.GetScale3D().Z);
                }
            }
            ++Drawn;
        }
        if (S->depth > Most) Most = S->depth, Deepest = P, Below = Low;
    }
    return FString::Printf(TEXT("%d of %d slabs up, %d sagging (%d hang), %d drawn so; deepest: slab %d, %.3f m, drawn %.3f m"), Whole,
                           SlabShown.Num(), Sagging, Hanging, Drawn, Deepest, Most, Below);
}

void ADestructBuilding::SetShowUtilisation(bool bShow) {
    if (bShowUtilisation == bShow) return;
    bShowUtilisation = bShow;
    bColoursDirty = true;
}

bool ADestructBuilding::IsAtRest() const { return !Frame || Frame->atRest(); }

int32 ADestructBuilding::LevelOf(double Z) const {
    if (BlockDesign) return FMath::RoundToInt(Z / BlockDesign->spec.storeyHeight);
    if (ArchetypeDesign && !ArchetypeDesign->levels.empty()) {
        const std::vector<double>& L = ArchetypeDesign->levels;
        int32 Best = 0;
        for (int32 I = 1; I < static_cast<int32>(L.size()); ++I)
            if (FMath::Abs(L[I] - Z) < FMath::Abs(L[Best] - Z)) Best = I;
        return Best;
    }
    if (WalkupDesign) {
        const WalkupSpec& S = WalkupDesign->spec;
        return Z < 0.5 * S.groundStorey ? 0 : 1 + FMath::RoundToInt((Z - S.groundStorey) / S.storeyHeight);
    }
    return FMath::RoundToInt(Z / StoreyHeight);
}

double ADestructBuilding::TotalMassTonnes() const { return Frame ? Frame->totalMass() / 1000.0 : 0.0; }

double ADestructBuilding::FrameMassCentre(FVector& WorldCentre) const {
    WorldCentre = GetActorLocation();
    if (!Frame) return 0;
    double Kg = 0;
    FVector Sum = FVector::ZeroVector;
    for (uint32 N = 0; N < Frame->nodeCount(); ++N) {
        const double Mass = Frame->nodeMass(N);
        if (Mass <= 0) continue;
        Kg += Mass;
        Sum += Mass * NodeLocal(N);
    }
    if (Kg > 0) WorldCentre = Members->GetComponentTransform().TransformPosition(Sum / Kg);
    return Kg;
}

FString ADestructBuilding::DescribeMotion() const {
    if (!Frame) return TEXT("no frame");
    double Fastest = 0, Highest = -1e300;
    uint32 FastNode = 0;
    double Sag = 0;  // the furthest a joint still held up by the supports is below where it was built
    uint32 SagNode = 0;
    for (uint32 N = 0; N < Frame->nodeCount(); ++N) {
        if (Frame->nodeMass(N) <= 0) continue;
        if (Frame->velocity(N).norm() > Fastest) Fastest = Frame->velocity(N).norm(), FastNode = N;
        Highest = FMath::Max(Highest, Frame->position(N).z());
        if (N < uint32(Frame->model().nodes.size()) && Frame->nodeSupported(N)) {
            const double Down = Frame->model().nodes[N].pos.z() - Frame->position(N).z();
            if (Down > Sag) Sag = Down, SagNode = N;
        }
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
    const uint32 FN = AS.fastestNode;
    const Eigen::Vector3d FV = Frame->velocity(FN);
    const FString FastestNode = AS.fastestSpeed <= 0 ? FString()
        : FString::Printf(TEXT("; the fastest awake node %u at %.4f m/s, v (%.4f %.4f %.4f), at (%.2f %.2f %.3f), %.0f kg + %.0f kg debris, %d members, on %s%s%s%s%s"),
                          FN, AS.fastestSpeed, FV.x(), FV.y(), FV.z(), Frame->position(FN).x(), Frame->position(FN).y(),
                          Frame->position(FN).z(), Frame->nodeMass(FN), Frame->nodeAddedMass(FN), Frame->nodeMemberCount(FN),
                          (AS.fastestOn & 1) ? TEXT("ground ") : TEXT(""), (AS.fastestOn & 2) ? TEXT("rubble ") : TEXT(""),
                          (AS.fastestOn & 4) ? TEXT("slab ") : TEXT(""), AS.fastestOn ? TEXT("") : TEXT("nothing"),
                          Frame->nodeSupported(FN) ? TEXT(", supported") : TEXT(""));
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
                                     T.cause == 2 ? *FString::Printf(TEXT(" %.2f m/s2: left over (%.2f %.2f %.2f) kN, turning %.2f m/s2, held by %s%s%s"),
                                                                     T.acceleration, 1e-3 * T.residual.x(), 1e-3 * T.residual.y(),
                                                                     1e-3 * T.residual.z(), T.turning, (T.held & 1) ? TEXT("ground ") : TEXT(""),
                                                                     (T.held & 2) ? TEXT("rubble ") : TEXT(""), (T.held & 4) ? TEXT("slab") : TEXT(""))
                                                  : TEXT(""), X.x(), X.y(), X.z(),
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
                           WS.lastNode, WS.lastSpeed, Frame->time(), int32(Frame->sleepingNodes()), Live, *Wakes, *(Awake + FastestNode + Often), *Step) +
           (bRubble ? FString::Printf(TEXT("; on rubble: %d nodes, of %d boxes; woken %llu times by rubble going; %llu ")
                                          TEXT("contacts begun, %llu against a box frozen into the node (held there, ")
                                          TEXT("deepest %.0f mm), the strongest push %.1f times the node's weight"),
                                      int32(Frame->nodesOnRubble()), int32(Frame->rubbleCount()), WS.rubble,
                                      Frame->rubbleStats().starts, Frame->rubbleStats().overlapping,
                                      1e3 * Frame->rubbleStats().deepest, Frame->rubbleStats().pushed)
                    : FString()) +
           FString::Printf(TEXT("; deepest sag of the frame standing %.2f m (node %u)"), Sag, SagNode);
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
            if (BlockDesign) {
                const bool bFacade = static_cast<std::size_t>(Member) < BlockDesign->facade.size() && BlockDesign->facade[Member];
                What = bFacade ? (bUp ? FString::Printf(TEXT("Concrete wall between windows, storey %d"), Level + 1)
                                      : FString::Printf(TEXT("Concrete wall over the windows, floor %d"), Level))
                               : (bUp ? FString::Printf(TEXT("Concrete cross wall, storey %d"), Level + 1)
                                      : FString::Printf(TEXT("Concrete cross wall at floor %d"), Level));
            } else if (Mat.kind == MaterialKind::ReinforcedConcrete) {
                What = bUp ? FString::Printf(TEXT("Concrete core wall, storey %d"), Level + 1)
                           : FString::Printf(TEXT("Concrete core wall at floor %d"), Level);
            } else {
                What = bUp ? FString::Printf(TEXT("Brick wall, storey %d"), Level + 1)
                           : FString::Printf(TEXT("Brick wall over the windows and floor, floor %d"), Level);
            }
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
    FString Text = FString::Printf(TEXT("%s\n%s, %s\naxial %.0f kN %s, moment %.0f kN m, utilisation %.0f %%\nsection left %.0f %%, %s"),
                                   *What, *Shape, *Grade, FMath::Abs(St.axial) / 1e3,
                                   St.axial >= 0 ? TEXT("tension") : TEXT("compression"), Mmax / 1e3, St.utilisation * 100.0,
                                   St.remaining * 100.0, *State);
    if (const UDestructFire* Fi = UDestructFire::Find(this))
        if (const FString Line = Fi->InspectLine(Member); !Line.IsEmpty()) Text += TEXT("\n") + Line;  // docs/fire.md
    return Text;
}
