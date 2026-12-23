// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructDebris.h"

#include "DestructBuilding.h"
#include "DestructCity.h"
#include "DestructEffects.h"
#include "DestructPlayerDebris.h"
#include "DestructVehicle.h"

#include "Physics/DebrisWorld.h"

#include "Components/CapsuleComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "GameFramework/Character.h"
#include "Kismet/GameplayStatics.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformMisc.h"
#include "HAL/PlatformTime.h"
#include "Engine/CollisionProfile.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Materials/MaterialInterface.h"
#include "UObject/ConstructorHelpers.h"
#include <cstdlib>

DEFINE_LOG_CATEGORY_STATIC(LogDestructDebris, Log, All);

namespace {

using dc::physics::DebrisWorld;

constexpr int32 kCustomFloats = 5;  // as M_Structure reads them: RGB, metallic, roughness
const FTransform kHidden(FQuat::Identity, FVector(0, 0, -100000.0), FVector(1e-3));

TAutoConsoleVariable<int32> CVarDebrisLumen(
    TEXT("dc.Debris.Lumen"), 0,
    TEXT("1: debris pieces are part of Lumen's scene (they bounce and block indirect light); 0 (default): they are ")
    TEXT("lit and cast shadows, but Lumen ignores them. Lumen's surface-cache update for moving pieces cost 9 ms of ")
    TEXT("GPU time at 4000 pieces (docs/spikes/debris.md); the look differs little (screen traces still shade piles)."));

TAutoConsoleVariable<int32> CVarDebrisThreads(
    TEXT("dc.Debris.Threads"), 0,
    TEXT("Jolt's worker threads for the debris world, the calling thread included; 0 (default): chosen from the CPU."));

int32 AutoDebrisThreads() {
    // All but four of the CPU's threads (the render, RHI and audio threads and the rest of the game), at most 16.
    return FMath::Clamp(FPlatformMisc::NumberOfCoresIncludingHyperthreads() - 4, 2, 16);
}

TAutoConsoleVariable<int32> CVarDebrisAsync(
    TEXT("dc.Debris.Async"), 1,
    TEXT("1 (default): the debris world steps on a worker from the end of a frame into the next, alongside the ")
    TEXT("buildings' own steps, and the buildings draw their members a frame late, with the debris; 0: it steps at the ")
    TEXT("end of the frame on the game thread. It does that anyway while the crane is out (it steps its ball in it)."));

// Unreal transforms (cm, the unit cube scaled to the box's size in m) to the debris world's boxes (m).
bool Finite(const FTransform& T) {
    return !T.ContainsNaN() && T.GetLocation().GetAbsMax() < 1e8;  // within 1000 km
}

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
    // Last in the frame: every building has stepped and moved its solids, the crane has hung its loads, the player
    // has moved. A step on a worker then runs on while the frame goes out and the next one's buildings step.
    PrimaryActorTick.TickGroup = TG_LastDemotable;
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

bool ADestructDebris::StepsAlongside() const {
    // (Not while anything else holds the world: the crane steps its ball in it from its own tick.)
    return CVarDebrisAsync.GetValueOnGameThread() != 0 && Sim && Sim.GetSharedReferenceCount() == 1;
}

void ADestructDebris::EndPlay(const EEndPlayReason::Type Reason) {
    if (Pending.IsValid()) Pending.Wait();  // (nothing to hand out: the buildings are going too)
    Pending = UE::Tasks::FTask();
    Super::EndPlay(Reason);
}

void ADestructDebris::BeginDestroy() {
    if (Pending.IsValid()) Pending.Wait();  // (not Join: nothing is handed out any more)
    Super::BeginDestroy();
}

void ADestructDebris::Join() const {
    if (!Pending.IsValid()) return;
    ADestructDebris* Self = const_cast<ADestructDebris*>(this);
    const double T0 = FPlatformTime::Seconds();
    Self->Pending.Wait();
    Self->Pending = UE::Tasks::FTask();
    Self->WaitedMs = (FPlatformTime::Seconds() - T0) * 1e3;
    Self->FinishStep();
}

void ADestructDebris::FinishStep() {
    const double T0 = FPlatformTime::Seconds();
    if (AsyncSteps > 0) DispatchLoads();
    const double T1 = FPlatformTime::Seconds();
    AdvancedSteps = AsyncSteps;
    Redraw();
    const double T2 = FPlatformTime::Seconds();
    // Hitch hunting, as in the tick: the step's own time (on the worker) and what the game thread waited for it.
    if (AsyncMs > 8.0) {
        const dc::physics::DebrisWorld::AdvanceTimes& A = Sim->lastAdvanceTimes();
        UE_LOG(LogDestructDebris, Log,
               TEXT("slow tick %.1f ms: step %.1f (%d steps, %u pieces, %u moving, %u bodies awake, %d solids moved: send %.1f, Jolt %.1f, read %.1f, "
                    "loads %.1f (sharing %.1f, passing %.1f), settle %.1f), loads out %.1f, redraw %.1f; alongside, waited %.1f"),
               WaitedMs + (T2 - T0) * 1e3, AsyncMs, AsyncSteps, Sim->pieceCount(), Sim->activePieces(), Sim->activeBodies(),
               int32(A.solidsMoved), A.send, A.update, A.read, A.loads, A.loadsShare, A.loadsIgnores, A.settle, (T1 - T0) * 1e3,
               (T2 - T1) * 1e3, WaitedMs);
    }
    AsyncSteps = 0;
    AsyncMs = 0;
}

dc::physics::DebrisWorld& ADestructDebris::W() {
    Join();
    // Made on first use, not in the constructor: that also runs for the class default object, in the editor
    // and the cooker, which must not start Jolt's worker threads.
    if (!Sim) {
        dc::physics::DebrisSettings S;
        S.maxPieces = 32768;
        S.maxSolids = 65536;
        S.threads = AutoDebrisThreads();
        Sim = MakeShared<DebrisWorld>(S);
        // The ground: the test block's 2 km square, top at z = 0, 100 m deep so nothing fast goes through it. A city
        // map gives its own streets and terrain instead (ADestructCity::AddDebrisGround).
        if (!ADestructCity::Get(GetWorld()))
            FlatGround = static_cast<int32>(Sim->addSolid(Eigen::Vector3d(0, 0, -50), Eigen::Quaterniond::Identity(),
                                                          Eigen::Vector3d(1000, 1000, 50), dc::physics::SolidKind::Ground));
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

FString ADestructDebris::DescribeFar(const FVector& Centre, double RadiusM, int32 N) const {
    Join();
    return Sim ? FString(UTF8_TO_TCHAR(Sim->describeFar(Centre.X / 100.0, Centre.Y / 100.0, RadiusM, N).c_str())) : FString();
}

int32 ADestructDebris::MassNear(const FVector& Centre, double RadiusM, double& Kg, FVector& MassCentre) const {
    Join();
    Kg = 0;
    MassCentre = Centre;
    if (!Sim) return 0;
    Eigen::Vector3d C;
    const std::size_t N = Sim->massNear(Centre.X / 100.0, Centre.Y / 100.0, RadiusM, Kg, C);
    if (Kg > 0) MassCentre = FVector(C.x(), C.y(), C.z()) * 100.0;
    return static_cast<int32>(N);
}

FString ADestructDebris::DescribeAwake(int32 N) const {
    Join();
    return Sim ? FString(UTF8_TO_TCHAR(Sim->describeAwake(N).c_str())) : FString();
}

FString ADestructDebris::DescribeSolid(int32 Id) const {
    Join();
    return Sim && Id >= 0 ? FString(UTF8_TO_TCHAR(Sim->describeSolid(uint32(Id)).c_str())) : FString();
}

int32 ADestructDebris::ApplyBlast(const FVector& WorldLocation, double KgTnt, TArray<uint32> Skip) {
    Skip.Sort();
    const std::vector<uint32> Sorted(Skip.GetData(), Skip.GetData() + Skip.Num());
    const FVector P = WorldLocation / 100.0;
    return W().applyBlast(Eigen::Vector3d(P.X, P.Y, P.Z), KgTnt, Sorted);
}

int32 ADestructDebris::AddPiece(const FTransform& World, double MassKg, const FVector& VelocityCmS,
                                TArrayView<const float> Look, const FVector& SpinRadS) {
    while (W().pieceCount() >= static_cast<uint32>(FMath::Max(1, MaxPieces)) && OrderHead < Order.Num()) {
        const uint32 Old = Order[OrderHead++];
        if (W().hasPiece(Old)) {
            W().removePiece(Old);
            Changed.Add(static_cast<int32>(Old));
        }
    }
    if (!Finite(World) || VelocityCmS.ContainsNaN() || SpinRadS.ContainsNaN()) return INDEX_NONE;
    if (OrderHead > 4096 && OrderHead * 2 > Order.Num()) {
        Order.RemoveAt(0, OrderHead);
        OrderHead = 0;
    }
    FTransform At = World;
    if (StepsAlongside()) {
        // The debris world is a frame behind the buildings (this frame's step comes at the end of it): the piece
        // starts where its material was then, and that step brings it here.
        const double Dt = GetWorld()->GetDeltaSeconds();
        At.AddToTranslation(-VelocityCmS * Dt);
        if (const double Rate = SpinRadS.Size(); Rate > 0) At.SetRotation(FQuat(SpinRadS / Rate, -Rate * Dt) * World.GetRotation());
    }
    Eigen::Vector3d C, H;
    Eigen::Quaterniond R;
    ToBox(At, C, R, H);
    const FVector V = VelocityCmS / 100.0;
    const uint32 Slot = W().addPiece(C, R, H, MassKg, Eigen::Vector3d(V.X, V.Y, V.Z),
                                     Eigen::Vector3d(SpinRadS.X, SpinRadS.Y, SpinRadS.Z));
    if (Slot == UINT32_MAX) return INDEX_NONE;
    const int32 S = static_cast<int32>(Slot);
    if (S >= Pieces->GetInstanceCount()) {
        TArray<FTransform> More;
        More.Init(kHidden, S + 1 - Pieces->GetInstanceCount());
        Pieces->AddInstances(More, false, true, false);
    }
    if (SlotSize.Num() <= S) SlotSize.SetNum(S + 1);
    SlotSize[S] = FVector3f(World.GetScale3D().GetAbs());
    if (Serials.Num() <= S) Serials.SetNum(S + 1);
    Serials[S] = ++NextSerial;
    if (Look.Num() >= kCustomFloats) Pieces->SetCustomData(S, Look.Left(kCustomFloats), false);
    if (SlotMass.Num() <= S) SlotMass.SetNum(S + 1), SlotColour.SetNum(S + 1);
    SlotMass[S] = float(MassKg);
    SlotColour[S] = Look.Num() >= 4 ? FColor(uint8(FMath::Clamp(Look[0], 0.f, 1.f) * 255), uint8(FMath::Clamp(Look[1], 0.f, 1.f) * 255),
                                             uint8(FMath::Clamp(Look[2], 0.f, 1.f) * 255), Look[3] < 0.3f ? 255 : 0)
                                      : FColor(128, 128, 128, 255);
    if (Motion.IsValidIndex(S)) Motion[S] = FMotion();
    Order.Add(Slot);
    Changed.Add(S);
    return S;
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

int32 ADestructDebris::AddSolid(const FTransform& World, ADestructBuilding* Owner, int32 Tag) {
    if (!Finite(World)) return INDEX_NONE;
    Eigen::Vector3d C, H;
    Eigen::Quaterniond R;
    ToBox(World, C, R, H);
    const uint32 Id = W().addSolid(C, R, H);
    if (Id == UINT32_MAX) return INDEX_NONE;
    if (SolidOwner.Num() <= int32(Id)) SolidOwner.SetNum(Id + 1);
    SolidOwner[Id] = {Owner, Tag};
    return static_cast<int32>(Id);
}

bool ADestructDebris::TraceStructure(const FVector& Start, const FVector& End, FStructureHit& Hit) const {
    Join();
    if (!Sim) return false;
    const FVector A = Start / 100.0, B = End / 100.0;
    dc::physics::DebrisWorld::RayHit R;
    if (!Sim->castRay(Eigen::Vector3d(A.X, A.Y, A.Z), Eigen::Vector3d(B.X, B.Y, B.Z), R)) return false;
    if (!SolidOwner.IsValidIndex(int32(R.solid)) || !SolidOwner[R.solid].Building.IsValid()) return false;
    Hit.Building = SolidOwner[R.solid].Building;
    Hit.Tag = SolidOwner[R.solid].Tag;
    Hit.Point = FVector(R.point.x(), R.point.y(), R.point.z()) * 100.0;
    Hit.Normal = FVector(R.normal.x(), R.normal.y(), R.normal.z());
    Hit.Distance = R.distance * 100.0;
    return true;
}

int32 ADestructDebris::AddBallSolid(const FVector& Centre, double RadiusCm) {
    if (Centre.ContainsNaN()) return INDEX_NONE;
    const FVector C = Centre / 100.0;
    const uint32 Id = W().addSphereSolid(Eigen::Vector3d(C.X, C.Y, C.Z), RadiusCm / 100.0);
    if (Id == UINT32_MAX) return INDEX_NONE;
    if (SolidOwner.Num() <= int32(Id)) SolidOwner.SetNum(Id + 1);
    SolidOwner[Id] = {};
    return static_cast<int32>(Id);
}

void ADestructDebris::MoveSolid(int32 Id, const FTransform& World) {
    if (Id == INDEX_NONE || !Finite(World)) return;
    Eigen::Vector3d C, H;
    Eigen::Quaterniond R;
    ToBox(World, C, R, H);
    W().moveSolid(static_cast<uint32>(Id), C, R);
}

bool ADestructDebris::HasPiece(int32 Slot, uint32 Serial) const {
    Join();
    return Sim && Serials.IsValidIndex(Slot) && Serials[Slot] == Serial && Sim->hasPiece(static_cast<uint32>(Slot));
}

bool ADestructDebris::RemovePiece(int32 Slot, uint32 Serial) {
    if (!Serials.IsValidIndex(Slot) || Serials[Slot] != Serial || !W().hasPiece(static_cast<uint32>(Slot))) return false;
    W().removePiece(static_cast<uint32>(Slot));
    Changed.Add(Slot);
    return true;
}

int32 ADestructDebris::AddGround(const FTransform& World) {
    if (!Finite(World)) return INDEX_NONE;
    Eigen::Vector3d C, H;
    Eigen::Quaterniond R;
    ToBox(World, C, R, H);
    const uint32 Id = W().addSolid(C, R, H, dc::physics::SolidKind::Ground);
    if (Id == UINT32_MAX) return INDEX_NONE;
    if (SolidOwner.IsValidIndex(int32(Id))) SolidOwner[int32(Id)] = {};  // (an id a building's solid had before)
    return static_cast<int32>(Id);
}

void ADestructDebris::SetGround(TArrayView<const FTransform> Boxes, double FloorZ) {
    W();  // (made now, with its flat slab, so the slab is there to take away)
    const bool bFlat = FlatGround != INDEX_NONE;
    if (bFlat) RemoveSolid(FlatGround);
    FlatGround = INDEX_NONE;
    for (const int32 Id : GroundSolids) RemoveSolid(Id);
    GroundSolids.Reset();
    for (const FTransform& B : Boxes)
        if (const int32 Id = AddGround(B); Id != INDEX_NONE) GroundSolids.Add(Id);
    // The floor: 20 km square, 50 m deep.
    const FTransform Floor(FRotator::ZeroRotator, FVector(0, 0, FloorZ - 2500.0), FVector(20000, 20000, 50));
    if (const int32 Id = AddGround(Floor); Id != INDEX_NONE) GroundSolids.Add(Id);
    UE_LOG(LogDestructDebris, Log, TEXT("DcDebris: ground: %d boxes, a floor at %.1f m%s"), Boxes.Num(), FloorZ / 100.0,
           bFlat ? TEXT(" (the flat slab taken away)") : TEXT(""));
}

double ADestructDebris::DrawnGroundZ(double X, double Y) const {
    const ADestructCity* City = ADestructCity::Get(GetWorld());
    if (!City) return 0.0;
    const double Terrain = (City->GroundZ(X / 100.0, -Y / 100.0) - City->OriginZ) * 100.0;
    // The ground the city draws there (roadbed, a sidewalk a kerb above it, plazas, grass), from 60 cm over the
    // terrain down: higher than that is a building.
    const FVector Top(X, Y, Terrain + 60.0), Bottom(X, Y, Terrain - 30.0);
    const FCollisionQueryParams Q(SCENE_QUERY_STAT(DcCityGround), true);
    double Z = Terrain;
    bool bHit = false;
    for (UActorComponent* AC : City->GetComponents()) {
        UPrimitiveComponent* P = Cast<UPrimitiveComponent>(AC);
        if (!P || !P->IsCollisionEnabled()) continue;
        const FBox B = P->Bounds.GetBox();
        if (X < B.Min.X || X > B.Max.X || Y < B.Min.Y || Y > B.Max.Y) continue;
        FHitResult Hit;
        if (P->LineTraceComponent(Hit, Top, Bottom, Q) && (!bHit || Hit.ImpactPoint.Z > Z)) {
            Z = Hit.ImpactPoint.Z;
            bHit = true;
        }
    }
    return Z;
}

void ADestructDebris::CoverGround(const FVector& At, double RadiusCm) {
    if (!ADestructCity::Get(GetWorld()) || At.ContainsNaN()) return;
    if (!bCityGround) {
        bCityGround = true;
        SetGround({}, -10000.0);  // tiles from here on; what gets past them stops 100 m down
    }
    constexpr double S = 400.0, Thick = 200.0;  // cm
    const int32 R = FMath::CeilToInt(RadiusCm / S);
    const int32 CI = FMath::FloorToInt(At.X / S), CJ = FMath::FloorToInt(At.Y / S);
    auto Corner = [&](int32 I, int32 J) {
        if (const float* Z = Corners.Find(FIntPoint(I, J))) return double(*Z);
        const float Z = static_cast<float>(DrawnGroundZ(I * S, J * S));
        Corners.Add(FIntPoint(I, J), Z);
        return double(Z);
    };
    int32 Added = 0;
    bool bFull = false;
    for (int32 J = CJ - R; J <= CJ + R && !bFull; ++J)
        for (int32 I = CI - R; I <= CI + R; ++I) {
            const FIntPoint Cell(I, J);
            const double X0 = I * S, Y0 = J * S;
            if (Tiles.Contains(Cell) || FVector2D(X0 + S / 2 - At.X, Y0 + S / 2 - At.Y).Size() > RadiusCm + S) continue;
            // A plane through the four corners' mean, sloped as they are (the twist between them is left out: a few
            // cm where a tile crosses a kerb).
            const double Z00 = Corner(I, J), Z10 = Corner(I + 1, J), Z01 = Corner(I, J + 1), Z11 = Corner(I + 1, J + 1);
            const double Gx = ((Z10 + Z11) - (Z00 + Z01)) / (2 * S), Gy = ((Z01 + Z11) - (Z00 + Z10)) / (2 * S);
            const FVector N = FVector(-Gx, -Gy, 1.0).GetSafeNormal();
            const FVector Top(X0 + S / 2, Y0 + S / 2, 0.25 * (Z00 + Z10 + Z01 + Z11));
            const FTransform Box(FQuat::FindBetweenNormals(FVector::UpVector, N), Top - N * (Thick / 2),
                                 FVector(S * 1.03 / 100.0, S * 1.03 / 100.0, Thick / 100.0));  // 3 % overlap
            const int32 Id = AddGround(Box);
            if (Id == INDEX_NONE) {
                bFull = true;
                break;
            }
            Tiles.Add(Cell, Id);
            ++Added;
        }
    if (Added)
        UE_LOG(LogDestructDebris, Log, TEXT("DcDebris: %d ground tiles round (%.0f, %.0f) m, %d in all; the ground there %.2f m"),
               Added, At.X / 100, At.Y / 100, Tiles.Num(), DrawnGroundZ(At.X, At.Y) / 100.0);
    // Many: those over 250 m from the player and every vehicle go (debris on them drops to the floor).
    if (Tiles.Num() > 24000) {
        TArray<FVector, TInlineAllocator<16>> Near{At};
        for (const auto& [Who, Where] : Followed)
            if (Who.IsValid()) Near.Add(Where);
        for (auto It = Tiles.CreateIterator(); It; ++It) {
            const FVector C((It.Key().X + 0.5) * S, (It.Key().Y + 0.5) * S, 0);
            bool bKeep = false;
            for (const FVector& P : Near) bKeep |= FVector::DistSquared2D(C, P) < FMath::Square(25000.0);
            if (bKeep) continue;
            RemoveSolid(It.Value());
            It.RemoveCurrent();
        }
    }
}

void ADestructDebris::FollowGround() {
    if (!bCityGround && !ADestructCity::Get(GetWorld())) return;
    TArray<AActor*, TInlineAllocator<16>> Movers;
    if (const APlayerController* PC = GetWorld()->GetFirstPlayerController())
        if (APawn* P = PC->GetPawn()) Movers.Add(P);
    for (ADestructVehicle* V : ADestructVehicle::All(GetWorld())) Movers.Add(V);
    for (AActor* A : Movers) {
        const ADestructVehicle* V = Cast<ADestructVehicle>(A);
        const FVector At = V ? V->Centre() : A->GetActorLocation();
        if (const FVector* Last = Followed.Find(A); Last && FVector::DistSquared2D(*Last, At) < FMath::Square(400.0)) continue;
        Followed.Add(A, At);
        CoverGround(At, V ? 3200.0 : 4800.0);
    }
}

int32 ADestructDebris::AddMeshSolid(const TArray<FVector>& World, const TArray<int32>& Triangles) {
    if (World.Num() < 3 || Triangles.Num() < 3) return INDEX_NONE;
    std::vector<Eigen::Vector3f> V;
    V.reserve(World.Num());
    for (const FVector& P : World) V.emplace_back(float(P.X / 100.0), float(P.Y / 100.0), float(P.Z / 100.0));
    std::vector<std::uint32_t> I(Triangles.Num());
    for (int32 K = 0; K < Triangles.Num(); ++K) I[K] = static_cast<std::uint32_t>(Triangles[K]);
#if 0  // DebrisWorld::addMeshSolid: coming on main
    const uint32 Id = W().addMeshSolid(V, I, dc::physics::SolidKind::Ground);
#else
    const uint32 Id = UINT32_MAX;
#endif
    if (Id == UINT32_MAX) return INDEX_NONE;
    if (SolidOwner.Num() <= int32(Id)) SolidOwner.SetNum(Id + 1);
    SolidOwner[Id] = {};
    return static_cast<int32>(Id);
}

void ADestructDebris::RemoveSolid(int32 Id) {
    if (Id == INDEX_NONE) return;
    W().removeSolid(static_cast<uint32>(Id));
    if (SolidOwner.IsValidIndex(Id)) SolidOwner[Id] = {};
}

void ADestructDebris::Optimize() { W().optimize(); }

int32 ADestructDebris::NumPieces() const {
    Join();
    return Sim ? static_cast<int32>(Sim->pieceCount()) : 0;
}

int32 ADestructDebris::NumActive() const {
    Join();
    return Sim ? static_cast<int32>(Sim->activePieces()) : 0;
}

double ADestructDebris::LastStepMs() const {
    Join();
    return Sim ? Sim->lastAdvanceMs() : 0.0;
}

FString ADestructDebris::Describe() const {
    Join();
    if (!Sim) return TEXT("no debris");
    float Lo, Hi, V;
    Sim->stats(Lo, Hi, V);
    return FString::Printf(TEXT("%u debris pieces, %u moving, centres at %.2f to %.2f m, fastest %.2f m/s"),
                           Sim->pieceCount(), Sim->activePieces(), Lo, Hi, V);
}

void ADestructDebris::Tick(float DeltaSeconds) {
    Super::Tick(DeltaSeconds);
    const bool bLumen = CVarDebrisLumen.GetValueOnGameThread() != 0;
    if (bLumen != Pieces->bAffectDynamicIndirectLighting) {
        Pieces->bAffectDynamicIndirectLighting = bLumen;
        Pieces->bAffectDistanceFieldLighting = bLumen;
        Pieces->MarkRenderStateDirty();
    }
    if (!Sim) return;
    Join();  // (normally done: the first building to move a solid waited for it)
    FollowGround();
    const int32 Threads = CVarDebrisThreads.GetValueOnGameThread();
    Sim->setThreads(Threads > 0 ? Threads : AutoDebrisThreads());
    if (StepsAlongside()) {
        SyncPlayer();
        dc::physics::DebrisWorld* World = Sim.Get();  // (EndPlay and BeginDestroy wait for the step)
        Pending = UE::Tasks::Launch(
            UE_SOURCE_LOCATION,
            [this, World, DeltaSeconds] {
                const double T0 = FPlatformTime::Seconds();
                AsyncSteps = World->advance(DeltaSeconds);
                AsyncMs = (FPlatformTime::Seconds() - T0) * 1e3;
            },
            UE::Tasks::ETaskPriority::BackgroundHigh);  // (a background worker: the buildings' steps use the others)
        return;
    }
    const double T0 = FPlatformTime::Seconds();
    SyncPlayer();
    const int Steps = Sim->advance(DeltaSeconds);
    const double T1 = FPlatformTime::Seconds();
    if (Steps > 0) DispatchLoads();
    const double T2 = FPlatformTime::Seconds();
    AdvancedSteps = Steps;
    Redraw();
    const double T3 = FPlatformTime::Seconds();
    // Hitch hunting, as the buildings do: where the time went whenever a tick costs more than a 120 fps frame.
    if ((T3 - T0) * 1e3 > 8.0) {
        const dc::physics::DebrisWorld::AdvanceTimes& A = Sim->lastAdvanceTimes();
        UE_LOG(LogDestructDebris, Log,
               TEXT("slow tick %.1f ms: step %.1f (%d steps, %u pieces, %u moving, %u bodies awake, %d solids moved: send %.1f, Jolt %.1f, read %.1f, "
                    "loads %.1f (sharing %.1f, passing %.1f), settle %.1f), loads out %.1f, redraw %.1f"),
               (T3 - T0) * 1e3, (T1 - T0) * 1e3, Steps, Sim->pieceCount(), Sim->activePieces(), Sim->activeBodies(), int32(A.solidsMoved), A.send,
               A.update, A.read, A.loads, A.loadsShare, A.loadsIgnores, A.settle, (T2 - T1) * 1e3, (T3 - T2) * 1e3);
    }
}

void ADestructDebris::DispatchLoads() {
    // Each building gets the loads on its members and slabs, or none: a building given loads last time and
    // none now has had its debris leave.
    for (auto& [B, L] : ByOwner) L.Reset();
    for (const dc::physics::SolidLoad& L : Sim->solidLoads()) {
        if (!SolidOwner.IsValidIndex(int32(L.solid))) continue;
        const FOwner& O = SolidOwner[int32(L.solid)];
        if (!O.Building.IsValid()) continue;
        ByOwner.FindOrAdd(O.Building).Add({O.Tag, L.mass, FVector(L.weight.x(), L.weight.y(), L.weight.z()),
                                            FVector(L.blow.x(), L.blow.y(), L.blow.z()),
                                            FVector(L.point.x(), L.point.y(), L.point.z()) * 100.0});
    }
    const double Seconds = Sim->lastAdvanceSeconds();
    TArray<TWeakObjectPtr<ADestructBuilding>> Now;
    for (auto& [B, L] : ByOwner)
        if (L.Num() > 0 || Loaded.Contains(B)) {
            if (ADestructBuilding* Building = B.Get()) Building->SetDebrisLoads(L, Seconds);
            if (L.Num() > 0) Now.Add(B);
        }
    Loaded = MoveTemp(Now);
    for (auto It = ByOwner.CreateIterator(); It; ++It)
        if (!It->Key.IsValid()) It.RemoveCurrent();
    DispatchRubble();
}

void ADestructDebris::DispatchRubble() {
    // What froze and what thawed or went since the last step, to every frame that has broken; one that has just
    // broken gets every frozen piece first.
    static std::vector<dc::physics::FrozenBox> Frozen, All;
    static std::vector<uint32> Gone;
    static const bool bOff = std::getenv("DC_NO_RUBBLE") != nullptr;  // diagnostics: frames rest on no debris
    if (bOff) return;
    Sim->takeFrozenChanges(Frozen, Gone);
    bool bHaveAll = false;
    for (ADestructBuilding* B : TActorRange<ADestructBuilding>(GetWorld())) {
        if (!B->WantsRubble()) continue;
        if (!B->HasRubble()) {
            if (!bHaveAll) Sim->frozenBoxes(All), bHaveAll = true;
            B->SetRubble(All, {}, true);
        } else if (!Frozen.empty() || !Gone.empty()) {
            B->SetRubble(Frozen, Gone, false);
        }
    }
}

void ADestructDebris::SyncPlayer() {
    // Heavy debris stops, carries and pushes the player, and bears its weight (UDestructPlayerDebris); in the debris
    // world the player's capsule shoves only the lighter pieces aside.
    ACharacter* C = UGameplayStatics::GetPlayerCharacter(this, 0);
    UDestructPlayerDebris* PD = FindComponentByClass<UDestructPlayerDebris>();
    if (!PD) {
        PD = NewObject<UDestructPlayerDebris>(this, TEXT("PlayerDebris"));
        PD->RegisterComponent();
    }
    PD->Update(W(), C);
    const UCapsuleComponent* Cap = C ? C->GetCapsuleComponent() : nullptr;
    if (!Cap || Cap->GetCollisionEnabled() == ECollisionEnabled::NoCollision) {
        if (PlayerSolid != INDEX_NONE) W().removeSolid(uint32(PlayerSolid));
        PlayerSolid = INDEX_NONE;
        return;
    }
    const FVector At = Cap->GetComponentLocation() / 100.0;
    if (PlayerSolid == INDEX_NONE) {
        const double R = Cap->GetScaledCapsuleRadius() / 100.0, HalfH = Cap->GetScaledCapsuleHalfHeight() / 100.0;
        const uint32 Id = W().addCapsuleSolid(Eigen::Vector3d(At.X, At.Y, At.Z), FMath::Max(0.0, HalfH - R), R);
        PlayerSolid = Id == UINT32_MAX ? INDEX_NONE : int32(Id);
        if (Id != UINT32_MAX) W().setPushLimit(Id, UDestructPlayerDebris::PushLimit);
    } else if (FVector::Dist(At, PlayerAt) > 3.0) {
        // Further than the player can run or fall in a frame: a respawn or teleport, not a sweep through debris.
        W().teleportSolid(uint32(PlayerSolid), Eigen::Vector3d(At.X, At.Y, At.Z), Eigen::Quaterniond::Identity());
    } else if (!At.Equals(PlayerAt, 1e-4)) {
        W().moveSolid(uint32(PlayerSolid), Eigen::Vector3d(At.X, At.Y, At.Z), Eigen::Quaterniond::Identity());
    }
    PlayerAt = At;
}

void ADestructDebris::Redraw() {
    // Every piece that moved in the last step is drawn between its last two poses (they change every frame
    // until it stops), plus pieces added or removed since the last frame.
    ReportMotion();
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
        Pieces->BatchUpdateInstancesTransforms(Lo, Range, true, false, false);
    } else {
        for (const uint32 S : Moved)
            if (int32(S) <= Hi) Pieces->UpdateInstanceTransform(int32(S), Xf(int32(S)), true, false, false);
        for (const int32 S : Changed)
            if (S <= Hi) Pieces->UpdateInstanceTransform(S, Xf(S), true, false, false);
    }
    // (Without making the render state again: the instance changes are sent at the end of the frame by themselves,
    // and a new render state each frame redoes the whole mesh's scene, ray-tracing and draw-command data.)
    Changed.Reset();
}

void ADestructDebris::ReportMotion() {
    // Velocities from the drawn positions (the world's own velocity() takes a body lock per piece): a piece that lost
    // over 4 m/s between two redraws struck something, with half its mass times the speed it lost (squared) of
    // energy; one moving faster than 3 m/s drags the air along with it.
    ADestructEffects* FX = Sim ? ADestructEffects::Get(GetWorld()) : nullptr;
    // Over the steps the world took since the last redraw, not the frame's time: a frame can take none (above the
    // step rate) or many (after a hitch, a screenshot say), and a move divided by the wrong time reads as a blow.
    if (!FX || AdvancedSteps <= 0) return;
    ++Redraws;
    const float Dt = float(AdvancedSteps * Sim->stepSeconds());
    for (const uint32 Slot : Sim->movedSlots()) {
        const int32 S = int32(Slot);
        if (!Sim->hasPiece(Slot) || !SlotMass.IsValidIndex(S) || !SlotSize.IsValidIndex(S)) continue;
        if (Motion.Num() <= S) Motion.SetNum(S + 1);
        FMotion& M = Motion[S];
        const dc::physics::Pose Pose = Sim->pose(Slot);
        const FVector3f P = FVector3f(Pose.p.x(), Pose.p.y(), Pose.p.z()) * 100.f;
        if (M.Seen + 1 == Redraws) {
            const FVector3f V = (P - M.P) / Dt;
            if (M.bV) {
                const float Lost = M.V.SizeSquared() - V.SizeSquared();
                if (Lost > 0 && (V - M.V).Size() > 400.f) {
                    const FColor C = SlotColour[S];
                    FX->Impact(FVector(P), FVector(M.V), 0.5 * SlotMass[S] * Lost * 1e-4,
                               FLinearColor(C.R / 255.f, C.G / 255.f, C.B / 255.f), C.A == 255, 100.f * SlotSize[S].GetMax());
                }
            }
            // Drag, 1/2 rho Cd A v^2 (Cd about 1 for a tumbling block), on its mean face area, over the frame.
            const float Speed = V.Size();
            const FVector3f Sz = SlotSize[S];
            const float Area = (Sz.X * Sz.Y + Sz.Y * Sz.Z + Sz.Z * Sz.X) / 3.f;
            if (Speed > 300.f && Area > 0.2f && FX->StirsAir(FVector(P))) {
                const float Ms = Speed / 100.f;
                FX->DragAir(FVector(P), FVector(V / Speed * (0.5f * 1.2f * Area * Ms * Ms * Dt)), FVector(V));
            }
            M.V = V;
            M.bV = true;
        } else {
            M.bV = false;
        }
        M.P = P;
        M.Seen = Redraws;
    }
}
