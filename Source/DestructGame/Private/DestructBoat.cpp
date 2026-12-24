// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructBoat.h"
#include "DestructDebris.h"

#include "DestructCharacter.h"
#include "DestructTools.h"
#include "Physics/Blast.h"
#include "Water/Boats.h"
#include "Water/Hydrostatics.h"

#include "Components/StaticMeshComponent.h"
#include "Engine/CollisionProfile.h"
#include "Engine/StaticMesh.h"
#include "Engine/StaticMeshActor.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/CharacterMovementComponent.h"
#include "GameFramework/PlayerController.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "Misc/CommandLine.h"
#include "ProceduralMeshComponent.h"

#include <algorithm>
#include <cmath>
#include <vector>

DEFINE_LOG_CATEGORY_STATIC(LogDestructBoat, Log, All);

using dc::water::Vec3;

namespace {

constexpr double kStep = 1.0 / 120.0;
// Plating of a 24 m steel workboat, m: the shell (bottom and sides) and the deck.
constexpr double kShell = 0.008, kDeckPlate = 0.006;
// Kerf cut round a loop before the plate inside it falls out, m: a disc about 0.32 m across, what a torch cuts for "a
// hole". Until then a cut is a slot as long as the kerf and as wide as the tool's.
constexpr double kLoop = 1.0;

Vec3 ToCore(const FVector& Cm) { return Vec3(Cm.X, Cm.Y, Cm.Z) / 100.0; }
FVector ToCm(const Vec3& M) { return FVector(M.x(), M.y(), M.z()) * 100.0; }
FVector ToF(const Vec3& V) { return FVector(V.x(), V.y(), V.z()); }
Vec3 ToV(const FVector& F) { return Vec3(F.X, F.Y, F.Z); }

UMaterialInterface* StructureMaterial() {
    return LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Destruct/M_Structure.M_Structure"));
}

UMaterialInstanceDynamic* Paint(UMaterialInterface* Base, UObject* Outer, const FLinearColor& Colour, float Metallic,
                                float Roughness) {
    if (!Base) return nullptr;
    UMaterialInstanceDynamic* M = UMaterialInstanceDynamic::Create(Base, Outer);
    M->SetVectorParameterValue(TEXT("BaseColor"), Colour);
    M->SetScalarParameterValue(TEXT("Metallic"), Metallic);
    M->SetScalarParameterValue(TEXT("Roughness"), Roughness);
    return M;
}

// The point of triangle abc nearest p (Ericson, Real-Time Collision Detection, 5.1.5).
Vec3 NearestOnTriangle(const Vec3& p, const Vec3& a, const Vec3& b, const Vec3& c) {
    const Vec3 ab = b - a, ac = c - a, ap = p - a;
    const double d1 = ab.dot(ap), d2 = ac.dot(ap);
    if (d1 <= 0 && d2 <= 0) return a;
    const Vec3 bp = p - b;
    const double d3 = ab.dot(bp), d4 = ac.dot(bp);
    if (d3 >= 0 && d4 <= d3) return b;
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0 && d1 >= 0 && d3 <= 0) return a + ab * (d1 / (d1 - d3));
    const Vec3 cp = p - c;
    const double d5 = ab.dot(cp), d6 = ac.dot(cp);
    if (d6 >= 0 && d5 <= d6) return c;
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0 && d2 >= 0 && d6 <= 0) return a + ac * (d2 / (d2 - d6));
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0 && d4 - d3 >= 0 && d5 - d6 >= 0) return b + (c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6)));
    const double den = 1.0 / (va + vb + vc);
    return a + ab * (vb * den) + ac * (vc * den);
}

// The keel's depth under the surface at the hull's ends (as Vessel::draughtFore and draughtAft), m.
void Draughts(const dc::water::TriMesh& Hull, const dc::water::Pose& P, double Level, double& Fore, double& Aft) {
    const Eigen::AlignedBox3d Box = Hull.bounds();
    Fore = Level - P.toWorld(Vec3(Box.max().x(), 0, 0)).z();
    Aft = Level - P.toWorld(Vec3(Box.min().x(), 0, 0)).z();
}

}  // namespace

// ---------------------------------------------------------------------------------------------------------------
// The basin

ADestructWater::ADestructWater() {
    PrimaryActorTick.bCanEverTick = false;
    RootComponent = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
}

ADestructWater* ADestructWater::Get(UWorld* World, bool bSpawn) {
    if (!World || !World->IsGameWorld()) return nullptr;
    if (TActorIterator<ADestructWater> It(World); It) return *It;
    if (!bSpawn) return nullptr;
    FActorSpawnParameters P;
    P.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    ADestructWater* W = World->SpawnActor<ADestructWater>(FVector::ZeroVector, FRotator::ZeroRotator, P);
    if (W) W->Build();
    return W;
}

dc::water::Basin ADestructWater::Basin() const {
    dc::water::Basin B;
    B.water.level = Level;
    B.bed = Bed;
    // The slipway's toe stands for the west wall (the hull touches walls, not slopes).
    B.walls = Eigen::AlignedBox2d(Eigen::Vector2d(CentreX - HalfLength + SlipLength, CentreY - HalfWidth),
                                  Eigen::Vector2d(CentreX + HalfLength, CentreY + HalfWidth));
    return B;
}

UStaticMeshComponent* ADestructWater::AddPart(const TCHAR* Name, UStaticMesh* Mesh, const FTransform& Xf,
                                              UMaterialInterface* Material, bool bCollide) {
    UStaticMeshComponent* C = NewObject<UStaticMeshComponent>(this, Name);
    C->SetMobility(EComponentMobility::Movable);
    C->SetStaticMesh(Mesh);
    C->SetupAttachment(RootComponent);
    C->SetWorldTransform(Xf);
    if (Material) C->SetMaterial(0, Material);
    C->SetCollisionProfileName(bCollide ? UCollisionProfile::BlockAll_ProfileName : UCollisionProfile::NoCollision_ProfileName);
    C->RegisterComponent();
    Parts.Add(C);
    return C;
}

void ADestructWater::Build() {
    UStaticMesh* Cube = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube"));
    UStaticMesh* Plane = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Plane.Plane"));
    UMaterialInterface* Base = StructureMaterial();
    UMaterialInterface* Concrete = Paint(Base, this, FLinearColor(0.42f, 0.41f, 0.38f), 0.f, 0.85f);
    // Harbour water: dark green-grey, nearly opaque a hand's depth down, smooth.
    UMaterialInterface* Water = Paint(Base, this, FLinearColor(0.012f, 0.045f, 0.05f), 0.f, 0.04f);
    // Boxes in metres: lo and hi corners.
    auto Box = [&](const TCHAR* Name, const FVector& Lo, const FVector& Hi, UMaterialInterface* M) {
        AddPart(Name, Cube, FTransform(FRotator::ZeroRotator, (Lo + Hi) * 50.0, Hi - Lo), M, true);
    };
    const double X0 = CentreX - HalfLength, X1 = CentreX + HalfLength, Y0 = CentreY - HalfWidth, Y1 = CentreY + HalfWidth;
    const double Foot = Bed - 1.0;  // under the floor slab

    // The test block's ground is one 2 km slab: hide it and put four pieces of it round the basin's hole.
    for (TActorIterator<AStaticMeshActor> It(GetWorld()); It; ++It) {
        UStaticMeshComponent* G = It->GetStaticMeshComponent();
        UMaterialInterface* GMat = G ? G->GetMaterial(0) : nullptr;
        if (!GMat || !GMat->GetPathName().Contains(TEXT("M_Ground")) || !G->GetStaticMesh()) continue;
        const FBox B = G->Bounds.GetBox();
        const FBox L = G->GetStaticMesh()->GetBoundingBox();
        It->SetActorHiddenInGame(true);
        It->SetActorEnableCollision(false);
        auto Piece = [&](const TCHAR* Name, double Ax, double Ay, double Bx, double By) {  // cm
            if (Bx <= Ax || By <= Ay) return;
            const FVector Scale = FVector(Bx - Ax, By - Ay, B.GetSize().Z) / L.GetSize();
            const FVector Centre((Ax + Bx) / 2, (Ay + By) / 2, B.GetCenter().Z);
            AddPart(Name, G->GetStaticMesh(), FTransform(FRotator::ZeroRotator, Centre - L.GetCenter() * Scale, Scale), GMat, true);
        };
        const double HX0 = (X0 - Wall) * 100, HX1 = (X1 + Wall) * 100, HY0 = (Y0 - Wall) * 100, HY1 = (Y1 + Wall) * 100;
        Piece(TEXT("GroundA"), B.Min.X, B.Min.Y, B.Max.X, HY0);
        Piece(TEXT("GroundB"), B.Min.X, HY1, B.Max.X, B.Max.Y);
        Piece(TEXT("GroundC"), B.Min.X, HY0, HX0, HY1);
        Piece(TEXT("GroundD"), HX1, HY0, B.Max.X, HY1);
        break;
    }
    // Quay walls 1 m thick from the foot of the floor to the ground, the floor slab, and the slipway: a slab from the
    // quay at the west end down to the bed 20 m on (1 in 2, steep but walkable).
    Box(TEXT("WallS"), FVector(X0 - Wall, Y0 - Wall, Foot), FVector(X1 + Wall, Y0, 0), Concrete);
    Box(TEXT("WallN"), FVector(X0 - Wall, Y1, Foot), FVector(X1 + Wall, Y1 + Wall, 0), Concrete);
    Box(TEXT("WallW"), FVector(X0 - Wall, Y0, Foot), FVector(X0, Y1, 0), Concrete);
    Box(TEXT("WallE"), FVector(X1, Y0, Foot), FVector(X1 + Wall, Y1, 0), Concrete);
    Box(TEXT("Floor"), FVector(X0, Y0, Foot), FVector(X1, Y1, Bed), Concrete);
    {
        const double Run = SlipLength, Drop = -Bed, Len = FMath::Sqrt(Run * Run + Drop * Drop);
        const FVector Down = FVector(Run, 0, -Drop) / Len, Up(Drop / Len, 0, Run / Len);
        const FVector TopMid(X0 + Run / 2, CentreY, Bed / 2);
        const FRotator Pitch(-FMath::RadiansToDegrees(FMath::Atan2(Drop, Run)), 0, 0);
        AddPart(TEXT("Slipway"), Cube, FTransform(Pitch, (TopMid - Up * 0.5) * 100.0, FVector(Len, Y1 - Y0, 1.0)), Concrete, true);
        (void)Down;
    }
    // The water's surface (the plane mesh is 1 m square).
    // It casts no shadow: light goes through water, and what's under it (a sunk boat, the bed) is lit.
    UStaticMeshComponent* Surface = AddPart(TEXT("Water"), Plane, FTransform(FRotator::ZeroRotator, FVector(CentreX, CentreY, Level) * 100.0,
                                             FVector(X1 - X0, Y1 - Y0, 1.0)),
            Water, false);
    Surface->SetCastShadow(false);
    UE_LOG(LogDestructBoat, Log, TEXT("Basin: %.0f x %.0f m at (%.0f, %.0f), water at %.1f m, bed at %.1f m"), X1 - X0,
           Y1 - Y0, CentreX, CentreY, Level, Bed);
    // The debris world (rubble, props, the cars) had the whole slab too: it gets the same parts as its ground, so what
    // goes into the basin sinks to the bed, and the slipway leads down to it.
    if (ADestructDebris* D = ADestructDebris::Get(GetWorld())) {
        TArray<FTransform> Ground;
        for (const UStaticMeshComponent* C : Parts) {
            if (!C || !C->IsCollisionEnabled() || !C->GetStaticMesh()) continue;
            const FBox L = C->GetStaticMesh()->GetBoundingBox();
            const FTransform& X = C->GetComponentTransform();
            Ground.Add(FTransform(X.GetRotation(), X.TransformPosition(L.GetCenter()), L.GetSize() * X.GetScale3D() / 100.0));
        }
        D->SetGround(Ground, Foot * 100.0);
    }
}

// ---------------------------------------------------------------------------------------------------------------
// The boat

ADestructBoat::ADestructBoat() {
    PrimaryActorTick.bCanEverTick = true;
    Hull = CreateDefaultSubobject<UProceduralMeshComponent>(TEXT("Hull"));
    Hull->SetMobility(EComponentMobility::Movable);
    Hull->bUseComplexAsSimpleCollision = true;
    Hull->SetCollisionProfileName(UCollisionProfile::BlockAll_ProfileName);
    RootComponent = Hull;
}

ADestructBoat* ADestructBoat::Get(UWorld* World, bool bSpawn) {
    if (!World || !World->IsGameWorld()) return nullptr;
    if (TActorIterator<ADestructBoat> It(World); It) return *It;
    if (!bSpawn) return nullptr;
    ADestructWater* W = ADestructWater::Get(World, true);
    if (!W) return nullptr;
    FActorSpawnParameters P;
    P.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    ADestructBoat* B = World->SpawnActor<ADestructBoat>(FVector::ZeroVector, FRotator::ZeroRotator, P);
    if (B) B->Launch(dc::water::workboat(), W->Basin(), W->Middle().X, W->Middle().Y, 0.0);
    return B;
}

void ADestructBoat::Launch(const dc::water::VesselSpec& Spec, const dc::water::Basin& Basin, double X, double Y, double Yaw) {
    Sim = std::make_unique<dc::water::Vessel>(Spec, Basin);
    Sim->place(X, Y, Yaw);
    FirstHole = int32(Sim->spec().openings.size());
    BuildMeshes();
    UpdatePose();
    UE_LOG(LogDestructBoat, Log, TEXT("Boat: %s launched: %s"), UTF8_TO_TCHAR(Spec.name.c_str()), *Describe());
}

void ADestructBoat::BuildMeshes() {
    Base = StructureMaterial();
    const dc::water::TriMesh& M = Sim->spec().hull;
    const double Deck = M.bounds().max().z();
    // The boot top: the red bottom paint up to the first waterline of the hull's offsets 10 cm or more over the line
    // it floats at, so the paint's edge runs along the triangles' edges.
    const double Float = 0.5 * (Sim->draughtFore() + Sim->draughtAft()) + 0.1;
    double Boot = Deck;
    for (const Vec3& P : M.v)
        if (P.z() >= Float && P.z() < Boot) Boot = P.z();
    // Each corner's normal is the area-weighted mean of the faces round its vertex that lie within 35 degrees of its
    // own face, so the round bilge shades smooth and the deck edge, stem and transom stay sharp.
    const std::size_t NT = M.t.size();
    std::vector<Vec3> Fn(NT, Vec3::Zero());
    std::vector<double> Fa(NT, 0.0);
    std::vector<std::vector<int>> Around(M.v.size());
    for (std::size_t I = 0; I < NT; ++I) {
        const Vec3 N = (M.v[M.t[I][1]] - M.v[M.t[I][0]]).cross(M.v[M.t[I][2]] - M.v[M.t[I][0]]);
        Fa[I] = 0.5 * N.norm();
        if (Fa[I] > 0) Fn[I] = N.normalized();
        for (int K = 0; K < 3; ++K) Around[M.t[I][K]].push_back(int(I));
    }
    const double Crease = FMath::Cos(FMath::DegreesToRadians(35.0));
    TArray<FVector> V[3], N[3];
    TArray<int32> T[3];
    TArray<FVector2D> UV[3];
    for (std::size_t I = 0; I < NT; ++I) {
        if (Fa[I] <= 0) continue;
        const Vec3 C = (M.v[M.t[I][0]] + M.v[M.t[I][1]] + M.v[M.t[I][2]]) / 3.0;
        const int S = (Fn[I].z() > 0.9 && C.z() > Deck - 0.01) ? 2 : C.z() < Boot ? 0 : 1;  // bottom, topsides, deck
        for (int K : {0, 2, 1}) {  // Unreal's front faces wind the other way round (KismetProceduralMeshLibrary)
            const int Vi = M.t[I][K];
            Vec3 Sum = Vec3::Zero();
            for (int F : Around[Vi])
                if (Fn[F].dot(Fn[I]) > Crease) Sum += Fa[F] * Fn[F];
            const Vec3& P = M.v[Vi];
            T[S].Add(V[S].Num());
            V[S].Add(ToCm(P));
            N[S].Add(ToF(Sum.normalized()));
            UV[S].Add(FVector2D(P.x(), P.y() + P.z()) * 0.5);
        }
    }
    const TArray<FLinearColor> NoColours;
    const TArray<FProcMeshTangent> NoTangents;
    for (int S = 0; S < 3; ++S) Hull->CreateMeshSection_LinearColor(S, V[S], T[S], N[S], UV[S], NoColours, NoTangents, true);
    Hull->SetMaterial(0, Paint(Base, this, FLinearColor(0.32f, 0.045f, 0.03f), 0.f, 0.6f));   // antifouling red
    Hull->SetMaterial(1, Paint(Base, this, FLinearColor(0.02f, 0.035f, 0.07f), 0.1f, 0.45f)); // dark blue topsides
    Hull->SetMaterial(2, Paint(Base, this, FLinearColor(0.16f, 0.19f, 0.15f), 0.f, 0.8f));    // green deck paint

    // On deck, body metres: the deckhouse aft over the engine room (its door to port is the engine room's
    // companionway, open: the core's opening of that name), the wheelhouse on it with windows all round, the hold's
    // hatch coaming and cover, a mast. Their weight is in the hull's mass and centre of gravity, and the corners of
    // the deckhouse, wheelhouse roof and coaming are the core's contact points (dc::water::workboat).
    UStaticMesh* Cube = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube"));
    UMaterialInterface* White = Paint(Base, this, FLinearColor(0.75f, 0.75f, 0.72f), 0.f, 0.5f);
    UMaterialInterface* Glass = Paint(Base, this, FLinearColor(0.03f, 0.05f, 0.06f), 0.6f, 0.08f);
    UMaterialInterface* Dark = Paint(Base, this, FLinearColor(0.01f, 0.01f, 0.01f), 0.f, 0.9f);
    UMaterialInterface* Grey = Paint(Base, this, FLinearColor(0.2f, 0.21f, 0.2f), 0.3f, 0.6f);
    UMaterialInterface* Yellow = Paint(Base, this, FLinearColor(0.8f, 0.55f, 0.05f), 0.2f, 0.5f);
    auto Box = [&](const TCHAR* Name, const FVector& Lo, const FVector& Hi, UMaterialInterface* Mat, bool bCollide) {
        UStaticMeshComponent* C = NewObject<UStaticMeshComponent>(this, Name);
        C->SetMobility(EComponentMobility::Movable);
        C->SetStaticMesh(Cube);
        C->SetupAttachment(Hull);
        C->SetRelativeTransform(FTransform(FRotator::ZeroRotator, (Lo + Hi) * 50.0, Hi - Lo));
        C->SetMaterial(0, Mat);
        C->SetCollisionProfileName(bCollide ? UCollisionProfile::BlockAll_ProfileName : UCollisionProfile::NoCollision_ProfileName);
        C->RegisterComponent();
        Parts.Add(C);
    };
    const double D = Deck;
    Box(TEXT("Deckhouse"), FVector(-9.0, -1.6, D), FVector(-3.2, 1.6, D + 2.3), White, true);
    Box(TEXT("Door"), FVector(-6.4, -1.62, D + 0.3), FVector(-5.6, -1.58, D + 1.7), Dark, false);
    Box(TEXT("Wheelhouse"), FVector(-7.6, -1.6, D + 2.3), FVector(-4.2, 1.6, D + 3.0), White, true);
    Box(TEXT("Windows"), FVector(-7.55, -1.55, D + 3.0), FVector(-4.25, 1.55, D + 3.9), Glass, true);
    Box(TEXT("Roof"), FVector(-7.8, -1.7, D + 3.9), FVector(-4.0, 1.7, D + 4.2), White, true);
    Box(TEXT("Mast"), FVector(-6.0, -0.08, D + 4.2), FVector(-5.84, 0.08, D + 7.2), Yellow, false);
    Box(TEXT("Coaming"), FVector(-0.75, -1.0, D), FVector(1.75, 1.0, D + 0.6), Grey, true);
    Box(TEXT("HatchCover"), FVector(-0.8, -1.05, D + 0.6), FVector(1.8, 1.05, D + 0.7), Grey, true);
}

void ADestructBoat::UpdatePose() {
    const dc::water::Pose P = Sim->pose();
    // Unreal's matrices take row vectors: rows are the body axes in world terms (the columns of R).
    FMatrix M = FMatrix::Identity;
    for (int R = 0; R < 3; ++R)
        for (int C = 0; C < 3; ++C) M.M[R][C] = P.R(C, R);
    SetActorLocationAndRotation(ToCm(P.p), FQuat(M));
}

void ADestructBoat::Wake() {
    bAsleep = false;
    Still = 0;
}

void ADestructBoat::Tick(float DeltaSeconds) {
    Super::Tick(DeltaSeconds);
    if (!Sim || bAsleep) return;
    Accumulator += FMath::Min(double(DeltaSeconds), 0.1);
    int32 N = 0;
    while (Accumulator >= kStep && N < 12) {
        Sim->step(kStep);
        Accumulator -= kStep;
        ++N;
        ++Steps;
    }
    if (N == 12) Accumulator = 0;  // behind: slow it down rather than fall further behind
    UpdatePose();
    // Asleep once still for 2 s with no water moving; a cut, a blast or a script wakes it.
    double Flow = 0;
    for (std::size_t I = 0; I < Sim->spec().openings.size(); ++I) Flow += std::abs(Sim->flow(int(I)));
    const bool bStill = Sim->velocity().norm() < 1e-3 && Sim->spin().norm() < 1e-4 && Flow < 1e-6;
    Still = bStill ? Still + DeltaSeconds : 0.0;
    if (Still > 2.0) bAsleep = true;
}

void ADestructBoat::Mark(const FVector& Body, const FVector& BodyNormal, double Width, double Height, int32 Index) {
    static UStaticMesh* Cylinder = LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
    UStaticMeshComponent* C = Marks.IsValidIndex(Index) ? Marks[Index].Get() : nullptr;
    if (!C) {
        C = NewObject<UStaticMeshComponent>(this);
        C->SetMobility(EComponentMobility::Movable);
        C->SetStaticMesh(Cylinder);
        C->SetupAttachment(Hull);
        C->SetMaterial(0, Paint(Base, this, FLinearColor(0.005f, 0.005f, 0.005f), 0.f, 0.95f));
        C->SetCollisionProfileName(UCollisionProfile::NoCollision_ProfileName);
        C->RegisterComponent();
        Marks.Add(C);
    }
    // A dark disc (a slot: a long one, upright on the sides) just proud of the plate, its axis along the normal.
    const FVector Nn = BodyNormal.GetSafeNormal(1e-6, FVector(0, 0, -1));
    const FRotator Rot = FMath::Abs(Nn.Z) > 0.9 ? FRotationMatrix::MakeFromZX(Nn, FVector::ForwardVector).Rotator()
                                                : FRotationMatrix::MakeFromZY(Nn, FVector::UpVector).Rotator();
    C->SetRelativeTransform(FTransform(Rot, Body * 100.0 + Nn * 0.4, FVector(FMath::Max(Width, 0.01), FMath::Max(Height, 0.01), 0.004)));
}

double ADestructBoat::PlateAt(const FVector& Point) const {
    return Sim && Sim->pose().toBody(ToCore(Point)).z() > Sim->spec().hull.bounds().max().z() - 0.05 ? kDeckPlate : kShell;
}

FString ADestructBoat::Cut(const FVector& Point, const FVector& Normal, double RemovedM2, double KerfM) {
    if (!Sim || RemovedM2 <= 0 || KerfM <= 0) return TEXT("makes no impression on the hull's steel");
    const dc::water::Pose P = Sim->pose();
    const Vec3 B = P.toBody(ToCore(Point));
    const double Deck = Sim->spec().hull.bounds().max().z();
    if (B.z() > Deck + 0.05) return TEXT("above the deck: a cut here lets no water in");
    const bool bDeck = B.z() > Deck - 0.05;
    const FVector Body = ToF(B);
    FCut* C = Cuts.FindByPredicate([&Body](const FCut& X) { return FVector::Dist(X.Body, Body) < 0.25; });
    if (!C) {
        C = &Cuts.AddDefaulted_GetRef();
        C->Body = Body;
        C->Normal = ToF(P.R.transpose() * ToV(Normal));
    }
    C->Kerf = FMath::Max(C->Kerf, KerfM);
    C->Length += RemovedM2 / (bDeck ? kDeckPlate : kShell);
    const bool bOut = C->Length >= kLoop;
    const double Across = C->Length / UE_DOUBLE_PI;
    const double Area = bOut ? UE_DOUBLE_PI * Across * Across / 4 : C->Kerf * C->Length;
    const double Height = bOut ? Across : 0.0;  // a slot counts as a point; a hole as round
    const bool bNew = C->Opening == INDEX_NONE;
    if (bNew) C->Opening = Sim->addHole(P.toWorld(B), Area, Height, "cut");
    else Sim->setOpeningArea(C->Opening, Area, Height);
    if (C->MarkIndex == INDEX_NONE) C->MarkIndex = Marks.Num();
    Mark(C->Body, C->Normal, bOut ? Across : C->Kerf, bOut ? Across : C->Length, C->MarkIndex);
    Wake();
    const dc::water::Opening& O = Sim->spec().openings[C->Opening];
    const FString Room = UTF8_TO_TCHAR(Sim->spec().compartments[O.a].name.c_str());
    const TCHAR* Under = P.toWorld(B).z() < Sim->basin().water.level ? TEXT(", under the water") : TEXT("");
    if (bNew)
        UE_LOG(LogDestructBoat, Log, TEXT("Boat: a cut started at (%.2f %.2f %.2f) on the hull, into the %s%s"), B.x(), B.y(), B.z(),
               *Room, Under);
    if (bOut && !C->bOut) UE_LOG(LogDestructBoat, Log, TEXT("Boat: cut out a %.0f cm hole into the %s%s"), 100.0 * Across, *Room, Under);
    C->bOut = bOut;
    if (bOut) return FString::Printf(TEXT("cut out a %.0f cm hole into the %s%s"), 100.0 * Across, *Room, Under);
    return FString::Printf(TEXT("a %.0f cm kerf into the %s, %.0f cm^2 open%s; %.0f cm more and the plate falls out"),
                           100.0 * C->Length, *Room, 1e4 * Area, Under, 100.0 * (kLoop - C->Length));
}

int32 ADestructBoat::Hole(const FVector& Body, double Area, const FString& Name) {
    if (!Sim) return INDEX_NONE;
    const dc::water::Pose P = Sim->pose();
    const int32 I = Sim->addHole(P.toWorld(ToV(Body)), Area, -1, TCHAR_TO_UTF8(*Name));
    // The mark faces out across from the centreline, or down under the bottom.
    const FVector Out = FMath::Abs(Body.Y) > 0.3 ? FVector(0, FMath::Sign(Body.Y), 0) : FVector(0, 0, -1);
    const double Across = 2.0 * FMath::Sqrt(Area / UE_DOUBLE_PI);
    Mark(Body, Out, Across, Across, INDEX_NONE);
    Wake();
    return I;
}

void ADestructBoat::ApplyBlast(const FVector& At, const FVector& Normal, double KgOnHull, double KgTnt) {
    if (!Sim || KgTnt <= 0) return;
    const dc::water::Pose P = Sim->pose();
    const dc::water::TriMesh& M = Sim->spec().hull;
    const Vec3 A = ToCore(At);
    const double Reach = dc::physics::blastReach(KgTnt);
    const Eigen::AlignedBox3d Box = M.bounds();
    if ((P.toBody(A) - Box.center()).norm() > Reach + 0.5 * Box.sizes().norm()) return;
    const double Deck = Box.max().z();

    // Against the shell (the block lies on the face it was put on, 2.5 cm off it): a cutting charge. The steel-cutting
    // rule the game uses on members (FM 3-34.214, P = 3/8 A) gives the section it cuts; through the plate that is a
    // cut that long, the perimeter of the hole it blows out.
    const Vec3 Face = P.toBody(ToCore(At - Normal * 2.5));
    double Best = 1e300;
    Vec3 Near = Vec3::Zero(), NearN = Vec3::UnitZ();
    for (const dc::water::Tri& T : M.t) {
        const Vec3 Q = NearestOnTriangle(Face, M.v[T[0]], M.v[T[1]], M.v[T[2]]);
        const double D2 = (Q - Face).squaredNorm();
        const Vec3 N = (M.v[T[1]] - M.v[T[0]]).cross(M.v[T[2]] - M.v[T[0]]);
        if (D2 < Best && N.squaredNorm() > 0) {
            Best = D2;
            Near = Q;
            NearN = N.normalized();
        }
    }
    FString Breach = TEXT("no breach");
    if (KgOnHull > 0 && Best < 0.1 * 0.1 && Near.z() < Deck + 0.05) {
        const double Plate = Near.z() > Deck - 0.05 ? kDeckPlate : kShell;
        const double Length = KgOnHull / C4ToCut(EDestructMaterial::Steel, 1.0, Plate) / Plate;
        const double Across = Length / UE_DOUBLE_PI;
        const int32 I = Sim->addHole(P.toWorld(Near), UE_DOUBLE_PI * Across * Across / 4, Across, "C4 breach");
        Mark(ToF(Near), ToF(NearN), Across, Across, INDEX_NONE);
        Breach = FString::Printf(TEXT("a %.0f cm hole into the %s"), 100.0 * Across,
                                 UTF8_TO_TCHAR(Sim->spec().compartments[Sim->spec().openings[I].a].name.c_str()));
    }
    // The blast on the hull in the air: each face turned toward it takes the reflected impulse over its area. (Under
    // the water a charge's shock and bubble act far harder; not modelled: docs/water.md.)
    const double Level = Sim->basin().water.level, Nearest = dc::physics::blastNearest(KgTnt);
    Vec3 Total = Vec3::Zero();
    for (const dc::water::Tri& T : M.t) {
        const Vec3 Pa = P.toWorld(M.v[T[0]]), Pb = P.toWorld(M.v[T[1]]), Pc = P.toWorld(M.v[T[2]]);
        const Vec3 N = (Pb - Pa).cross(Pc - Pa);
        const double Area = 0.5 * N.norm();
        const Vec3 C = (Pa + Pb + Pc) / 3.0;
        if (Area <= 0 || C.z() < Level) continue;
        const Vec3 Off = C - A;
        const double R = Off.norm();
        if (R > Reach || R <= 0) continue;
        const double Facing = -N.normalized().dot(Off) / R;
        if (Facing <= 0) continue;
        const Vec3 J = -N.normalized() * (dc::physics::blastFaceImpulse(std::max(R, Nearest), KgTnt) * Area * Facing);
        Sim->applyImpulse(C, J);
        Total += J;
    }
    Wake();
    UE_LOG(LogDestructBoat, Log, TEXT("Boat: blast at (%.0f %.0f %.0f), %.2f kg of it on the hull: %s, %.0f N s on the hull"), At.X, At.Y,
           At.Z, KgOnHull, *Breach, Total.norm());
}

FString ADestructBoat::Describe() const {
    if (!Sim) return TEXT("no boat");
    FString S = UTF8_TO_TCHAR(Sim->describe().c_str());
    const dc::water::VesselSpec& Spec = Sim->spec();
    for (std::size_t C = 0; C < Spec.compartments.size(); ++C)
        if (Sim->water(int(C)) > 0.005) S += FString::Printf(TEXT(", %s %.2f m3"), UTF8_TO_TCHAR(Spec.compartments[C].name.c_str()), Sim->water(int(C)));
    int32 Holes = 0;
    double Open = 0;
    for (int32 I = FirstHole; I < int32(Spec.openings.size()); ++I)
        if (Spec.openings[I].open && Spec.openings[I].area > 0) ++Holes, Open += Spec.openings[I].area;
    const TCHAR* State = Sim->submerged() ? TEXT("sunk") : Sim->capsized() ? TEXT("capsized") : Sim->aground() ? TEXT("aground") : TEXT("afloat");
    const dc::water::Pose P = Sim->pose();
    double Low = 1e300;
    for (const Vec3& V : Spec.hull.v) Low = std::min(Low, P.toWorld(V).z());
    for (const Vec3& V : Spec.contactPoints) Low = std::min(Low, P.toWorld(V).z());
    const FVector L = GetActorLocation() / 100.0;
    return S + FString::Printf(TEXT("; %d holes %.4f m2; %s%s; lowest point %.2f m; actor at (%.2f %.2f %.2f) m"), Holes, Open,
                               State, bAsleep ? TEXT(", at rest") : TEXT(""), Low, L.X, L.Y, L.Z);
}

FString ADestructBoat::Predict() const {
    if (!Sim) return TEXT("model: no boat");
    const dc::water::VesselSpec& Spec = Sim->spec();
    const dc::water::Water W = Sim->basin().water;
    // The compartments a hole made in play opens to the sea below the water at a pose. Each fills to the sea's level,
    // and its share of the hull gives no buoyancy (lost buoyancy); a hole above the water lets none in. The set is
    // found again at each equilibrium until it holds.
    auto OpenAt = [&](const dc::water::Pose& P) {
        std::vector<int> Out;
        for (int32 I = FirstHole; I < int32(Spec.openings.size()); ++I) {
            const dc::water::Opening& O = Spec.openings[I];
            if (!O.open || O.area <= 0 || O.b != dc::water::kSea || P.toWorld(O.at).z() - O.height / 2 >= W.level) continue;
            if (std::find(Out.begin(), Out.end(), O.a) == Out.end()) Out.push_back(O.a);
        }
        std::sort(Out.begin(), Out.end());
        return Out;
    };
    std::vector<int> Holed = OpenAt(Sim->pose());
    dc::water::Attitude A;
    for (int Round = 0; Round < 6; ++Round) {
        const dc::water::ExtraLoads Lost = [&](const dc::water::Pose& P, Vec3& F, Vec3& Mo) {
            for (int C : Holed) {
                const dc::water::Immersion Im = dc::water::immerse(Spec.compartments[C].mesh, P, W);
                F -= Spec.compartments[C].permeability * Im.force;
                Mo -= Spec.compartments[C].permeability * Im.moment;
            }
        };
        A = dc::water::Attitude();
        if (!dc::water::floatAt(Spec.hull, Spec.mass, Spec.cog, W, A, true, true, Lost))
            return FString::Printf(TEXT("model with %d compartments open to the sea: no equilibrium afloat, sinks"), int32(Holed.size()));
        const std::vector<int> Now = OpenAt(A.pose());
        if (Now == Holed) break;
        Holed = Now;
    }
    double Fore = 0, Aft = 0;
    Draughts(Spec.hull, A.pose(), W.level, Fore, Aft);
    return FString::Printf(TEXT("model with %d compartments open to the sea: z %.3f m, heel %.2f deg, trim %.2f deg, draught fore %.3f aft %.3f m"),
                           int32(Holed.size()), A.z, FMath::RadiansToDegrees(A.heel), FMath::RadiansToDegrees(A.trim), Fore, Aft);
}

bool ADestructBoat::RunCommand(UWorld* World, const TArray<FString>& A) {
    if (A.Num() == 0) return false;
    const FString& Cmd = A[0];
    auto F = [&A](int32 I) { return A.IsValidIndex(I) ? FCString::Atod(*A[I]) : 0.0; };
    ADestructBoat* B = Get(World, Cmd == TEXT("boat"));
    if (!B || !B->Sim) return false;
    if (Cmd == TEXT("boat") || Cmd == TEXT("boatinfo")) {
        UE_LOG(LogDestructBoat, Log, TEXT("DcScript: boat: %s"), *B->Describe());
        UE_LOG(LogDestructBoat, Log, TEXT("DcScript: boat %s"), *B->Predict());
    } else if (Cmd == TEXT("boathole") && A.Num() == 5) {
        // boathole X Y Z AREA: a hole of AREA m^2 at a body point (m).
        const int32 I = B->Hole(FVector(F(1), F(2), F(3)), F(4), TEXT("hole"));
        UE_LOG(LogDestructBoat, Log, TEXT("DcScript: boat: hole of %.3f m2 at (%.2f %.2f %.2f) into the %s"), F(4), F(1), F(2), F(3),
               UTF8_TO_TCHAR(B->Sim->spec().compartments[B->Sim->spec().openings[I].a].name.c_str()));
    } else if (Cmd == TEXT("boataim") && A.Num() == 5) {
        // boataim X Y Z DIST: the player, flying, DIST m off the hull at a body point (m), looking at it.
        APlayerController* PC = World->GetFirstPlayerController();
        ADestructCharacter* Player = PC ? Cast<ADestructCharacter>(PC->GetPawn()) : nullptr;
        if (!Player) return false;
        const dc::water::Pose P = B->Sim->pose();
        const Vec3 Body(F(1), F(2), F(3));
        const Vec3 Out = P.R * (std::abs(Body.y()) > 0.3 ? Vec3(0, Body.y() > 0 ? 1 : -1, 0) : Vec3(0, 0, -1));
        const FVector Eye = ToCm(P.toWorld(Body) + Out * F(4));
        Player->SetFlying(true);
        Player->SetActorLocation(Eye - FVector(0, 0, 70));  // the camera rides 70 cm over the capsule's middle
        if (UCharacterMovementComponent* Move = Player->GetCharacterMovement()) Move->StopMovementImmediately();
        PC->SetControlRotation((-ToF(Out)).Rotation());
        UE_LOG(LogDestructBoat, Log, TEXT("DcScript: boat: aiming at (%.2f %.2f %.2f) on the hull from %.1f m"), F(1), F(2), F(3), F(4));
    } else if (Cmd == TEXT("boatrun") && A.Num() == 2) {
        // boatrun T: T seconds of the boat's time at once, in its 120 Hz steps, all in this frame (for tests).
        const double T0 = FPlatformTime::Seconds();
        const int32 N = FMath::RoundToInt32(F(1) / kStep);
        for (int32 I = 0; I < N; ++I) B->Sim->step(kStep);
        B->Steps += N;
        B->UpdatePose();
        B->Wake();
        UE_LOG(LogDestructBoat, Log, TEXT("DcScript: boat: ran %.0f s of its time in %.1f s"), F(1), FPlatformTime::Seconds() - T0);
    } else if (Cmd == TEXT("boatplace") && A.Num() == 4) {
        // boatplace X Y YAW: afloat at rest at world (X, Y) m, heading YAW degrees.
        B->Sim->place(F(1), F(2), FMath::DegreesToRadians(F(3)));
        B->UpdatePose();
        B->Wake();
    } else {
        return false;
    }
    return true;
}

// ---------------------------------------------------------------------------------------------------------------

bool UDestructWaterSubsystem::DoesSupportWorldType(const EWorldType::Type Type) const {
    return Type == EWorldType::Game || Type == EWorldType::PIE;
}

void UDestructWaterSubsystem::OnWorldBeginPlay(UWorld& World) {
    Super::OnWorldBeginPlay(World);
    if (World.GetMapName().Contains(TEXT("TestBlock")) && !FParse::Param(FCommandLine::Get(), TEXT("DcNoBoat")))
        ADestructBoat::Get(&World, true);
}
