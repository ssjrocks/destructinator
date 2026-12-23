// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructVehicle.h"

#include "DestructBuilding.h"
#include "DestructDebris.h"
#include "Physics/DebrisWorld.h"
#include "SoftBody/VehicleDesigns.h"

#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "ProceduralMeshComponent.h"
#include "UObject/ConstructorHelpers.h"

namespace {

using dc::softbody::PanelKind;

constexpr int32 kInner = 4;  // the section for the inside of every panel

Eigen::Vector3d ToM(const FVector& Cm) { return Eigen::Vector3d(Cm.X, Cm.Y, Cm.Z) / 100.0; }

FTransform ToTransform(const dc::physics::Pose& P) {
    return FTransform(FQuat(P.q.x(), P.q.y(), P.q.z(), P.q.w()), FVector(P.p.x(), P.p.y(), P.p.z()) * 100.0);
}

ADestructDebris* FindDebris(UWorld* World) {  // without spawning one
    if (!World) return nullptr;
    TActorIterator<ADestructDebris> It(World);
    return It ? *It : nullptr;
}

}  // namespace

ADestructVehicle::ADestructVehicle() {
    PrimaryActorTick.bCanEverTick = true;
    // Like the crane: after the buildings; the debris, which steps the soft body, comes after this.
    PrimaryActorTick.TickGroup = TG_PostPhysics;
    Root = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
    RootComponent = Root;
    Root->SetMobility(EComponentMobility::Movable);
    Hull = CreateDefaultSubobject<UProceduralMeshComponent>(TEXT("Hull"));
    Hull->SetupAttachment(Root);
    Hull->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Hull->bUseAsyncCooking = true;
    Bump = CreateDefaultSubobject<UBoxComponent>(TEXT("Bump"));
    Bump->SetupAttachment(Root);
    Bump->SetCollisionProfileName(TEXT("BlockAllDynamic"));
    Bump->SetHiddenInGame(true);
    static ConstructorHelpers::FObjectFinder<UStaticMesh> CylF(TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
    static ConstructorHelpers::FObjectFinder<UMaterialInterface> MatF(TEXT("/Game/Destruct/M_Structure.M_Structure"));
    WheelMesh = CylF.Object;
    BaseMaterial = MatF.Object;
}

ADestructVehicle* ADestructVehicle::Spawn(UWorld* World, const FString& Kind, const FVector& Ground, double YawDeg,
                                          FString& Why) {
    if (!World || !World->IsGameWorld()) {
        Why = TEXT("not a game world");
        return nullptr;
    }
    FActorSpawnParameters P;
    P.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    ADestructVehicle* V = World->SpawnActor<ADestructVehicle>(Ground, FRotator(0, YawDeg, 0), P);
    if (!V) {
        Why = TEXT("couldn't spawn it");
        return nullptr;
    }
    if (!V->MakeCore(Kind, Ground, YawDeg, Why)) {
        V->Destroy();
        return nullptr;
    }
    return V;
}

TArray<ADestructVehicle*> ADestructVehicle::All(UWorld* World) {
    TArray<ADestructVehicle*> Out;
    if (World)
        for (TActorIterator<ADestructVehicle> It(World); It; ++It)
            if (It->Core) Out.Add(*It);
    return Out;
}

ADestructVehicle* ADestructVehicle::Nearest(UWorld* World, const FVector& Cm, double RangeCm) {
    ADestructVehicle* Best = nullptr;
    double BestD = RangeCm;
    for (ADestructVehicle* V : All(World)) {
        const double D = FVector::Dist2D(V->Centre(), Cm);
        if (D <= BestD) Best = V, BestD = D;
    }
    return Best;
}

bool ADestructVehicle::MakeCore(const FString& Kind, const FVector& Ground, double YawDeg, FString& Why) {
    const FString K = Kind.ToLower();
    dc::softbody::VehicleSpec Spec;
    if (K == TEXT("sedan") || K == TEXT("car")) Spec = dc::softbody::sedan();
    else if (K == TEXT("truck")) Spec = dc::softbody::truck();
    else if (K == TEXT("tanker")) Spec = dc::softbody::tanker();
    else if (K == TEXT("bus")) Spec = dc::softbody::bus();
    else {
        Why = FString::Printf(TEXT("no vehicle called %s (sedan, truck, tanker, bus)"), *Kind);
        return false;
    }
    ADestructDebris* D = ADestructDebris::Get(GetWorld());
    if (!D) {
        Why = TEXT("no physics world");
        return false;
    }
    World = D->SharedWorld();  // (waits for any step on a worker; while held, the world steps in the debris' tick)
    Core = std::make_unique<dc::softbody::Vehicle>(*World, Spec, ToM(Ground), FMath::DegreesToRadians(YawDeg));
    const auto& F = Spec.frameNodes;
    Eigen::Vector3d Cb = Eigen::Vector3d::Zero();
    for (const int N : F) Cb += 0.25 * Spec.nodes[std::size_t(N)];
    const Eigen::Vector3d S = Spec.seat - Cb;
    SeatLocal = FVector(S.x(), S.y(), S.z());
    D->AddTickPrerequisiteActor(this);  // the debris steps the vehicle, with this frame's controls
    BuildMesh();
    Draw();
    return true;
}

void ADestructVehicle::BuildMesh() {
    const dc::softbody::VehicleSpec& Spec = Core->spec();
    Sections.SetNum(kInner + 1);
    for (int32 P = 0; P < int32(Spec.panels.size()); ++P) {
        Sections[int32(Spec.panels[std::size_t(P)].kind)].Panels.Add(P);
        Sections[kInner].Panels.Add(P);
    }
    // Paint by kind; glass, black trim and tyres, pale lamps, a dark inside.
    const FString K = Kind();
    const FLinearColor Paint = K == TEXT("bus")      ? FLinearColor(0.80f, 0.52f, 0.04f)
                               : K == TEXT("truck")  ? FLinearColor(0.75f, 0.75f, 0.72f)
                               : K == TEXT("tanker") ? FLinearColor(0.62f, 0.63f, 0.64f)
                                                     : FLinearColor(0.42f, 0.04f, 0.03f);
    const FLinearColor Colour[kInner + 1] = {Paint, FLinearColor(0.12f, 0.15f, 0.18f), FLinearColor(0.025f, 0.025f, 0.025f),
                                             FLinearColor(0.85f, 0.85f, 0.75f), FLinearColor(0.06f, 0.06f, 0.06f)};
    const float Metal[kInner + 1] = {K == TEXT("tanker") ? 0.7f : 0.4f, 0.6f, 0.0f, 0.3f, 0.0f};
    const float Rough[kInner + 1] = {0.35f, 0.08f, 0.8f, 0.2f, 0.9f};
    const TArray<FVector2D> NoUV;
    const TArray<FColor> NoColour;
    const TArray<FProcMeshTangent> NoTangents;
    for (int32 S = 0; S <= kInner; ++S) {
        FSection& Sec = Sections[S];
        const int32 N = Sec.Panels.Num();
        Sec.Verts.Init(FVector::ZeroVector, 4 * N);
        Sec.Normals.Init(FVector::UpVector, 4 * N);
        Sec.Tris.Reset(6 * N);
        // Each panel's quad is wound outward (right-handed about its normal); Unreal's front faces are wound the other
        // way about theirs: outside (0 3 1) (1 3 2), inside (0 1 3) (1 2 3).
        for (int32 I = 0; I < N; ++I) {
            const int32 B = 4 * I;
            if (S == kInner) Sec.Tris.Append({B, B + 1, B + 3, B + 1, B + 2, B + 3});
            else Sec.Tris.Append({B, B + 3, B + 1, B + 1, B + 3, B + 2});
        }
        Hull->CreateMeshSection(S, Sec.Verts, Sec.Tris, Sec.Normals, NoUV, NoColour, NoTangents, false);
        if (BaseMaterial) {
            UMaterialInstanceDynamic* M = UMaterialInstanceDynamic::Create(BaseMaterial, this);
            M->SetVectorParameterValue(TEXT("BaseColor"), Colour[S]);
            M->SetScalarParameterValue(TEXT("Metallic"), Metal[S]);
            M->SetScalarParameterValue(TEXT("Roughness"), Rough[S]);
            Hull->SetMaterial(S, M);
        }
    }
    UMaterialInstanceDynamic* TyreM = nullptr;
    if (BaseMaterial) {
        TyreM = UMaterialInstanceDynamic::Create(BaseMaterial, this);
        TyreM->SetVectorParameterValue(TEXT("BaseColor"), FLinearColor(0.03f, 0.03f, 0.03f));
        TyreM->SetScalarParameterValue(TEXT("Metallic"), 0.0f);
        TyreM->SetScalarParameterValue(TEXT("Roughness"), 0.9f);
    }
    for (int32 I = 0; I < Core->wheelCount(); ++I) {
        UStaticMeshComponent* W = NewObject<UStaticMeshComponent>(this);
        W->SetupAttachment(Root);
        W->SetStaticMesh(WheelMesh);
        W->SetMobility(EComponentMobility::Movable);
        W->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        if (TyreM) W->SetMaterial(0, TyreM);
        W->RegisterComponent();
        Wheels.Add(W);
    }
}

void ADestructVehicle::Draw() {
    if (!Core) return;
    const FTransform T = ToTransform(Core->framePose());
    SetActorTransform(T);
    Core->nodePositions(Nodes);
    FVector Lo(1e30), Hi(-1e30);
    auto Local = [&](int32 N) {
        const Eigen::Vector3f& X = Nodes[std::size_t(N)];
        return T.InverseTransformPosition(FVector(X.x(), X.y(), X.z()) * 100.0);
    };
    for (int32 N = 0; N < int32(Nodes.size()); ++N) {
        const FVector L = Local(N);
        Lo = Lo.ComponentMin(L), Hi = Hi.ComponentMax(L);
    }
    const dc::softbody::VehicleSpec& Spec = Core->spec();
    const TArray<FVector2D> NoUV;
    const TArray<FColor> NoColour;
    const TArray<FProcMeshTangent> NoTangents;
    for (int32 S = 0; S < Sections.Num(); ++S) {
        FSection& Sec = Sections[S];
        for (int32 I = 0; I < Sec.Panels.Num(); ++I) {
            const auto& Q = Spec.panels[std::size_t(Sec.Panels[I])].node;
            FVector C[4];
            for (int32 J = 0; J < 4; ++J) C[J] = Local(Q[std::size_t(J)]);
            FVector Nrm = FVector::CrossProduct(C[2] - C[0], C[3] - C[1]).GetSafeNormal();  // outward
            if (S == kInner) Nrm = -Nrm;
            for (int32 J = 0; J < 4; ++J) Sec.Verts[4 * I + J] = C[J], Sec.Normals[4 * I + J] = Nrm;
        }
        Hull->UpdateMeshSection(S, Sec.Verts, Sec.Normals, NoUV, NoColour, NoTangents);
    }
    // The cylinder (1 m across, 1 m long along its Z) turned so its axis is the wheel's axle (+Y).
    const FQuat Axle = FQuat::FindBetweenNormals(FVector::UpVector, FVector::RightVector);
    for (int32 I = 0; I < Wheels.Num(); ++I) {
        const FTransform W = ToTransform(Core->wheelPose(I));
        const auto& WS = Spec.wheels[std::size_t(I)];
        Wheels[I]->SetWorldTransform(FTransform(W.GetRotation() * Axle, W.GetLocation(),
                                                FVector(2 * WS.radius, 2 * WS.radius, WS.width)));
    }
    // The player's bump box: the body's bounds in its own frame, kept unless they change by 5 cm.
    const FVector Mid = 0.5 * (Lo + Hi), Half = 0.5 * (Hi - Lo);
    if (!Bump->GetRelativeLocation().Equals(Mid, 5.0)) Bump->SetRelativeLocation(Mid);
    if (!Bump->GetUnscaledBoxExtent().Equals(Half, 5.0)) Bump->SetBoxExtent(Half);
}

void ADestructVehicle::Tick(float DeltaSeconds) {
    Super::Tick(DeltaSeconds);
    if (!Core) return;
    if (ADestructDebris* D = FindDebris(GetWorld())) D->Join();
    // The blows it struck in the last frame's steps go to the buildings in the next (as a Jolt vehicle's do).
    const double Handed = Core->deliver();
    if (Handed > 0) {
        Delivered += Handed;
        Hardest = FMath::Max(Hardest, Handed);
        ++StruckFrames;
    }
    Core->setControls(Controls);
    TopKmh = FMath::Max(TopKmh, FMath::Abs(SpeedKmh()));
    LastMs = Core->lastStepMs();
    PeakMs = FMath::Max(PeakMs, LastMs);
    Draw();
}

void ADestructVehicle::EndPlay(const EEndPlayReason::Type Reason) {
    if (ADestructDebris* D = FindDebris(GetWorld())) D->Join();
    Core.reset();
    World.Reset();
    Super::EndPlay(Reason);
}

void ADestructVehicle::SetDrive(float Throttle, float Steer, bool bHandBrake) {
    Controls.throttle = FMath::Clamp(Throttle, -1.f, 1.f);
    Controls.steer = FMath::Clamp(Steer, -1.f, 1.f);
    Controls.handBrake = bHandBrake;
}

void ADestructVehicle::Launch(double Kmh) {
    if (!Core) return;
    if (ADestructDebris* D = FindDebris(GetWorld())) D->Join();
    Core->setVelocity(Core->forward() * (Kmh / 3.6));
}

void ADestructVehicle::SetTarget(ADestructBuilding* Building, int32 Member) {
    TargetBuilding = Building;
    TargetMember = Member;
}

void ADestructVehicle::SetPayload(int32 Group, double Kg) {
    if (!Core) return;
    if (ADestructDebris* D = FindDebris(GetWorld())) D->Join();
    Core->setPayload(Group, Kg);
}

FVector ADestructVehicle::Seat() const {
    return Core ? ToTransform(Core->framePose()).TransformPosition(SeatLocal * 100.0) : GetActorLocation();
}

FVector ADestructVehicle::Centre() const { return Core ? ToTransform(Core->framePose()).GetLocation() : GetActorLocation(); }

FVector ADestructVehicle::Forward() const {
    if (!Core) return GetActorForwardVector();
    const Eigen::Vector3d F = Core->forward();
    return FVector(F.x(), F.y(), 0).GetSafeNormal();
}

double ADestructVehicle::Length() const { return Core ? Core->spec().length * 100.0 : 0.0; }

double ADestructVehicle::SpeedKmh() const { return Core ? Core->speed() * 3.6 : 0.0; }

FString ADestructVehicle::Describe() const {
    if (!Core) return TEXT("none");
    const dc::softbody::Vehicle& V = *Core;
    const Eigen::Vector3d C = V.cabinPosition(), U = V.up(), F = V.forward();
    const double Tilt = FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(U.z(), -1.0, 1.0)));
    const double Heading = FMath::RadiansToDegrees(FMath::Atan2(F.y(), F.x()));
    FString Target;
    if (TargetMember != INDEX_NONE && TargetBuilding.IsValid())
        Target = FString::Printf(TEXT("; target member %d of %s %s"), TargetMember, *TargetBuilding->GetName(),
                                 TargetBuilding->IsMemberGone(TargetMember) ? TEXT("gone") : TEXT("standing"));
    // (tools/test_game.sh reads these fields by their order: add new ones at the end.)
    return FString::Printf(TEXT("%s %.1f km/h (top %.1f), gear %d at %.0f rpm, %d of %d wheels down, front crushed %.2f m, "
                                "%d beams broken, struck structure for %.1f kN s (hardest %.1f in a frame, %d frames), "
                                "at (%.1f, %.1f, %.2f) m heading %.0f deg, tilt %.1f deg; step %.2f ms (peak %.2f), %d substeps, "
                                "%d boxes near%s"),
                           *Kind(), V.speed() * 3.6, TopKmh, V.gear(), V.rpm(), V.wheelsOnGround(), V.wheelCount(),
                           V.frontCrush(), V.body().brokenCount(), Delivered / 1e3, Hardest / 1e3, StruckFrames, C.x(), C.y(),
                           C.z(), Heading, Tilt, LastMs, PeakMs, V.lastSubsteps(), V.obstacleCount(), *Target);
}
