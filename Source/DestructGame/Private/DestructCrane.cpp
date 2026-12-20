// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructCrane.h"

#include "DestructBuilding.h"
#include "DestructDebris.h"

#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "UObject/ConstructorHelpers.h"

namespace {

// A mid-size crawler crane on wrecking-ball duty: a 36 m lattice boom slewing on a ring 2.5 m up, a drag line
// from the front of the cab. The ball hangs on about 15 m of cable where the boom can give it that.
constexpr double kBoom = 3600.0, kPivotHeight = 250.0, kCable = 1500.0;  // cm
constexpr double kMinBoomAngle = 20.0, kMaxBoomAngle = 80.0;           // degrees from level
constexpr double kClear = 30.0;          // cm between the hanging ball and the face it is rigged against
constexpr double kMaxHaul = 40.0;        // degrees from hanging straight the drag line hauls it back to
constexpr double kHaulSpeed = 2.0;       // m/s, the drag winch's line speed
constexpr double kHaulForce = 100e3;     // N, the most the drag winch pulls
// A swing dies down through the boom's and the cable's flexing and the air: an estimate, with the amplitude halving
// in about 40 s (a damping time of 30 s).
constexpr double kSwingDecay = 30.0;     // s
constexpr double kStep = 0.002;          // s, the ball's own step when no building steps it
constexpr double kMaxSimPerFrame = 1.0 / 30.0;  // as the buildings (ADestructBuilding::MaxSimPerFrame)
const Eigen::Vector3d kGravity(0, 0, -9.81);

FVector ToCm(const Eigen::Vector3d& M) { return FVector(M.x(), M.y(), M.z()) * 100.0; }
Eigen::Vector3d ToM(const FVector& Cm) { return Eigen::Vector3d(Cm.X, Cm.Y, Cm.Z) / 100.0; }

}  // namespace

ADestructCrane::ADestructCrane() {
    PrimaryActorTick.bCanEverTick = true;
    // After the buildings, which step the ball with their frames when it may touch them (TG_PrePhysics).
    PrimaryActorTick.TickGroup = TG_PostPhysics;
    Root = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
    RootComponent = Root;
    static ConstructorHelpers::FObjectFinder<UStaticMesh> CubeF(TEXT("/Engine/BasicShapes/Cube.Cube"));
    static ConstructorHelpers::FObjectFinder<UStaticMesh> CylF(TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
    static ConstructorHelpers::FObjectFinder<UStaticMesh> SphereF(TEXT("/Engine/BasicShapes/Sphere.Sphere"));
    auto Make = [this](const TCHAR* Name, UStaticMesh* Mesh) {
        UStaticMeshComponent* C = CreateDefaultSubobject<UStaticMeshComponent>(Name);
        C->SetupAttachment(Root);
        C->SetStaticMesh(Mesh);
        C->SetMobility(EComponentMobility::Movable);
        // Nothing collides with the crane in Unreal: the ball's contacts are DestructCore's, and the player and
        // debris pass through the crane (not modelled).
        C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        C->SetHiddenInGame(true);
        return C;
    };
    Body = Make(TEXT("Body"), CubeF.Object);
    Counterweight = Make(TEXT("Counterweight"), CubeF.Object);
    Boom = Make(TEXT("Boom"), CubeF.Object);
    Cable = Make(TEXT("Cable"), CylF.Object);
    DragLine = Make(TEXT("DragLine"), CylF.Object);
    BallMesh = Make(TEXT("Ball"), SphereF.Object);
}

ADestructCrane* ADestructCrane::Get(UWorld* World, bool bSpawn) {
    if (!World || !World->IsGameWorld()) return nullptr;
    if (TActorIterator<ADestructCrane> It(World); It) return *It;
    if (!bSpawn) return nullptr;
    FActorSpawnParameters P;
    P.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    ADestructCrane* C = World->SpawnActor<ADestructCrane>(FVector::ZeroVector, FRotator::ZeroRotator, P);
    if (!C) return nullptr;
    UMaterialInterface* Base = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Destruct/M_Structure.M_Structure"));
    auto Paint = [C, Base](UStaticMeshComponent* Part, const FLinearColor& Colour, float Metallic, float Roughness) {
        if (!Base) return;
        UMaterialInstanceDynamic* M = UMaterialInstanceDynamic::Create(Base, C);
        M->SetVectorParameterValue(TEXT("BaseColor"), Colour);
        M->SetScalarParameterValue(TEXT("Metallic"), Metallic);
        M->SetScalarParameterValue(TEXT("Roughness"), Roughness);
        Part->SetMaterial(0, M);
    };
    const FLinearColor Yellow(0.85f, 0.6f, 0.04f), Steel(0.1f, 0.1f, 0.1f);
    Paint(C->Body, Yellow, 0.3f, 0.5f);
    Paint(C->Boom, Yellow, 0.3f, 0.5f);
    Paint(C->Counterweight, FLinearColor(0.15f, 0.15f, 0.14f), 0.2f, 0.7f);
    Paint(C->Cable, Steel, 0.8f, 0.4f);
    Paint(C->DragLine, Steel, 0.8f, 0.4f);
    Paint(C->BallMesh, FLinearColor(0.08f, 0.08f, 0.08f), 0.9f, 0.45f);
    return C;
}

FString ADestructCrane::Rig(const FVector& Point, const FVector& Normal) {
    FVector N(Normal.X, Normal.Y, 0.0);
    if (!N.Normalize()) return TEXT("aim at the side of a wall or column, not a floor");
    const double R = Striker.radius * 100.0;
    const FVector Hang = Point + N * (R + kClear);
    // The boom's angle that gives the ball its usual cable, within what the boom can do.
    const double Want = FMath::Clamp((Hang.Z + kCable - kPivotHeight) / kBoom, FMath::Sin(FMath::DegreesToRadians(kMinBoomAngle)),
                                     FMath::Sin(FMath::DegreesToRadians(kMaxBoomAngle)));
    const double Angle = FMath::Asin(Want);
    const double TipZ = kPivotHeight + kBoom * FMath::Sin(Angle), CableCm = TipZ - Hang.Z;
    if (CableCm < 300.0) return TEXT("too high for the crane's 36 m boom");
    const double Reach = kBoom * FMath::Cos(Angle);
    const FVector Base = FVector(Hang.X, Hang.Y, 0.0) + N * Reach;
    // It needs ground to stand on, clear of the buildings.
    for (TActorIterator<ADestructBuilding> It(GetWorld()); It; ++It) {
        const FBox B = It->GetComponentsBoundingBox().ExpandBy(FVector(500.0, 500.0, 0.0));
        if (Base.X > B.Min.X && Base.X < B.Max.X && Base.Y > B.Min.Y && Base.Y < B.Max.Y)
            return TEXT("no room for the crane there: a building is in the way");
    }
    BasePoint = Base;
    Toward = -N;
    Pivot = Base + FVector(0, 0, kPivotHeight);
    Tip = FVector(Hang.X, Hang.Y, TipZ);
    Fairlead = Pivot + Toward * 250.0 - FVector(0, 0, 50.0);
    Striker = dc::structure::Striker{};
    Striker.anchor = ToM(Tip);
    Striker.cable = CableCm / 100.0;
    Striker.x = ToM(Hang);
    Striker.groundZ = 0.0;
    TargetPoint = Point;
    bRigged = true;
    bHauling = false;
    if (ADestructDebris* D = ADestructDebris::Get(GetWorld())) {
        if (DebrisSolid != INDEX_NONE) D->RemoveSolid(DebrisSolid);
        DebrisSolid = D->AddBallSolid(Hang, R);
        D->AddTickPrerequisiteActor(this);  // the debris steps with where the ball is this frame
    }
    for (UStaticMeshComponent* C : {Body.Get(), Counterweight.Get(), Boom.Get(), Cable.Get(), BallMesh.Get()})
        C->SetHiddenInGame(false);
    Draw();
    return FString();
}

void ADestructCrane::Remove() {
    bRigged = bHauling = false;
    if (ADestructDebris* D = ADestructDebris::Get(GetWorld()); D && DebrisSolid != INDEX_NONE) D->RemoveSolid(DebrisSolid);
    DebrisSolid = INDEX_NONE;
    for (UStaticMeshComponent* C : {Body.Get(), Counterweight.Get(), Boom.Get(), Cable.Get(), DragLine.Get(), BallMesh.Get()})
        C->SetHiddenInGame(true);
}

void ADestructCrane::SetHauling(bool bOn) {
    bOn = bOn && bRigged;
    if (bHauling && !bOn) Fastest = 0;  // let go: a new swing
    bHauling = bOn;
}

void ADestructCrane::TakeBall(const dc::structure::Striker& Moved) {
    Striker = Moved;
    CarriedFrame = GFrameCounter;
}

void ADestructCrane::UpdateHaul() {
    const FVector Ball = ToCm(Striker.x), FromTip = Ball - Tip;
    HangAngle = FMath::Acos(FMath::Clamp(-FromTip.Z / FMath::Max(FromTip.Size(), 1.0), -1.0, 1.0));
    // Air: 0.5 rho Cd A |v| v (Cd 0.5 for a ball), small but always there.
    const double Area = UE_DOUBLE_PI * Striker.radius * Striker.radius;
    Eigen::Vector3d F = -0.5 * 1.2 * 0.5 * Area * Striker.v.norm() * Striker.v - Striker.mass / kSwingDecay * Striker.v;
    if (bHauling) {
        // The drag winch hauls at its line speed until the ball is kMaxHaul out, then holds it there: holding a
        // pendulum out at angle a takes m g tan(a) sideways, and the rest brings the line to the speed wanted.
        const Eigen::Vector3d Dir = ToM(Fairlead - Ball).normalized();
        const double Along = Striker.v.dot(Dir);
        const double Want = HangAngle < FMath::DegreesToRadians(kMaxHaul) ? kHaulSpeed : 0.0;
        const double Hold = Striker.mass * 9.81 * FMath::Tan(FMath::Min(HangAngle, 1.2));
        F += FMath::Clamp(Hold + Striker.mass * (Want - Along) / 0.5, 0.0, kHaulForce) * Dir;
    }
    Striker.pull = F;
}

void ADestructCrane::Tick(float DeltaSeconds) {
    Super::Tick(DeltaSeconds);
    if (!bRigged) return;
    if (!CarriedThisFrame()) {
        // No building stepped it this frame: it is clear of them all, swinging free.
        const double T = FMath::Min<double>(DeltaSeconds, kMaxSimPerFrame);
        const int32 N = FMath::Max(1, FMath::CeilToInt(T / kStep));
        for (int32 K = 0; K < N; ++K) Striker.move(T / N, kGravity);
    }
    Fastest = FMath::Max(Fastest, Striker.v.norm());
    UpdateHaul();  // for the next frame's steps
    if (ADestructDebris* D = ADestructDebris::Get(GetWorld()); D && DebrisSolid != INDEX_NONE)
        D->MoveSolid(DebrisSolid, FTransform(ToCm(Striker.x)));
    Draw();
}

void ADestructCrane::Place(UStaticMeshComponent* C, const FVector& From, const FVector& To, double Thickness) {
    const FVector D = To - From;
    const double L = D.Size();
    if (L < 1.0) {
        C->SetWorldScale3D(FVector(0.01));
        return;
    }
    // The engine's cube and cylinder are 100 cm along each axis, centred: stretch along Z from one end to the other.
    C->SetWorldLocationAndRotation(From + 0.5 * D, FRotationMatrix::MakeFromZ(D / L).ToQuat());
    C->SetWorldScale3D(FVector(Thickness / 100.0, Thickness / 100.0, L / 100.0));
}

void ADestructCrane::Draw() {
    const FRotator Yaw(0.0, Toward.Rotation().Yaw, 0.0);
    Body->SetWorldLocationAndRotation(BasePoint + FVector(0, 0, 0.5 * kPivotHeight), Yaw);
    Body->SetWorldScale3D(FVector(6.5, 4.5, kPivotHeight / 100.0));
    Counterweight->SetWorldLocationAndRotation(BasePoint - Toward * 300.0 + FVector(0, 0, kPivotHeight + 80.0), Yaw);
    Counterweight->SetWorldScale3D(FVector(2.0, 4.0, 1.6));
    Place(Boom, Pivot, Tip, 90.0);
    const FVector Ball = ToCm(Striker.x);
    Place(Cable, Tip, Ball, 5.0);
    DragLine->SetHiddenInGame(!bHauling);
    if (bHauling) Place(DragLine, Fairlead, Ball, 4.0);
    BallMesh->SetWorldLocation(Ball);
    BallMesh->SetWorldScale3D(FVector(Striker.radius * 2.0));
}

FString ADestructCrane::Describe() const {
    if (!bRigged) return TEXT("no crane: aim at a wall or column and hold the mouse button to bring it in");
    const double Angle = FMath::RadiansToDegrees(HangAngle);
    const TCHAR* State = bHauling ? (Angle >= kMaxHaul - 1.0 ? TEXT("held back, let go to swing") : TEXT("hauling back"))
                                  : (Striker.v.norm() > 0.2 ? TEXT("swinging") : TEXT("hanging"));
    return FString::Printf(
        TEXT("ball %.1f m/s (fastest %.1f), %.0f deg out on %.1f m of cable, %s; hardest blow %.2f MN, %d blows, %d broken"),
        Striker.v.norm(), Fastest, Angle, Striker.cable, State, Striker.peakForce / 1e6, Striker.blows, Striker.broken);
}
