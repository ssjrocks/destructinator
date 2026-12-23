// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructCrane.h"

#include "DestructBuilding.h"
#include "DestructDebris.h"
#include "DestructTools.h"
#include "Physics/DebrisWorld.h"

#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "UObject/ConstructorHelpers.h"

namespace {

constexpr double kCable = 15.0;          // m of cable the ball usually hangs on
constexpr double kClear = 30.0;          // cm between the hanging ball and the face it is rigged against
constexpr double kMaxHaul = 40.0;        // degrees from hanging straight the drag line hauls it back to
constexpr double kHaulSpeed = 2.0;       // m/s, the drag winch's line speed
constexpr double kHaulForce = 100e3;     // N, the most the drag winch pulls
constexpr double kHoistSpeed = 1.0;      // m/s, the hoist's line speed
constexpr double kStep = 0.002;          // s, the ball's own step when no building steps it
constexpr double kMaxSimPerFrame = 1.0 / 30.0;  // as the buildings (ADestructBuilding::MaxSimPerFrame)
constexpr double kG = 9.81;
// The hoist is the crane's, whatever ball hangs on it: figures in weights of the 2.7 t ball.
constexpr double kBallWeight = 2700.0 * kG;
constexpr double kHoistPull = 2.0 * kBallWeight;  // N, the hoist lifts up to this (53 kN; a 50 t crane's winch pulls 58-73)
constexpr double kBrake = 3.0 * kBallWeight;      // N, its brake holds this
constexpr double kDrum = 0.05 * kBallWeight;      // N, brake off, the drum's own drag
const Eigen::Vector3d kGravity(0, 0, -kG);

// Parts, by index in ADestructCrane::Parts.
enum EPart : int32 {
    Chassis, Cab, Wheel0, Pad0 = Wheel0 + dc::physics::Crane::kWheels, Beam0 = Pad0 + dc::physics::Crane::kPads,
    Jack0 = Beam0 + dc::physics::Crane::kPads, Deck = Jack0 + dc::physics::Crane::kPads, Counterweight, UpperCab, Boom,
    NumParts
};

FVector ToCm(const Eigen::Vector3d& M) { return FVector(M.x(), M.y(), M.z()) * 100.0; }
Eigen::Vector3d ToM(const FVector& Cm) { return Eigen::Vector3d(Cm.X, Cm.Y, Cm.Z) / 100.0; }
FTransform ToXf(const dc::physics::Pose& P) {
    return FTransform(FQuat(P.q.x(), P.q.y(), P.q.z(), P.q.w()), FVector(P.p.x(), P.p.y(), P.p.z()) * 100.0);
}

}  // namespace

ADestructCrane::ADestructCrane() {
    PrimaryActorTick.bCanEverTick = true;
    // After the buildings, which step the ball with their frames when it may touch them (TG_PrePhysics); the debris,
    // which steps the crane, comes after this.
    PrimaryActorTick.TickGroup = TG_PostPhysics;
    Root = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
    RootComponent = Root;
    static ConstructorHelpers::FObjectFinder<UStaticMesh> CubeF(TEXT("/Engine/BasicShapes/Cube.Cube"));
    static ConstructorHelpers::FObjectFinder<UStaticMesh> CylF(TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
    static ConstructorHelpers::FObjectFinder<UStaticMesh> SphereF(TEXT("/Engine/BasicShapes/Sphere.Sphere"));
    auto Make = [this](const FString& Name, UStaticMesh* Mesh) {
        UStaticMeshComponent* C = CreateDefaultSubobject<UStaticMeshComponent>(*Name);
        C->SetupAttachment(Root);
        C->SetStaticMesh(Mesh);
        C->SetMobility(EComponentMobility::Movable);
        C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        C->SetHiddenInGame(true);
        return C;
    };
    for (int32 I = 0; I < NumParts; ++I) {
        const bool bWheel = I >= Wheel0 && I < Pad0;
        Parts.Add(Make(FString::Printf(TEXT("Part%d"), I), bWheel ? CylF.Object : CubeF.Object));
    }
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
    const FLinearColor Yellow(0.85f, 0.6f, 0.04f), Steel(0.1f, 0.1f, 0.1f), Tyre(0.03f, 0.03f, 0.03f),
        Grey(0.15f, 0.15f, 0.14f), Glass(0.2f, 0.25f, 0.3f);
    for (int32 I = 0; I < NumParts; ++I) {
        if (I >= Wheel0 && I < Pad0) Paint(C->Parts[I], Tyre, 0.0f, 0.9f);
        else if (I >= Pad0 && I < Deck) Paint(C->Parts[I], Grey, 0.4f, 0.6f);
        else if (I == Counterweight) Paint(C->Parts[I], Grey, 0.2f, 0.7f);
        else if (I == Cab || I == UpperCab) Paint(C->Parts[I], Glass, 0.5f, 0.2f);
        else Paint(C->Parts[I], Yellow, 0.3f, 0.5f);
    }
    Paint(C->Cable, Steel, 0.8f, 0.4f);
    Paint(C->DragLine, Steel, 0.8f, 0.4f);
    Paint(C->BallMesh, FLinearColor(0.08f, 0.08f, 0.08f), 0.9f, 0.45f);
    return C;
}

bool ADestructCrane::MakeCore(const FVector& Ground, double YawDeg, double BoomAngle, bool bRigged, double BallKg, FString& Why) {
    // It needs ground to stand on, clear of the buildings (its outriggers reach 3.7 m out, its ends 5.5 m).
    for (TActorIterator<ADestructBuilding> It(GetWorld()); It; ++It) {
        const FBox B = It->GetComponentsBoundingBox().ExpandBy(FVector(600.0, 600.0, 0.0));
        if (Ground.X > B.Min.X && Ground.X < B.Max.X && Ground.Y > B.Min.Y && Ground.Y < B.Max.Y) {
            Why = TEXT("no room for the crane there: a building is in the way");
            return false;
        }
    }
    ADestructDebris* D = ADestructDebris::Get(GetWorld());
    if (!D) {
        Why = TEXT("no physics world");
        return false;
    }
    if (DebrisSolid != INDEX_NONE) D->RemoveSolid(DebrisSolid);
    DebrisSolid = INDEX_NONE;
    Core.reset();
    World = D->SharedWorld();
    const Eigen::Vector3d At = ToM(Ground);
    const double Yaw = FMath::DegreesToRadians(YawDeg);
    dc::physics::CraneSpec Spec;
    Spec.ballMass = BallKg;
    Core = std::make_unique<dc::physics::Crane>(*World, At, Yaw, BoomAngle, Spec);
    if (bRigged) Core->place(At, Yaw, true);
    Controls = dc::physics::CraneControls{};
    Controls.outriggers = bRigged;
    Core->setControls(Controls);
    // The ball hangs under the tip, a metre clear of the ground at most kCable down.
    const Eigen::Vector3d Tip = Core->tip();
    Striker = dc::structure::Striker{};
    Striker.mass = BallKg;
    Striker.radius = BallRadius(BallKg);
    Striker.anchor = Tip;
    Striker.cable = FMath::Clamp(Tip.z() - Striker.radius - 1.0, 2.0, kCable);
    Striker.x = Tip - Eigen::Vector3d(0, 0, Striker.cable);
    Striker.groundZ = At.z();
    Striker.minCable = 2.0;
    Striker.maxCable = 60.0;
    Striker.reelPull = kHoistPull;
    Striker.maxTension = kBrake;
    bHauling = bDropping = false;
    Hoist = 0;
    HaulForce.setZero();
    Fastest = 0;
    DebrisSolid = D->AddBallSolid(ToCm(Striker.x), Striker.radius * 100.0);
    D->AddTickPrerequisiteActor(this);  // the debris steps the crane, with this frame's loads on it
    Show(true);
    Draw();
    return true;
}

FString ADestructCrane::Deliver(const FVector& Ground, double YawDeg, double BallKg) {
    FString Why;
    if (!MakeCore(FVector(Ground.X, Ground.Y, 0.0), YawDeg, 0.6, false, BallKg, Why)) return Why;
    TargetPoint = FVector::ZeroVector;
    return FString();
}

FString ADestructCrane::Rig(const FVector& Point, const FVector& Normal, double BallKg) {
    FVector N(Normal.X, Normal.Y, 0.0);
    if (!N.Normalize()) return TEXT("aim at the side of a wall or column, not a floor");
    // Where the ball should hang, and the boom angle that gives it its usual cable, within what the boom can do.
    const dc::physics::CraneSpec S;
    const double R = BallRadius(BallKg) * 100.0;
    const FVector Hang = Point + N * (R + kClear);
    const double RingZ = S.rideHeight + S.depth + S.padLift, FootZ = RingZ + S.boomFootZ;  // m, rigged
    const double Angle = FMath::Asin(FMath::Clamp((Hang.Z / 100.0 + kCable - FootZ) / S.boomLength,
                                                   FMath::Sin(S.minBoom + 0.02), FMath::Sin(S.maxBoom - 0.02)));
    const double TipZ = FootZ + S.boomLength * FMath::Sin(Angle);
    if (TipZ - Hang.Z / 100.0 < 3.0) return TEXT("too high for the crane's 30 m boom");
    // The carrier faces the face: the ring the boom's reach back from the ball, the carrier's centre ahead of it.
    const FVector Forward = -N;
    const FVector Ring = FVector(Hang.X, Hang.Y, 0.0) + N * (S.boomFootX + S.boomLength * FMath::Cos(Angle)) * 100.0;
    const FVector Centre = Ring - Forward * S.slewX * 100.0;
    FString Why;
    if (!MakeCore(Centre, Forward.Rotation().Yaw, Angle, true, BallKg, Why)) return Why;
    // The ball where it should hang: on the cable from the tip as it is.
    const Eigen::Vector3d Tip = Core->tip();
    Striker.cable = FMath::Max(2.0, Tip.z() - Hang.Z / 100.0);
    Striker.x = Tip - Eigen::Vector3d(0, 0, Striker.cable);
    TargetPoint = Point;
    Draw();
    return FString();
}

FString ADestructCrane::PlaceRigged(const FVector& Ground, double YawDeg, double BoomDeg, double CableM, double BallKg) {
    FString Why;
    if (!MakeCore(FVector(Ground.X, Ground.Y, 0.0), YawDeg, FMath::DegreesToRadians(BoomDeg), true, BallKg, Why)) return Why;
    const Eigen::Vector3d Tip = Core->tip();
    Striker.cable = FMath::Clamp(CableM, 2.0, 60.0);
    Striker.x = Tip - Eigen::Vector3d(0, 0, Striker.cable);
    TargetPoint = FVector::ZeroVector;
    Draw();
    return FString();
}

void ADestructCrane::Remove() {
    bHauling = bDropping = false;
    if (ADestructDebris* D = ADestructDebris::Get(GetWorld()); D && DebrisSolid != INDEX_NONE) D->RemoveSolid(DebrisSolid);
    DebrisSolid = INDEX_NONE;
    Core.reset();
    Show(false);
}

void ADestructCrane::EndPlay(const EEndPlayReason::Type Reason) {
    Core.reset();
    World.Reset();
    Super::EndPlay(Reason);
}

void ADestructCrane::SetDrive(float Throttle, float Steer, bool bHandBrake) {
    Controls.throttle = FMath::Clamp(Throttle, -1.f, 1.f);
    Controls.steer = FMath::Clamp(Steer, -1.f, 1.f);
    Controls.handBrake = bHandBrake;
}
void ADestructCrane::SetSlew(float Rate) { Controls.slew = FMath::Clamp(Rate, -1.f, 1.f); }
void ADestructCrane::SetLuff(float Rate) { Controls.luff = FMath::Clamp(Rate, -1.f, 1.f); }
void ADestructCrane::SetHoist(float Rate) { Hoist = FMath::Clamp(Rate, -1.f, 1.f); }
void ADestructCrane::SetOutriggers(bool bOut) { Controls.outriggers = bOut; }

void ADestructCrane::SetHauling(bool bOn) {
    bOn = bOn && Core;
    if (bHauling && !bOn) Fastest = 0;  // let go: a new swing
    bHauling = bOn;
}

FVector ADestructCrane::Seat() const {
    if (!Core) return GetActorLocation();
    const FTransform C = ToXf(Core->carrierPose());
    return C.TransformPosition(FVector(0.5 * Core->spec().length - 1.0, 0.0, 0.5 * Core->spec().depth + 0.8) * 100.0);
}

FVector ADestructCrane::OrbitCentre() const {
    if (!Core) return GetActorLocation();
    return ToXf(Core->upperPose()).GetLocation() + FVector(0, 0, 400.0);
}

double ADestructCrane::DistanceTo(const FVector& Cm) const {
    if (!Core) return 1e12;
    return FVector::Dist2D(ToXf(Core->carrierPose()).GetLocation(), Cm);
}

void ADestructCrane::PrepareBall() {
    if (PreparedFrame == GFrameCounter || !Core) return;
    PreparedFrame = GFrameCounter;
    // The cable hangs from the tip as the crane last stepped it, and moves with it.
    Striker.anchor = Core->tip();
    Striker.anchorV = Core->tipVelocity();
    Striker.cableImpulse.setZero();
    Striker.cableRate = -Hoist * kHoistSpeed;
    Striker.maxTension = bDropping ? kDrum : kBrake;
}

const dc::structure::Striker& ADestructCrane::Ball() {
    PrepareBall();
    return Striker;
}

void ADestructCrane::TakeBall(const dc::structure::Striker& Moved) {
    Striker = Moved;
    CarriedFrame = GFrameCounter;
}

void ADestructCrane::UpdateHaul() {
    const FVector BallCm = ToCm(Striker.x), FromTip = BallCm - ToCm(Core->tip());
    HangAngle = FMath::Acos(FMath::Clamp(-FromTip.Z / FMath::Max(FromTip.Size(), 1.0), -1.0, 1.0));
    HaulForce.setZero();
    if (bHauling) {
        // The drag winch hauls at its line speed until the ball is kMaxHaul out, then holds it there: holding a
        // pendulum out at angle a takes m g tan(a) sideways, and the rest brings the line to the speed wanted.
        const Eigen::Vector3d Dir = (Core->fairlead() - Striker.x).normalized();
        const double Along = Striker.v.dot(Dir);
        const double Want = HangAngle < FMath::DegreesToRadians(kMaxHaul) ? kHaulSpeed : 0.0;
        const double Hold = Striker.mass * kG * FMath::Tan(FMath::Min(HangAngle, 1.2));
        HaulForce = FMath::Clamp(Hold + Striker.mass * (Want - Along) / 0.5, 0.0, kHaulForce) * Dir;
    }
    // Air: 0.5 rho Cd A |v| v (Cd 0.5 for a ball). Whatever else takes the swing down comes from the crane's own motion.
    const double Area = UE_DOUBLE_PI * Striker.radius * Striker.radius;
    Striker.pull = HaulForce - 0.5 * 1.2 * 0.5 * Area * Striker.v.norm() * Striker.v;
}

void ADestructCrane::Tick(float DeltaSeconds) {
    Super::Tick(DeltaSeconds);
    if (!Core) return;
    PrepareBall();
    const double T = FMath::Min<double>(DeltaSeconds, kMaxSimPerFrame);
    if (!CarriedThisFrame() && T > 0) {
        // No building stepped it this frame: it is clear of them all.
        const int32 N = FMath::Max(1, FMath::CeilToInt(T / kStep));
        for (int32 K = 0; K < N; ++K) Striker.move(T / N, kGravity);
    }
    Fastest = FMath::Max(Fastest, Striker.v.norm());
    // What the cable and the drag line did to the ball this frame, the crane gets back over its next steps.
    Core->setTipLoad(T > 0 ? Eigen::Vector3d(-Striker.cableImpulse / T) : Eigen::Vector3d(0, 0, -Striker.mass * kG));
    Core->setFairleadLoad(-HaulForce);
    Core->setControls(Controls);
    UpdateHaul();  // for the next frame's steps
    if (ADestructDebris* D = ADestructDebris::Get(GetWorld()); D && DebrisSolid != INDEX_NONE)
        D->MoveSolid(DebrisSolid, FTransform(ToCm(Striker.x)));
    Draw();
}

void ADestructCrane::Show(bool bOn) {
    for (UStaticMeshComponent* C : Parts) {
        C->SetHiddenInGame(!bOn);
        // The crane blocks the player (Jolt keeps the player's capsule out of the crane's own contacts).
        C->SetCollisionProfileName(bOn ? TEXT("BlockAllDynamic") : TEXT("NoCollision"));
    }
    Cable->SetHiddenInGame(!bOn);
    BallMesh->SetHiddenInGame(!bOn);
    DragLine->SetHiddenInGame(true);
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
    if (!Core) return;
    const dc::physics::CraneSpec& S = Core->spec();
    // A box of the engine's 1 m cube in a part's frame: its centre and size there (m).
    auto Box = [](UStaticMeshComponent* M, const FTransform& Frame, const FVector& Centre, const FVector& Size) {
        M->SetWorldLocationAndRotation(Frame.TransformPosition(Centre * 100.0), Frame.GetRotation());
        M->SetWorldScale3D(Size);
    };
    const FTransform C = ToXf(Core->carrierPose());
    Box(Parts[Chassis], C, FVector::ZeroVector, FVector(S.length, S.width, S.depth));
    Box(Parts[Cab], C, FVector(0.5 * S.length - 1.0, 0, 0.5 * S.depth + 0.8), FVector(2.0, S.width, 1.6));
    for (int32 I = 0; I < dc::physics::Crane::kWheels; ++I) {
        const FTransform W = ToXf(Core->wheelPose(I));
        // The cylinder's axis (Z) along the axle (the wheel's Y).
        Parts[Wheel0 + I]->SetWorldLocationAndRotation(
            W.GetLocation(), FRotationMatrix::MakeFromZX(W.GetUnitAxis(EAxis::Y), W.GetUnitAxis(EAxis::X)).ToQuat());
        Parts[Wheel0 + I]->SetWorldScale3D(FVector(2.0 * S.wheelRadius, 2.0 * S.wheelRadius, S.wheelWidth));
    }
    const double BeamZ = -0.5 * S.depth + 0.25;
    for (int32 I = 0; I < dc::physics::Crane::kPads; ++I) {
        const Eigen::Vector3d P = Core->padCentre(I);
        const FVector Pad(P.x(), P.y(), P.z());
        Box(Parts[Pad0 + I], C, Pad, FVector(0.6, 0.6, 0.3));
        Box(Parts[Beam0 + I], C, FVector(Pad.X, 0.5 * Pad.Y, BeamZ), FVector(0.35, FMath::Abs(Pad.Y), 0.3));
        const double Top = BeamZ, Bottom = Pad.Z + 0.15;
        Box(Parts[Jack0 + I], C, FVector(Pad.X, Pad.Y, 0.5 * (Top + Bottom)), FVector(0.25, 0.25, FMath::Max(0.05, Top - Bottom)));
    }
    const FTransform U = ToXf(Core->upperPose());
    Box(Parts[Deck], U, FVector(0.8, 0, 0.6), FVector(5.0, 2.6, 1.2));
    Box(Parts[Counterweight], U, FVector(S.counterweightX, 0, 0.9), FVector(2.0, 2.6, 1.6));
    Box(Parts[UpperCab], U, FVector(1.9, -1.0, 1.9), FVector(1.6, 0.9, 1.4));
    const FTransform B = ToXf(Core->boomPose());
    const FVector Foot = B.GetLocation(), Tip = B.TransformPosition(FVector(S.boomLength * 100.0, 0, 0));
    Place(Parts[Boom], Foot, Tip, 90.0);
    const FVector BallCm = ToCm(Striker.x);
    Place(Cable, Tip, BallCm, 5.0);
    DragLine->SetHiddenInGame(!bHauling);
    if (bHauling) Place(DragLine, ToCm(Core->fairlead()), BallCm, 4.0);
    BallMesh->SetWorldLocation(BallCm);
    BallMesh->SetWorldScale3D(FVector(Striker.radius * 2.0));
}

FString ADestructCrane::Describe() const {
    if (!Core) return TEXT("no crane: aim at the ground to bring it there, or at a wall or column to rig it there");
    const double Angle = FMath::RadiansToDegrees(HangAngle);
    const TCHAR* State = bDropping ? TEXT("falling free")
                         : bHauling ? (Angle >= kMaxHaul - 1.0 ? TEXT("held back, let go to swing") : TEXT("hauling back"))
                                    : (Striker.v.norm() > 0.2 ? TEXT("swinging") : TEXT("hanging"));
    const double Out = Core->outriggerTravel();
    const FString Rigging = Core->outriggersSet() ? TEXT("on outriggers")
                            : Out > 0            ? FString::Printf(TEXT("outriggers %s"), Controls.outriggers ? TEXT("going out") : TEXT("coming in"))
                                                 : FString::Printf(TEXT("%.0f km/h, gear %d"), FMath::Abs(Core->speed()) * 3.6, Core->gear());
    return FString::Printf(TEXT("crane %s, boom %.0f deg, slewed %.0f deg, tilt %.1f deg; %.1f t ball %.1f m/s (fastest %.1f), %.0f deg out on "
                                "%.1f m of cable, %s; hardest blow %.3f MN, %d blows, %d broken"),
                           *Rigging, FMath::RadiansToDegrees(Core->boomAngle()), FMath::RadiansToDegrees(Core->slewAngle()),
                           FMath::RadiansToDegrees(Core->tilt()), Striker.mass / 1000.0, Striker.v.norm(), Fastest, Angle, Striker.cable, State,
                           Striker.peakForce / 1e6, Striker.blows, Striker.broken);
}
