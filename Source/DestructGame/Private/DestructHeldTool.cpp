// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructHeldTool.h"

#include "Camera/CameraComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"
#include "UObject/ConstructorHelpers.h"

namespace {
// Colours (linear albedo), metallic, roughness.
struct FFinish {
    FLinearColor Colour;
    float Metallic, Roughness;
};
constexpr FFinish kToolSteel{{0.45f, 0.45f, 0.47f}, 1.0f, 0.35f};
constexpr FFinish kDarkSteel{{0.10f, 0.10f, 0.11f}, 0.8f, 0.5f};
constexpr FFinish kWood{{0.45f, 0.28f, 0.12f}, 0.0f, 0.6f};
constexpr FFinish kRubber{{0.025f, 0.025f, 0.025f}, 0.0f, 0.85f};
constexpr FFinish kOrange{{0.60f, 0.20f, 0.02f}, 0.0f, 0.45f};   // the breaker's and lance holder's paint
constexpr FFinish kTeal{{0.02f, 0.20f, 0.26f}, 0.0f, 0.4f};      // the grinder's housing
constexpr FFinish kBrass{{0.62f, 0.45f, 0.18f}, 1.0f, 0.3f};
constexpr FFinish kCopper{{0.70f, 0.32f, 0.16f}, 1.0f, 0.3f};
constexpr FFinish kDisc{{0.16f, 0.16f, 0.17f}, 0.2f, 0.7f};
constexpr FFinish kDiscMark{{0.70f, 0.68f, 0.60f}, 0.0f, 0.6f};
constexpr FFinish kC4{{0.75f, 0.72f, 0.58f}, 0.0f, 0.7f};         // as the placed blocks
constexpr FFinish kOlive{{0.10f, 0.12f, 0.05f}, 0.0f, 0.6f};
constexpr FFinish kRed{{0.50f, 0.02f, 0.02f}, 0.0f, 0.4f};
constexpr FFinish kGreen{{0.03f, 0.35f, 0.05f}, 0.0f, 0.4f};
constexpr FFinish kBottle{{0.10f, 0.30f, 0.12f}, 0.0f, 0.1f};  // green bottle glass
constexpr FFinish kRag{{0.55f, 0.50f, 0.42f}, 0.0f, 0.9f};
constexpr FFinish kYellow{{0.65f, 0.48f, 0.02f}, 0.0f, 0.45f};

// The stroke of a hammer through one blow (P from 0, just after one lands, to 1, as the next does): raised back to
// Back by 55 % of it, then brought down, accelerating, to Fwd.
float Stroke(float P, float Back, float Fwd) {
    if (P < 0.55f) return FMath::Lerp(Fwd, Back, FMath::SmoothStep(0.f, 1.f, P / 0.55f));
    const float Q = (P - 0.55f) / 0.45f;
    return FMath::Lerp(Back, Fwd, Q * Q);
}
}  // namespace

UDestructHeldTool::UDestructHeldTool() {
    PrimaryComponentTick.bCanEverTick = false;  // the character poses it each tick
    static ConstructorHelpers::FObjectFinder<UStaticMesh> CubeF(TEXT("/Engine/BasicShapes/Cube.Cube"));
    static ConstructorHelpers::FObjectFinder<UStaticMesh> CylinderF(TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
    static ConstructorHelpers::FObjectFinder<UStaticMesh> SphereF(TEXT("/Engine/BasicShapes/Sphere.Sphere"));
    static ConstructorHelpers::FObjectFinder<UStaticMesh> ConeF(TEXT("/Engine/BasicShapes/Cone.Cone"));
    static ConstructorHelpers::FObjectFinder<UMaterialInterface> SurfaceF(TEXT("/Game/Destruct/M_Structure.M_Structure"));
    static ConstructorHelpers::FObjectFinder<UMaterialInterface> FlameF(TEXT("/Game/Destruct/M_Flame.M_Flame"));
    Meshes = {CubeF.Object, CylinderF.Object, SphereF.Object, ConeF.Object};
    Surface = SurfaceF.Object;
    FlameMaterial = FlameF.Object;
}

float UDestructHeldTool::Rand() {
    Seed ^= Seed << 13;
    Seed ^= Seed >> 17;
    Seed ^= Seed << 5;
    return float(Seed & 0xFFFFFF) / float(0x1000000);
}

USceneComponent* UDestructHeldTool::Pivot(USceneComponent* Parent, const FVector& At, const FRotator& Rot) {
    USceneComponent* C = NewObject<USceneComponent>(GetOwner(), NAME_None, RF_Transient);
    C->SetupAttachment(Parent);
    C->SetRelativeLocationAndRotation(At, Rot);
    C->RegisterComponent();
    Made.Add(C);
    return C;
}

UStaticMeshComponent* UDestructHeldTool::Part(USceneComponent* Parent, EShape Shape, const FVector& At, const FRotator& Rot,
                                              const FVector& SizeCm, const FLinearColor& Colour, float Metallic, float Roughness) {
    UStaticMeshComponent* C = NewObject<UStaticMeshComponent>(GetOwner(), NAME_None, RF_Transient);
    C->SetStaticMesh(Meshes[static_cast<int32>(Shape)]);
    C->SetupAttachment(Parent);
    C->SetRelativeLocationAndRotation(At, Rot);
    C->SetRelativeScale3D(SizeCm / 100.0);  // the basic shapes are 1 m across
    C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    C->SetGenerateOverlapEvents(false);
    C->SetCanEverAffectNavigation(false);
    C->SetCastShadow(false);
    C->SetFirstPersonPrimitiveType(EFirstPersonPrimitiveType::FirstPerson);
    if (Surface)
        if (UMaterialInstanceDynamic* M = UMaterialInstanceDynamic::Create(Surface, C)) {
            M->SetVectorParameterValue(TEXT("BaseColor"), Colour);
            M->SetScalarParameterValue(TEXT("Metallic"), Metallic);
            M->SetScalarParameterValue(TEXT("Roughness"), Roughness);
            C->SetMaterial(0, M);
        }
    C->RegisterComponent();
    Made.Add(C);
    return C;
}

UStaticMeshComponent* UDestructHeldTool::Flame(USceneComponent* Parent, const FVector& At, const FRotator& Rot, const FVector& SizeCm) {
    // Under a pivot at the nozzle whose z runs along the jet, so the flame grows out of it.
    USceneComponent* Base = Pivot(Parent, At, Rot);
    UStaticMeshComponent* C = NewObject<UStaticMeshComponent>(GetOwner(), NAME_None, RF_Transient);
    C->SetStaticMesh(Meshes[static_cast<int32>(EShape::Sphere)]);
    C->SetupAttachment(Base);
    C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    C->SetGenerateOverlapEvents(false);
    C->SetCanEverAffectNavigation(false);
    C->SetCastShadow(false);
    C->SetFirstPersonPrimitiveType(EFirstPersonPrimitiveType::FirstPerson);
    if (FlameMaterial) C->SetMaterial(0, UMaterialInstanceDynamic::Create(FlameMaterial, C));
    C->RegisterComponent();
    Made.Add(C);
    SetFlame(C, FLinearColor::Black, 0.f, SizeCm);
    return C;
}

void UDestructHeldTool::SetFlame(UStaticMeshComponent* F, const FLinearColor& Colour, float Level, const FVector& SizeCm) {
    if (!F) return;
    F->SetRelativeLocation(FVector(0, 0, 0.5 * SizeCm.Z));
    F->SetRelativeScale3D(SizeCm / 100.0);
    F->SetVisibility(Level > 0.f);
    if (UMaterialInstanceDynamic* M = Cast<UMaterialInstanceDynamic>(F->GetMaterial(0))) {
        M->SetVectorParameterValue(TEXT("Colour"), Colour);
        M->SetScalarParameterValue(TEXT("Level"), Level);
    }
}

void UDestructHeldTool::Clear() {
    for (USceneComponent* C : Made)
        if (C) C->DestroyComponent();
    Made.Reset();
    Hand = Swing = Spinner = End = nullptr;
    FlameInner = FlameOuter = nullptr;
}

void UDestructHeldTool::Show(EDestructTool Tool, int32 Setting) {
    if (Tool == Current && Setting == CurrentSetting) return;
    Clear();
    Current = Tool;
    CurrentSetting = Setting;
    SwingDeg = 0.f;
    SpinRate = SpinAngle = Burn = 0.f;
    bReported = false;  // (Report covers this tool only)
    if (Tool == EDestructTool::Count) return;
    const TArray<FDestructToolOption>& Options = DestructToolOptions(Tool);
    const FDestructToolOption Choice = Options.IsValidIndex(Setting) ? Options[Setting] : FDestructToolOption();
    const double K = Choice.ModelScale;  // the part that changes size, against the default setting's
    FlameScale = K;
    // Sizes in cm, in the hand's space: x forward from the eye, y to the right, z up. Cylinders and cones run
    // along their own z; a pitch of 90 lays one along x, a roll of 90 along y.
    const FRotator AlongX(90, 0, 0), AlongY(0, 0, 90), JetAlongX(-90, 0, 0);
    auto P = [this](USceneComponent* Parent, EShape S, const FVector& At, const FRotator& Rot, const FVector& Size,
                    const FFinish& F) { return Part(Parent, S, At, Rot, Size, F.Colour, F.Metallic, F.Roughness); };
    switch (Tool) {
        case EDestructTool::Hammer: {
            // A 0.6 kg claw hammer, 33 cm long, held near the end of its handle in the right hand. The stroke turns
            // in a plane aimed in at the crosshair: raised, the head is at the screen's right edge; it lands just
            // below and right of the crosshair.
            HandAt = FVector(36, 20, -24);
            Hand = Pivot(this, HandAt, FRotator(0, -37, 0));
            Swing = Pivot(Hand, FVector::ZeroVector);
            P(Swing, EShape::Cylinder, FVector(0, 0, 8), FRotator::ZeroRotator, FVector(3, 3, 32), kWood);
            if (Choice.MassKg > 1.0) {
                // The club hammer: a square block of a head, its two faces alike.
                P(Swing, EShape::Cube, FVector(0, 0, 26), FRotator::ZeroRotator, FVector(11, 4.6, 4.6), kDarkSteel);
                P(Swing, EShape::Cube, FVector(0, 0, 26), FRotator::ZeroRotator, FVector(11.6, 4.0, 4.0), kToolSteel);
                End = Pivot(Swing, FVector(5.8, 0, 26));
            } else {
                P(Swing, EShape::Cube, FVector(1.5, 0, 26), FRotator::ZeroRotator, FVector(11, 3.2, 3.2) * K, kToolSteel);
                P(Swing, EShape::Cylinder, FVector(1.5 + 6.0 * K, 0, 26), AlongX, FVector(3.4, 3.4, 1.6) * K, kToolSteel);
                P(Swing, EShape::Cube, FVector(1.5 - 8.0 * K, 0, 26 + 1.5 * K), FRotator(-25, 0, 0), FVector(6, 2.6, 1.4) * K, kToolSteel);
                End = Pivot(Swing, FVector(1.5 + 7.0 * K, 0, 26));
            }
            SwingDeg = 15.f;
            break;
        }
        case EDestructTool::Sledgehammer: {
            // A 5 kg sledge on a 90 cm handle, both hands on it, swung over the shoulder.
            HandAt = FVector(36, 14, -34);
            Hand = Pivot(this, HandAt, FRotator(0, -8, 0));
            Swing = Pivot(Hand, FVector::ZeroVector);
            P(Swing, EShape::Cylinder, FVector(0, 0, 22), FRotator::ZeroRotator, FVector(3.6, 3.6, 80), kWood);
            P(Swing, EShape::Cube, FVector(1, 0, 66), FRotator::ZeroRotator, FVector(20, 8.5, 8.5) * K, kDarkSteel);
            End = Pivot(Swing, FVector(1 + 10.0 * K, 0, 66));
            SwingDeg = 35.f;
            break;
        }
        case EDestructTool::Jackhammer: {
            if (K < 0.9) {
                // The smaller hammers: a motor body with a handle behind it and a grip in front, held up in both hands.
                HandAt = FVector(30, 18, -22);
                Hand = Pivot(this, HandAt, FRotator(12, -15, 0));
                Swing = Pivot(Hand, FVector::ZeroVector);
                const double L = 36 * K, D = 13 * K, Bit = 30 * K + 6;
                P(Swing, EShape::Cylinder, FVector(-3, 0, -2), FRotator::ZeroRotator, FVector(3.6, 3.6, 12), kRubber);
                P(Swing, EShape::Cube, FVector(2, 0, 2), FRotator::ZeroRotator, FVector(10, 0.7 * D, 0.7 * D), kDarkSteel);
                P(Swing, EShape::Cylinder, FVector(6 + 0.5 * L, 0, 2), AlongX, FVector(D, D, L), kOrange);
                P(Swing, EShape::Cylinder, FVector(6 + L, -0.5 * D - 4, 2), AlongY, FVector(3, 3, 11), kRubber);
                P(Swing, EShape::Cylinder, FVector(9 + L, 0, 2), AlongX, FVector(0.5 * D, 0.5 * D, 7), kDarkSteel);
                P(Swing, EShape::Cylinder, FVector(12 + L + 0.5 * Bit, 0, 2), AlongX, FVector(3 * K, 3 * K, Bit), kToolSteel);
                P(Swing, EShape::Cone, FVector(14 + L + Bit, 0, 2), FRotator(-90, 0, 0), FVector(3 * K, 3 * K, 4), kToolSteel);
                End = Pivot(Swing, FVector(16 + L + Bit, 0, 2));
                break;
            }
            // A 30 kg breaker, both hands on its T handle low on the right, the bit reaching in to the crosshair about
            // a metre out (seen from behind and above, not end on).
            HandAt = FVector(24, 20, -32);
            Hand = Pivot(this, HandAt, FRotator(18, -15, 0));
            Swing = Pivot(Hand, FVector::ZeroVector);
            P(Swing, EShape::Cylinder, FVector::ZeroVector, AlongY, FVector(3.2, 3.2, 46), kDarkSteel);
            P(Swing, EShape::Cylinder, FVector(0, 18, 0), AlongY, FVector(4.6, 4.6, 12), kRubber);
            P(Swing, EShape::Cylinder, FVector(0, -18, 0), AlongY, FVector(4.6, 4.6, 12), kRubber);
            P(Swing, EShape::Cube, FVector(5, 0, 0), FRotator::ZeroRotator, FVector(10, 8, 8), kDarkSteel);
            P(Swing, EShape::Cylinder, FVector(28, 0, 0), AlongX, FVector(13, 13, 36), kOrange);
            P(Swing, EShape::Cylinder, FVector(49, 0, 0), AlongX, FVector(7, 7, 6), kDarkSteel);
            P(Swing, EShape::Cylinder, FVector(66, 0, 0), AlongX, FVector(3, 3, 28), kToolSteel);
            P(Swing, EShape::Cone, FVector(82, 0, 0), FRotator(-90, 0, 0), FVector(3, 3, 4), kToolSteel);
            End = Pivot(Swing, FVector(84, 0, 0));
            break;
        }
        case EDestructTool::AngleGrinder: {
            // An angle grinder, 125 mm unless set otherwise (its disc by K, its body by its weight): the motor in the
            // right hand, the side handle in the left, the disc's plane upright and along the view, so it cuts
            // what the player looks at.
            HandAt = FVector(30, 14, -20);
            Hand = Pivot(this, HandAt, FRotator(-8, -6, 0));
            Swing = Pivot(Hand, FVector::ZeroVector);
            const double B = Choice.MassKg > 0 ? FMath::Pow(Choice.MassKg / 2.1, 1.0 / 3.0) : 1.0;
            const FVector Disc(24 * B, 5 * B, -B);
            P(Swing, EShape::Cylinder, FVector(6, 0, 0) * B, AlongX, FVector(6.5, 6.5, 24) * B, kTeal);
            P(Swing, EShape::Cylinder, FVector(-8, 0, 0) * B, AlongX, FVector(5.6, 5.6, 5) * B, kRubber);
            P(Swing, EShape::Cube, FVector(21, 0, 0) * B, FRotator::ZeroRotator, FVector(7, 6, 7) * B, kDarkSteel);
            P(Swing, EShape::Cylinder, FVector(21, -8.5, 0) * B, AlongY, FVector(3, 3, 11), kRubber);
            P(Swing, EShape::Cube, Disc + FVector(-4 * K, 0.6, 4.5 * K), FRotator::ZeroRotator, FVector(9 * K, 1.0, 7 * K), kDarkSteel);  // guard
            Spinner = Pivot(Swing, Disc);
            P(Spinner, EShape::Cylinder, FVector::ZeroVector, AlongY, FVector(12.5 * K, 12.5 * K, 0.35), kDisc);
            P(Spinner, EShape::Cube, FVector(0, 0.25, 0), FRotator::ZeroRotator, FVector(11 * K, 0.2, 1.4), kDiscMark);
            P(Spinner, EShape::Cube, FVector(0, 0.25, 0), FRotator::ZeroRotator, FVector(1.4, 0.2, 11 * K), kDiscMark);
            P(Spinner, EShape::Cylinder, FVector(0, 0.4, 0), AlongY, FVector(2.6, 2.6, 0.6), kDarkSteel);  // nut
            End = Pivot(Swing, Disc + FVector(6 * K, 0, -3 * K));
            break;
        }
        case EDestructTool::OxyTorch: {
            // A cutting torch: brass handle with its two valves, the head bent down, a copper nozzle. Held up from
            // the lower right, the nozzle pointing in at the crosshair.
            HandAt = FVector(24.5, 14, -17.5);
            Hand = Pivot(this, HandAt, FRotator(21.5, -10.5, 0));
            Swing = Pivot(Hand, FVector::ZeroVector);
            P(Swing, EShape::Cylinder, FVector(0, 0, 0), AlongX, FVector(2.6, 2.6, 22), kBrass);
            P(Swing, EShape::Cylinder, FVector(-8, 1.8, 1.4), FRotator::ZeroRotator, FVector(1.6, 1.6, 3), kGreen);
            P(Swing, EShape::Cylinder, FVector(-8, -1.8, 1.4), FRotator::ZeroRotator, FVector(1.6, 1.6, 3), kRed);
            P(Swing, EShape::Cube, FVector(4, 0, 1.8), FRotator::ZeroRotator, FVector(5, 0.8, 1.2), kBrass);  // oxygen lever
            USceneComponent* Head = Pivot(Swing, FVector(11, 0, 0), FRotator(-10, 0, 0));
            P(Head, EShape::Cylinder, FVector(5, 0, 0), AlongX, FVector(1.4, 1.4, 10), kBrass);
            P(Head, EShape::Cylinder, FVector(11, 0, 0), AlongX, FVector(1.9, 1.9, 3), kCopper);
            FlameInner = Flame(Head, FVector(12.5, 0, 0), JetAlongX, FVector(0.8, 0.8, 2));
            FlameOuter = Flame(Head, FVector(12.5, 0, 0), JetAlongX, FVector(1.6, 1.6, 5));
            End = Pivot(Head, FVector(18, 0, 0));
            break;
        }
        case EDestructTool::ThermalLance: {
            // A burning iron pipe 1.2 m long in a holder: oxygen in at the back, burning at the front.
            HandAt = FVector(28, 16, -17);
            Hand = Pivot(this, HandAt, FRotator(0, -6, 0));
            Swing = Pivot(Hand, FVector::ZeroVector);
            P(Swing, EShape::Cylinder, FVector(0, 0, 0), AlongX, FVector(4.2, 4.2, 20), kOrange);
            P(Swing, EShape::Cube, FVector(2, 0, 3), FRotator::ZeroRotator, FVector(5, 1.2, 2), kDarkSteel);
            P(Swing, EShape::Cylinder, FVector(70, 0, 0), AlongX, FVector(2.2 * K, 2.2 * K, 120), {{0.30f, 0.22f, 0.16f}, 0.6f, 0.6f});
            FlameInner = Flame(Swing, FVector(130, 0, 0), JetAlongX, FVector(3, 3, 3));
            FlameOuter = Flame(Swing, FVector(129, 0, 0), JetAlongX, FVector(6, 6, 8));
            End = Pivot(Swing, FVector(133, 0, 0));
            break;
        }
        case EDestructTool::C4: {
            // A block of C4 flat on the right palm, pointing ahead; the firing device in the left hand, low left.
            HandAt = FVector(34, 16, -16);
            Hand = Pivot(this, HandAt, FRotator(-8, -14, 0));
            Swing = Pivot(Hand, FVector::ZeroVector);
            // More blocks lie four to a layer, the stack held lower so its top stays where one block is.
            const int32 Blocks = FMath::Max(Choice.Blocks, 1), Across = FMath::Min(Blocks, 4), Layers = (Blocks + 3) / 4;
            for (int32 I = 0; I < Blocks; ++I) {
                const int32 Row = I / 4, In = FMath::Min(Blocks - 4 * Row, 4);
                P(Swing, EShape::Cube,
                  FVector(8, 5.2 * (I % 4 - 0.5 * (In - 1)) + 1.8 * (Across - 1), 4.0 * Row - 3.4 * (Layers - 1)),
                  FRotator::ZeroRotator, FVector(28, 5, 3.8), kC4);
            }
            P(this, EShape::Cube, FVector(32, -17, -15), FRotator(10, 10, 0), FVector(4, 6, 10), kOlive);
            P(this, EShape::Cylinder, FVector(32.5, -17, -9.5), FRotator(10, 10, 0), FVector(1.6, 1.6, 1.2), kRed);
            P(this, EShape::Cylinder, FVector(30, -15, -5), FRotator(10, 10, 0), FVector(0.5, 0.5, 12), kDarkSteel);
            End = Pivot(Swing, FVector(22, 0, 0));
            break;
        }
        case EDestructTool::WreckingBall: {
            // The crane's radio remote.
            HandAt = FVector(30, 18, -18);
            Hand = Pivot(this, HandAt, FRotator(15, -10, 0));
            P(Hand, EShape::Cube, FVector(2, 0, 4), FRotator::ZeroRotator, FVector(6, 3, 14), kRubber);
            P(Hand, EShape::Cube, FVector(2, 0, 10.5), FRotator::ZeroRotator, FVector(6.2, 3.2, 2.5), kYellow);
            P(Hand, EShape::Cylinder, FVector(2, -1.8, 18), FRotator::ZeroRotator, FVector(0.6, 0.6, 14), kDarkSteel);
            P(Hand, EShape::Cylinder, FVector(-0.8, 0, 7), FRotator(90, 0, 0), FVector(1.5, 1.5, 1.2), kGreen);
            P(Hand, EShape::Cylinder, FVector(-0.8, 0, 3), FRotator(90, 0, 0), FVector(1.5, 1.5, 1.2), kRed);
            End = Pivot(Hand, FVector(2, 0, 10));
            break;
        }
        case EDestructTool::Molotov: {
            // A bottle of gasoline held round its body in the right hand, tipped back, the rag in its neck alight.
            HandAt = FVector(30, 18, -18);
            Hand = Pivot(this, HandAt, FRotator(-15, -12, 0));
            Swing = Pivot(Hand, FVector::ZeroVector);
            P(Swing, EShape::Cylinder, FVector(0, 0, -10 * K), FRotator::ZeroRotator, FVector(7.5, 7.5, 20) * K, kBottle);
            P(Swing, EShape::Cylinder, FVector(0, 0, 3 * K), FRotator::ZeroRotator, FVector(2.8, 2.8, 8) * K, kBottle);
            P(Swing, EShape::Cube, FVector(0, 0, 8.5 * K), FRotator(0, 0, 15), FVector(3.2, 3.2, 4) * K, kRag);
            FlameOuter = Flame(Swing, FVector(0, 0, 12 * K), FRotator::ZeroRotator, FVector(3, 3, 6));
            End = Pivot(Swing, FVector(0, 0, 12 * K));
            break;
        }
        case EDestructTool::Flamethrower: {
            // The gun of a flamethrower in both hands: a pipe with a grip at the back and one in front, its hose going
            // back to the tanks, and the igniter's shroud round the nozzle with its pilot flame.
            HandAt = FVector(38, 17, -20);
            Hand = Pivot(this, HandAt, FRotator(5, -2, 0));
            Swing = Pivot(Hand, FVector::ZeroVector);
            P(Swing, EShape::Cylinder, FVector(18, 0, 0), AlongX, FVector(3.4, 3.4, 44), kOlive);
            P(Swing, EShape::Cylinder, FVector(3, 0, -6), FRotator(-15, 0, 0), FVector(3.2, 3.2, 11), kRubber);
            P(Swing, EShape::Cylinder, FVector(27, 0, -6), FRotator::ZeroRotator, FVector(3.2, 3.2, 10), kRubber);
            P(Swing, EShape::Cube, FVector(9, 0, 3), FRotator::ZeroRotator, FVector(9, 2.6, 3), kDarkSteel);  // the valve
            P(Swing, EShape::Cylinder, FVector(18, 3, 1.5), AlongX, FVector(1.2, 1.2, 40), kBrass);           // the igniter's gas
            P(Swing, EShape::Cylinder, FVector(2, 7, -7), FRotator(50, 60, 0), FVector(2.6, 2.6, 18), kRubber);  // the hose
            P(Swing, EShape::Cylinder, FVector(43, 0, 0), AlongX, FVector(6.4, 6.4, 9) * K, kDarkSteel);
            P(Swing, EShape::Cylinder, FVector(43 + 5.5 * K, 0, 0), AlongX, FVector(2.2, 2.2, 3), kBrass);
            FlameInner = Flame(Swing, FVector(44 + 6 * K, 0, 0), JetAlongX, FVector(1.5, 1.5, 3));
            FlameOuter = Flame(Swing, FVector(43 + 5 * K, 0, 2.6 * K), FRotator::ZeroRotator, FVector(1.2, 1.2, 3));
            End = Pivot(Swing, FVector(47 + 6 * K, 0, 0));
            break;
        }
        case EDestructTool::Thermite: {
            // A canister of it, held round its body, the fuse standing out of its top.
            HandAt = FVector(36, 15, -17);
            Hand = Pivot(this, HandAt, FRotator(-10, -12, 0));
            Swing = Pivot(Hand, FVector::ZeroVector);
            const FVector Low(6.3 * (K - 1.0), 0, 14.5 * (1.0 - K));  // (a bigger one held lower and further off)
            P(Swing, EShape::Cylinder, Low, FRotator::ZeroRotator, FVector(6.3, 6.3, 14.5) * K, {{0.32f, 0.10f, 0.08f}, 0.0f, 0.5f});
            P(Swing, EShape::Cylinder, Low + FVector(0, 0, 2 * K), FRotator::ZeroRotator, FVector(6.4 * K, 6.4 * K, 1.4), kYellow);
            P(Swing, EShape::Cylinder, Low + FVector(0, 0, 7.4 * K), FRotator::ZeroRotator, FVector(5.6 * K, 5.6 * K, 0.8), kToolSteel);
            P(Swing, EShape::Cylinder, Low + FVector(0, 0, 7.4 * K + 2), FRotator(12, 0, 0), FVector(0.7, 0.7, 5), kRag);
            End = Pivot(Swing, Low + FVector(0, 0, 7.4 * K + 4.5));
            break;
        }
        default:
            break;
    }
}

void UDestructHeldTool::Animate(float Dt, bool bUsing, float BlowPhase, float Speed) {
    if (!Hand) return;
    Time += Dt;
    // Walking bobs the hands: up and down twice a stride, side to side once.
    const float Walk = FMath::Clamp(Speed / 450.f, 0.f, 1.f);
    FVector Off(0, 0.6f * Walk * FMath::Sin(Time * UE_TWO_PI * 0.9f), 0.8f * Walk * FMath::Sin(Time * UE_TWO_PI * 1.8f));
    switch (Current) {
        case EDestructTool::Hammer:
        case EDestructTool::Sledgehammer: {
            const bool bSledge = Current == EDestructTool::Sledgehammer;
            const float Rest = bSledge ? 35.f : 15.f;
            const float Target = bUsing ? Stroke(BlowPhase, bSledge ? 5.f : -20.f, bSledge ? 88.f : 52.f) : Rest;
            SwingDeg = FMath::FInterpTo(SwingDeg, Target, Dt, 30.f);
            Swing->SetRelativeRotation(FRotator(-SwingDeg, 0, 0));
            break;
        }
        case EDestructTool::Jackhammer: {
            // Leaned into the work and shaking with the blows (about 25 a second).
            Burn = FMath::FInterpTo(Burn, bUsing ? 1.f : 0.f, Dt, 12.f);
            const float A = 0.6f * Burn;
            Off += FVector(4.f * Burn + A * (2.f * Rand() - 1.f), A * (2.f * Rand() - 1.f), A * (2.f * Rand() - 1.f));
            break;
        }
        case EDestructTool::AngleGrinder: {
            // Up to speed in about a third of a second, running down for two once let go. 35 turns a second here,
            // not the real 160, which a frame rate can't show anyway.
            const float Full = 35.f * 360.f;
            SpinRate = bUsing ? FMath::Min(Full, SpinRate + Full * Dt / 0.3f) : SpinRate * FMath::Exp(-Dt / 0.7f);
            SpinAngle = FMath::Fmod(SpinAngle + SpinRate * Dt, 360.f);
            Spinner->SetRelativeRotation(FQuat(FVector::YAxisVector, FMath::DegreesToRadians(SpinAngle)));
            const float A = 0.15f * SpinRate / Full;
            Off += FVector(A * (2.f * Rand() - 1.f), A * (2.f * Rand() - 1.f), A * (2.f * Rand() - 1.f));
            break;
        }
        case EDestructTool::OxyTorch: {
            // A small preheat flame; with the oxygen lever down, the long blue cutting jet.
            Burn = FMath::FInterpTo(Burn, bUsing ? 1.f : 0.f, Dt, 15.f);
            const float Flicker = 0.9f + 0.2f * Rand();
            SetFlame(FlameInner, FLinearColor(0.55f, 0.75f, 1.0f), (6e4f + 1.5e5f * Burn) * Flicker,
                     FVector(0.6f + 0.3f * Burn, 0.6f + 0.3f * Burn, (1.5f + 2.5f * Burn) * Flicker));
            SetFlame(FlameOuter, FLinearColor(0.25f, 0.4f, 1.0f), (8e3f + 2.5e4f * Burn) * Flicker,
                     FVector(1.4f + 0.6f * Burn, 1.4f + 0.6f * Burn, (4.f + 12.f * Burn) * Flicker));
            break;
        }
        case EDestructTool::ThermalLance: {
            // Its tip glows dull red between uses and burns white with the oxygen on.
            Burn = FMath::FInterpTo(Burn, bUsing ? 1.f : 0.f, Dt, 6.f);
            const float Flicker = 0.85f + 0.3f * Rand();
            SetFlame(FlameInner, FLinearColor(1.0f, 0.85f + 0.1f * Burn, 0.55f + 0.3f * Burn), (2e3f + 2e5f * Burn) * Flicker,
                     FVector(2.6f + 1.f * Burn, 2.6f + 1.f * Burn, 3.f + 2.f * Burn) * FlameScale);
            SetFlame(FlameOuter, FLinearColor(1.0f, 0.45f, 0.12f), (5e2f + 5e4f * Burn) * Flicker,
                     FVector(4.f + 4.f * Burn, 4.f + 4.f * Burn, (4.f + 14.f * Burn) * Flicker) * FlameScale);
            break;
        }
        case EDestructTool::Flamethrower: {
            // The pilot flame, licking up; with the valve open, the stream catching as it leaves (its flight is drawn in
            // the world: UDestructFireWorld::DrawStream).
            Burn = FMath::FInterpTo(Burn, bUsing ? 1.f : 0.f, Dt, 15.f);
            const float Flicker = 0.8f + 0.4f * Rand();
            SetFlame(FlameOuter, FLinearColor(1.0f, 0.55f, 0.15f), 6e3f * Flicker, FVector(1.4f, 1.4f, 3.5f * Flicker));
            SetFlame(FlameInner, FLinearColor(1.0f, 0.62f, 0.25f), Burn < 0.02f ? 0.f : 1.2e4f * Burn * Flicker,
                     FVector(2.f + 2.f * Burn, 2.f + 2.f * Burn, (4.f + 26.f * Burn) * Flicker));
            Off += FVector(0.3f * Rand() - 0.8f, 0.3f * Rand() - 0.15f, 0.3f * Rand() - 0.15f) * Burn;  // its push back
            break;
        }
        case EDestructTool::Molotov: {
            // The rag's lazy yellow flame.
            const float Flicker = 0.75f + 0.5f * Rand();
            SetFlame(FlameOuter, FLinearColor(1.0f, 0.55f, 0.15f), 6e3f * Flicker, FVector(2.5f, 2.5f, 5.f * Flicker) * FlameScale);
            break;
        }
        default:
            break;
    }
    Hand->SetRelativeLocation(HandAt + Off);
    int32 InView = 0, Cut = 0;
    Measure(InView, Cut);
    if (!bReported) {
        SwingLo = SwingHi = SwingDeg;
        SpinPeak = SpinRate;
        BurnPeak = Burn;
        InViewLo = InViewHi = InView;
        CutHi = Cut;
        bReported = true;
    }
    SwingLo = FMath::Min(SwingLo, SwingDeg);
    SwingHi = FMath::Max(SwingHi, SwingDeg);
    SpinPeak = FMath::Max(SpinPeak, SpinRate);
    BurnPeak = FMath::Max(BurnPeak, Burn);
    InViewLo = FMath::Min(InViewLo, InView);
    InViewHi = FMath::Max(InViewHi, InView);
    CutHi = FMath::Max(CutHi, Cut);
}

// The camera draws the parts with its first-person field of view, pulled toward the eye by its first-person scale (so
// they don't poke into walls), and the near clip plane cuts away anything pulled nearer than it: at a scale of 0.3 and
// the engine's default 10 cm plane, everything within 33 cm of the eye. A part counts as in view when its centre is on
// a 16:9 screen and none of it is cut.
void UDestructHeldTool::Measure(int32& InView, int32& Cut) const {
    const UCameraComponent* Cam = Cast<UCameraComponent>(GetAttachParent());
    const double Scale = Cam && Cam->bEnableFirstPersonScale ? Cam->FirstPersonScale : 1.0;
    const double Fov = !Cam ? 90.0 : Cam->bEnableFirstPersonFieldOfView ? Cam->FirstPersonFieldOfView : Cam->FieldOfView;
    const double TanX = FMath::Tan(FMath::DegreesToRadians(0.5 * Fov)), TanY = TanX * 9.0 / 16.0;
    const FTransform Eye = GetComponentTransform();
    InView = Cut = 0;
    for (const USceneComponent* C : Made) {
        const UStaticMeshComponent* M = Cast<UStaticMeshComponent>(C);
        if (!M || !M->GetStaticMesh() || !M->IsVisible()) continue;
        const FBox Box = M->GetStaticMesh()->GetBoundingBox();
        const FTransform T = M->GetComponentTransform();
        double Nearest = TNumericLimits<double>::Max();
        for (int32 K = 0; K < 8; ++K) {
            const FVector Corner(K & 1 ? Box.Max.X : Box.Min.X, K & 2 ? Box.Max.Y : Box.Min.Y, K & 4 ? Box.Max.Z : Box.Min.Z);
            Nearest = FMath::Min(Nearest, Eye.InverseTransformPosition(T.TransformPosition(Corner)).X);
        }
        const bool bCut = Nearest * Scale < GNearClippingPlane;
        const FVector P = Eye.InverseTransformPosition(T.TransformPosition(Box.GetCenter()));
        Cut += bCut;
        InView += !bCut && P.X > 0 && FMath::Abs(P.Y) <= TanX * P.X && FMath::Abs(P.Z) <= TanY * P.X;
    }
}

FString UDestructHeldTool::Report() {
    int32 Parts = 0;
    for (const USceneComponent* C : Made) Parts += C && C->IsA<UStaticMeshComponent>();
    const FString S = FString::Printf(TEXT("%s, %d parts, stroke %.0f to %.0f deg, disc up to %.1f rev/s, work up to %.2f, ")
                                      TEXT("%d to %d parts in view, %d cut by the near plane"),
                                      Current == EDestructTool::Count ? TEXT("nothing") : DestructToolSpec(Current).Name, Parts,
                                      SwingLo, SwingHi, SpinPeak / 360.f, BurnPeak, InViewLo, InViewHi, CutHi);
    bReported = false;
    return S;
}

FVector UDestructHeldTool::WorkingEnd() const { return End ? End->GetComponentLocation() : GetComponentLocation(); }
