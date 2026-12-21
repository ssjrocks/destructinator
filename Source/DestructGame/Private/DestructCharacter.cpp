// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructCharacter.h"

#include "DestructBuilding.h"
#include "DestructCrane.h"
#include "DestructDebris.h"
#include "DestructGameMode.h"

#include "Camera/CameraComponent.h"
#include "Components/BoxComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/CapsuleComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/LocalPlayer.h"
#include "Engine/StaticMesh.h"
#include "Engine/StaticMeshActor.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "EnhancedInputComponent.h"
#include "EnhancedInputSubsystems.h"
#include "GameFramework/CharacterMovementComponent.h"
#include "GameFramework/PlayerController.h"
#include "InputAction.h"
#include "InputMappingContext.h"
#include "InputModifiers.h"
#include "Kismet/GameplayStatics.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "HAL/IConsoleManager.h"

DEFINE_LOG_CATEGORY_STATIC(LogDestructPlayer, Log, All);

namespace {

const float kTimeScales[] = {0.01f, 0.02f, 0.05f, 0.1f, 0.25f, 0.5f, 1.f, 2.f, 4.f};

// Tools take material away at real rates; this multiplies the rate, for players who'd rather not spend eight
// minutes on a column with a jackhammer (docs/decisions.md). Charges and their blast are not affected.
TAutoConsoleVariable<float> CVarToolPower(TEXT("dc.ToolPower"), 1.f,
                                          TEXT("Tool cutting rate as a multiple of the real one, 1 to 100 (default 1)"));

}  // namespace

ADestructCharacter::ADestructCharacter() {
    PrimaryActorTick.bCanEverTick = true;
    // After the buildings have stepped: what the player aims at is traced in the debris world, which steps on a
    // worker from the end of the last frame until the first building is done stepping (ADestructDebris::Join).
    PrimaryActorTick.TickGroup = TG_PostPhysics;
    GetCapsuleComponent()->InitCapsuleSize(35.f, 90.f);
    Camera = CreateDefaultSubobject<UCameraComponent>(TEXT("Camera"));
    Camera->SetupAttachment(GetCapsuleComponent());
    Camera->SetRelativeLocation(FVector(0, 0, 70.f));  // eye height 1.6 m above the floor
    Camera->bUsePawnControlRotation = true;
    Camera->SetFieldOfView(90.f);
    bUseControllerRotationYaw = true;
    UCharacterMovementComponent* Move = GetCharacterMovement();
    Move->MaxWalkSpeed = 450.f;
    Move->MaxFlySpeed = 3000.f;
    Move->BrakingDecelerationFlying = 6000.f;
    Move->JumpZVelocity = 420.f;
}

void ADestructCharacter::EnsureInput() {
    if (Mapping) return;
    Mapping = NewObject<UInputMappingContext>(this, TEXT("DestructMapping"));
    auto Action = [this](const TCHAR* Name, EInputActionValueType Type) {
        UInputAction* A = NewObject<UInputAction>(this, Name);
        A->ValueType = Type;
        Actions.Add(Name, A);
        return A;
    };
    auto Swizzle = [this](FEnhancedActionKeyMapping& M) { M.Modifiers.Add(NewObject<UInputModifierSwizzleAxis>(this)); };
    auto Negate = [this](FEnhancedActionKeyMapping& M, bool bX, bool bY) {
        UInputModifierNegate* N = NewObject<UInputModifierNegate>(this);
        N->bX = bX;
        N->bY = bY;
        N->bZ = false;
        M.Modifiers.Add(N);
    };
    // Move: X right, Y forward.
    UInputAction* MoveA = Action(TEXT("Move"), EInputActionValueType::Axis2D);
    Swizzle(Mapping->MapKey(MoveA, EKeys::W));
    {
        FEnhancedActionKeyMapping& S = Mapping->MapKey(MoveA, EKeys::S);
        Swizzle(S);
        Negate(S, true, true);
    }
    Mapping->MapKey(MoveA, EKeys::D);
    Negate(Mapping->MapKey(MoveA, EKeys::A), true, true);
    UInputAction* LookA = Action(TEXT("Look"), EInputActionValueType::Axis2D);
    Negate(Mapping->MapKey(LookA, EKeys::Mouse2D), false, true);
    UInputAction* UpA = Action(TEXT("UpDown"), EInputActionValueType::Axis1D);
    Mapping->MapKey(UpA, EKeys::E);
    Negate(Mapping->MapKey(UpA, EKeys::Q), true, true);
    Mapping->MapKey(Action(TEXT("Jump"), EInputActionValueType::Boolean), EKeys::SpaceBar);
    Mapping->MapKey(Action(TEXT("Use"), EInputActionValueType::Boolean), EKeys::LeftMouseButton);
    Mapping->MapKey(Action(TEXT("Alt"), EInputActionValueType::Boolean), EKeys::RightMouseButton);
    Mapping->MapKey(Action(TEXT("NextTool"), EInputActionValueType::Boolean), EKeys::MouseScrollDown);
    Mapping->MapKey(Action(TEXT("PrevTool"), EInputActionValueType::Boolean), EKeys::MouseScrollUp);
    UInputAction* Inspect = Action(TEXT("Inspect"), EInputActionValueType::Boolean);
    Mapping->MapKey(Inspect, EKeys::I);
    Mapping->MapKey(Inspect, EKeys::Tab);
    Mapping->MapKey(Action(TEXT("Fly"), EInputActionValueType::Boolean), EKeys::F);
    Mapping->MapKey(Action(TEXT("Slower"), EInputActionValueType::Boolean), EKeys::Comma);
    Mapping->MapKey(Action(TEXT("Faster"), EInputActionValueType::Boolean), EKeys::Period);
    Mapping->MapKey(Action(TEXT("RealTime"), EInputActionValueType::Boolean), EKeys::Slash);
    Mapping->MapKey(Action(TEXT("Freeze"), EInputActionValueType::Boolean), EKeys::P);
    // The crane's: R/F boom up and down, Shift/Ctrl hoist up and down, O outriggers, G in and out.
    UInputAction* LuffA = Action(TEXT("Luff"), EInputActionValueType::Axis1D);
    Mapping->MapKey(LuffA, EKeys::R);
    Negate(Mapping->MapKey(LuffA, EKeys::F), true, true);
    UInputAction* HoistA = Action(TEXT("Hoist"), EInputActionValueType::Axis1D);
    Mapping->MapKey(HoistA, EKeys::LeftShift);
    Negate(Mapping->MapKey(HoistA, EKeys::LeftControl), true, true);
    Mapping->MapKey(Action(TEXT("Outriggers"), EInputActionValueType::Boolean), EKeys::O);
    Mapping->MapKey(Action(TEXT("Crane"), EInputActionValueType::Boolean), EKeys::G);
    Mapping->MapKey(Action(TEXT("Report"), EInputActionValueType::Boolean), EKeys::F8);
    Mapping->MapKey(Action(TEXT("Update"), EInputActionValueType::Boolean), EKeys::F9);
    const FKey Digits[] = {EKeys::One, EKeys::Two, EKeys::Three, EKeys::Four, EKeys::Five, EKeys::Six, EKeys::Seven,
                           EKeys::Eight};
    for (int32 K = 0; K < UE_ARRAY_COUNT(Digits); ++K) {
        UInputAction* A = NewObject<UInputAction>(this, *FString::Printf(TEXT("Tool%d"), K + 1));
        A->ValueType = EInputActionValueType::Boolean;
        Mapping->MapKey(A, Digits[K]);
        ToolKeys.Add(A);
    }
}

void ADestructCharacter::NotifyControllerChanged() {
    Super::NotifyControllerChanged();
    EnsureInput();
    if (const APlayerController* PC = Cast<APlayerController>(Controller))
        if (UEnhancedInputLocalPlayerSubsystem* Sub =
                ULocalPlayer::GetSubsystem<UEnhancedInputLocalPlayerSubsystem>(PC->GetLocalPlayer()))
            Sub->AddMappingContext(Mapping, 0);
}

void ADestructCharacter::SetupPlayerInputComponent(UInputComponent* PlayerInputComponent) {
    Super::SetupPlayerInputComponent(PlayerInputComponent);
    EnsureInput();
    UEnhancedInputComponent* In = Cast<UEnhancedInputComponent>(PlayerInputComponent);
    if (!In) {
        UE_LOG(LogDestructPlayer, Error, TEXT("Input component is not Enhanced Input; check DefaultInput.ini"));
        return;
    }
    auto A = [this](const TCHAR* Name) { return Actions.FindRef(Name).Get(); };
    In->BindAction(A(TEXT("Move")), ETriggerEvent::Triggered, this, &ADestructCharacter::Move);
    In->BindAction(A(TEXT("Look")), ETriggerEvent::Triggered, this, &ADestructCharacter::Look);
    In->BindAction(A(TEXT("UpDown")), ETriggerEvent::Triggered, this, &ADestructCharacter::UpDown);
    In->BindAction(A(TEXT("Jump")), ETriggerEvent::Started, this, &ADestructCharacter::JumpStarted);
    In->BindAction(A(TEXT("Jump")), ETriggerEvent::Completed, this, &ADestructCharacter::JumpStopped);
    In->BindAction(A(TEXT("Use")), ETriggerEvent::Started, this, &ADestructCharacter::UseStarted);
    In->BindAction(A(TEXT("Use")), ETriggerEvent::Completed, this, &ADestructCharacter::UseStopped);
    In->BindAction(A(TEXT("Alt")), ETriggerEvent::Started, this, &ADestructCharacter::Alt);
    In->BindAction(A(TEXT("Alt")), ETriggerEvent::Completed, this, &ADestructCharacter::AltStopped);
    In->BindAction(A(TEXT("Luff")), ETriggerEvent::Triggered, this, &ADestructCharacter::Luff);
    In->BindAction(A(TEXT("Hoist")), ETriggerEvent::Triggered, this, &ADestructCharacter::HoistInput);
    In->BindAction(A(TEXT("Outriggers")), ETriggerEvent::Started, this, &ADestructCharacter::ToggleOutriggers);
    In->BindAction(A(TEXT("Crane")), ETriggerEvent::Started, this, &ADestructCharacter::ToggleCrane);
    In->BindAction(A(TEXT("NextTool")), ETriggerEvent::Started, this, &ADestructCharacter::NextTool);
    In->BindAction(A(TEXT("PrevTool")), ETriggerEvent::Started, this, &ADestructCharacter::PrevTool);
    In->BindAction(A(TEXT("Inspect")), ETriggerEvent::Started, this, &ADestructCharacter::ToggleInspect);
    In->BindAction(A(TEXT("Fly")), ETriggerEvent::Started, this, &ADestructCharacter::ToggleFly);
    In->BindAction(A(TEXT("Slower")), ETriggerEvent::Started, this, &ADestructCharacter::Slower);
    In->BindAction(A(TEXT("Faster")), ETriggerEvent::Started, this, &ADestructCharacter::Faster);
    In->BindAction(A(TEXT("RealTime")), ETriggerEvent::Started, this, &ADestructCharacter::RealTime);
    In->BindAction(A(TEXT("Freeze")), ETriggerEvent::Started, this, &ADestructCharacter::ToggleFreeze);
    In->BindAction(A(TEXT("Report")), ETriggerEvent::Started, this, &ADestructCharacter::ReportProblem);
    In->BindAction(A(TEXT("Update")), ETriggerEvent::Started, this, &ADestructCharacter::OpenUpdatePage);
    for (int32 K = 0; K < ToolKeys.Num(); ++K)
        In->BindAction(ToolKeys[K].Get(), ETriggerEvent::Started, this, &ADestructCharacter::SelectTool, K);
}

void ADestructCharacter::Move(const FInputActionValue& Value) {
    const FVector2D V = Value.Get<FVector2D>();
    if (bInCrane) {
        CraneThrottle.Set(static_cast<float>(V.Y));
        CraneSteer.Set(static_cast<float>(V.X));
        return;
    }
    const FRotator View = GetControlRotation();
    if (bFlying) {
        AddMovementInput(View.Vector(), V.Y);
        AddMovementInput(FRotationMatrix(View).GetUnitAxis(EAxis::Y), V.X);
    } else {
        const FRotator Yaw(0, View.Yaw, 0);
        AddMovementInput(FRotationMatrix(Yaw).GetUnitAxis(EAxis::X), V.Y);
        AddMovementInput(FRotationMatrix(Yaw).GetUnitAxis(EAxis::Y), V.X);
    }
}

void ADestructCharacter::Look(const FInputActionValue& Value) {
    const FVector2D V = Value.Get<FVector2D>();
    AddControllerYawInput(V.X);
    AddControllerPitchInput(V.Y);
}

void ADestructCharacter::UpDown(const FInputActionValue& Value) {
    if (bInCrane) {
        CraneSlew.Set(Value.Get<float>());  // E to the right, Q to the left
        return;
    }
    if (bFlying) AddMovementInput(FVector::UpVector, Value.Get<float>());
}

void ADestructCharacter::Luff(const FInputActionValue& Value) {
    if (bInCrane) CraneLuff.Set(Value.Get<float>());
}

void ADestructCharacter::HoistInput(const FInputActionValue& Value) {
    if (bInCrane) CraneHoist.Set(Value.Get<float>());
}

void ADestructCharacter::JumpStarted() {
    if (bInCrane) bCraneHandBrake = true;
    else Jump();
}

void ADestructCharacter::JumpStopped() {
    bCraneHandBrake = false;
    StopJumping();
}

void ADestructCharacter::ToggleOutriggers() {
    if (!bInCrane) return;
    if (ADestructCrane* Crane = ADestructCrane::Get(GetWorld())) Crane->SetOutriggers(!Crane->OutriggersWanted());
}

void ADestructCharacter::ToggleCrane() {
    if (bInCrane) ExitCrane();
    else if (!EnterCrane()) ToolStatus = TEXT("no crane within 8 m to get into");
}

bool ADestructCharacter::EnterCrane() {
    ADestructCrane* Crane = ADestructCrane::Get(GetWorld());
    if (!Crane || !Crane->IsPresent() || Crane->DistanceTo(GetActorLocation()) > 800.0) return false;
    if (bFlying) SetFlying(false);
    bInCrane = true;
    bUsing = false;
    SetActorEnableCollision(false);
    GetCharacterMovement()->DisableMovement();
    return true;
}

void ADestructCharacter::ExitCrane() {
    if (!bInCrane) return;
    bInCrane = false;
    bCraneHandBrake = false;
    if (ADestructCrane* Crane = ADestructCrane::Get(GetWorld())) {
        Crane->SetDrive(0, 0, false);
        Crane->SetSlew(0);
        Crane->SetLuff(0);
        Crane->SetHoist(0);
        Crane->SetHauling(false);
        Crane->SetDropping(false);
        if (Crane->IsPresent()) {
            // Down on the ground beside the cab, on the left.
            const FVector Seat = Crane->Seat();
            const FVector Side = FRotationMatrix(FRotator(0, GetControlRotation().Yaw, 0)).GetUnitAxis(EAxis::Y);
            SetActorLocation(FVector(Seat.X, Seat.Y, 0.0) - Side * 300.0 + FVector(0, 0, 100.0));
        }
    }
    Camera->SetRelativeLocation(FVector(0, 0, 70.f));
    SetActorEnableCollision(true);
    GetCharacterMovement()->SetMovementMode(MOVE_Falling);
}

bool ADestructCharacter::HoldCraneControl(const FString& Name, float Value) {
    FHeld* H = Name == TEXT("throttle") ? &CraneThrottle
               : Name == TEXT("steer")  ? &CraneSteer
               : Name == TEXT("slew")   ? &CraneSlew
               : Name == TEXT("luff")   ? &CraneLuff
               : Name == TEXT("hoist")  ? &CraneHoist
                                        : nullptr;
    if (H) H->Set(Value, true);
    else if (Name == TEXT("handbrake")) bCraneHandBrake = Value != 0;
    else return false;
    return true;
}

void ADestructCharacter::WorkCrane() {
    ADestructCrane* Crane = ADestructCrane::Get(GetWorld());
    if (!Crane || !Crane->IsPresent()) {
        ExitCrane();
        return;
    }
    Crane->SetDrive(CraneThrottle.Get(), CraneSteer.Get(), bCraneHandBrake);
    Crane->SetSlew(CraneSlew.Get());
    Crane->SetLuff(CraneLuff.Get());
    Crane->SetHoist(CraneHoist.Get());
    // Sitting in the cab, the view turning about the upper works from 25 m off, never below the ground.
    SetActorLocation(Crane->Seat());
    const FVector Pivot = Crane->OrbitCentre();
    FVector Eye = Pivot - GetViewRotation().Vector() * 2500.0;
    FHitResult Hit;
    FCollisionQueryParams Params(SCENE_QUERY_STAT(DestructCraneCamera), false, this);
    Params.AddIgnoredActor(Crane);
    if (TraceView(Hit, Pivot, Eye, Params)) Eye = Hit.Location + Hit.ImpactNormal * 50.0;
    Eye.Z = FMath::Max(Eye.Z, 150.0);
    Camera->SetWorldLocation(Eye);
    ToolStatus = Crane->Describe();
}

void ADestructCharacter::SelectTool(int32 Index) {
    if (Index < 0 || Index >= static_cast<int32>(EDestructTool::Count)) return;
    if (ADestructCrane* Crane = ADestructCrane::Get(GetWorld())) Crane->SetHauling(false);
    Tool = static_cast<EDestructTool>(Index);
    BlowTimer = 0.f;
    ToolStatus.Reset();
}

void ADestructCharacter::NextTool() { SelectTool((static_cast<int32>(Tool) + 1) % static_cast<int32>(EDestructTool::Count)); }

void ADestructCharacter::PrevTool() {
    const int32 N = static_cast<int32>(EDestructTool::Count);
    SelectTool((static_cast<int32>(Tool) + N - 1) % N);
}

void ADestructCharacter::SetFlying(bool bFly) {
    bFlying = bFly;
    GetCharacterMovement()->SetMovementMode(bFly ? MOVE_Flying : MOVE_Falling);
    // The free camera passes through everything; traces for tools and inspect still work.
    SetActorEnableCollision(!bFly);
}

void ADestructCharacter::ToggleFly() {
    if (!bInCrane) SetFlying(!bFlying);  // F lowers the boom in the crane
}

void ADestructCharacter::SetInspect(bool bOn) {
    bInspect = bOn;
    for (TActorIterator<ADestructBuilding> It(GetWorld()); It; ++It) It->SetShowUtilisation(bOn);
}

void ADestructCharacter::ToggleInspect() { SetInspect(!bInspect); }

float ADestructCharacter::TimeScale() const { return UGameplayStatics::GetGlobalTimeDilation(this); }

void ADestructCharacter::SetTimeScale(float Scale) { UGameplayStatics::SetGlobalTimeDilation(this, Scale); }

void ADestructCharacter::Slower() {
    const float Now = TimeScale();
    for (int32 K = UE_ARRAY_COUNT(kTimeScales) - 1; K >= 0; --K)
        if (kTimeScales[K] < Now * 0.99f) {
            SetTimeScale(kTimeScales[K]);
            return;
        }
}

void ADestructCharacter::Faster() {
    const float Now = TimeScale();
    for (float S : kTimeScales)
        if (S > Now * 1.01f) {
            SetTimeScale(S);
            return;
        }
}

void ADestructCharacter::RealTime() { SetTimeScale(1.f); }

void ADestructCharacter::ToggleFreeze() {
    bFrozen = !bFrozen;
    for (TActorIterator<ADestructBuilding> It(GetWorld()); It; ++It) It->bSimulate = !bFrozen;
}

void ADestructCharacter::ReportProblem() {
    bUsing = false;
    if (ADestructGameMode* GM = GetWorld()->GetAuthGameMode<ADestructGameMode>()) GM->OpenReportDialog();
}

void ADestructCharacter::OpenUpdatePage() {
    if (ADestructGameMode* GM = GetWorld()->GetAuthGameMode<ADestructGameMode>()) GM->OpenUpdatePage();
}

void ADestructCharacter::UseStarted() {
    if (bInCrane) {  // the drag line
        if (ADestructCrane* Crane = ADestructCrane::Get(GetWorld())) Crane->SetHauling(true);
        return;
    }
    bUsing = true;
    BlowTimer = 0.f;
    if (Tool == EDestructTool::C4) PlaceCharge();
    if (Tool == EDestructTool::WreckingBall) HaulBall();
}

void ADestructCharacter::UseStopped() {
    bUsing = false;
    if (ADestructCrane* Crane = ADestructCrane::Get(GetWorld())) Crane->SetHauling(false);
}

void ADestructCharacter::HaulBall() {
    // Aimed at a new spot on a wall or column (and the ball still), the crane is brought in there, rigged, first;
    // aimed at open ground, it is brought there on its wheels. Then the drag line hauls.
    ADestructCrane* Crane = ADestructCrane::Get(GetWorld(), true);
    if (!Crane) return;
    const double Reach = DestructToolSpec(EDestructTool::WreckingBall).Reach * 100.0;
    const bool bAimed = TargetBuilding.IsValid() && TargetMember != INDEX_NONE && TargetDistance <= Reach;
    const bool bStill = !Crane->IsPresent() || Crane->Ball().v.norm() < 0.5;
    const bool bGround = !TargetBuilding.IsValid() && TargetHit.bBlockingHit && TargetHit.GetActor() != Crane &&
                         TargetHit.ImpactNormal.Z > 0.7 && TargetHit.Distance <= Reach;
    if (bAimed && bStill && (!Crane->IsPresent() || FVector::Dist(Crane->Target(), TargetHit.ImpactPoint) > 200.0)) {
        const FString Why = Crane->Rig(TargetHit.ImpactPoint, TargetHit.ImpactNormal);
        if (!Why.IsEmpty()) {
            ToolStatus = Why;
            return;
        }
    } else if (bGround && (!Crane->IsPresent() || Crane->DistanceTo(TargetHit.ImpactPoint) > 1500.0)) {
        const FString Why = Crane->Deliver(TargetHit.ImpactPoint, GetControlRotation().Yaw);
        ToolStatus = Why.IsEmpty() ? TEXT("crane delivered: G to get in") : Why;
        return;
    }
    if (!Crane->IsPresent()) {
        ToolStatus = TEXT("aim at the ground, or a wall or column, within 150 m to bring the crane in");
        return;
    }
    Crane->SetHauling(true);
}

void ADestructCharacter::LookAt(const FVector& World) {
    if (AController* C = GetController()) C->SetControlRotation((World - Camera->GetComponentLocation()).Rotation());
    UpdateTarget();
}

FString ADestructCharacter::DescribeTarget() const {
    const AActor* Hit = TargetHit.GetActor();
    const FVector Fwd = GetViewRotation().Vector();
    return FString::Printf(TEXT("eye (%.1f, %.1f, %.1f) m looking (%.2f, %.2f, %.2f); hit %s %s at (%.1f, %.1f, %.1f) m, normal (%.2f, %.2f, %.2f); member %d of %s, %.1f m"),
                           Camera->GetComponentLocation().X / 100, Camera->GetComponentLocation().Y / 100,
                           Camera->GetComponentLocation().Z / 100, Fwd.X, Fwd.Y, Fwd.Z, Hit ? *Hit->GetName() : TEXT("nothing"),
                           TargetHit.GetComponent() ? *TargetHit.GetComponent()->GetName() : TEXT(""),
                           TargetHit.ImpactPoint.X / 100, TargetHit.ImpactPoint.Y / 100, TargetHit.ImpactPoint.Z / 100,
                           TargetHit.ImpactNormal.X, TargetHit.ImpactNormal.Y, TargetHit.ImpactNormal.Z, TargetMember,
                           TargetBuilding.IsValid() ? *TargetBuilding->GetName() : TEXT("none"), TargetDistance / 100);
}

void ADestructCharacter::AltStopped() {
    if (bInCrane)
        if (ADestructCrane* Crane = ADestructCrane::Get(GetWorld())) Crane->SetDropping(false);
}

void ADestructCharacter::Alt() {
    if (bInCrane) {  // the hoist's brake off: the ball falls free
        if (ADestructCrane* Crane = ADestructCrane::Get(GetWorld())) Crane->SetDropping(true);
        return;
    }
    if (Tool == EDestructTool::C4) Detonate();
    if (Tool == EDestructTool::WreckingBall)
        if (ADestructCrane* Crane = ADestructCrane::Get(GetWorld())) Crane->Remove();
}

bool ADestructCharacter::TraceView(FHitResult& Hit, const FVector& Start, const FVector& End, const FCollisionQueryParams& Params) const {
    const bool bWorld = GetWorld()->LineTraceSingleByChannel(Hit, Start, End, ECC_Visibility, Params);
    // A box standing in for a member or slab near the player (ADestructBuilding::UpdatePlayerCollision) is that
    // member: the debris world's hit says which.
    const bool bStandIn = bWorld && Cast<ADestructBuilding>(Hit.GetActor()) && Cast<UBoxComponent>(Hit.GetComponent());
    ADestructDebris::FStructureHit S;
    ADestructDebris* D = ADestructDebris::Get(GetWorld());
    if (!D || !D->TraceStructure(Start, End, S) || (bWorld && !bStandIn && Hit.Distance <= S.Distance)) return bWorld;
    Hit = S.Building->HitFromSolid(S.Tag, Start, End, S.Point, S.Normal);
    return true;
}

void ADestructCharacter::UpdateTarget() {
    TargetBuilding.Reset();
    TargetMember = INDEX_NONE;
    TargetDistance = 0.f;
    const FVector Start = Camera->GetComponentLocation();
    // Where the player looks (the controller's view), not the camera component's own rotation: that only follows
    // the view when a frame is drawn, so without rendering (-nullrhi tests) it never turns.
    const FVector End = Start + GetViewRotation().Vector() * 30000.0;  // inspect reaches 300 m
    FCollisionQueryParams Params(SCENE_QUERY_STAT(DestructTarget), false, this);
    if (!TraceView(TargetHit, Start, End, Params)) return;
    if (ADestructBuilding* B = Cast<ADestructBuilding>(TargetHit.GetActor())) {
        const int32 M = B->MemberFromHit(TargetHit);
        if (M != INDEX_NONE && !B->IsMemberGone(M)) {
            TargetBuilding = B;
            TargetMember = M;
            TargetDistance = TargetHit.Distance;
        }
    }
}

void ADestructCharacter::UseTool(float DeltaSeconds) {
    const FDestructToolSpec& Spec = DestructToolSpec(Tool);
    ADestructBuilding* B = TargetBuilding.Get();
    if (!B || TargetMember == INDEX_NONE || TargetDistance > Spec.Reach * 100.f) {
        ToolStatus = TEXT("nothing in reach");
        return;
    }
    const double Area = B->MemberArea(TargetMember);
    const double Rate = Spec.CutRate[static_cast<int>(B->MemberMaterial(TargetMember))] *
                        FMath::Clamp(CVarToolPower.GetValueOnGameThread(), 1.f, 100.f);
    double Removed = 0;
    if (Spec.BlowsPerSecond > 0) {
        BlowTimer += DeltaSeconds;
        const float Period = 1.f / Spec.BlowsPerSecond;
        while (BlowTimer >= Period) {
            BlowTimer -= Period;
            Removed += Rate * Period;
            B->ApplyImpulse(TargetHit.ImpactPoint, GetViewRotation().Vector() * Spec.Impulse);
        }
    } else {
        Removed = Rate * DeltaSeconds;
    }
    const double Left = B->MemberRemaining(TargetMember);
    if (Removed > 0) B->SetMemberRemaining(TargetMember, Left - Removed / Area);
    const double Now = B->MemberRemaining(TargetMember);
    if (Rate <= 0)
        ToolStatus = TEXT("makes no impression on this material");
    else if (Now <= 0)
        ToolStatus = TEXT("cut through");
    else
        ToolStatus = FString::Printf(TEXT("%.1f %% of the section gone, %.0f s more to cut through"), (1.0 - Now) * 100.0,
                                     Now * Area / Rate);
}

void ADestructCharacter::PlaceCharge() {
    ADestructBuilding* B = TargetBuilding.Get();
    if (!B || TargetMember == INDEX_NONE || TargetDistance > DestructToolSpec(EDestructTool::C4).Reach * 100.f) {
        ToolStatus = TEXT("no member in reach to place a charge on");
        return;
    }
    // The block, 28 x 5 x 5 cm, against the member's face.
    FActorSpawnParameters Params;
    Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    const FTransform Xf(TargetHit.ImpactNormal.Rotation(), TargetHit.ImpactPoint + TargetHit.ImpactNormal * 2.5,
                        FVector(0.05, 0.28, 0.05));
    AStaticMeshActor* Mesh = GetWorld()->SpawnActor<AStaticMeshActor>(AStaticMeshActor::StaticClass(), Xf, Params);
    if (Mesh) {
        Mesh->SetMobility(EComponentMobility::Movable);
        UStaticMeshComponent* C = Mesh->GetStaticMeshComponent();
        C->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube")));
        C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        if (UMaterialInterface* Base = B->Members->GetMaterial(0))
            if (UMaterialInstanceDynamic* Mat = UMaterialInstanceDynamic::Create(Base, Mesh)) {
                Mat->SetVectorParameterValue(TEXT("BaseColor"), FLinearColor(0.75f, 0.72f, 0.58f));
                Mat->SetScalarParameterValue(TEXT("Metallic"), 0.f);
                Mat->SetScalarParameterValue(TEXT("Roughness"), 0.7f);
                C->SetMaterial(0, Mat);
            }
    }
    Charges.Add({B, TargetMember, Mesh});
    const double Need = C4ToCut(B->MemberMaterial(TargetMember), B->MemberArea(TargetMember), B->MemberDepth(TargetMember),
                                B->MemberWidth(TargetMember));
    double OnThis = 0;
    for (const FCharge& Ch : Charges)
        if (Ch.Building == TargetBuilding && Ch.Member == TargetMember) OnThis += kC4BlockKg;
    ToolStatus = FString::Printf(TEXT("%.2f kg on this member, %.1f kg cuts it through; right-click to detonate"), OnThis, Need);
}

void ADestructCharacter::Detonate() {
    if (Charges.Num() == 0) {
        ToolStatus = TEXT("no charges placed");
        return;
    }
    // A contact charge cuts the share of the section its mass is of what a full cut needs.
    TMap<TPair<ADestructBuilding*, int32>, double> Kg;
    for (const FCharge& Ch : Charges) {
        if (AActor* M = Ch.Mesh.Get()) M->Destroy();
        if (ADestructBuilding* B = Ch.Building.Get()) Kg.FindOrAdd({B, Ch.Member}) += kC4BlockKg;
    }
    int32 Cut = 0;
    for (const auto& [Key, Mass] : Kg) {
        ADestructBuilding* B = Key.Key;
        const int32 M = Key.Value;
        if (B->IsMemberGone(M)) continue;
        const double Need = C4ToCut(B->MemberMaterial(M), B->MemberArea(M), B->MemberDepth(M), B->MemberWidth(M));
        const double Left = B->MemberRemaining(M) - Mass / Need;
        B->SetMemberRemaining(M, Left);
        if (Left <= 0) ++Cut;
    }
    UE_LOG(LogDestructPlayer, Log, TEXT("Detonated %.2f kg of C4 on %d members, %d cut through"), PlacedC4Kg(), Kg.Num(), Cut);
    ToolStatus = FString::Printf(TEXT("detonated %.2f kg: %d of %d members cut through"), PlacedC4Kg(), Cut, Kg.Num());
    Charges.Reset();
}

void ADestructCharacter::Tick(float DeltaSeconds) {
    Super::Tick(DeltaSeconds);
    if (bInCrane) {
        WorkCrane();
        return;
    }
    UpdateTarget();
    if (Tool == EDestructTool::WreckingBall) {
        const ADestructCrane* Crane = ADestructCrane::Get(GetWorld());
        if (Crane && Crane->IsPresent()) ToolStatus = Crane->Describe();
    } else if (bUsing && Tool != EDestructTool::C4) {
        UseTool(DeltaSeconds);
    }
}
