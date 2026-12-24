// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructCharacter.h"

#include "DestructBoat.h"
#include "DestructBuilding.h"
#include "DestructCrane.h"
#include "DestructVehicle.h"
#include "DestructDebris.h"
#include "DestructEffects.h"
#include "DestructFire.h"
#include "DestructFuel.h"
#include "DestructHeldTool.h"
#include "Physics/Blast.h"
#include "DestructGameMode.h"
#include "DestructHUD.h"
#include "DestructUserSettings.h"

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
#include "GameFramework/PlayerInput.h"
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

constexpr float kTankSwapS = 10.f;  // s to put fresh tanks on the flamethrower once its are empty

}  // namespace

ADestructCharacter::ADestructCharacter() {
    PrimaryActorTick.bCanEverTick = true;
    for (int32 I = 0; I < UE_ARRAY_COUNT(Options); ++I) Options[I] = DestructToolDefaultOption(static_cast<EDestructTool>(I));
    // After the buildings have stepped: what the player aims at is traced in the debris world, which steps on a
    // worker from the end of the last frame until the first building is done stepping (ADestructDebris::Join).
    PrimaryActorTick.TickGroup = TG_PostPhysics;
    GetCapsuleComponent()->InitCapsuleSize(35.f, 90.f);
    Camera = CreateDefaultSubobject<UCameraComponent>(TEXT("Camera"));
    Camera->SetupAttachment(GetCapsuleComponent());
    Camera->SetRelativeLocation(FVector(0, 0, 70.f));  // eye height 1.6 m above the floor
    Camera->bUsePawnControlRotation = true;
    Camera->SetFieldOfView(90.f);
    // The tool in the hands is drawn with the engine's first-person rendering: the same field of view, but scaled
    // to 30 % towards the eye, so it never pokes into a wall the player stands against (the capsule keeps the eye
    // 35 cm off; the tools reach 30-130 cm).
    Camera->SetEnableFirstPersonFieldOfView(true);
    Camera->SetFirstPersonFieldOfView(90.f);
    Camera->SetEnableFirstPersonScale(true);
    Camera->SetFirstPersonScale(0.3f);
    Held = CreateDefaultSubobject<UDestructHeldTool>(TEXT("HeldTool"));
    Held->SetupAttachment(Camera);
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
    UInputAction* PauseA = Action(TEXT("Pause"), EInputActionValueType::Boolean);
    PauseA->bTriggerWhenPaused = true;
    Mapping->MapKey(PauseA, EKeys::Escape);
    UInputAction* WheelA = Action(TEXT("Wheel"), EInputActionValueType::Boolean);  // held: the tool wheel
    Mapping->MapKey(WheelA, EKeys::T);
    Mapping->MapKey(WheelA, EKeys::MiddleMouseButton);
    Mapping->MapKey(Action(TEXT("Spawn"), EInputActionValueType::Boolean), EKeys::B);
    Mapping->MapKey(Action(TEXT("Keys"), EInputActionValueType::Boolean), EKeys::F1);
    const FKey Digits[] = {EKeys::One, EKeys::Two, EKeys::Three, EKeys::Four, EKeys::Five, EKeys::Six, EKeys::Seven,
                           EKeys::Eight, EKeys::Nine, EKeys::Zero};  // (thermite, the eleventh, by the wheel)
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
    In->BindAction(A(TEXT("Pause")), ETriggerEvent::Started, this, &ADestructCharacter::PauseMenu);
    In->BindAction(A(TEXT("Wheel")), ETriggerEvent::Started, this, &ADestructCharacter::WheelOpen);
    In->BindAction(A(TEXT("Wheel")), ETriggerEvent::Completed, this, &ADestructCharacter::WheelClose);
    In->BindAction(A(TEXT("Spawn")), ETriggerEvent::Started, this, &ADestructCharacter::SpawnMenu);
    In->BindAction(A(TEXT("Keys")), ETriggerEvent::Started, this, &ADestructCharacter::KeysList);
    // Development builds bind F1-F5 to Unreal's view modes (F1 wireframe, F2 unlit...): not for players. F1 is the
    // key list instead.
    if (const APlayerController* PC = Cast<APlayerController>(GetController()); PC && PC->PlayerInput)
        PC->PlayerInput->DebugExecBindings.RemoveAll([](const FKeyBind& B) {
            return B.Key == EKeys::F1 || B.Key == EKeys::F2 || B.Key == EKeys::F3 || B.Key == EKeys::F4 || B.Key == EKeys::F5;
        });
    for (int32 K = 0; K < ToolKeys.Num(); ++K)
        In->BindAction(ToolKeys[K].Get(), ETriggerEvent::Started, this, &ADestructCharacter::SelectTool, K);
}

void ADestructCharacter::Move(const FInputActionValue& Value) {
    const FVector2D V = Value.Get<FVector2D>();
    if (bInCrane || bInVehicle) {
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

void ADestructCharacter::Look(const FInputActionValue& Value) { ApplyLook(Value.Get<FVector2D>()); }

FVector2D ADestructCharacter::ApplyLook(const FVector2D& V) {
    if (ADestructHUD* H = HUD(); H && H->IsWheelOpen()) {
        H->AimWheel(V);
        return FVector2D::ZeroVector;
    }
    const UDestructUserSettings* S = UDestructUserSettings::Get();
    const FVector2D Turn(V.X * S->MouseSensitivity, V.Y * S->MouseSensitivity * (S->bInvertMouseY ? -1.0 : 1.0));
    AddControllerYawInput(Turn.X);
    AddControllerPitchInput(Turn.Y);
    return Turn;
}

ADestructHUD* ADestructCharacter::HUD() const {
    const APlayerController* PC = Cast<APlayerController>(Controller);
    return PC ? Cast<ADestructHUD>(PC->GetHUD()) : nullptr;
}

void ADestructCharacter::PauseMenu() {
    if (ADestructHUD* H = HUD()) H->TogglePauseMenu();
}

void ADestructCharacter::WheelOpen() {
    if (ADestructHUD* H = HUD()) H->OpenWheel();
}

void ADestructCharacter::WheelClose() {
    if (ADestructHUD* H = HUD()) H->CloseWheel(true);
}

void ADestructCharacter::SpawnMenu() {
    if (ADestructHUD* H = HUD()) H->ShowScreen(EDestructScreen::Spawn);
}

void ADestructCharacter::KeysList() {
    if (ADestructHUD* H = HUD()) H->ToggleKeys();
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
    if (bInCrane || bInVehicle) bCraneHandBrake = true;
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
    else if (bInVehicle) ExitVehicle();
    else if (!EnterVehicle() && !EnterCrane()) ToolStatus = TEXT("no car within 5 m or crane within 8 m to get into");
}

ADestructVehicle* ADestructCharacter::CurrentVehicle() const { return bInVehicle ? InVehicle.Get() : nullptr; }

bool ADestructCharacter::EnterVehicle(ADestructVehicle* Which) {
    if (bInCrane || bInVehicle) return false;
    ADestructVehicle* V = Which ? Which : ADestructVehicle::Nearest(GetWorld(), GetActorLocation(), 500.0);
    if (!V || !V->Physics()) return false;
    if (bFlying) SetFlying(false);
    bInVehicle = true;
    InVehicle = V;
    bUsing = false;
    CraneThrottle.Set(0);
    CraneSteer.Set(0);
    bCraneHandBrake = false;
    SetActorEnableCollision(false);
    GetCharacterMovement()->DisableMovement();
    return true;
}

void ADestructCharacter::ExitVehicle() {
    if (!bInVehicle) return;
    bInVehicle = false;
    bCraneHandBrake = false;
    CraneThrottle.Set(0);
    CraneSteer.Set(0);
    if (ADestructVehicle* V = InVehicle.Get()) {
        V->SetDrive(0, 0, true);  // left with the hand brake on
        // Out on the ground on the driver's side (its left), clear of the body.
        const FVector Left = FVector::CrossProduct(V->Forward(), FVector::UpVector).GetSafeNormal();
        const FVector Seat = V->Seat();
        SetActorLocation(FVector(Seat.X, Seat.Y, V->GetActorLocation().Z) + Left * 180.0 + FVector(0, 0, 100.0));
    }
    InVehicle.Reset();
    Camera->SetRelativeLocation(FVector(0, 0, 70.f));
    SetActorEnableCollision(true);
    GetCharacterMovement()->SetMovementMode(MOVE_Falling);
}

void ADestructCharacter::WorkVehicle() {
    ADestructVehicle* V = InVehicle.Get();
    if (!V || !V->Physics()) {
        ExitVehicle();
        return;
    }
    V->SetDrive(CraneThrottle.Get(), CraneSteer.Get(), bCraneHandBrake);
    // In the driver's seat; the view turns about the vehicle from twice its length off, above the ground.
    SetActorLocation(V->Seat());
    const FVector Pivot = V->Centre() + FVector(0, 0, 100.0);
    FVector Eye = Pivot - GetViewRotation().Vector() * FMath::Max(800.0, 1.6 * V->Length());
    FHitResult Hit;
    FCollisionQueryParams Params(SCENE_QUERY_STAT(DestructVehicleCamera), false, this);
    Params.AddIgnoredActor(V);
    if (TraceView(Hit, Pivot, Eye, Params)) Eye = Hit.Location + Hit.ImpactNormal * 50.0;
    Eye.Z = FMath::Max(Eye.Z, 120.0);
    Camera->SetWorldLocation(Eye);
    ToolStatus = V->Describe();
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

void ADestructCharacter::SetToolOption(int32 Option) {
    const TArray<FDestructToolOption>& All = DestructToolOptions(Tool);
    int32& Mine = Options[static_cast<int32>(Tool)];
    Option = FMath::Clamp(Option, 0, All.Num() - 1);
    if (Option == Mine) return;
    Mine = Option;
    BlowTimer = 0.f;
    ToolStatus.Reset();
    UE_LOG(LogDestructPlayer, Log, TEXT("DcTool: %s set to %s: %s"), DestructToolSpec(Tool).Name, *All[Mine].Label, *All[Mine].Note);
}

bool ADestructCharacter::StepToolOption(int32 By) {
    const APlayerController* PC = Cast<APlayerController>(Controller);
    // In the crane Shift is the hoist's, and at a wheel there is no tool in the hands.
    if (!PC || bInCrane || bInVehicle || !(PC->IsInputKeyDown(EKeys::LeftShift) || PC->IsInputKeyDown(EKeys::RightShift))) return false;
    SetToolOption(ToolOption(Tool) + By);
    return true;
}

void ADestructCharacter::SetC4Delay(int32 Step) {
    Step = FMath::Clamp(Step, 0, DetonatorDelaysMs().Num() - 1);
    if (Step == DelayStep) return;
    DelayStep = Step;
    ToolStatus.Reset();
    UE_LOG(LogDestructPlayer, Log, TEXT("DcTool: C4 detonators set to %d ms"), C4DelayMs());
}

bool ADestructCharacter::StepC4Delay(int32 By) {
    const APlayerController* PC = Cast<APlayerController>(Controller);
    if (!PC || bInCrane || bInVehicle || Tool != EDestructTool::C4 ||
        !(PC->IsInputKeyDown(EKeys::LeftControl) || PC->IsInputKeyDown(EKeys::RightControl)))
        return false;
    SetC4Delay(DelayStep + By);
    return true;
}

FString ADestructCharacter::ToolSettingText(EDestructTool Which) const {
    const FString& Label = ToolChoice(Which).Label;
    return Which == EDestructTool::C4 && C4DelayMs() > 0 ? FString::Printf(TEXT("%s, %d ms"), *Label, C4DelayMs()) : Label;
}

void ADestructCharacter::NextTool() {
    if (StepC4Delay(-1)) return;
    if (!StepToolOption(-1)) SelectTool((static_cast<int32>(Tool) + 1) % static_cast<int32>(EDestructTool::Count));
}

void ADestructCharacter::PrevTool() {
    if (StepC4Delay(1) || StepToolOption(1)) return;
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
    Tally = {};
    if (Tool == EDestructTool::C4) PlaceCharge();
    if (Tool == EDestructTool::WreckingBall) HaulBall();
    if (Tool == EDestructTool::Molotov) Throw();
    if (Tool == EDestructTool::Thermite) PlaceThermite();
}

void ADestructCharacter::UseStopped() {
    StopStream();
    if (bUsing && Tally.Seconds > 0)
        UE_LOG(LogDestructPlayer, Log, TEXT("DcTool: used %s, %s, %.2f s: %.2f cm2 of section gone, %d blows, %.1f N s"),
               DestructToolSpec(Tool).Name, *ToolChoice(Tool).Label, Tally.Seconds, Tally.AreaM2 * 1e4, Tally.Blows, Tally.ImpulseNs);
    Tally = {};
    bUsing = false;
    if (ADestructCrane* Crane = ADestructCrane::Get(GetWorld())) Crane->SetHauling(false);
}

void ADestructCharacter::HaulBall() {
    // Aimed at a new spot on a wall or column (and the ball still, or another one chosen), the crane is brought in there,
    // rigged, first; aimed at open ground, it is brought there on its wheels. Then the drag line hauls.
    ADestructCrane* Crane = ADestructCrane::Get(GetWorld(), true);
    if (!Crane) return;
    const double Reach = DestructToolSpec(EDestructTool::WreckingBall).Reach * 100.0;
    // A different ball is hung on when the crane is next brought in, so with one chosen it is brought in again.
    const double BallKg = ToolChoice(EDestructTool::WreckingBall).MassKg;
    const bool bOtherBall = Crane->IsPresent() && !FMath::IsNearlyEqual(Crane->BallMass(), BallKg, 1.0);
    const bool bAimed = TargetBuilding.IsValid() && TargetMember != INDEX_NONE && TargetDistance <= Reach;
    const bool bStill = !Crane->IsPresent() || Crane->Ball().v.norm() < 0.5;
    const bool bGround = !TargetBuilding.IsValid() && TargetHit.bBlockingHit && TargetHit.GetActor() != Crane &&
                         TargetHit.ImpactNormal.Z > 0.7 && TargetHit.Distance <= Reach;
    if (bAimed && (bStill || bOtherBall) && (!Crane->IsPresent() || bOtherBall || FVector::Dist(Crane->Target(), TargetHit.ImpactPoint) > 200.0)) {
        const FString Why = Crane->Rig(TargetHit.ImpactPoint, TargetHit.ImpactNormal, BallKg);
        if (!Why.IsEmpty()) {
            ToolStatus = Why;
            return;
        }
    } else if (bGround && (!Crane->IsPresent() || bOtherBall || Crane->DistanceTo(TargetHit.ImpactPoint) > 1500.0)) {
        const FString Why = Crane->Deliver(TargetHit.ImpactPoint, GetControlRotation().Yaw, BallKg);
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
    return FString::Printf(TEXT("eye (%.1f, %.1f, %.1f) m looking (%.2f, %.2f, %.2f); hit %s %s at (%.1f, %.1f, %.1f) m, normal (%.2f, %.2f, %.2f); member %d of %s, %.1f m, slab %d"),
                           Camera->GetComponentLocation().X / 100, Camera->GetComponentLocation().Y / 100,
                           Camera->GetComponentLocation().Z / 100, Fwd.X, Fwd.Y, Fwd.Z, Hit ? *Hit->GetName() : TEXT("nothing"),
                           TargetHit.GetComponent() ? *TargetHit.GetComponent()->GetName() : TEXT(""),
                           TargetHit.ImpactPoint.X / 100, TargetHit.ImpactPoint.Y / 100, TargetHit.ImpactPoint.Z / 100,
                           TargetHit.ImpactNormal.X, TargetHit.ImpactNormal.Y, TargetHit.ImpactNormal.Z, TargetMember,
                           TargetBuilding.IsValid() ? *TargetBuilding->GetName() : TEXT("none"), TargetDistance / 100, TargetSlab);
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
    TargetBoat.Reset();
    TargetMember = INDEX_NONE;
    TargetSlab = INDEX_NONE;
    TargetTank = INDEX_NONE;
    TargetDistance = 0.f;
    const FVector Start = Camera->GetComponentLocation();
    // Where the player looks (the controller's view), not the camera component's own rotation: that only follows
    // the view when a frame is drawn, so without rendering (-nullrhi tests) it never turns.
    const FVector End = Start + GetViewRotation().Vector() * 30000.0;  // inspect reaches 300 m
    FCollisionQueryParams Params(SCENE_QUERY_STAT(DestructTarget), false, this);
    if (!TraceView(TargetHit, Start, End, Params)) return;
    if (ADestructBoat* Boat = Cast<ADestructBoat>(TargetHit.GetActor())) {
        TargetBoat = Boat;
        TargetDistance = TargetHit.Distance;
        return;
    }
    if (ADestructFuel* Fuel = ADestructFuel::Get(GetWorld())) {
        if (const int32 T = Fuel->TankFromHit(TargetHit); T != INDEX_NONE) {
            TargetTank = T;
            TargetDistance = TargetHit.Distance;
            return;
        }
    }
    if (ADestructBuilding* B = Cast<ADestructBuilding>(TargetHit.GetActor())) {
        const int32 M = B->MemberFromHit(TargetHit);
        if (M != INDEX_NONE && !B->IsMemberGone(M)) {
            TargetBuilding = B;
            TargetMember = M;
            TargetDistance = TargetHit.Distance;
        } else if (const int32 P = B->SlabFromHit(TargetHit); P != INDEX_NONE) {
            TargetBuilding = B;
            TargetSlab = P;
            TargetDistance = TargetHit.Distance;
        }
    }
}

void ADestructCharacter::UseTool(float DeltaSeconds) {
    Tally.Seconds += DeltaSeconds;
    const FDestructToolSpec Spec = ToolSpec();
    const FDestructToolOption& Choice = ToolChoice(Tool);
    // A torch's tip goes through steel up to its rated thickness and no further.
    auto TipTooSmall = [this, &Choice](double PlateM) {
        if (Tool != EDestructTool::OxyTorch || PlateM <= Choice.TipMaxM + 1e-6) return false;
        const int32 Needed = TipForPlate(PlateM);
        ToolStatus = FString::Printf(TEXT("%s only cuts steel up to %.0f mm; this is %.0f mm: %s"), *Choice.Label, Choice.TipMaxM * 1e3,
                                     PlateM * 1e3,
                                     Needed == INDEX_NONE
                                         ? TEXT("too thick for any of its tips")
                                         : *FString::Printf(TEXT("take %s (Shift and the wheel)"),
                                                            *DestructToolOptions(EDestructTool::OxyTorch)[Needed].Label));
        return true;
    };
    if (ADestructBoat* Boat = TargetBoat.Get(); Boat && TargetDistance <= Spec.Reach * 100.f) {
        // A boat's steel plate: the cutting tools' kerf through it, m (the grinder's disc, the torch's jet, the
        // lance's burning rod); the hammers and the breaker only ring on it.
        const double Kerf = Tool == EDestructTool::AngleGrinder   ? 0.003
                            : Tool == EDestructTool::OxyTorch     ? 0.003
                            : Tool == EDestructTool::ThermalLance ? 0.03
                                                                  : 0.0;
        const bool bSmall = TipTooSmall(Boat->PlateAt(TargetHit.ImpactPoint));
        const double Rate = Kerf > 0 && !bSmall ? Spec.CutRate[static_cast<int>(EDestructMaterial::Steel)] *
                                           FMath::Clamp(CVarToolPower.GetValueOnGameThread(), 1.f, 100.f)
                                     : 0.0;
        int32 Blows = 0;
        if (Spec.BlowsPerSecond > 0)
            for (BlowTimer += DeltaSeconds; BlowTimer >= 1.f / Spec.BlowsPerSecond; BlowTimer -= 1.f / Spec.BlowsPerSecond) ++Blows;
        ToolEffects(DeltaSeconds, Blows, EDestructMaterial::Steel, Rate);
        if (!bSmall) ToolStatus = Boat->Cut(TargetHit.ImpactPoint, TargetHit.ImpactNormal, Rate * DeltaSeconds, Kerf);
        return;
    }
    if (ADestructFuel* Fuel = TargetTank != INDEX_NONE ? ADestructFuel::Get(GetWorld()) : nullptr;
        Fuel && TargetDistance <= Spec.Reach * 100.f) {
        const float Power = FMath::Clamp(CVarToolPower.GetValueOnGameThread(), 1.f, 100.f);
        if (TipTooSmall(Fuel->ShellThickness(TargetTank))) {
            ToolEffects(DeltaSeconds, 0, EDestructMaterial::Steel, 0.0);
            return;
        }
        // (The tank takes the tool's own rate; the setting's share of it goes in as time.)
        ToolStatus = Fuel->WorkTank(TargetTank, Tool, static_cast<float>(DeltaSeconds * Power * Choice.RateScale), TargetHit.ImpactPoint,
                                    TargetHit.ImpactNormal);
        ToolEffects(DeltaSeconds, 0, EDestructMaterial::Steel, Spec.CutRate[static_cast<int>(EDestructMaterial::Steel)] * Power);
        return;
    }
    // The torch's and the lance's flames light what they are held on (docs/fire.md): a window's glass cracks out, a
    // room's contents, timber, a spill catch. The flame's tip: on what the view meets within reach, or at the reach.
    FString FireStatus;
    if (Tool == EDestructTool::OxyTorch || Tool == EDestructTool::ThermalLance)
        if (UDestructFireWorld* FW = UDestructFireWorld::Get(GetWorld())) {
            const FVector Eye = Camera->GetComponentLocation();
            const bool bNear = TargetHit.Distance > 0 && TargetHit.Distance <= Spec.Reach * 100.f;
            const FVector Tip = bNear ? FVector(TargetHit.ImpactPoint) : Eye + GetViewRotation().Vector() * Spec.Reach * 100.0;
            const bool bOn = TargetBuilding.IsValid() && TargetDistance <= Spec.Reach * 100.f;
            FireStatus = FW->ToolFlame(Tool == EDestructTool::ThermalLance, Eye, Tip, bOn ? TargetBuilding.Get() : nullptr,
                                       bOn ? TargetMember : INDEX_NONE, bOn ? TargetSlab : INDEX_NONE, DeltaSeconds);
        }
    ADestructBuilding* B = TargetBuilding.Get();
    if (!B || TargetMember == INDEX_NONE || TargetDistance > Spec.Reach * 100.f) {
        ToolStatus = FireStatus.IsEmpty() ? FString(TEXT("nothing in reach")) : FireStatus;
        if (Spec.BlowsPerSecond > 0) BlowTimer = FMath::Fmod(BlowTimer + DeltaSeconds, 1.f / Spec.BlowsPerSecond);  // swings at air
        return;
    }
    const double Area = B->MemberArea(TargetMember), Left = B->MemberRemaining(TargetMember);
    const EDestructMaterial Material = B->MemberMaterial(TargetMember);
    const bool bSmallTip = Material == EDestructMaterial::Steel && TipTooSmall(B->MemberPlate(TargetMember));
    // A grinder's disc only goes as deep as it stands out past its flange and guard. Steel is plates, thinner than that;
    // a solid section keeps the core the disc can't reach from any face.
    double Core = 0.0;
    if (Tool == EDestructTool::AngleGrinder && Material != EDestructMaterial::Steel)
        Core = 1.0 - DiscReach(Choice.DepthM, B->MemberWidth(TargetMember), B->MemberDepth(TargetMember), B->MemberIsWall(TargetMember));
    const bool bDiscSpent = Core > 1e-6 && Left <= Core + 1e-9;
    const double Rate = bSmallTip || bDiscSpent ? 0.0
                                                : Spec.CutRate[static_cast<int>(Material)] *
                                                      FMath::Clamp(CVarToolPower.GetValueOnGameThread(), 1.f, 100.f);
    double Removed = 0;
    int32 Blows = 0;
    if (Spec.BlowsPerSecond > 0) {
        BlowTimer += DeltaSeconds;
        const float Period = 1.f / Spec.BlowsPerSecond;
        while (BlowTimer >= Period) {
            BlowTimer -= Period;
            Removed += Rate * Period;
            ++Blows;
            B->ApplyImpulse(TargetHit.ImpactPoint, GetViewRotation().Vector() * Spec.Impulse);
            Tally.ImpulseNs += Spec.Impulse;
        }
    } else {
        Removed = Rate * DeltaSeconds;
    }
    ToolEffects(DeltaSeconds, Blows, Material, Rate);
    if (Removed > 0) B->SetMemberRemaining(TargetMember, Core > 1e-6 ? FMath::Max(Left - Removed / Area, Core) : Left - Removed / Area);
    const double Now = B->MemberRemaining(TargetMember);
    Tally.AreaM2 += (Left - Now) * Area;
    Tally.Blows += Blows;
    if (Removed > 0 && Now > 0) {
        // The notch it leaves: a saw's or torch's kerf (a grinder's 3 mm drawn 1 cm, to be seen at all), or what
        // chipping breaks out, as wide as it is deep and a little more.
        const double DepthCm = 100.0 * FMath::Max(B->MemberDepth(TargetMember), B->MemberWidth(TargetMember)) * (1.0 - Now);
        const float Width = Tool == EDestructTool::AngleGrinder   ? 1.0f
                            : Tool == EDestructTool::OxyTorch     ? 1.5f
                            : Tool == EDestructTool::ThermalLance ? 4.0f
                                                                  : float(6.0 + DepthCm);
        B->MarkDamage(TargetMember, TargetHit.ImpactPoint, TargetHit.ImpactNormal, Width);
    }
    if (!FireStatus.IsEmpty()) {  // timber alight: that first
        ToolStatus = FireStatus;
        return;
    }
    if (bSmallTip) return;  // (its status says which tip it takes)
    if (Core > 1e-6 && Now > 0 && Now <= Core + 1e-9)
        ToolStatus = FString::Printf(TEXT("%.1f %% of the section gone: the disc has gone in all the way, %.0f mm from each face; "
                                          "a bigger one or another tool goes deeper"),
                                     (1.0 - Now) * 100.0, Choice.DepthM * 1e3);
    else if (Rate <= 0)
        ToolStatus = TEXT("makes no impression on this material");
    else if (Now <= 0)
        ToolStatus = TEXT("cut through");
    else
        ToolStatus = FString::Printf(TEXT("%.1f %% of the section gone, %.0f s more to %s"), (1.0 - Now) * 100.0,
                                     (Now - FMath::Max(Core, 0.0)) * Area / Rate,
                                     Core > 1e-6 ? TEXT("go as deep as the disc reaches") : TEXT("cut through"));
}

void ADestructCharacter::ToolEffects(float DeltaSeconds, int32 Blows, EDestructMaterial Material, double Rate) {
    ADestructEffects* FX = ADestructEffects::Get(GetWorld());
    if (!FX) return;
    const FVector At = TargetHit.ImpactPoint + TargetHit.ImpactNormal * 1.0, N = TargetHit.ImpactNormal;
    const bool bSteel = Material == EDestructMaterial::Steel, bBites = Rate > 0;
    const FLinearColor Colour = ADestructBuilding::MaterialColour(Material);
    // Continuous tools: so many particles a second, a whole number each frame.
    auto Owed = [this, DeltaSeconds](float PerSecond) {
        EmitDebt += PerSecond * DeltaSeconds;
        const int32 N = FMath::FloorToInt32(EmitDebt);
        EmitDebt -= float(N);
        return N;
    };
    // Off the face and down: where hot metal and grit thrown off a cut go.
    const FVector OutDown = (N * 0.6 - FVector::UpVector).GetSafeNormal();
    const float Frame = FMath::Max(1.5f * DeltaSeconds, 0.01f);  // a glow kept up a frame at a time
    switch (Tool) {
        case EDestructTool::Hammer:
        case EDestructTool::Sledgehammer: {
            const bool bBig = Tool == EDestructTool::Sledgehammer;
            for (int32 I = 0; I < Blows; ++I) {
                if (bSteel) FX->Sparks(At, N, bBig ? 10 : 4, bBig ? 500.0 : 300.0, 70.f);
                else FX->Dust(At, N, bBites ? (bBig ? 16 : 6) : 2, Colour, bBig ? 18.f : 8.f);
            }
            break;
        }
        case EDestructTool::Jackhammer:
            if (bSteel) FX->Sparks(At, N, Owed(40.f), 300.0, 70.f);
            else FX->Dust(At, N, Owed(bBites ? 30.f : 6.f), Colour, 12.f);
            break;
        case EDestructTool::AngleGrinder:
            // Off steel, a stream of sparks along the disc's rim, fast; off brick and concrete, a plume of dust.
            if (bSteel) FX->Sparks(At, OutDown, Owed(400.f), 1500.0, 20.f);
            else FX->Dust(At, N, Owed(bBites ? 25.f : 5.f), Colour, 10.f);
            break;
        case EDestructTool::OxyTorch:
            // Steel burns where the oxygen hits it, white-orange, and the slag blows out the back as sparks. Other
            // materials only glow a little under the flame.
            if (bSteel && bBites) {
                FX->Sparks(At, OutDown, Owed(150.f), 500.0, 30.f);
                FX->Glow(At, 3.f, FLinearColor(1.0f, 0.6f, 0.25f), 4e4f, Frame);
            } else {
                FX->Glow(At, 2.f, FLinearColor(1.0f, 0.3f, 0.06f), 3e3f, Frame);
            }
            break;
        case EDestructTool::ThermalLance:
            // Burning iron at 4000 C: a white spot and a shower of sparks off anything.
            FX->Sparks(At, (N - FVector::UpVector * 0.4).GetSafeNormal(), Owed(300.f), 700.0, 55.f);
            FX->Glow(At, 6.f, FLinearColor(1.0f, 0.85f, 0.6f), 1e5f, Frame);
            if (!bSteel) FX->Dust(At, N, FMath::RandRange(0, 1), Colour, 10.f);
            break;
        default:
            break;
    }
}

void ADestructCharacter::PlaceCharge() {
    ADestructBuilding* B = TargetBuilding.Get();
    ADestructBoat* Boat = TargetBoat.Get();
    if ((!Boat && (!B || (TargetMember == INDEX_NONE && TargetSlab == INDEX_NONE))) ||
        TargetDistance > DestructToolSpec(EDestructTool::C4).Reach * 100.f) {
        ToolStatus = TEXT("no member, slab or hull in reach to place a charge on");
        return;
    }
    // The charge, so many blocks of 28 x 5 x 5 cm, against the member's face.
    const FDestructToolOption& Choice = ToolChoice(EDestructTool::C4);
    const double Kg = Choice.MassKg;
    const FVector Size = C4ChargeSize(Choice.Blocks);
    FActorSpawnParameters Params;
    Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    ADestructEffects::Get(GetWorld());  // there before the blast, so its fireball shows on the blast's own frame
    const FTransform Xf(TargetHit.ImpactNormal.Rotation(), TargetHit.ImpactPoint + TargetHit.ImpactNormal * 0.5 * Size.X,
                        Size / 100.0);
    AStaticMeshActor* Mesh = GetWorld()->SpawnActor<AStaticMeshActor>(AStaticMeshActor::StaticClass(), Xf, Params);
    if (Mesh) {
        Mesh->SetMobility(EComponentMobility::Movable);
        UStaticMeshComponent* C = Mesh->GetStaticMeshComponent();
        C->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cube.Cube")));
        C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        if (UMaterialInterface* Base = B ? B->Members->GetMaterial(0)
                                         : LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Destruct/M_Structure.M_Structure")))
            if (UMaterialInstanceDynamic* Mat = UMaterialInstanceDynamic::Create(Base, Mesh)) {
                Mat->SetVectorParameterValue(TEXT("BaseColor"), FLinearColor(0.75f, 0.72f, 0.58f));
                Mat->SetScalarParameterValue(TEXT("Metallic"), 0.f);
                Mat->SetScalarParameterValue(TEXT("Roughness"), 0.7f);
                C->SetMaterial(0, Mat);
            }
    }
    if (Boat) {  // on a boat's hull: it rides with the boat
        if (Mesh) Mesh->AttachToActor(Boat, FAttachmentTransformRules::KeepWorldTransform);
        Charges.Add({nullptr, INDEX_NONE, INDEX_NONE, Mesh, Boat, Kg, C4DelayMs()});
        double OnHull = 0;
        for (const FCharge& Ch : Charges)
            if (Ch.Boat == TargetBoat) OnHull += Ch.Kg;
        ToolStatus = FString::Printf(TEXT("%.2f kg on the hull; right-click to detonate"), OnHull);
        return;
    }
    if (TargetMember == INDEX_NONE) {
        // On a floor slab: what it takes to blow a hole through it (the breach as deep as the slab is thick).
        Charges.Add({B, INDEX_NONE, TargetSlab, Mesh, nullptr, Kg, C4DelayMs()});
        double OnThis = 0;
        for (const FCharge& Ch : Charges)
            if (Ch.Building == TargetBuilding && Ch.Slab == TargetSlab) OnThis += Ch.Kg;
        const double Hole = C4BreachRadius(B->SlabMaterial(), OnThis);
        ToolStatus = Hole >= B->SlabThickness()
                         ? FString::Printf(TEXT("%.2f kg on this slab, blows a %.1f m hole through it; right-click to detonate"),
                                           OnThis, 2.0 * Hole)
                         : FString::Printf(TEXT("%.2f kg on this slab, too little to go through its %.2f m; right-click to detonate"),
                                           OnThis, B->SlabThickness());
        return;
    }
    Charges.Add({B, TargetMember, INDEX_NONE, Mesh, nullptr, Kg, C4DelayMs()});
    const double Need = C4ToCut(B->MemberMaterial(TargetMember), B->MemberArea(TargetMember), B->MemberDepth(TargetMember),
                                B->MemberWidth(TargetMember), B->MemberIsWall(TargetMember));
    double OnThis = 0;
    for (const FCharge& Ch : Charges)
        if (Ch.Building == TargetBuilding && Ch.Member == TargetMember) OnThis += Ch.Kg;
    ToolStatus = FString::Printf(TEXT("%.2f kg on this member, %.1f kg cuts it through; right-click to detonate"), OnThis, Need);
}

float ADestructCharacter::PlacedC4Kg() const {
    double Kg = 0;
    for (const FCharge& Ch : Charges) Kg += Ch.Kg;
    return static_cast<float>(Kg);
}

FVector ADestructCharacter::FCharge::At() const {
    if (const AActor* Block = Mesh.Get()) return Block->GetActorLocation();
    const ADestructBuilding* B = Building.Get();
    return !B ? FVector::ZeroVector : Member != INDEX_NONE ? B->MemberCentre(Member) : B->GetActorLocation();
}

void ADestructCharacter::Detonate() {
    // One press fires every detonator, and each burns its own delay in its charge: a charge that goes off first can't
    // cut off the ones after it.
    int32 Fired = 0;
    for (FCharge& Ch : Charges) {
        if (Ch.bFired) continue;
        Ch.bFired = true;
        Ch.FireIn = Ch.DelayMs / 1000.0;
        ++Fired;
    }
    if (Fired == 0) {
        ToolStatus = Charges.Num() ? TEXT("fired already: the rest go off as their delays run out") : TEXT("no charges placed");
        return;
    }
    StepCharges(0.0);
    if (Charges.Num() == Fired) ToolStatus = FString::Printf(TEXT("fired %d charges, %.2f kg"), Fired, PlacedC4Kg());
}

void ADestructCharacter::PlaceThermite() {
    ADestructBuilding* B = TargetBuilding.Get();
    UDestructFireWorld* FW = UDestructFireWorld::Get(GetWorld());
    if (!FW || !B || (TargetMember == INDEX_NONE && TargetSlab == INDEX_NONE) ||
        TargetDistance > DestructToolSpec(EDestructTool::Thermite).Reach * 100.f) {
        ToolStatus = TEXT("no member or floor in reach to put a charge on");
        return;
    }
    const FDestructToolOption& Choice = ToolChoice(EDestructTool::Thermite);
    FW->PlaceThermite(B, TargetMember, TargetSlab, TargetHit.ImpactPoint, TargetHit.ImpactNormal, Choice.MassKg);
    ToolStatus = FString::Printf(TEXT("%s lit: stand back"), *Choice.Label);
}

void ADestructCharacter::FireStream(float DeltaSeconds) {
    UDestructFireWorld* FW = UDestructFireWorld::Get(GetWorld());
    if (!FW) return;
    if (TankWait > 0.f) {
        ToolStatus = FString::Printf(TEXT("the tanks are empty: fresh ones on in %.0f s"), FMath::CeilToFloat(TankWait));
        return;
    }
    const FDestructToolOption& Choice = ToolChoice(EDestructTool::Flamethrower);
    const double Litres = FMath::Min(Choice.FlowLs * DeltaSeconds, TankLeft * Choice.VolumeL);
    // Out of the nozzle, at arm's length low on the right, towards what is ahead 15 m off; from the eye if the nozzle is
    // through something the player stands against.
    const FVector Eye = Camera->GetComponentLocation(), Fwd = GetViewRotation().Vector();
    const FRotationMatrix View(GetViewRotation());
    FVector Nozzle = Eye + Fwd * 88.0 + View.GetUnitAxis(EAxis::Y) * 15.0 - View.GetUnitAxis(EAxis::Z) * 15.0;
    FCollisionQueryParams Params(SCENE_QUERY_STAT(DestructStream), false, this);
    FHitResult Hit;
    if (TraceView(Hit, Eye, Nozzle, Params)) Nozzle = Eye;
    const FVector Dir = (Eye + Fwd * 1500.0 - Nozzle).GetSafeNormal();
    const FString What = FW->Stream(Nozzle, Dir * Choice.SpeedMs * 100.0 + (bFlying ? FVector::ZeroVector : GetVelocity()),
                                    Litres / FMath::Max(DeltaSeconds, 1e-6f), DeltaSeconds,
                                    [this, &Params](FHitResult& H, const FVector& A, const FVector& B) { return TraceView(H, A, B, Params); });
    bStreaming = true;
    TankLeft = FMath::Max(0.0, TankLeft - Litres / Choice.VolumeL);
    Tally.Seconds += DeltaSeconds;
    Tally.Litres += Litres;
    ToolStatus = FString::Printf(TEXT("%s%s%.1f L left"), *What, What.IsEmpty() ? TEXT("") : TEXT("; "), TankLeft * Choice.VolumeL);
    if (TankLeft <= 1e-6) {
        TankWait = kTankSwapS;
        StopStream();
    }
}

void ADestructCharacter::StopStream() {
    if (!bStreaming) return;
    bStreaming = false;
    if (UDestructFireWorld* FW = UDestructFireWorld::Get(GetWorld())) FW->EndStream();
    const FDestructToolOption& Choice = ToolChoice(EDestructTool::Flamethrower);
    UE_LOG(LogDestructPlayer, Log, TEXT("DcTool: used Flamethrower, %s, %.2f s: %.1f L of burning gasoline, %.1f L left%s"), *Choice.Label,
           Tally.Seconds, Tally.Litres, TankLeft * Choice.VolumeL, TankWait > 0.f ? TEXT(": fresh tanks in 10 s") : TEXT(""));
    Tally = {};
}

void ADestructCharacter::Throw() {
    if (ThrowCooldown > 0.f) {
        ToolStatus = TEXT("lighting the next bottle");
        return;
    }
    const FDestructToolOption& Choice = ToolChoice(EDestructTool::Molotov);
    const FVector Dir = GetViewRotation().Vector();
    FBottle B;
    B.At = Camera->GetComponentLocation() + Dir * 40.0 + GetActorRightVector() * 15.0;  // off the right hand
    B.Velocity = Dir * Choice.SpeedMs * 100.0 + (bFlying ? FVector::ZeroVector : GetVelocity());
    B.VolumeM3 = Choice.VolumeL * 1e-3;
    // Drag: a bottle tumbling end over end, Cd about 0.8 on its side's area (length x diameter), in air at 1.2 kg/m^3.
    const double Scale = Choice.ModelScale, AreaM2 = (0.30 * Scale) * (0.075 * Scale);
    B.DragPerM = 0.5 * 1.2 * 0.8 * AreaM2 / FMath::Max(Choice.MassKg, 0.1);
    FActorSpawnParameters Params;
    Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
    if (AStaticMeshActor* Mesh = GetWorld()->SpawnActor<AStaticMeshActor>(AStaticMeshActor::StaticClass(), FTransform(B.At), Params)) {
        Mesh->SetMobility(EComponentMobility::Movable);
        UStaticMeshComponent* C = Mesh->GetStaticMeshComponent();
        C->SetStaticMesh(LoadObject<UStaticMesh>(nullptr, TEXT("/Engine/BasicShapes/Cylinder.Cylinder")));
        C->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        Mesh->SetActorScale3D(FVector(0.075, 0.075, 0.30) * Scale);
        if (UMaterialInterface* Base = LoadObject<UMaterialInterface>(nullptr, TEXT("/Game/Destruct/M_Structure.M_Structure")))
            if (UMaterialInstanceDynamic* Mat = UMaterialInstanceDynamic::Create(Base, Mesh)) {
                Mat->SetVectorParameterValue(TEXT("BaseColor"), FLinearColor(0.10f, 0.30f, 0.12f));  // green bottle glass
                Mat->SetScalarParameterValue(TEXT("Metallic"), 0.f);
                Mat->SetScalarParameterValue(TEXT("Roughness"), 0.1f);
                C->SetMaterial(0, Mat);
            }
        B.Mesh = Mesh;
    }
    Bottles.Add(B);
    ThrowCooldown = 1.0f;
    ToolStatus = FString::Printf(TEXT("thrown: %s of gasoline at %.0f m/s"), *Choice.Label, Choice.SpeedMs);
    UE_LOG(LogDestructPlayer, Log, TEXT("DcTool: threw a Molotov, %s, %.1f kg, at %.0f m/s from (%.1f, %.1f, %.1f) m"), *Choice.Label,
           Choice.MassKg, Choice.SpeedMs, B.At.X / 100, B.At.Y / 100, B.At.Z / 100);
}

void ADestructCharacter::StepBottles(double Dt) {
    ThrowCooldown = FMath::Max(0.f, ThrowCooldown - float(Dt));
    if (!Bottles.Num()) return;
    UDestructFireWorld* FW = UDestructFireWorld::Get(GetWorld());
    ADestructEffects* FX = ADestructEffects::Get(GetWorld());
    const FVector G(0, 0, -980.665);  // cm/s^2
    for (int32 I = Bottles.Num() - 1; I >= 0; --I) {
        FBottle& B = Bottles[I];
        B.Age += float(Dt);
        bool bDone = B.Age > 15.f;  // (lost: off the map)
        FString What;
        for (double Left = Dt; Left > 1e-9 && !bDone;) {
            const double H = FMath::Min(Left, 1.0 / 120.0);
            Left -= H;
            const FVector A = G - B.Velocity * (B.DragPerM * B.Velocity.Size() / 100.0);  // drag: k |v| v, v in cm/s
            const FVector V1 = B.Velocity + A * H, To = B.At + 0.5 * (B.Velocity + V1) * H;
            FHitResult Hit;
            FCollisionQueryParams Params(SCENE_QUERY_STAT(DestructBottle), false, this);
            const bool bHit = TraceView(Hit, B.At, To, Params);
            FVector Broke;
            // A window on the way (the glass, or the wall it is in, met there): through it into the room, the glass
            // taking some of its speed.
            if (FW && FW->ThroughWindow(B.At, To, Broke) &&
                (!bHit || FVector::Dist(B.At, Hit.ImpactPoint) >= FVector::Dist(B.At, Broke) - 30.0)) {
                B.At = Broke + (To - B.At).GetSafeNormal() * 50.0;
                B.Velocity = V1 * 0.7;
                B.bThroughWindow = true;
                continue;
            }
            if (bHit) {
                What = FW ? FW->Burst(Hit.ImpactPoint, Hit.ImpactNormal, B.VolumeM3) : FString(TEXT("burst"));
                if (FX) FX->Glow(FVector(Hit.ImpactPoint) + FVector(Hit.ImpactNormal) * 30.0, 180.f, FLinearColor(1.0f, 0.45f, 0.1f), 2e4f, 0.6f);
                UE_LOG(LogDestructPlayer, Log, TEXT("DcTool: the Molotov burst after %.1f s, %.1f m away%s: %s"), B.Age,
                       FVector::Dist(Hit.ImpactPoint, GetActorLocation()) / 100.0, B.bThroughWindow ? TEXT(", through a window") : TEXT(""),
                       *What);
                if (Tool == EDestructTool::Molotov) ToolStatus = What;
                bDone = true;
                break;
            }
            B.At = To;
            B.Velocity = V1;
        }
        if (AActor* M = B.Mesh.Get()) {
            if (bDone) {
                M->Destroy();
            } else {
                // Tumbling end over end, about two turns a second.
                M->SetActorLocationAndRotation(B.At, FRotator(B.Age * 720.f, B.Velocity.Rotation().Yaw, 0.f));
            }
        }
        if (!bDone && FX) FX->Glow(B.At, 40.f, FLinearColor(1.0f, 0.5f, 0.12f), 4e3f, 0.05f);  // its rag alight
        if (bDone) Bottles.RemoveAt(I);
    }
}

// Counts the fired charges' delays down in the structures' time, and sets off those whose time is up.
void ADestructCharacter::StepCharges(double Dt) {
    if (Charges.Num() == 0) return;
    TArray<FCharge> Due;
    auto Take = [this, &Due](auto&& Goes) {
        for (int32 I = 0; I < Charges.Num();) {
            if (Goes(Charges[I])) {
                Due.Add(Charges[I]);
                Charges.RemoveAt(I);
            } else {
                ++I;
            }
        }
    };
    for (FCharge& Ch : Charges)
        if (Ch.bFired) Ch.FireIn -= Dt;
    Take([](const FCharge& Ch) { return Ch.bFired && Ch.FireIn <= 1e-6; });
    if (Due.Num() == 0) return;
    // A charge within 50 cm of one going off goes with it, whatever its own delay.
    for (int32 K = 0; K < Due.Num(); ++K) {
        const FVector P = Due[K].At();
        Take([&P](const FCharge& Ch) { return FVector::Dist(Ch.At(), P) < 50.0; });
    }
    Due.StableSort([](const FCharge& A, const FCharge& B) { return A.FireIn < B.FireIn; });
    if (Charges.Num() > 0 || Dt > 0)
        for (const FCharge& Ch : Due)
            UE_LOG(LogDestructPlayer, Log, TEXT("DcTool: %.2f kg on a %d ms detonator went off %.0f ms after firing, %d charges to go"),
                   Ch.Kg, Ch.DelayMs, Ch.bFired ? Ch.DelayMs - 1000.0 * Ch.FireIn : 0.0, Charges.Num());
    SetOff(Due);
}

void ADestructCharacter::SetOff(const TArray<FCharge>& Due) {
    // Charges within 50 cm of each other go off as one (At and Normal: sums weighted by mass).
    struct FGroup {
        FVector At = FVector::ZeroVector, Normal = FVector::ZeroVector;
        double Kg = 0, OnHull = 0;
        TMap<TPair<ADestructBuilding*, int32>, double> OnMember, OnSlab;
    };
    TArray<FGroup> Groups;
    double Total = 0;
    for (const FCharge& Ch : Due) {
        Total += Ch.Kg;
        const AActor* Block = Ch.Mesh.Get();
        ADestructBuilding* B = Ch.Building.Get();
        if (!Block && !B) continue;
        const FVector P = Ch.At();
        const FVector Normal = Block ? Block->GetActorForwardVector() : FVector::UpVector;  // placed facing out
        FGroup* G = Groups.FindByPredicate([&](const FGroup& Gr) { return FVector::Dist(Gr.At / Gr.Kg, P) < 50.0; });
        if (!G) G = &Groups.AddDefaulted_GetRef();
        G->At += P * Ch.Kg;
        G->Normal += Normal * Ch.Kg;
        G->Kg += Ch.Kg;
        if (Ch.Boat.IsValid()) G->OnHull += Ch.Kg;
        if (B && Ch.Member != INDEX_NONE) G->OnMember.FindOrAdd({B, Ch.Member}) += Ch.Kg;
        if (B && Ch.Slab != INDEX_NONE) G->OnSlab.FindOrAdd({B, Ch.Slab}) += Ch.Kg;
    }
    for (const FCharge& Ch : Due)
        if (AActor* Block = Ch.Mesh.Get()) Block->Destroy();
    ADestructDebris* D = ADestructDebris::Get(GetWorld());
    ADestructEffects* FX = ADestructEffects::Get(GetWorld());
    int32 Members = 0, Cut = 0, Holed = 0;
    for (FGroup& G : Groups) {
        G.At /= G.Kg;
        G.Normal = G.Normal.GetSafeNormal(1e-6, FVector::UpVector);
        // The contact charge cuts the share of each member's section its mass is of what a full cut needs.
        ADestructBuilding* BreachB = nullptr;
        int32 BreachMember = INDEX_NONE;
        double Breach = 0;
        for (const auto& [Key, Kg] : G.OnMember) {
            ADestructBuilding* B = Key.Key;
            const int32 M = Key.Value;
            if (B->IsMemberGone(M)) continue;
            ++Members;
            const EDestructMaterial Mat = B->MemberMaterial(M);
            const double Need = C4ToCut(Mat, B->MemberArea(M), B->MemberDepth(M), B->MemberWidth(M), B->MemberIsWall(M));
            const double Left = B->MemberRemaining(M) - Kg / Need;
            B->SetMemberRemaining(M, Left);
            if (Left <= 0) ++Cut;
            else B->MarkDamage(M, G.At, G.Normal, float(FMath::Max(8.0, 200.0 * C4BreachRadius(Mat, Kg))));
            if (const double R = C4BreachRadius(Mat, G.Kg); R > Breach) Breach = R, BreachB = B, BreachMember = M;
        }
        // On a slab the whole charge is against its face (a group's blocks lie within 50 cm of each other).
        ADestructBuilding* SlabB = nullptr;
        for (const auto& [Key, Kg] : G.OnSlab)
            if (const double R = C4BreachRadius(Key.Key->SlabMaterial(), G.Kg); R > Breach)
                Breach = R, BreachB = SlabB = Key.Key, BreachMember = INDEX_NONE;
        // Brick and concrete round it within the breach radius are broken too: as much of each as a charge that much
        // further off would cut (the charge a breach needs goes as the cube of its radius).
        FLinearColor Dust(0, 0, 0, 0);
        TArray<uint32> Fragments;
        if (BreachB) {
            TArray<TPair<int32, double>> Near;
            BreachB->MembersNear(G.At, Breach, Near);
            for (const auto& [M, Dist] : Near) {
                const EDestructMaterial Mat = BreachB->MemberMaterial(M);
                if (G.OnMember.Contains({BreachB, M}) || BreachB->IsMemberGone(M) ||
                    (Mat != EDestructMaterial::Masonry && Mat != EDestructMaterial::Concrete))
                    continue;
                const double Need = C4ToCut(Mat, BreachB->MemberArea(M), BreachB->MemberDepth(M), BreachB->MemberWidth(M),
                                            BreachB->MemberIsWall(M));
                const double Share = G.Kg / Need * FMath::Pow(1.0 - Dist / Breach, 3.0);
                BreachB->SetMemberRemaining(M, BreachB->MemberRemaining(M) - Share);
                // Broken in from the side the charge was on, as wide as the breach is there.
                const FVector Toward = (G.At - BreachB->MemberCentre(M)).GetSafeNormal(1e-6, G.Normal);
                BreachB->MarkDamage(M, G.At, Toward, float(FMath::Max(10.0, 200.0 * (Breach - Dist))));
            }
            Dust = ADestructBuilding::MaterialColour(BreachMember != INDEX_NONE ? BreachB->MemberMaterial(BreachMember)
                                                                                 : BreachB->SlabMaterial());
            BreachB->FlushCuts(G.At, Breach, G.Kg, &Fragments);
        }
        for (const auto& [Key, Kg] : G.OnSlab)
            Holed += Key.Key->BreachSlab(Key.Value, G.At, C4BreachRadius(Key.Key->SlabMaterial(), G.Kg), G.Kg, &Fragments);
        for (const auto& [Key, Kg] : G.OnMember) Key.Key->FlushCuts();
        // The blast: a charge against a surface acts on the open side as one of 1.8 times its mass in free air.
        const double KgTnt = G.Kg * dc::physics::kC4Tnt * dc::physics::kSurfaceBurst;
        const int32 Thrown = D ? D->ApplyBlast(G.At, KgTnt, Fragments) : 0;
        double Given = 0;
        for (TActorIterator<ADestructBuilding> It(GetWorld()); It; ++It) Given += It->ApplyBlast(G.At, KgTnt);
        if (ADestructBoat* Boat = ADestructBoat::Get(GetWorld())) Boat->ApplyBlast(G.At, G.Normal, G.OnHull, KgTnt);
        TakeBlast(G.At, KgTnt);
        if (FX) FX->Explosion(G.At, G.Normal, KgTnt, Dust);
        // The charge's fireball, about a metre across a kilogram (an estimate), lights fuel it reaches.
        if (ADestructFuel* Fuel = ADestructFuel::Get(GetWorld())) Fuel->Ignite(G.At, 1.0 + FMath::Pow(G.Kg, 1.0 / 3.0));
        UE_LOG(LogDestructPlayer, Log,
               TEXT("Blast of %.2f kg of C4 at (%.0f %.0f %.0f): %d fragments thrown from a %.2f m breach, %d debris pieces "
                    "pushed, %.0f N s on the buildings"),
               G.Kg, G.At.X, G.At.Y, G.At.Z, Fragments.Num(), Breach, Thrown, Given);
    }
    UE_LOG(LogDestructPlayer, Log, TEXT("Detonated %.2f kg of C4 on %d members, %d cut through, %d slabs holed"), Total, Members,
           Cut, Holed);
    ToolStatus = Holed ? FString::Printf(TEXT("detonated %.2f kg: %d of %d members cut through, %d slabs holed"), Total, Cut, Members, Holed)
                       : FString::Printf(TEXT("detonated %.2f kg: %d of %d members cut through"), Total, Cut, Members);
}

FString ADestructCharacter::ReportHeld() { return Held ? Held->Report() : FString(TEXT("no hands")); }

void ADestructCharacter::TakeBlast(const FVector& At, double KgTnt) {
    // Standing, you show about 0.7 m^2 to a blast and weigh about 80 kg.
    const FVector Off = GetActorLocation() - At;
    const double R = Off.Size() / 100.0;
    if (R > dc::physics::blastReach(KgTnt)) return;
    const double J = dc::physics::blastFaceImpulse(R, KgTnt) * 0.7;
    const FVector V = Off.GetSafeNormal(1e-6, FVector::UpVector) * FMath::Min(J / 80.0, 30.0) * 100.0;
    if (V.Size() > 50.0 && !bInCrane && !bInVehicle) LaunchCharacter(V + FVector(0, 0, 0.3 * V.Size()), false, false);
    // The view shakes with the overpressure that reaches you: a few cm at 10 kPa.
    const float Kpa = float(dc::physics::blastOverpressure(R, KgTnt) / 1e3);
    const float Amp = FMath::Clamp(0.4f * Kpa, 0.0f, 12.0f);
    if (Amp > ShakeCm * (ShakeTime > 0 ? ShakeLeft / ShakeTime : 0.0f)) {
        ShakeCm = Amp;
        ShakeTime = ShakeLeft = 0.6f;
    }
}

void ADestructCharacter::Tick(float DeltaSeconds) {
    Super::Tick(DeltaSeconds);
    StepCharges(DeltaSeconds);
    StepBottles(DeltaSeconds);
    if (TankWait > 0.f && (TankWait -= DeltaSeconds) <= 0.f) TankLeft = 1.0;
    if (!bUsing || Tool != EDestructTool::Flamethrower || bInCrane || bInVehicle) StopStream();
    if (ShakeLeft > 0 && !bInCrane) {
        ShakeLeft = FMath::Max(0.0f, ShakeLeft - DeltaSeconds);
        const float A = ShakeCm * ShakeLeft / ShakeTime;
        Camera->SetRelativeLocation(FVector(0, 0, 70.f) + FVector(FMath::FRandRange(-A, A), FMath::FRandRange(-A, A), FMath::FRandRange(-A, A)));
    }
    if (bInCrane) {
        Held->Show(EDestructTool::Count);  // both hands on the crane's controls
        WorkCrane();
        return;
    }
    if (bInVehicle) {
        Held->Show(EDestructTool::Count);  // both hands on the wheel
        WorkVehicle();
        return;
    }
    // The tool in the hands, posed for this frame (the blow's phase for the striking tools).
    // (Empty-handed for a moment after a throw, until the next bottle is lit.)
    Held->Show(Tool == EDestructTool::Molotov && ThrowCooldown > 0.f ? EDestructTool::Count : Tool, ToolOption(Tool));
    const FDestructToolSpec HeldSpec = ToolSpec();
    const bool bPlaced = Tool == EDestructTool::C4 || Tool == EDestructTool::Molotov || Tool == EDestructTool::Thermite;  // with a click
    const bool bWorking = bUsing && !bPlaced && Tool != EDestructTool::WreckingBall &&
                          !(Tool == EDestructTool::Flamethrower && TankWait > 0.f);
    Held->Animate(DeltaSeconds, bWorking, HeldSpec.BlowsPerSecond > 0 ? BlowTimer * HeldSpec.BlowsPerSecond : 0.f,
                  bFlying ? 0.f : float(GetVelocity().Size2D()));
    UpdateTarget();
    if (Tool == EDestructTool::WreckingBall) {
        const ADestructCrane* Crane = ADestructCrane::Get(GetWorld());
        if (Crane && Crane->IsPresent()) ToolStatus = Crane->Describe();
    } else if (Tool == EDestructTool::Flamethrower) {
        if (bUsing) FireStream(DeltaSeconds);
        else if (TankWait > 0.f) ToolStatus = FString::Printf(TEXT("the tanks are empty: fresh ones on in %.0f s"), FMath::CeilToFloat(TankWait));
    } else if (Tool == EDestructTool::Thermite) {
        // How the charge is burning, and then what it did (while the button is down, what the click did).
        if (const UDestructFireWorld* FW = UDestructFireWorld::Get(GetWorld()); FW && !bUsing) {
            if (FW->NumThermite() || bThermite) ToolStatus = FW->ThermiteStatus();
            bThermite = FW->NumThermite() > 0;
        }
    } else if (bUsing && !bPlaced) {
        UseTool(DeltaSeconds);
    }
}
