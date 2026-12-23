// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The player: first-person walker who can switch to a free-flying camera, carries the tools, and holds
// the inspect and time controls. Input is set up in code (Enhanced Input), so there are no input assets.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Character.h"
#include "DestructTools.h"
#include "DestructCharacter.generated.h"

class ADestructBuilding;
class ADestructBoat;
class ADestructVehicle;
class UCameraComponent;
class UDestructHeldTool;
class UInputAction;
class UInputMappingContext;
struct FInputActionValue;

UCLASS()
class DESTRUCTGAME_API ADestructCharacter : public ACharacter {
    GENERATED_BODY()

public:
    ADestructCharacter();

    EDestructTool Tool = EDestructTool::AngleGrinder;
    bool bInspect = false;
    bool bFlying = false;
    bool bFrozen = false;

    // What the crosshair is on.
    TWeakObjectPtr<ADestructBuilding> TargetBuilding;
    TWeakObjectPtr<ADestructBoat> TargetBoat;  // or a boat
    int32 TargetMember = INDEX_NONE;
    int32 TargetSlab = INDEX_NONE;  // a floor slab panel, when that is what it's on
    int32 TargetTank = INDEX_NONE;  // a fuel tank (ADestructFuel), when that is what it's on
    float TargetDistance = 0.f;  // cm
    FString ToolStatus;
    // The blast of KgTnt of TNT at At (cm) on you: thrown by the impulse on your front, and the view shaken.
    void TakeBlast(const FVector& At, double KgTnt);

    float PlacedC4Kg() const { return Charges.Num() * kC4BlockKg; }
    void SelectTool(int32 Index);
    void SetFlying(bool bFly);
    void SetInspect(bool bOn);
    void SetTimeScale(float Scale);
    float TimeScale() const;
    // The same as holding / releasing the use button and pressing the alt button (test scripts).
    void BeginUse() { UseStarted(); }
    void EndUse() { UseStopped(); }
    void AltUse() { Alt(); }
    void LookAt(const FVector& World);
    FString DescribeTarget() const;  // what the crosshair is on, for logs
    FString ReportHeld();            // the tool in the hands and how it has moved (UDestructHeldTool::Report)
    // The look input as the mouse gives it: it aims the tool wheel while the wheel is open, else it turns the view,
    // scaled and flipped as the mouse settings say. Returns what went to the view.
    FVector2D ApplyLook(const FVector2D& LookInput);
    const UInputMappingContext* InputMapping() const { return Mapping; }  // the settings screen's key list
    // In the crane's cab (G near it): the movement keys drive it and the rest work it (DestructHUD lists them).
    bool bInCrane = false;
    bool EnterCrane();
    void ExitCrane();
    // Test scripts: a crane control held at a value until set again (throttle, steer, slew, luff, hoist,
    // handbrake), as if its keys were held. False for a name it doesn't know.
    bool HoldCraneControl(const FString& Name, float Value);
    // In a car, truck or bus (G near one, before the crane): the movement keys drive it, Space is the hand brake, the
    // view turns about it. Its controls are the crane's drive controls (HoldCraneControl: throttle, steer, handbrake).
    bool bInVehicle = false;
    bool EnterVehicle(ADestructVehicle* Which = nullptr);  // the nearest within 5 m of its middle, if none given
    void ExitVehicle();
    ADestructVehicle* CurrentVehicle() const;

protected:
    virtual void Tick(float DeltaSeconds) override;
    virtual void SetupPlayerInputComponent(UInputComponent* PlayerInputComponent) override;
    virtual void NotifyControllerChanged() override;

private:
    void EnsureInput();
    void Move(const FInputActionValue& Value);
    void Look(const FInputActionValue& Value);
    void UpDown(const FInputActionValue& Value);
    void UseStarted();
    void UseStopped();
    void Alt();
    void NextTool();
    void PrevTool();
    void ToggleInspect();
    void ToggleFly();
    void Slower();
    void Faster();
    void RealTime();
    void ToggleFreeze();
    void ReportProblem();
    void OpenUpdatePage();
    void PauseMenu();
    void WheelOpen();
    void WheelClose();
    void SpawnMenu();
    class ADestructHUD* HUD() const;
    void AltStopped();
    void JumpStarted();
    void JumpStopped();
    void Luff(const FInputActionValue& Value);
    void HoistInput(const FInputActionValue& Value);
    void ToggleOutriggers();
    void ToggleCrane();
    void WorkCrane();
    void WorkVehicle();
    TWeakObjectPtr<ADestructVehicle> InVehicle;

    void UpdateTarget();
    // The nearest thing on the line: in Unreal's world (the ground, the crane) or a building's member or slab (traced
    // in the debris world, since the buildings' meshes have no collision).
    bool TraceView(FHitResult& Hit, const FVector& Start, const FVector& End, const FCollisionQueryParams& Params) const;
    void UseTool(float DeltaSeconds);
    void PlaceCharge();
    void HaulBall();
    void Detonate();
    // The sparks, dust and glow where the tool works the member (Blows: the blows landed this frame), as the
    // material and how fast the tool takes it away (Rate, m^2/s) make them.
    void ToolEffects(float DeltaSeconds, int32 Blows, EDestructMaterial Material, double Rate);

    UPROPERTY(VisibleAnywhere, Category = "Camera")
    TObjectPtr<UCameraComponent> Camera;
    UPROPERTY(VisibleAnywhere, Category = "Camera")
    TObjectPtr<UDestructHeldTool> Held;  // the tool in the hands

    UPROPERTY()
    TObjectPtr<UInputMappingContext> Mapping;
    UPROPERTY()
    TMap<FName, TObjectPtr<UInputAction>> Actions;
    UPROPERTY()
    TArray<TObjectPtr<UInputAction>> ToolKeys;

    bool bUsing = false;
    float BlowTimer = 0.f;
    float ShakeCm = 0.f, ShakeLeft = 0.f, ShakeTime = 0.f;
    float EmitDebt = 0.f;  // particles owed by a tool working continuously (a fraction a frame)  // the view shaken by a blast: amplitude, time left, length
    // The crane's controls as held this frame: (value, frame it was last given), as Enhanced Input sends an axis
    // every frame it is held and nothing when let go.
    struct FHeld {
        float Value = 0.f;
        uint64 Frame = 0;
        bool bHeld = false;  // by a test script, until set again
        float Get() const { return bHeld || Frame + 1 >= GFrameCounter ? Value : 0.f; }
        void Set(float V, bool bHold = false) { Value = V, Frame = GFrameCounter, bHeld = bHold; }
    };
    FHeld CraneThrottle, CraneSteer, CraneSlew, CraneLuff, CraneHoist;
    bool bCraneHandBrake = false;
    FHitResult TargetHit;

    struct FCharge {
        TWeakObjectPtr<ADestructBuilding> Building;
        int32 Member = INDEX_NONE;
        int32 Slab = INDEX_NONE;  // or on a floor slab
        TWeakObjectPtr<AActor> Mesh;
        TWeakObjectPtr<ADestructBoat> Boat;  // or on a boat's hull
    };
    TArray<FCharge> Charges;
};
