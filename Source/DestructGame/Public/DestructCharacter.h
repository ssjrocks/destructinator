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
class UCameraComponent;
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
    int32 TargetMember = INDEX_NONE;
    float TargetDistance = 0.f;  // cm
    FString ToolStatus;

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

    void UpdateTarget();
    void UseTool(float DeltaSeconds);
    void PlaceCharge();
    void HaulBall();
    void Detonate();

    UPROPERTY(VisibleAnywhere, Category = "Camera")
    TObjectPtr<UCameraComponent> Camera;

    UPROPERTY()
    TObjectPtr<UInputMappingContext> Mapping;
    UPROPERTY()
    TMap<FName, TObjectPtr<UInputAction>> Actions;
    UPROPERTY()
    TArray<TObjectPtr<UInputAction>> ToolKeys;

    bool bUsing = false;
    float BlowTimer = 0.f;
    FHitResult TargetHit;

    struct FCharge {
        TWeakObjectPtr<ADestructBuilding> Building;
        int32 Member = INDEX_NONE;
        TWeakObjectPtr<AActor> Mesh;
    };
    TArray<FCharge> Charges;
};
