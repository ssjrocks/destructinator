// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The tool in the player's hands, built from the engine's basic shapes and drawn with the engine's first-person
// rendering (scaled towards the eye, so it never pokes into a wall the player stands against). It moves with its
// use: the hammers swing, a blow landing as the stroke ends (DestructTools' blows a second); the jackhammer
// shakes; the grinder's disc spins up and runs down; the torch keeps a small flame that roars when cutting; the
// lance's tip burns. What the tools do to the member, and the sparks and dust at it, are ADestructCharacter's.
#pragma once

#include "Components/SceneComponent.h"
#include "CoreMinimal.h"
#include "DestructTools.h"

#include "DestructHeldTool.generated.h"

class UMaterialInstanceDynamic;
class UMaterialInterface;
class UStaticMesh;
class UStaticMeshComponent;

UCLASS()
class DESTRUCTGAME_API UDestructHeldTool : public USceneComponent {
    GENERATED_BODY()

public:
    UDestructHeldTool();
    // Build that tool's parts in the hands (EDestructTool::Count: nothing), as its setting makes them: a heavier head,
    // a bigger disc, a thicker rod, a stack of blocks.
    void Show(EDestructTool Tool, int32 Setting = INDEX_NONE);
    EDestructTool Shown() const { return Current; }
    // Pose it for this frame. BlowPhase: how far through its blow the striking tools are (0 just after one lands,
    // 1 as the next does); Speed: how fast the player walks, cm/s, for the bob.
    void Animate(float Dt, bool bUsing, float BlowPhase, float Speed);
    // Where its working end is in the world (the hammer's face, the disc's rim, the flame, the lance's tip), as
    // the player sees it.
    FVector WorkingEnd() const;
    // For test scripts: the tool shown and its parts, and how it has moved since the last call: the stroke's range,
    // the disc's fastest, how hard the flame or the breaker has worked at most.
    FString Report();

private:
    enum class EShape : uint8 { Cube, Cylinder, Sphere, Cone };
    // A part: a basic shape of SizeCm (along its own x, y, z) at At, turned by Rot, under Parent.
    UStaticMeshComponent* Part(USceneComponent* Parent, EShape Shape, const FVector& At, const FRotator& Rot,
                               const FVector& SizeCm, const FLinearColor& Colour, float Metallic, float Roughness);
    // A flame or hot glow (M_Flame): its brightness and colour are set each frame.
    UStaticMeshComponent* Flame(USceneComponent* Parent, const FVector& At, const FRotator& Rot, const FVector& SizeCm);
    USceneComponent* Pivot(USceneComponent* Parent, const FVector& At, const FRotator& Rot = FRotator::ZeroRotator);
    void SetFlame(UStaticMeshComponent* F, const FLinearColor& Colour, float Level, const FVector& SizeCm);
    void Clear();

    UPROPERTY()
    TArray<TObjectPtr<USceneComponent>> Made;  // everything Show built, to remove on the next
    UPROPERTY()
    TObjectPtr<USceneComponent> Hand;  // where the hand holds it, relative to the eye: bobs and shakes
    UPROPERTY()
    TObjectPtr<USceneComponent> Swing;  // turns about the grip: the hammers' strokes
    UPROPERTY()
    TObjectPtr<USceneComponent> Spinner;  // the grinder's disc
    UPROPERTY()
    TObjectPtr<USceneComponent> End;  // the working end
    UPROPERTY()
    TObjectPtr<UStaticMeshComponent> FlameInner;
    UPROPERTY()
    TObjectPtr<UStaticMeshComponent> FlameOuter;
    UPROPERTY()
    TArray<TObjectPtr<UStaticMesh>> Meshes;  // by EShape
    UPROPERTY()
    TObjectPtr<UMaterialInterface> Surface;  // M_Structure
    UPROPERTY()
    TObjectPtr<UMaterialInterface> FlameMaterial;  // M_Flame

    EDestructTool Current = EDestructTool::Count;
    int32 CurrentSetting = INDEX_NONE;
    float Time = 0.f;
    float SwingDeg = 0.f;   // the stroke, forward positive
    float SpinRate = 0.f;   // the disc, degrees a second
    float SpinAngle = 0.f;
    double FlameScale = 1.0;  // the lance's, with its rod
    float Burn = 0.f;       // the torch or lance, 0 idle to 1 cutting
    float SwingLo = 0.f, SwingHi = 0.f, SpinPeak = 0.f, BurnPeak = 0.f;  // since the last Report
    int32 InViewLo = 0, InViewHi = 0, CutHi = 0;                          // parts the eye sees, and parts cut away
    // How many parts the eye sees this frame, as the camera draws them, and how many the near clip plane cuts.
    void Measure(int32& InView, int32& Cut) const;
    bool bReported = false;
    FVector HandAt = FVector::ZeroVector;
    uint32 Seed = 0x2545F491u;
    float Rand();
};
