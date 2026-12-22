// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// What explosions and tools look like: the flash, fireball, embers and smoke of a blast, the dust of what it
// breaks, sparks off steel, chips and dust off concrete and brick, a torch's hot spot. Particles are spheres drawn
// as instances of one mesh in two materials (M_EffectGlow, additive and unlit; M_EffectSmoke, translucent and
// lit), moved here each tick. They are only looks: they touch nothing and nothing touches them.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"

#include "DestructEffects.generated.h"

class UInstancedStaticMeshComponent;
class UPointLightComponent;

UCLASS()
class DESTRUCTGAME_API ADestructEffects : public AActor {
    GENERATED_BODY()

public:
    ADestructEffects();
    static ADestructEffects* Get(UWorld* World);  // spawned on first use (game worlds only)

    // An explosion of KgTnt of TNT at At (cm) on a surface facing Normal: a flash, a fireball as big as a charge
    // of that size makes, embers, smoke, and if Dust.A > 0, a cloud of the material it broke, in that colour.
    void Explosion(const FVector& At, const FVector& Normal, double KgTnt, const FLinearColor& Dust);
    // Count hot sparks from At in a cone of HalfAngleDeg round Dir, at about SpeedCmS, falling and cooling.
    void Sparks(const FVector& At, const FVector& Dir, int32 Count, double SpeedCmS, float HalfAngleDeg,
                const FLinearColor& Colour = FLinearColor(1.0f, 0.55f, 0.18f));
    // Chips and dust of a material (Colour) off At, along Dir: Count puffs of about SizeCm.
    void Dust(const FVector& At, const FVector& Dir, int32 Count, const FLinearColor& Colour, float SizeCm);
    // A glow at a point for Life s (a torch's hot spot, glowing steel at a cut). Intensity is its luminance in
    // cd/m^2: a sunlit wall is about 1e4, steel glowing yellow at 1300 K about 1e3, a torch's flame 1e4-1e5.
    void Glow(const FVector& At, float RadiusCm, const FLinearColor& Colour, float Intensity, float Life);
    int32 NumParticles() const { return Glows.Num() + Smokes.Num(); }

    virtual void Tick(float DeltaSeconds) override;

private:
    struct FParticle {
        FVector P = FVector::ZeroVector, V = FVector::ZeroVector;  // cm, cm/s
        float Size0 = 0, Size1 = 0;  // diameter at birth and at the end of its life, cm
        float Grow = 1;              // seconds to reach most of Size1
        float Age = 0, Life = 1;
        float Drag = 0;              // 1/s
        float Gravity = 0;           // cm/s^2 down (negative rises)
        float Peak = 1;              // glow intensity or smoke opacity at its peak
        float FadeIn = 0.05f;        // smoke: seconds to thicken to its peak
        FLinearColor Colour = FLinearColor::White;
    };
    struct FFlash {  // one for each of Lights
        float Age = 0, Life = 0, Peak = 0;
    };
    void Draw(UInstancedStaticMeshComponent* Mesh, const TArray<FParticle>& Parts, bool bGlow);
    void Move(TArray<FParticle>& Parts, float Dt);
    void Flash(const FVector& At, float Candela, float RadiusCm, float Life);
    float Rand();  // 0 to 1, a fixed sequence (runs repeat)

    UPROPERTY() TObjectPtr<UInstancedStaticMeshComponent> GlowMesh;
    UPROPERTY() TObjectPtr<UInstancedStaticMeshComponent> SmokeMesh;
    UPROPERTY() TArray<TObjectPtr<UPointLightComponent>> Lights;
    TArray<FFlash> Flashes;
    TArray<FParticle> Glows, Smokes;
    uint32 Seed = 12345;
    static constexpr int32 kMaxGlows = 4000, kMaxSmokes = 1500;
};
