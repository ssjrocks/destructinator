// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// What explosions, tools and collapses look like (docs/effects.md):
// - the flash, fireball, embers and smoke of a blast, sparks off steel, chips and dust off concrete and brick, a torch's
//   hot spot: spheres drawn as instances of one mesh in two materials (M_EffectGlow, additive and unlit;
//   M_EffectSmoke, translucent and lit), moved here each tick;
// - rubble: fragments and grit thrown off breaks and blows, too small for rigid bodies (under the debris' 10 cm),
//   falling, bouncing and lying where they land, drawn as instances in the structure's material;
// - dust clouds: boxes of DestructCore's dust field (Effects/DustField.h), the air's motion and the dust in it, put
//   in by breaks, blows and falling debris, stepped on a worker and drawn by ray marching each box's dust as a volume
//   texture (M_DustVolume, tools/editor/make_effects.py);
// - fires (DestructFireFX.cpp): flames from the fuel's pool fires, fireballs and flash fires and the buildings'
//   window flames, ray marched in boxes of their own (M_FlameVolume); their smoke as plumes (Effects/Plume.h) drawn in
//   boxes by the dust's material with soot's albedo; and their light.
// They are looks: nothing here pushes on the simulation.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Tasks/Task.h"

#include "DestructEffects.generated.h"

class ADestructBuilding;
class UInstancedStaticMeshComponent;
class UMaterialInstanceDynamic;
class UMaterialInterface;
class UPointLightComponent;
class UStaticMeshComponent;
class UVolumeTexture;
namespace dc::effects {
class DustField;
class SmokePlume;
}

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

    // A blow at At (cm): something moving at VelocityCmS struck something and lost EnergyJ of its motion (a debris
    // piece landing, a falling floor meeting the one below). Brittle material (concrete, brick) is crushed at the
    // contact into dust in proportion to the energy, and throws rubble; the rest of the blow warms the air a little.
    void Impact(const FVector& At, const FVector& VelocityCmS, double EnergyJ, const FLinearColor& Colour, bool bBrittle,
                float SizeCm);
    // A piece broke off a building (its debris): a puff of dust off the fracture and grit, if brittle.
    void Broke(const FVector& At, const FVector& VelocityCmS, double MassKg, const FLinearColor& Colour, bool bBrittle,
               float SizeCm);
    // Air dragged along by something moving through it: ImpulseNs (N s) in a frame, at its velocity (cm/s).
    void DragAir(const FVector& At, const FVector& ImpulseNs, const FVector& VelocityCmS);
    // Whether dust is being simulated round At (cm): DragAir there does something.
    bool StirsAir(const FVector& At) const;
    // A building's frame stepped: blows between its own parts (floors landing on floors) raise dust, and a building
    // coming down gets a dust box of its own, big enough for its cloud.
    void BuildingStepped(const ADestructBuilding& Building);

    // The dust boxes, one line each (mass in the air and settled, the cloud's top and reach), and the rubble.
    FString DescribeDust() const;
    int32 NumRubble() const { return RubbleLive; }
    int32 NumDustBoxes() const { return Regions.Num(); }
    double DustAirborneKg() const;

    // The fire tools' flames, for this frame (call each frame they burn): off a burning stream along Path (cm, from the
    // nozzle), RadiusCm(way out, cm) thick, PowerW of it burning on the way; and a spot of molten metal. Neither draws
    // anything where the effects don't draw fires (DrawsFires).
    void StreamFlames(const TArray<FVector>& Path, TFunctionRef<double(double)> RadiusCm, double PowerW);
    void MoltenSpot(const FVector& At, float RadiusCm, float Kelvin);

    // The fires drawn (DestructFireFX.cpp): a line for the flames and lights, one a smoke plume.
    FString DescribeFires() const;
    // Whether fires' flames are drawn here (dc.FireFX on and M_FlameVolume made): stand-in flames can step aside.
    bool DrawsFires() const;
    int32 NumFlames() const { return LastFlames.Num(); }
    int32 NumSmokePlumes() const { return SmokeSites.Num(); }

    virtual void Tick(float DeltaSeconds) override;

protected:
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;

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

    // Rubble (DestructEffects.cpp).
    struct FRubble {
        FVector P = FVector::ZeroVector, V = FVector::ZeroVector;  // cm, cm/s
        FQuat Q = FQuat::Identity;
        FVector Spin = FVector::ZeroVector;  // rad/s
        FVector3f Size = FVector3f::ZeroVector;  // cm
        float Floor = 0;  // cm: what it lands on
        float Age = 0;
        uint8 State = 0;  // 0 free, 1 flying, 2 lying
    };
    void SpawnRubble(const FVector& At, const FVector& VelocityCmS, int32 Count, const FLinearColor& Colour, float SizeCm,
                     float SpeedCmS);
    void MoveRubble(float Dt);
    float FloorUnder(const FVector& At) const;  // cm: the ground or a member or slab below At
    mutable TArray<FVector4f> FloorCache;      // recent floors found: x, y, z of the point asked about, the floor (cm)
    mutable int32 FloorCacheNext = 0, FloorTraces = 0;
    UPROPERTY() TObjectPtr<UInstancedStaticMeshComponent> RubbleMesh;
    TArray<FRubble> Rubble;
    TArray<int32> FreeRubble, RubbleDirty;
    TArray<int32> RubbleOrder;  // slots, oldest first from RubbleHead
    int32 RubbleHead = 0, RubbleLive = 0, RubbleCheck = 0, RubbleSpawnedThisFrame = 0;
    static constexpr int32 kMaxRubble = 20000;

    // Dust (DestructDust.cpp).
    struct FDustRegion {
        TSharedPtr<dc::effects::DustField> Field;
        TWeakObjectPtr<const ADestructBuilding> Building;  // the building it was opened for, if any
        FVector3f AlbedoSum = FVector3f::ZeroVector;
        double AlbedoKg = 0, PeakKg = 0;
        float Quiet = 0;  // s since it last held a visible cloud
        // From the last step (written on the worker): kg in the air, densest extinction (1/m), the cloud's top above
        // the ground and its reach from the box's middle (m).
        double Airborne = 0;
        float MaxExtinction = 0, Top = 0, Reach = 0;
        FVector CloudCentre = FVector::ZeroVector;  // the cloud's centre of mass (m), if bCloud
        bool bCloud = false;
        TArray<FFloat16> Baked;  // the last step's drawing data, for the texture
        FVector BakedMin = FVector::ZeroVector;  // where the box was for it (cm; the box follows its cloud)
        FVector BakedLo = FVector::ZeroVector, BakedHi = FVector::ZeroVector;  // the visible dust's bounds in it (cm, box-local)
        bool bBaked = false;
    };
    struct FPendingOpen {  // a box asked for by a building coming down, opened at the next StepDust
        FVector Centre = FVector::ZeroVector;  // m
        double Ground = 0, Length = 0, Height = 0, Cell = 0;
        TWeakObjectPtr<const ADestructBuilding> Building;
    };
    TArray<FPendingOpen> PendingOpens;
    struct FPendingPuff {
        FVector At = FVector::ZeroVector;  // m
        double Radius = 1, Kg = 0, Heat = 0;
        FVector3f Albedo = FVector3f::OneVector;
    };
    void QueueDust(const FVector& AtCm, double RadiusCm, double Kg, double HeatJ, const FLinearColor& Colour, bool bBrittle);
    int32 RegionAt(const FVector& AtM, double Margin = 0) const;
    int32 OpenRegion(const FVector& CentreM, double GroundZM, double LengthM, double HeightM, double CellM,
                     const ADestructBuilding* For);
    void CloseRegion(int32 I);
    void StepDust(float Dt);
    void JoinDust();
    void UpdateLight();
    UVolumeTexture* MakeNoise();
    TArray<FDustRegion> Regions;
    TArray<FPendingPuff> PendingPuffs;
    struct FPendingPush {
        FVector At, Impulse, Velocity;  // m, N s, m/s
    };
    TArray<FPendingPush> PendingPushes;
    TMap<TWeakObjectPtr<const ADestructBuilding>, TArray<FVector3f>> NodeVelocities;
    UE::Tasks::FTask DustTask;
    float DustClock = 0, DustStepped = 0;
    double DustStepMs = 0;
    FVector SunDir = FVector(0.5, -0.6, 0.62);
    FLinearColor SunLux = FLinearColor(60000, 60000, 60000);
    bool bDustDisabled = false;
    UPROPERTY() TObjectPtr<UMaterialInterface> DustMaterial;
    UPROPERTY() TObjectPtr<UVolumeTexture> NoiseTexture;
    UPROPERTY() TArray<TObjectPtr<UVolumeTexture>> DustTextures;            // per region
    UPROPERTY() TArray<TObjectPtr<UMaterialInstanceDynamic>> DustMaterials;  // per region
    UPROPERTY() TArray<TObjectPtr<UStaticMeshComponent>> DustBoxes;          // per region

    // Fires (DestructFireFX.cpp).
    struct FFlameDraw {
        FVector Base = FVector::ZeroVector;  // cm: the middle of the flame's base (a fireball's centre)
        FVector2D Axis = FVector2D(1, 0);    // along its width
        FVector2D Lean = FVector2D::ZeroVector;  // how far its axis leans, per unit of height
        float HalfW = 0, HalfD = 0, Length = 0;  // cm (a fireball: its radius, and its diameter)
        float Kelvin = 1250;  // its clear soot's mean temperature
        float Clear = 1;      // share of its surface not shrouded in smoke
        float Kappa = 2;      // absorption, 1/m
        float PuffHz = 0.5f;
        int32 Kind = 0;  // 0 a flame, 1 a fireball
        float Seed = 0;
        double Power = 0;  // W, to choose which to draw when there are too many
        const TCHAR* What = TEXT("");
    };
    struct FFireSmoke {  // what a fire gives its plume
        FVector Top = FVector::ZeroVector;  // m
        double Diameter = 1, Hrr = 0, Convective = 0.7, Soot = 0;  // m, W, share, kg/s
        const void* Key = nullptr;  // the building on fire (its windows' smoke is one plume); nullptr for the fuel's fires
    };
    struct FSmokeSite {
        TSharedPtr<dc::effects::SmokePlume> Plume;
        FVector At = FVector::ZeroVector;  // m: its fire (the flames' top)
        const void* Key = nullptr;
        double Ground = 0;  // m
        double Diameter = 1;
        bool bFed = false;
        double Hrr = 0;
        // The box: kSmokeN cells, from Min (m), Cell m each; grown by the worker when the smoke reaches its sides.
        double Cell = 0;
        FVector Min = FVector::ZeroVector;
        // From the last step (the worker): drawing data, where the box was for it (cm) and its cell (m), the smoke's
        // bounds in it (cm, box-local).
        TArray<FFloat16> Baked;
        FVector BakedMin = FVector::ZeroVector;
        double BakedCell = 0;
        FVector BakedLo = FVector::ZeroVector, BakedHi = FVector::ZeroVector;
        bool bBaked = false, bAny = false;
    };
    void StepFires(float Dt);
    void GatherFires(TArray<FFlameDraw>& Flames, TArray<FFireSmoke>& Smoke, TArray<FVector4>& RoomGlows) const;
    void DrawFlames(const TArray<FFlameDraw>& Flames);
    void FeedSmoke(const TArray<FFireSmoke>& Smoke);
    void OpenSmoke(const FFireSmoke& S);
    void CloseSmoke(int32 I);
    void JoinFires();
    static constexpr int32 kMaxFlames = 32, kMaxSmoke = 6, kFireLights = 4;
    static constexpr int32 kSmokeNX = 80, kSmokeNZ = 48;  // a smoke box's cells across (x and y) and up
    TArray<FFlameDraw> LastFlames;
    TArray<FFlameDraw> ToolFlames;  // the fire tools', this frame's
    int32 NumToolFlames = 0;        // how many the last frame drew
    TArray<FSmokeSite> SmokeSites;
    UE::Tasks::FTask SmokeTask;
    float FireClock = 0, FireTime = 0;
    double SmokeStepMs = 0;
    bool bFlamesMissing = false;
    int8 StandInsSet = -1;  // what dc.Fire.StandInFlames was last set to (-1: not yet)
    UPROPERTY() TObjectPtr<UMaterialInterface> FlameMaterial;
    UPROPERTY() TArray<TObjectPtr<UStaticMeshComponent>> FlameBoxes;
    UPROPERTY() TArray<TObjectPtr<UMaterialInstanceDynamic>> FlameMaterials;
    UPROPERTY() TArray<TObjectPtr<UPointLightComponent>> FireLights;
    UPROPERTY() TArray<TObjectPtr<UVolumeTexture>> SmokeTextures;
    UPROPERTY() TArray<TObjectPtr<UMaterialInstanceDynamic>> SmokeMaterials;
    UPROPERTY() TArray<TObjectPtr<UStaticMeshComponent>> SmokeBoxes;
};
