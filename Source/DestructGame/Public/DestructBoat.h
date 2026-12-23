// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Water and boats (docs/water.md). ADestructWater is the test basin in the test block, a dock cut into the ground
// south of the player's start, until the city maps bring a harbour. ADestructBoat is DestructCore's dc::water::Vessel,
// a rigid hull afloat in it (buoyancy by pressure over the hull's wetted triangles, compartments that flood through
// holes, bulkheads, free surfaces), stepped at 120 Hz and drawn from its pose.
//
// The tools hole it (ADestructCharacter): a cutting tool's kerf is a slot that leaks, and once the cut has gone round
// a loop the plate inside it falls out; C4 against the shell cuts a hole by the steel-cutting rule the game uses on
// steel members, and its blast pushes the hull. Nothing above the deck lets water in.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Subsystems/WorldSubsystem.h"
#include "Water/Vessel.h"

#include <memory>

#include "DestructBoat.generated.h"

class UProceduralMeshComponent;
class UStaticMeshComponent;
class UMaterialInterface;

UCLASS()
class DESTRUCTGAME_API ADestructWater : public AActor {
    GENERATED_BODY()

public:
    ADestructWater();
    // The test basin, built (with the ground round it opened up) when bSpawn and there is none.
    static ADestructWater* Get(UWorld* World, bool bSpawn = false);
    // The core's view of it, metres: the water, the bed and the walls the hull touches.
    dc::water::Basin Basin() const;
    // Metres, world: the middle of the water, where a boat is put.
    FVector2D Middle() const { return FVector2D(CentreX + 10.0, CentreY); }

    // Metres. The basin is 80 m by 24 m inside, its west end a slipway from the bed up to the quay.
    static constexpr double CentreX = -60.0, CentreY = -100.0, HalfLength = 40.0, HalfWidth = 12.0;
    static constexpr double Level = -1.0, Bed = -10.0, Wall = 1.0, SlipLength = 20.0;

private:
    void Build();
    UStaticMeshComponent* AddPart(const TCHAR* Name, class UStaticMesh* Mesh, const FTransform& Xf,
                                  UMaterialInterface* Material, bool bCollide);

    UPROPERTY()
    TArray<TObjectPtr<UStaticMeshComponent>> Parts;
};

UCLASS()
class DESTRUCTGAME_API ADestructBoat : public AActor {
    GENERATED_BODY()

public:
    ADestructBoat();
    // The first boat; with bSpawn and none there, the workboat afloat in the test basin.
    static ADestructBoat* Get(UWorld* World, bool bSpawn = false);
    // Puts a vessel afloat at (X, Y) m, heading Yaw rad, in a basin.
    void Launch(const dc::water::VesselSpec& Spec, const dc::water::Basin& Basin, double X, double Y, double Yaw);
    virtual void Tick(float DeltaSeconds) override;

    // A cutting tool at work on the shell: RemovedM2 of steel section taken away (its rate times the time), by a kerf
    // KerfM wide, at Point (cm, world). Returns what it has done, for the HUD.
    FString Cut(const FVector& Point, const FVector& Normal, double RemovedM2, double KerfM);
    double PlateAt(const FVector& Point) const;  // the plating's thickness there, m (Point in cm, world)
    // A charge gone off at At (cm, world), facing Normal, KgTnt its TNT equivalent as the blast sees it. KgOnHull of
    // it was placed on the hull (0 for one elsewhere): that cuts a hole in the plate there. Above the water the blast
    // pushes the hull.
    void ApplyBlast(const FVector& At, const FVector& Normal, double KgOnHull, double KgTnt);
    // A hole of Area m^2 at a body point (m: x forward from midships, z up from the keel), for scripts.
    int32 Hole(const FVector& Body, double Area, const FString& Name);

    // Its state, and where the static model puts it once each holed compartment has filled to the sea (lost
    // buoyancy), for logs and tests.
    FString Describe() const;
    FString Predict() const;
    const dc::water::Vessel* Vessel() const { return Sim.get(); }

    // Script commands starting "boat" (DestructGameMode): boat, boatinfo, boathole, boataim, boatrun, boatplace.
    static bool RunCommand(UWorld* World, const TArray<FString>& Args);

private:
    void BuildMeshes();
    void UpdatePose();
    void Wake();
    void Mark(const FVector& Body, const FVector& BodyNormal, double Width, double Height, int32 Index);

    std::unique_ptr<dc::water::Vessel> Sim;
    double Accumulator = 0, Still = 0;
    bool bAsleep = false;
    int32 Steps = 0;
    int32 FirstHole = 0;  // openings from this index on are holes made in play

    // A cut in progress, body metres; Length is the kerf cut so far, m.
    struct FCut {
        FVector Body = FVector::ZeroVector, Normal = FVector::ZeroVector;
        int32 Opening = INDEX_NONE;
        double Length = 0, Kerf = 0;
        int32 MarkIndex = INDEX_NONE;
        bool bOut = false;  // the plate inside the cut has fallen out
    };
    TArray<FCut> Cuts;

    UPROPERTY()
    TObjectPtr<UProceduralMeshComponent> Hull;
    UPROPERTY()
    TArray<TObjectPtr<UStaticMeshComponent>> Parts;
    UPROPERTY()
    TArray<TObjectPtr<UStaticMeshComponent>> Marks;
    UPROPERTY()
    TObjectPtr<UMaterialInterface> Base;
};

// Puts the basin and its boat in the test block when play starts.
UCLASS()
class DESTRUCTGAME_API UDestructWaterSubsystem : public UWorldSubsystem {
    GENERATED_BODY()

public:
    virtual bool DoesSupportWorldType(const EWorldType::Type Type) const override;
    virtual void OnWorldBeginPlay(UWorld& World) override;
};
