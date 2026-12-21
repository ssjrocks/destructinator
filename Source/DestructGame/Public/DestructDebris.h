// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The world's falling debris: rigid bodies in Jolt (dc::physics::DebrisWorld), drawn as instances of one
// mesh (decision of 2026-12-19, docs/spikes/debris.md). Buildings add their members and slabs as solids the
// debris lands on, and move or remove them as the structure moves or fails.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"

#include "DestructDebris.generated.h"

class ADestructBuilding;
class UInstancedStaticMeshComponent;
class UMaterialInterface;
class UStaticMesh;
namespace dc::physics {
class DebrisWorld;
}

// Debris on a building's member or slab over one debris step (dc::physics::SolidLoad): Unreal world axes,
// N s, and where (cm).
struct FDebrisLoad {
    int32 Tag = 0;                        // what the building registered the solid as
    double Mass = 0;                      // kg resting there
    FVector Weight = FVector::ZeroVector;  // of what rests there, over the step
    FVector Blow = FVector::ZeroVector;    // of what landed there in the step
    FVector Point = FVector::ZeroVector;
};

UCLASS()
class DESTRUCTGAME_API ADestructDebris : public AActor {
    GENERATED_BODY()

public:
    ADestructDebris();

    // The world's debris actor, spawned on first use (game worlds only).
    static ADestructDebris* Get(UWorld* World);

    // A falling box: World's scale is its size in metres along its own axes (the engine's 1 m cube, scaled).
    // Look: base colour RGB, metallic, roughness, as M_Structure reads from instance data.
    // SpinRadS: angular velocity, rad/s, in world axes.
    void AddPiece(const FTransform& World, double MassKg, const FVector& VelocityCmS, TArrayView<const float> Look,
                  const FVector& SpinRadS = FVector::ZeroVector);
    FString DescribeAwake(int32 N) const;  // up to N awake pieces, one per line (diagnostics)
    FString DescribeSolid(int32 Id) const;  // the pieces touching a solid (diagnostics)
    FString DescribeFar(const FVector& Centre, double RadiusM, int32 N) const;  // pieces far from Centre (cm)
    void Clear();  // removes every piece

    // Boxes the debris lands on and is pushed by: World as for AddPiece. INDEX_NONE when full. An owner gets
    // what debris puts on the box (ADestructBuilding::SetDebrisLoads), with this tag.
    int32 AddSolid(const FTransform& World, ADestructBuilding* Owner = nullptr, int32 Tag = 0);
    void MoveSolid(int32 Id, const FTransform& World);
    // A ball that pushes debris aside (a wrecking ball), centre and radius in cm; moved with MoveSolid.
    int32 AddBallSolid(const FVector& Centre, double RadiusCm);
    void RemoveSolid(int32 Id);
    // The nearest member or slab of a building on the line from Start to End (cm), as the debris world has it: what
    // the player aims at (the buildings' meshes have no collision of their own).
    struct FStructureHit {
        TWeakObjectPtr<ADestructBuilding> Building;
        int32 Tag = 0;  // what the building registered the solid as
        FVector Point = FVector::ZeroVector, Normal = FVector::ZeroVector;
        double Distance = 0;  // cm
    };
    bool TraceStructure(const FVector& Start, const FVector& End, FStructureHit& Hit) const;
    // The world itself, for what lives in it (the crane); it lasts as long as the last holder.
    TSharedPtr<dc::physics::DebrisWorld> SharedWorld() {
        W();
        return Sim;
    }
    void Optimize();  // after adding many solids at once

    int32 NumPieces() const;
    int32 NumActive() const;
    double LastStepMs() const;
    FString Describe() const;  // counts, height range and top speed, for logs

    // The oldest pieces go beyond this.
    int32 MaxPieces = 20000;

protected:
    virtual void Tick(float DeltaSeconds) override;

private:
    dc::physics::DebrisWorld& W();
    void Redraw();
    void DispatchLoads();
    void SyncPlayer();

    struct FOwner {
        TWeakObjectPtr<ADestructBuilding> Building;
        int32 Tag = 0;
    };
    TArray<FOwner> SolidOwner;  // per solid
    TArray<TWeakObjectPtr<ADestructBuilding>> Loaded;  // given loads by the last step
    TMap<TWeakObjectPtr<ADestructBuilding>, TArray<FDebrisLoad>> ByOwner;
    int32 PlayerSolid = INDEX_NONE;
    FVector PlayerAt = FVector::ZeroVector;

    // Shared pointer: it destroys the world with its full type known, wherever the last reference goes.
    TSharedPtr<dc::physics::DebrisWorld> Sim;
    TArray<FVector3f> SlotSize;  // metres, per slot
    TArray<uint32> Order;        // slots, oldest first from OrderHead
    int32 OrderHead = 0;
    TArray<int32> Changed;       // slots to redraw outside the simulation's own list (added, removed)

    UPROPERTY()
    TObjectPtr<UInstancedStaticMeshComponent> Pieces;
    UPROPERTY()
    TObjectPtr<UStaticMesh> Cube;
};
