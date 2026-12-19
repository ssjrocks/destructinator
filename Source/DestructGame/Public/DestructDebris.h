// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The world's falling debris: rigid bodies in Jolt (dc::physics::DebrisWorld), drawn as instances of one
// mesh (decision of 2026-12-19, docs/spikes/debris.md). Buildings add their members and slabs as solids the
// debris lands on, and move or remove them as the structure moves or fails.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"

#include "DestructDebris.generated.h"

class UInstancedStaticMeshComponent;
class UMaterialInterface;
class UStaticMesh;
namespace dc::physics {
class DebrisWorld;
}

UCLASS()
class DESTRUCTGAME_API ADestructDebris : public AActor {
    GENERATED_BODY()

public:
    ADestructDebris();

    // The world's debris actor, spawned on first use (game worlds only).
    static ADestructDebris* Get(UWorld* World);

    // A falling box: World's scale is its size in metres along its own axes (the engine's 1 m cube, scaled).
    // Look: base colour RGB, metallic, roughness, as M_Structure reads from instance data.
    void AddPiece(const FTransform& World, double MassKg, const FVector& VelocityCmS, TArrayView<const float> Look);
    void Clear();  // removes every piece

    // Boxes the debris lands on and is pushed by: World as for AddPiece. INDEX_NONE when full.
    int32 AddSolid(const FTransform& World);
    void MoveSolid(int32 Id, const FTransform& World);
    void RemoveSolid(int32 Id);
    void Optimize();  // after adding many solids at once

    int32 NumPieces() const;
    int32 NumActive() const;
    double LastStepMs() const;

    // The oldest pieces go beyond this.
    int32 MaxPieces = 20000;

protected:
    virtual void Tick(float DeltaSeconds) override;

private:
    dc::physics::DebrisWorld& W();
    void Redraw();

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
