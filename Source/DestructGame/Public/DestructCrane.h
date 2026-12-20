// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// A crawler crane with a wrecking ball (tool 8). Aimed at a wall or column, the crane is brought in so the ball
// hangs just clear of the face where the crosshair is; holding the use button hauls the ball back toward the crane
// with the drag line, and letting go lets it swing into the building.
//
// The ball is DestructCore's Striker (docs/structure-solver.md, "Wrecking ball"): a 2.7 t steel ball, 0.9 m
// across, on a cable that doesn't stretch. A building steps it with its frame whenever it may touch it
// (ADestructBuilding::Tick, so contact is as stable as the frame itself); this actor steps it the rest of the
// time. It pushes debris aside like the player's capsule; debris doesn't push it back.
//
// Not modelled: the crane itself (it doesn't tip, sway or get hit), slewing the boom to swing the ball sideways,
// and dropping the ball from height.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Structure/DynamicFrame.h"

#include "DestructCrane.generated.h"

class UStaticMeshComponent;

UCLASS()
class DESTRUCTGAME_API ADestructCrane : public AActor {
    GENERATED_BODY()

public:
    ADestructCrane();

    // The world's crane, or none; with bSpawn, spawned on first use (game worlds only).
    static ADestructCrane* Get(UWorld* World, bool bSpawn = false);

    // Brings the crane in so the ball hangs just off a face at Point (cm), whose outward normal is Normal. Returns
    // why it can't, or an empty string.
    FString Rig(const FVector& Point, const FVector& Normal);
    bool IsRigged() const { return bRigged; }
    // Where it was last rigged to strike (cm).
    FVector Target() const { return TargetPoint; }
    // The drag line hauls the ball back toward the crane (up to kMaxHaul from hanging straight), and holds it there.
    void SetHauling(bool bOn);
    bool IsHauling() const { return bHauling; }
    void Remove();

    // For a building stepping the ball with its frame: the ball in world metres and Unreal axes, whether some
    // building has stepped it this frame already, and handing it back.
    const dc::structure::Striker& Ball() const { return Striker; }
    bool CarriedThisFrame() const { return CarriedFrame == GFrameCounter; }
    void TakeBall(const dc::structure::Striker& Moved);

    // One line: the ball's speed and swing, and its hardest blow and what it has broken.
    FString Describe() const;

protected:
    virtual void Tick(float DeltaSeconds) override;

private:
    void UpdateHaul();
    void Draw();
    static void Place(UStaticMeshComponent* C, const FVector& From, const FVector& To, double Thickness);

    dc::structure::Striker Striker;  // world metres, Unreal axes
    bool bRigged = false, bHauling = false;
    uint64 CarriedFrame = 0;
    FVector TargetPoint = FVector::ZeroVector;  // cm
    FVector BasePoint = FVector::ZeroVector;    // cm, on the ground under the slewing ring
    FVector Pivot = FVector::ZeroVector, Tip = FVector::ZeroVector, Fairlead = FVector::ZeroVector;  // cm
    FVector Toward = FVector::ForwardVector;   // horizontal, from the crane to the target
    double HangAngle = 0;                      // rad from vertical, now
    double Fastest = 0;                        // m/s, the ball's top speed since it was last let go
    int32 DebrisSolid = INDEX_NONE;

    UPROPERTY()
    TObjectPtr<USceneComponent> Root;
    UPROPERTY()
    TObjectPtr<UStaticMeshComponent> Body;
    UPROPERTY()
    TObjectPtr<UStaticMeshComponent> Counterweight;
    UPROPERTY()
    TObjectPtr<UStaticMeshComponent> Boom;
    UPROPERTY()
    TObjectPtr<UStaticMeshComponent> Cable;
    UPROPERTY()
    TObjectPtr<UStaticMeshComponent> DragLine;
    UPROPERTY()
    TObjectPtr<UStaticMeshComponent> BallMesh;
};
