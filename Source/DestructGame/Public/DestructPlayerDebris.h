// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The player among heavy debris (DestructCore's Physics/PlayerBody.h). Debris lives in the debris world (Jolt), the
// player in Unreal's character movement, which only sees Unreal's own collision. So the heavy pieces near the player
// get collision-only boxes, as the buildings' members and slabs do (ADestructBuilding::UpdatePlayerCollision): the
// player is stopped by them, steps and climbs onto them and rides them as they move. A piece moving into the player
// pushes it out and gives it its speed (a plastic impact); the player's weight bears on the piece it stands on, and
// walking into one pushes it with what a person can push (friction under the shoes). Lighter pieces have no boxes:
// the player's capsule in the debris world shoves them aside. ADestructDebris::SyncPlayer runs this between steps.
#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"

#include "DestructPlayerDebris.generated.h"

class ACharacter;
class UBoxComponent;
class UPrimitiveComponent;
struct FHitResult;

namespace dc::physics {
class DebrisWorld;
}  // namespace dc::physics

UCLASS()
class DESTRUCTGAME_API UDestructPlayerDebris : public UActorComponent {
    GENERATED_BODY()

public:
    // Pieces at least this heavy (kg) block and push the player; lighter ones the player shoves aside.
    static constexpr double PushLimit = 25.0;
    static constexpr double PlayerKg = 80.0;  // as ADestructCharacter::TakeBlast

    UDestructPlayerDebris();

    // Between debris steps: the boxes follow their pieces (as drawn), pieces moving into the player push it, and the
    // player's weight and push since the last call go to the pieces. Player null, or without collision: all boxes go.
    void Update(dc::physics::DebrisWorld& W, ACharacter* Player);
    // All boxes free.
    void Release();
    int32 NumBoxes() const { return BoxOf.Num(); }

private:
    UFUNCTION()
    void OnBoxHit(UPrimitiveComponent* Box, AActor* Other, UPrimitiveComponent* OtherComp, FVector NormalImpulse,
                  const FHitResult& Hit);
    int32 BoxIndex(const UPrimitiveComponent* C) const;
    void Free(int32 B);

    UPROPERTY(Transient)
    TArray<TObjectPtr<UBoxComponent>> Boxes;
    TArray<int64> BoxSlot;   // the piece each box stands in for, or -1
    TArray<FVector> BoxAt;   // where it was placed (cm), and how
    TArray<FQuat> BoxRot;
    TMap<uint32, int32> BoxOf;
    TArray<int32> Freed;     // boxes freed at the last call: the player may still be based on one, so not reused yet
    // The player's push on pieces it walked into since the last call (per piece: force N, point m), and the pieces
    // pushed at the call before (pushing one anew wakes it).
    TMap<uint32, TPair<FVector, FVector>> Pushes;
    TSet<uint32> PushedBefore;
    int64 StoodOn = -1;      // the piece the player stood on at the last call, and where it last woke it (m)
    FVector WokeAt = FVector::ZeroVector;
};
