// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructPlayerDebris.h"

#include "Physics/DebrisWorld.h"
#include "Physics/PlayerBody.h"

#include "Components/BoxComponent.h"
#include "Components/CapsuleComponent.h"
#include "GameFramework/Character.h"
#include "GameFramework/CharacterMovementComponent.h"

#include <algorithm>
#include <vector>

DEFINE_LOG_CATEGORY_STATIC(LogDestructPlayerDebris, Log, All);

namespace {

constexpr double Reach = 4.0;      // m: pieces whose boxes come this near the player's centre get boxes
constexpr int32 MaxBoxes = 128;    // the nearest
constexpr double Grip = 0.6;       // shoes on rubble: the player pushes with at most this times its weight
constexpr double WakeStep = 0.25;  // m: the player's footing moving this far along a piece wakes it again
constexpr double G = 9.81;

Eigen::Vector3d ToE(const FVector& V) { return Eigen::Vector3d(V.X, V.Y, V.Z); }
FVector ToF(const Eigen::Vector3d& V) { return FVector(V.x(), V.y(), V.z()); }

}  // namespace

UDestructPlayerDebris::UDestructPlayerDebris() { PrimaryComponentTick.bCanEverTick = false; }

int32 UDestructPlayerDebris::BoxIndex(const UPrimitiveComponent* C) const {
    if (!C) return INDEX_NONE;
    for (int32 B = 0; B < Boxes.Num(); ++B)
        if (Boxes[B] == C) return BoxSlot[B] >= 0 ? B : INDEX_NONE;
    return INDEX_NONE;
}

void UDestructPlayerDebris::Free(int32 B) {
    BoxOf.Remove(uint32(BoxSlot[B]));
    BoxSlot[B] = -1;
    Boxes[B]->SetCollisionEnabled(ECollisionEnabled::NoCollision);
    Freed.Add(B);
}

void UDestructPlayerDebris::Release() {
    for (int32 B = 0; B < Boxes.Num(); ++B)
        if (BoxSlot[B] >= 0) Free(B);
    Pushes.Reset();
    PushedBefore.Reset();
    StoodOn = -1;
}

void UDestructPlayerDebris::Update(dc::physics::DebrisWorld& W, ACharacter* Player) {
    const TArray<int32> FreedBefore = MoveTemp(Freed);
    Freed.Reset();
    UCapsuleComponent* Cap = Player ? Player->GetCapsuleComponent() : nullptr;
    UCharacterMovementComponent* Move = Player ? Player->GetCharacterMovement() : nullptr;
    if (!Cap || !Move || Cap->GetCollisionEnabled() == ECollisionEnabled::NoCollision) {
        Release();
        return;
    }
    const Eigen::Vector3d At = ToE(Cap->GetComponentLocation() / 100.0);
    std::vector<dc::physics::NearPiece> Near;
    W.piecesNear(At, Reach, PushLimit, Near);
    if (int32(Near.size()) > MaxBoxes) {
        auto Gap = [&At](const dc::physics::NearPiece& P) { return (P.centre - At).norm() - P.half.norm(); };
        std::nth_element(Near.begin(), Near.begin() + MaxBoxes, Near.end(),
                         [&Gap](const dc::physics::NearPiece& A, const dc::physics::NearPiece& B) { return Gap(A) < Gap(B); });
        Near.resize(MaxBoxes);
    }

    // Boxes whose pieces are gone or out of reach go free; the rest follow their pieces as drawn. A new piece takes a
    // free box, but none freed at the last call: the player may still be based on it, and would go where it goes.
    TSet<uint32> Wanted;
    for (const dc::physics::NearPiece& P : Near) Wanted.Add(P.slot);
    for (int32 B = 0; B < Boxes.Num(); ++B)
        if (BoxSlot[B] >= 0 && !Wanted.Contains(uint32(BoxSlot[B]))) Free(B);
    const int32 BaseBox = BoxIndex(Cast<UPrimitiveComponent>(Player->GetMovementBaseObject()));
    for (const dc::physics::NearPiece& P : Near) {
        int32 B = INDEX_NONE;
        if (const int32* Has = BoxOf.Find(P.slot)) B = *Has;
        if (B == INDEX_NONE) {
            for (int32 K = 0; K < Boxes.Num() && B == INDEX_NONE; ++K)
                if (BoxSlot[K] < 0 && !Freed.Contains(K) && !FreedBefore.Contains(K)) B = K;
            if (B == INDEX_NONE) {
                // Collision only, and only with pawns: traces for aiming and the camera pass through.
                UBoxComponent* Box = NewObject<UBoxComponent>(GetOwner());
                Box->SetMobility(EComponentMobility::Movable);
                Box->SetUsingAbsoluteLocation(true);
                Box->SetUsingAbsoluteRotation(true);
                Box->SetUsingAbsoluteScale(true);
                Box->SetCanEverAffectNavigation(false);
                Box->SetGenerateOverlapEvents(false);
                Box->SetHiddenInGame(true);
                Box->SetCollisionObjectType(ECC_WorldDynamic);
                Box->SetCollisionResponseToAllChannels(ECR_Ignore);
                Box->SetCollisionResponseToChannel(ECC_Pawn, ECR_Block);
                Box->SetCollisionEnabled(ECollisionEnabled::NoCollision);
                Box->OnComponentHit.AddDynamic(this, &UDestructPlayerDebris::OnBoxHit);
                Box->SetupAttachment(GetOwner()->GetRootComponent());
                Box->RegisterComponent();
                B = Boxes.Add(Box);
                BoxSlot.Add(-1);
                BoxAt.Add(FVector::ZeroVector);
                BoxRot.Add(FQuat::Identity);
            }
            BoxSlot[B] = P.slot;
            BoxOf.Add(P.slot, B);
            BoxAt[B] = FVector(1e12);  // placed below
            Boxes[B]->SetCollisionEnabled(ECollisionEnabled::QueryOnly);
        }
        UBoxComponent* Box = Boxes[B];
        const FVector L = ToF(P.centre) * 100.0;
        const FQuat Q(P.rot.x(), P.rot.y(), P.rot.z(), P.rot.w());
        // (Unreal gives a player leaving it, by a jump, the speed of what it stood on.)
        Box->ComponentVelocity = ToF(P.velocity) * 100.0;
        if (BoxAt[B].Equals(L, 0.05) && BoxRot[B].Equals(Q, 1e-6)) continue;
        // A box carried more than a metre at once stands in for a new piece in its piece's slot: whoever stood on it
        // isn't carried along.
        if (B == BaseBox && FVector::Dist(BoxAt[B], L) > 100.0) Player->SetBase(static_cast<FMovementBaseInterfaceData*>(nullptr));
        Box->SetBoxExtent(ToF(P.half) * 100.0, false);
        Box->SetWorldLocationAndRotation(L, Q, false, nullptr, ETeleportType::TeleportPhysics);
        BoxAt[B] = L;
        BoxRot[B] = Q;
    }

    // Pieces moving into the player push it out, with their speed. (The one it stands on carries it already: Unreal
    // moves a player with what it stands on.) Out sweeps against the world but not the boxes: pushCapsule has those.
    const int64 BaseSlot = BaseBox != INDEX_NONE ? BoxSlot[BaseBox] : -1;
    std::vector<dc::physics::NearPiece> Into;
    Into.reserve(Near.size());
    for (const dc::physics::NearPiece& P : Near)
        if (int64(P.slot) != BaseSlot) Into.push_back(P);
    const double R = Cap->GetScaledCapsuleRadius() / 100.0;
    const dc::physics::Capsule Body{At, FMath::Max(0.0, Cap->GetScaledCapsuleHalfHeight() / 100.0 - R), R};
    const dc::physics::CapsulePush Push =
        dc::physics::pushCapsule(Body, ToE(Move->Velocity / 100.0), PlayerKg, Into, Move->IsMovingOnGround());
    if (Push.pieces > 0) {
        const FVector Out = ToF(Push.out) * 100.0;
        if (!Out.IsNearlyZero(0.01)) {
            for (int32 B = 0; B < Boxes.Num(); ++B)
                if (BoxSlot[B] >= 0) Cap->IgnoreComponentWhenMoving(Boxes[B], true);
            FHitResult Hit;
            Move->SafeMoveUpdatedComponent(Out, Cap->GetComponentQuat(), true, Hit);
            for (int32 B = 0; B < Boxes.Num(); ++B)
                if (BoxSlot[B] >= 0) Cap->IgnoreComponentWhenMoving(Boxes[B], false);
        }
        const FVector Dv = ToF(Push.dv) * 100.0;
        if (Dv.Size() > 5.0) Move->AddImpulse(Dv, true);
        if (Dv.Size() > 50.0 || Out.Size() > 5.0)
            UE_LOG(LogDestructPlayerDebris, Log,
                   TEXT("debris pushes the player: %d pieces, out (%.2f, %.2f, %.2f) m, %.2f m/s (%.2f, %.2f, %.2f)"), Push.pieces,
                   Out.X / 100.0, Out.Y / 100.0, Out.Z / 100.0, Dv.Size() / 100.0, Dv.X / 100.0, Dv.Y / 100.0, Dv.Z / 100.0);
    }

    // The player's weight on the piece it stands on. Stepping onto one, or along it, wakes it: a balanced beam tips.
    const FFindFloorResult& Floor = Move->CurrentFloor;
    const int32 FloorBox = Move->IsMovingOnGround() && Floor.IsWalkableFloor() ? BoxIndex(Floor.HitResult.GetComponent()) : INDEX_NONE;
    if (FloorBox != INDEX_NONE) {
        const uint32 S = uint32(BoxSlot[FloorBox]);
        const FVector P = Floor.HitResult.ImpactPoint / 100.0;
        const bool bWake = int64(S) != StoodOn || FVector::Dist(P, WokeAt) > WakeStep;
        if (bWake) WokeAt = P;
        if (int64(S) != StoodOn) UE_LOG(LogDestructPlayerDebris, Log, TEXT("the player stands on debris: piece %u at (%.2f, %.2f, %.2f) m"), S, P.X, P.Y, P.Z);
        W.bearOn(S, Eigen::Vector3d(0, 0, -PlayerKg * G), ToE(P), bWake);
        StoodOn = S;
    } else {
        StoodOn = -1;
    }

    // What the player pushed by walking into pieces since the last call. Pushing one anew wakes it.
    TSet<uint32> Pushed;
    for (const TPair<uint32, TPair<FVector, FVector>>& KV : Pushes) {
        W.bearOn(KV.Key, ToE(KV.Value.Key), ToE(KV.Value.Value), !PushedBefore.Contains(KV.Key));
        Pushed.Add(KV.Key);
    }
    PushedBefore = MoveTemp(Pushed);
    Pushes.Reset();
}

void UDestructPlayerDebris::OnBoxHit(UPrimitiveComponent* Box, AActor* Other, UPrimitiveComponent* OtherComp, FVector,
                                     const FHitResult& Hit) {
    // The player walking into a piece pushes it, along the ground, as hard as it pushes into it: up to Grip times
    // its weight. (Hits on the top of a piece are its footing, below it the player's head.)
    const ACharacter* C = Cast<ACharacter>(Other);
    const int32 B = BoxIndex(Box);
    if (!C || B == INDEX_NONE || OtherComp != C->GetCapsuleComponent()) return;
    const FVector N = Hit.ImpactNormal;  // out of the piece, toward the player
    if (FMath::Abs(N.Z) > 0.7) return;
    const FVector Into = FVector(-N.X, -N.Y, 0.0).GetSafeNormal();
    const FVector Acc = C->GetCharacterMovement()->GetCurrentAcceleration();
    const double Along = Acc.IsNearlyZero() ? 0.0 : FVector::DotProduct(Acc.GetSafeNormal2D(), Into);
    if (Along <= 0.1 || Into.IsNearlyZero()) return;
    const FVector F = Into * (Grip * PlayerKg * G * Along);
    TPair<FVector, FVector>& P = Pushes.FindOrAdd(uint32(BoxSlot[B]), TPair<FVector, FVector>(FVector::ZeroVector, FVector::ZeroVector));
    if (F.SizeSquared() > P.Key.SizeSquared()) P = TPair<FVector, FVector>(F, Hit.ImpactPoint / 100.0);
}
