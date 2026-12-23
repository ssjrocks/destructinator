// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The wrecking-ball crane (tool 8): DestructCore's truck crane (dc::physics::Crane, rigid bodies in the debris world)
// with the wrecking ball on its hoist cable. Tool 8 on the ground brings it there on its wheels; on a wall or column
// it brings it in set up on its outriggers, the ball hanging just off the face, ready for the drag line. G near the
// cab gets in to drive and work it (DestructCharacter has the keys).
//
// The ball is DestructCore's Striker (docs/structure-solver.md, "Wrecking ball"): a steel ball, 2.7 t and 0.9 m across
// unless another is chosen (the tool's setting, docs/tools.md), on a cable that doesn't stretch, paid out and reeled in by the hoist winch, its brake let off for a free fall. A
// building steps it with its frame whenever it may touch it (ADestructBuilding::Tick, so contact is as stable as
// the frame itself); this actor steps it the rest of the time. The cable's pull goes to the boom's tip and the drag
// line's to the fairlead on the upper works (Crane.h says how the two are coupled), so the ball rocks, slews and can
// tip the crane. It pushes debris aside; debris doesn't push it back.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Physics/Crane.h"
#include "Structure/DynamicFrame.h"

#include <memory>

#include "DestructCrane.generated.h"

class UStaticMeshComponent;
namespace dc::physics {
class DebrisWorld;
}

UCLASS()
class DESTRUCTGAME_API ADestructCrane : public AActor {
    GENERATED_BODY()

public:
    ADestructCrane();

    // The world's crane actor, or none; with bSpawn, spawned on first use (game worlds only).
    static ADestructCrane* Get(UWorld* World, bool bSpawn = false);

    // Brings the crane to stand on its wheels at Ground (cm), facing YawDeg, a ball of BallKg hanging under the boom.
    FString Deliver(const FVector& Ground, double YawDeg, double BallKg);
    // Brings it in set up on its outriggers so the ball hangs just off a face at Point (cm), whose outward normal
    // is Normal. Returns why it can't, or an empty string.
    FString Rig(const FVector& Point, const FVector& Normal, double BallKg);
    // Test scripts: set up on its outriggers at Ground (cm), facing YawDeg, its boom at BoomDeg, the ball on CableM.
    FString PlaceRigged(const FVector& Ground, double YawDeg, double BoomDeg, double CableM, double BallKg);
    double BallMass() const { return Striker.mass; }  // kg, of the ball it was brought in with
    bool IsPresent() const { return Core != nullptr; }
    void Remove();
    FVector Target() const { return TargetPoint; }  // where it was last rigged to strike (cm)

    // Working it. Drive: throttle and steering -1 to 1 (+ forward, + right), the hand brake. Slew and luff -1 to 1
    // (+ right, + up). Hoist -1 to 1 (+ reels the ball up). Outriggers out and down, or up and in.
    void SetDrive(float Throttle, float Steer, bool bHandBrake);
    void SetSlew(float Rate);
    void SetLuff(float Rate);
    void SetHoist(float Rate);
    void SetOutriggers(bool bOut);
    bool OutriggersWanted() const { return Controls.outriggers; }
    // The drag line hauls the ball back toward the crane (up to kMaxHaul from hanging straight), and holds it there.
    void SetHauling(bool bOn);
    bool IsHauling() const { return bHauling; }
    // The hoist's brake let off: the ball falls, paying out cable, until it is let go of (the brake holds 3 g).
    void SetDropping(bool bOn) { bDropping = bOn && Core; }

    // Where to sit and to look from: the cab (cm), and the point the operator's camera turns about.
    FVector Seat() const;
    FVector OrbitCentre() const;
    double DistanceTo(const FVector& Cm) const;  // from the carrier's centre, across the ground

    // For a building stepping the ball with its frame: the ball in world metres and Unreal axes (its anchor at the
    // boom's tip now), whether some building has stepped it this frame already, and handing it back.
    const dc::structure::Striker& Ball();
    bool CarriedThisFrame() const { return CarriedFrame == GFrameCounter; }
    void TakeBall(const dc::structure::Striker& Moved);
    const dc::physics::Crane* Physics() const { return Core.get(); }

    // One line: what the crane and the ball are doing, the hardest blow and what it has broken.
    FString Describe() const;

protected:
    virtual void Tick(float DeltaSeconds) override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;

private:
    bool MakeCore(const FVector& Ground, double YawDeg, double BoomAngle, bool bRigged, double BallKg, FString& Why);
    void PrepareBall();
    void UpdateHaul();
    void Draw();
    void Show(bool bOn);
    static void Place(UStaticMeshComponent* C, const FVector& From, const FVector& To, double Thickness);

    // The world lives as long as the crane in it: World before Core, so Core goes first.
    TSharedPtr<dc::physics::DebrisWorld> World;
    std::unique_ptr<dc::physics::Crane> Core;
    dc::physics::CraneControls Controls;
    dc::structure::Striker Striker;  // world metres, Unreal axes
    bool bHauling = false, bDropping = false;
    float Hoist = 0;
    uint64 CarriedFrame = 0, PreparedFrame = 0;
    FVector TargetPoint = FVector::ZeroVector;            // cm
    Eigen::Vector3d HaulForce = Eigen::Vector3d::Zero();  // N, the drag line's on the ball this frame
    double HangAngle = 0;                                 // rad from vertical, now
    double Fastest = 0;                                   // m/s, the ball's top speed since it was last let go
    int32 DebrisSolid = INDEX_NONE;

    UPROPERTY()
    TObjectPtr<USceneComponent> Root;
    UPROPERTY()
    TArray<TObjectPtr<UStaticMeshComponent>> Parts;  // see the constructor for which is which
    UPROPERTY()
    TObjectPtr<UStaticMeshComponent> Cable;
    UPROPERTY()
    TObjectPtr<UStaticMeshComponent> DragLine;
    UPROPERTY()
    TObjectPtr<UStaticMeshComponent> BallMesh;
};
