// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// A drivable car, truck, road tanker or bus: DestructCore's node-beam soft body (dc::softbody::Vehicle, docs/vehicles.md)
// in the debris world, drawn from its nodes as they crumple. G near one gets in to drive it (DestructCharacter has the
// keys); it pushes debris, its blows go to the buildings it strikes (as the debris world's own vehicles' do), and its
// body bends, crushes and tears as the published crash tests say a car's does.
//
// Units: Unreal's (cm) here; the soft body works in the debris world's metres and axes (Unreal's world directly).
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "SoftBody/Vehicle.h"

#include <memory>
#include <vector>

#include "DestructVehicle.generated.h"

class ADestructBuilding;
class UBoxComponent;
class UMaterialInterface;
class UProceduralMeshComponent;
class UStaticMesh;
class UStaticMeshComponent;
namespace dc::physics {
class DebrisWorld;
}

UCLASS()
class DESTRUCTGAME_API ADestructVehicle : public AActor {
    GENERATED_BODY()

public:
    ADestructVehicle();
    // A new vehicle of a kind (sedan, truck, tanker or bus) standing on its wheels at Ground (cm), facing YawDeg. Null,
    // with why, if it can't be.
    static ADestructVehicle* Spawn(UWorld* World, const FString& Kind, const FVector& Ground, double YawDeg, FString& Why);
    // The nearest vehicle whose middle is within RangeCm of a point, across the ground; every vehicle in the world.
    static ADestructVehicle* Nearest(UWorld* World, const FVector& Cm, double RangeCm);
    static TArray<ADestructVehicle*> All(UWorld* World);

    // Driving: throttle -1 to 1 (+ forward; - brakes, then reverses), steering -1 to 1 (+ to the right), the hand brake.
    void SetDrive(float Throttle, float Steer, bool bHandBrake);
    // Test scripts: sets it rolling at Kmh along its facing (as if driven up to it); the member it is aimed at, so
    // Describe says whether it still stands.
    void Launch(double Kmh);
    void SetTarget(ADestructBuilding* Building, int32 Member);
    // Cargo or fuel (kg) in one of its payload groups (a tanker's compartments: 0-3).
    void SetPayload(int32 Group, double Kg);
    void Remove() { Destroy(); }

    FString Kind() const { return Core ? FString(UTF8_TO_TCHAR(Core->spec().name.c_str())) : FString(); }
    FVector Seat() const;     // the driver's eye (cm)
    FVector Centre() const;   // the middle of its frame (cm)
    FVector Forward() const;  // its frame's forward, across the ground
    double Length() const;    // cm, as built
    double SpeedKmh() const;  // along its forward
    const dc::softbody::Vehicle* Physics() const { return Core.get(); }
    // One line: speed, gear, engine, wheels down, crush, broken beams, what it struck and its own step time.
    FString Describe() const;

protected:
    virtual void Tick(float DeltaSeconds) override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;

private:
    bool MakeCore(const FString& Kind, const FVector& Ground, double YawDeg, FString& Why);
    void BuildMesh();
    void Draw();

    // The world lives as long as the vehicles in it: World before Core, so Core goes first.
    TSharedPtr<dc::physics::DebrisWorld> World;
    std::unique_ptr<dc::softbody::Vehicle> Core;
    dc::softbody::VehicleControls Controls;
    std::vector<Eigen::Vector3f> Nodes;  // world metres, this frame (scratch)
    // The hull's mesh sections: paint, glass, dark trim, lamps, and the inside of every panel. Their panels (by index
    // in the spec) and the buffers kept between frames.
    struct FSection {
        TArray<int32> Panels;
        TArray<FVector> Verts, Normals;
        TArray<int32> Tris;
    };
    TArray<FSection> Sections;
    FVector SeatLocal = FVector::ZeroVector;  // m, from the frame's origin as built
    double Delivered = 0, Hardest = 0;        // N s handed to structure, all told, and the most in one frame
    int32 StruckFrames = 0;
    double TopKmh = 0, LastMs = 0, PeakMs = 0;
    TWeakObjectPtr<ADestructBuilding> TargetBuilding;
    int32 TargetMember = INDEX_NONE;

    UPROPERTY()
    TObjectPtr<USceneComponent> Root;
    UPROPERTY()
    TObjectPtr<UProceduralMeshComponent> Hull;
    UPROPERTY()
    TObjectPtr<UBoxComponent> Bump;  // blocks the player on foot (Jolt keeps the player's capsule out of its contacts)
    UPROPERTY()
    TArray<TObjectPtr<UStaticMeshComponent>> Wheels;
    UPROPERTY()
    TObjectPtr<UStaticMesh> WheelMesh;
    UPROPERTY()
    TObjectPtr<UMaterialInterface> BaseMaterial;
};
