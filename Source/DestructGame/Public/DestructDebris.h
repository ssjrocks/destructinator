// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The world's falling debris: rigid bodies in Jolt (dc::physics::DebrisWorld), drawn as instances of one
// mesh (decision of 2026-12-19, docs/spikes/debris.md). Buildings add their members and slabs as solids the
// debris lands on, and move or remove them as the structure moves or fails.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Tasks/Task.h"

#include "DestructDebris.generated.h"

class ADestructBuilding;
class UInstancedStaticMeshComponent;
class UMaterialInterface;
class UStaticMesh;
namespace dc::physics {
class DebrisWorld;
struct FrozenBox;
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

    // A falling box: World's scale is its size in metres along its own axes (the 1 m unit, scaled).
    // Look: the kit's instance data (FKitLook, DestructKit.h); the first five (base colour RGB, metallic, roughness) are
    // enough. SpinRadS: angular velocity, rad/s, in world axes. Shape: the kit mesh it is drawn as (EKitMesh; the box
    // is still what collides). Returns its slot, or INDEX_NONE.
    int32 AddPiece(const FTransform& World, double MassKg, const FVector& VelocityCmS, TArrayView<const float> Look,
                   const FVector& SpinRadS = FVector::ZeroVector, int32 Shape = 0);
    // AddPiece at the end of this frame, in this actor's tick: AddPiece now waits for the step running alongside the
    // buildings' (StepsAlongside), this doesn't. For debris that may as well fall a frame later: a facade's glass and
    // cladding, which Describe counts apart from the frames' debris.
    // LifeS > 0: glass, which shatters into fragments too small to keep at the first thing it hits: it goes as soon as
    // its velocity shows a hit (more than free fall changes it), or LifeS after it is added at the latest.
    void AddPieceLater(const FTransform& World, double MassKg, const FVector& VelocityCmS, TArrayView<const float> Look,
                       const FVector& SpinRadS, int32 Shape, float LifeS = 0.f);
    // Each AddPiece numbers its piece: a slot's serial tells it from a later piece put in the same slot.
    uint32 PieceSerial(int32 Slot) const { return Serials.IsValidIndex(Slot) ? Serials[Slot] : 0; }
    // Takes away the piece AddPiece put in Slot with that serial; false if it's gone (or the slot holds another).
    bool RemovePiece(int32 Slot, uint32 Serial);
    bool HasPiece(int32 Slot, uint32 Serial) const;

    // The ground the debris (and the vehicles in its world) lands on. The test block's is one 2 km slab with its top
    // at z = 0. SetGround puts these boxes in its place (World as for AddPiece), with a slab 20 km across under them
    // whose top is at FloorZ (cm), to catch what gets past them; the basin's hole (ADestructWater) is made so.
    void SetGround(TArrayView<const FTransform> Boxes, double FloorZ);
    // On a city map (ADestructCity) the ground is the city's own streets, terrain and kerbs, as mesh solids by 250 m
    // tile (ADestructCity::CoverDebrisGround), put in round At (cm) out to RadiusCm where they aren't yet, over a slab
    // 100 m down to catch what gets past them. The tick does it round the player and each vehicle as they move.
    // No-op elsewhere.
    void CoverGround(const FVector& At, double RadiusCm);
    // An explosion of KgTnt of TNT at a world location (cm): pieces in reach are thrown (DestructCore's
    // DebrisWorld::applyBlast), except the slots in Skip. Returns how many moved.
    int32 ApplyBlast(const FVector& WorldLocation, double KgTnt, TArray<uint32> Skip = {});
    FString DescribeAwake(int32 N) const;  // up to N awake pieces, one per line (diagnostics)
    // The pieces whose centre is under world height ZCm: how many, their mass, and up to N of them (where, how big).
    FString DescribeBelow(double ZCm, int32 N) const;
    FString DescribeSolid(int32 Id) const;  // the pieces touching a solid (diagnostics)
    FString DescribeFar(const FVector& Centre, double RadiusM, int32 N) const;  // pieces far from Centre (cm)
    // Pieces within RadiusM across the ground from Centre (cm): how many, their mass and its centre (cm).
    int32 MassNear(const FVector& Centre, double RadiusM, double& Kg, FVector& MassCentre) const;
    void Clear();  // removes every piece

    // Boxes the debris lands on and is pushed by: World as for AddPiece. INDEX_NONE when full. An owner gets
    // what debris puts on the box (ADestructBuilding::SetDebrisLoads), with this tag.
    int32 AddSolid(const FTransform& World, ADestructBuilding* Owner = nullptr, int32 Tag = 0);
    void MoveSolid(int32 Id, const FTransform& World);
    // A ball that pushes debris aside (a wrecking ball), centre and radius in cm; moved with MoveSolid.
    int32 AddBallSolid(const FVector& Centre, double RadiusCm);
    // A fixed triangle mesh the debris lands on (a city's streets and buildings, ADestructCity): world positions (cm)
    // and three indices a triangle, each solid on the side (b - a) x (c - a) points to (DebrisWorld::addMeshSolid;
    // neighbours should share their edges' vertices). INDEX_NONE if it couldn't be made.
    int32 AddMeshSolid(const TArray<FVector>& World, const TArray<int32>& Triangles);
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
    // (Whoever holds it steps with it: while anyone else holds it, the world steps in this actor's tick.)
    TSharedPtr<dc::physics::DebrisWorld> SharedWorld() {
        W();
        return Sim;
    }
    // The world steps on a worker thread from the end of one frame into the next, alongside the buildings' own
    // steps (dc.Debris.Async). Every use of it waits for that step first, here; the step's results (loads on the
    // buildings, the pieces' poses) are handed out then. A building waits right after its own steps, when it
    // first moves a solid or adds a piece.
    void Join() const;
    // Whether this frame's step goes to a worker: the debris drawn next frame is then where it is at the end of
    // this frame's step, so buildings draw what they move this frame next frame, with it.
    bool StepsAlongside() const;
    void Optimize();  // after adding many solids at once

    int32 NumPieces() const;
    int32 NumActive() const;
    double LastStepMs() const;
    FString Describe() const;  // counts, height range and top speed, for logs

    // The oldest pieces go beyond this.
    int32 MaxPieces = 20000;

protected:
    virtual void Tick(float DeltaSeconds) override;
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;
    virtual void BeginDestroy() override;

private:
    void FinishStep();         // after a step on a worker: loads out, redraw, the slow-step log
    UE::Tasks::FTask Pending;  // the step in flight
    int32 AsyncSteps = 0;      // what it did (written by the worker, read after the wait)
    double AsyncMs = 0, WaitedMs = 0;
    dc::physics::DebrisWorld& W();
    void Redraw();
    void DispatchLoads();
    void SyncPlayer();
    // Blows and the air that debris drags along, for the effects (ADestructEffects: dust and rubble): each moving
    // piece's drawn position and velocity over the last two redraws, its mass and look.
    void ReportMotion();
    struct FMotion {
        FVector3f P = FVector3f::ZeroVector, V = FVector3f::ZeroVector;  // cm, cm/s
        uint32 Seen = 0;  // the redraw it was last drawn moving in
        bool bV = false;  // V is from two redraws in a row
    };
    TArray<FMotion> Motion;     // per slot
    TArray<float> SlotMass;     // kg, per slot
    TArray<FColor> SlotColour;  // per slot: RGB, and A 255 for brittle material (concrete, brick), 0 for steel
    uint32 Redraws = 0;
    int32 AdvancedSteps = 0;  // the steps the world took before this redraw

    struct FOwner {
        TWeakObjectPtr<ADestructBuilding> Building;
        int32 Tag = 0;
    };
    TArray<FOwner> SolidOwner;  // per solid
    TArray<TWeakObjectPtr<ADestructBuilding>> Loaded;  // given loads by the last step
    TMap<TWeakObjectPtr<ADestructBuilding>, TArray<FDebrisLoad>> ByOwner;
    // Frozen debris as rubble for the buildings that have broken (ADestructBuilding::SetRubble), after each step.
    void DispatchRubble();
    int32 PlayerSolid = INDEX_NONE;
    FVector PlayerAt = FVector::ZeroVector;
    TArray<uint32> Serials;  // per slot, the serial of its last AddPiece
    uint32 NextSerial = 0;

    // Ground (SetGround, CoverGround).
    int32 FlatGround = INDEX_NONE;   // the test block's slab while it's there
    TArray<int32> GroundSolids;      // SetGround's boxes and its floor
    bool bCityGround = false;
    TMap<TWeakObjectPtr<AActor>, FVector> Followed;  // where the tick last covered the ground round each
    void FollowGround();
    int32 AddGround(const FTransform& World);  // a box of ground: its solid, or INDEX_NONE when full

    // Shared pointer: it destroys the world with its full type known, wherever the last reference goes.
    TSharedPtr<dc::physics::DebrisWorld> Sim;
    TArray<FVector3f> SlotSize;  // metres, per slot
    TArray<uint32> Order;        // slots, oldest first from OrderHead
    int32 OrderHead = 0;
    TArray<int32> Changed;       // slots to redraw outside the simulation's own list (added, removed)

    // Each piece is drawn as an instance of its shape's mesh (Shapes[0], Pieces, the plain box).
    TArray<uint8> SlotShape;  // per slot
    TArray<int32> SlotInst;   // per slot: its instance in Shapes[SlotShape], INDEX_NONE when it has none
    struct FLaterPiece {
        FTransform World;
        double MassKg;
        FVector Velocity, Spin;
        TArray<float, TInlineAllocator<10>> Look;
        int32 Shape;
        float LifeS;
    };
    struct FExpiry {
        double Time;
        int32 Slot;
        uint32 Serial;
        FVector3f LastV = FVector3f::ZeroVector;  // m/s (core axes) when last seen
        bool bSeen = false;
    };
    int32 GlassHit = 0, GlassTimed = 0;  // glass gone at a hit, and at its time
    TArray<FExpiry> Expiring;  // pieces with a lifetime, by slot and serial (a slot may be reused meanwhile)
    TArray<uint32> SlotSerial; // per slot: AddPiece calls that used it
    TArray<FLaterPiece> Later;  // AddPieceLater's, added in Tick
    TArray<uint8> SlotLater;    // per slot: 1 if AddPieceLater's (a facade's: Describe counts them apart)
    bool bAddingLater = false;
    struct FShapeInstances {
        TArray<int32> Slot;  // per instance: the slot it draws, INDEX_NONE when free
        TArray<int32> Free;
    };
    TArray<FShapeInstances> ShapeInstances;
    UInstancedStaticMeshComponent* ShapeComponent(int32 Shape);
    void ReleaseInstance(int32 Slot);

    UPROPERTY()
    TObjectPtr<UInstancedStaticMeshComponent> Pieces;
    UPROPERTY()
    TArray<TObjectPtr<UInstancedStaticMeshComponent>> Shapes;
    UPROPERTY()
    TObjectPtr<UStaticMesh> Cube;
};
