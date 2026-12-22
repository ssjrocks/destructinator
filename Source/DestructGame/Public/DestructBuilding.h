// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// A building whose frame is simulated by DestructCore's dynamic solver and drawn from it every frame:
// members as instanced plates (an I-beam is a web and two flanges), floor slabs as instanced boxes on
// their beams. A slab whose supports have gone breaks into rigid-body (Chaos) pieces.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"

#include <vector>

#include "DestructBuilding.generated.h"

class UBoxComponent;
class UInstancedStaticMeshComponent;
class UMaterialInterface;
class UStaticMesh;

namespace dc::physics {
struct FrozenBox;
}  // namespace dc::physics
namespace dc::structure {
class DynamicFrame;
struct DynamicEvent;
struct Tower;
struct Walkup;
}  // namespace dc::structure

UENUM(BlueprintType)
enum class EDestructMaterial : uint8 { Steel, Concrete, Masonry, Timber };

// The structural system DestructCore designs for the building.
UENUM(BlueprintType)
enum class EDestructSystem : uint8 {
    SteelFrame,     // box columns and I-beams, composite slabs (1930s-1980s office towers)
    ConcreteFrame,  // reinforced-concrete columns and beams cast with the slabs (modern mid-rise)
    BrickWalkup,    // load-bearing brick walls and timber joist floors (New York walk-ups of about 1900)
};

UCLASS()
class DESTRUCTGAME_API ADestructBuilding : public AActor {
    GENERATED_BODY()

public:
    ADestructBuilding();

    // The building to design (DestructCore's designers). A walk-up is a 25 x 60 ft lot of Floors storeys: the
    // bays, span and storey height are for the towers.
    UPROPERTY(EditAnywhere, Category = "Building")
    EDestructSystem System = EDestructSystem::SteelFrame;
    UPROPERTY(EditAnywhere, Category = "Building", meta = (ClampMin = 1, ClampMax = 20))
    int32 BaysX = 4;
    UPROPERTY(EditAnywhere, Category = "Building", meta = (ClampMin = 1, ClampMax = 20))
    int32 BaysY = 4;
    UPROPERTY(EditAnywhere, Category = "Building", meta = (ClampMin = 1, ClampMax = 120))
    int32 Floors = 10;
    UPROPERTY(EditAnywhere, Category = "Building", meta = (ClampMin = 4, ClampMax = 15, Units = "m"))
    float Span = 9.f;
    UPROPERTY(EditAnywhere, Category = "Building", meta = (ClampMin = 3, ClampMax = 6, Units = "m"))
    float StoreyHeight = 4.f;

    // Simulated time per frame is capped here: if the solver can't keep up, the building runs slow
    // rather than taking ever longer frames.
    UPROPERTY(EditAnywhere, Category = "Simulation", meta = (Units = "s"))
    float MaxSimPerFrame = 1.f / 30.f;
    UPROPERTY(EditAnywhere, Category = "Simulation")
    bool bSimulate = true;

    UPROPERTY(VisibleAnywhere, Category = "Building")
    TObjectPtr<UInstancedStaticMeshComponent> Members;
    UPROPERTY(VisibleAnywhere, Category = "Building")
    TObjectPtr<UInstancedStaticMeshComponent> Slabs;

    // --- Used by tools, the HUD and test scripts -------------------------------------------------
    // The member a hit on this building landed on, or INDEX_NONE.
    int32 MemberFromHit(const FHitResult& Hit) const;
    // A hit on the solid the debris world holds for one of its instances (ADestructDebris::TraceStructure's tag),
    // as if traced against its mesh: component and instance filled in.
    FHitResult HitFromSolid(int32 Tag, const FVector& Start, const FVector& End, const FVector& Point, const FVector& Normal) const;
    int32 NumMembers() const;
    bool IsMemberGone(int32 Member) const;
    // Share of the member's section left (1 intact), and its full section area (m^2).
    double MemberRemaining(int32 Member) const;
    double MemberArea(int32 Member) const;
    double MemberDepth(int32 Member) const;  // m
    double MemberWidth(int32 Member) const;  // m
    EDestructMaterial MemberMaterial(int32 Member) const;
    // Take section away (tools); at zero the member is gone.
    void SetMemberRemaining(int32 Member, double Remaining);
    // A blow at a world location (N s, Unreal axes) on the nearest node.
    void ApplyImpulse(const FVector& WorldLocation, const FVector& Impulse);
    // Column (i, j) of storey s (0 = ground storey), or INDEX_NONE. In a walk-up: wall i (0 front, 1 right, 2 rear,
    // 3 left), pier or strip j.
    int32 Column(int32 I, int32 J, int32 Storey) const;
    FVector MemberCentre(int32 Member) const;  // world, cm
    // Inspect text: what the member is and what it's carrying.
    FString DescribeMember(int32 Member) const;
    void SetShowUtilisation(bool bShow);
    bool IsAtRest() const;
    double TotalMassTonnes() const;

    double LastSimMs = 0;
    // Diagnostics (DC_TRACE_AFTER=T: the fastest node T s into the frame's simulation, logged every step for 3 s).
    int32 TraceNode = INDEX_NONE;
    bool bTraceDone = false;
    bool bTraceShown = false;
    double TraceStart = -1;  // frame time the trace began
    // The frame's node wakes (as in DescribeMotion's report) at the last DescribeMotion, which reports the change.
    mutable uint64 LastWakes[15] = {};
    mutable TArray<uint32> LastTally;      // each node's wake count at the last report
    mutable TArray<FVector> LastReportPos; // and where it was then (solver coordinates, m)
    int32 SlabsBroken = 0;  // this tick, and the time it took
    double BreakMs = 0;
    int32 LastSteps = 0;
    int32 EventCount = 0;
    uint64 LoggedMassWakes = 0;

    // Debris spike (docs/spikes/debris.md): removes this building's debris, then drops N steel pieces
    // (1.5 x 0.3 x 0.3 m, 100 kg) as a ten-layer block centred over Where (world cm), through the game's own
    // debris path. N = 0 only clears.
    void DropTestDebris(int32 N, const FVector& Where);
    // What debris put on this building's members and slabs over the last debris step of Seconds: the mass
    // resting there is carried by their nodes until the next call; blows strike now.
    void SetDebrisLoads(TArrayView<const struct FDebrisLoad> Loads, double Seconds);
    // Frozen debris the frame's nodes may rest on (debris-world boxes, world metres): those frozen since the last
    // call and those gone, or with bAll every frozen piece. Only a frame that has broken takes rubble (a standing
    // one rests on its supports): WantsRubble; the first call gives it all there is (HasRubble then).
    bool WantsRubble() const { return EventCount > 0; }
    bool HasRubble() const { return bRubble; }
    void SetRubble(const std::vector<dc::physics::FrozenBox>& Frozen, const std::vector<uint32>& Gone, bool bAll);
    FString DescribeMotion() const;  // fastest node, top, debris load: for logs

protected:
    virtual void OnConstruction(const FTransform& Transform) override;
    virtual void BeginPlay() override;
    virtual void Tick(float DeltaSeconds) override;

private:
    void Design();
    void CreateInstances();
    void SyncInstances(bool bAll);
    void TraceStep();
    void MemberTransforms(int32 Member, TArray<FTransform, TInlineAllocator<4>>& Out) const;
    // The member's drawn ends (component space, cm): an upright piece of wall stops at the bands across it.
    void DrawnEnds(int32 Member, FVector& A, FVector& B) const;
    bool SlabTransform(int32 Panel, FTransform& Out) const;
    void BreakSlab(int32 Panel);
    FVector NodeLocal(uint32 Node) const;  // component space, cm
    FVector NodeVelocity(uint32 Node) const;  // component space, cm/s
    void UpdateColours();
    void SpawnMemberDebris(int32 Member, const dc::structure::DynamicEvent& Ev);
    void SpawnDebris(const FTransform& World, double MassKg, const FVector& Velocity, EDestructMaterial Material,
                     const FVector& Spin = FVector::ZeroVector);
    int32 LevelOf(double Z) const;  // floor level at height Z (m): 0 the ground

    // Shared pointers: they destroy the solver with its full type known, wherever the last one goes.
    TSharedPtr<dc::structure::Tower> Tower;          // one of these two
    TSharedPtr<dc::structure::Walkup> WalkupDesign;
    TSharedPtr<dc::structure::DynamicFrame> Frame;
    FVector Centre = FVector::ZeroVector;  // core coordinates of the building's centre, m

    TArray<int32> MemberFirst;     // first instance of each member
    TArray<uint8> MemberCount;     // its instance count (I: 3 plates, box and rectangle: 1, joists: one each)
    TArray<int32> InstanceMember;  // instance -> member
    // A steel member folded by the wrecking ball is drawn in two pieces, bent at the fold: its second piece's
    // instances, added at the end when it first folds (INDEX_NONE until then).
    TArray<int32> FoldFirst;
    int32 InstanceOf(int32 Member, int32 K) const {
        return K < MemberCount[Member] ? MemberFirst[Member] + K : FoldFirst[Member] + K - MemberCount[Member];
    }
    int32 DrawnCount(int32 Member) const { return MemberCount[Member] * (FoldFirst[Member] == INDEX_NONE ? 1 : 2); }
    TArray<FVector3f> SyncedEnds;  // per member, both ends' positions at the last instance update
    TArray<uint8> MemberHidden;
    TArray<uint8> SlabShown;
    // Per model node: the widest column there, m (0 without one). A beam's concrete or steel inside that width
    // belongs to the column, and a slab breaks at the column's faces: debris is cut to the clear size.
    TArray<float> JointWidth;
    // Per model node: the deepest band of wall lying across it, m. Upright wall is drawn between the bands.
    TArray<float> BandDepth;
    TArray<FVector3f> SlabSynced;  // slab centre at the last instance update
    // When the debris world steps on a worker (ADestructDebris::StepsAlongside), the debris drawn in a frame is
    // where the last frame's step left it: members and slabs are drawn a frame late too, with it. Their solids in
    // the debris world move at once (the step at the end of this frame takes them there).
    void DrawMember(int32 Instance, const FTransform& T);
    void DrawSlab(int32 Panel, const FTransform& T);
    void DrawLate();  // last frame's moves
    bool bDrawLate = false;
    // Rubble (SetRubble): taken since the first call, from within this region of the frame's space (as built,
    // grown by its height: what falls lands within it).
    bool bRubble = false;
    FVector RubbleLo = FVector::ZeroVector, RubbleHi = FVector::ZeroVector;
    TArray<TPair<int32, FTransform>> LateMembers, LateSlabs;
    // Collision for the player. The meshes have none: an instance's collision body moves with it, and in the
    // 30-storey drop moving 10 000 of them took 13-21 ms a frame. Boxes stand in for the members and slabs near
    // the player instead (what the player walks on and bumps into); what the player aims at is traced in the
    // debris world, which holds every one of them.
    void UpdatePlayerCollision();
    UPROPERTY()
    TArray<TObjectPtr<UBoxComponent>> NearBoxes;
    TArray<int32> NearBoxTag;          // the instance a box stands for (slab P: -1 - P), MIN_int32 when free
    TArray<FTransform> NearBoxPlaced;  // where it was last put
    TMap<int32, int32> NearBoxOf;      // tag to box
    bool bShowUtilisation = false;
    bool bColoursDirty = true;
    double ColourTimer = 0;
    // Members' and slabs' boxes in the debris world (what falling pieces land on), per instance.
    class ADestructDebris* Debris() const;
    void RemoveSolids();
    TArray<int32> InstanceSolid;
    TArray<int32> SlabSolid;
    TArray<uint32> DebrisNodes;  // nodes carrying debris as added mass
    double DebrisMass = 0;       // kg, all of it

    UPROPERTY()
    TObjectPtr<UStaticMesh> Cube;
    UPROPERTY()
    TObjectPtr<UMaterialInterface> StructureMaterial;
};
