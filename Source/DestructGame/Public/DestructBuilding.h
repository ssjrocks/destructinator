// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// A building whose frame is simulated by DestructCore's dynamic solver and drawn from it every frame:
// members as instanced plates (an I-beam is a web and two flanges), floor slabs as instanced boxes on
// their beams. A slab whose supports have gone breaks into rigid-body (Chaos) pieces.
#pragma once

#include "CoreMinimal.h"
#include "DestructKit.h"
#include "GameFramework/Actor.h"

#include <vector>

#include "DestructBuilding.generated.h"

class UBoxComponent;
class UInstancedStaticMeshComponent;
class UMaterialInterface;
class UStaticMesh;
struct FDestructFacade;
struct FDestructFacadeLayout;
struct FBuildingFront;
namespace DestructFront {
struct FNear;
}

namespace dc::physics {
struct FrozenBox;
}  // namespace dc::physics
namespace dc::structure {
class DynamicFrame;
struct DynamicSettings;
struct DynamicEvent;
struct Tower;
struct Walkup;
struct Block;
struct ArchetypeBuilding;
}  // namespace dc::structure
namespace dc::map {
struct BuildingRecord;
}  // namespace dc::map

UENUM(BlueprintType)
enum class EDestructMaterial : uint8 { Steel, Concrete, Masonry, Timber };

// The structural system DestructCore designs for the building.
UENUM(BlueprintType)
enum class EDestructSystem : uint8 {
    SteelFrame,     // box columns and I-beams, composite slabs (1930s-1980s office towers)
    ConcreteFrame,  // reinforced-concrete columns and beams cast with the slabs (modern mid-rise)
    BrickWalkup,    // load-bearing brick walls and timber joist floors (New York walk-ups of about 1900)
    ConcreteBlock,  // concrete cross walls and flat slabs: a long block of flats (Europe, 1960s-80s)
};

// The facade drawn on the frame (DestructFacade.cpp, docs/kit.md).
UENUM(BlueprintType)
enum class EDestructFacade : uint8 {
    Auto,              // the system's own era (below)
    None,              // the bare frame
    Tenement1900,      // walk-up: sash windows with brownstone sills and lintels, a shopfront, a pressed-metal cornice
    Masonry1930s,      // steel tower of 20 storeys or more: limestone piers, brick spandrels, steel windows, granite base
    CurtainWall1960s,  // lower steel tower: bronze mullions, vision and spandrel glass
    GlassModern,       // concrete tower: slab-edge bands and floor-to-ceiling glass
    Precast1970s,      // block of flats: precast panels, aluminium windows
    // City maps' too (DestructFront.h says which building gets which):
    Postwar1950s,  // white, buff or red brick, or precast concrete, with aluminium windows
    Sheeting,      // a shed: sheeting over a dwarf wall, a strip of windows under the eaves
};

UCLASS()
class DESTRUCTGAME_API ADestructBuilding : public AActor {
    GENERATED_BODY()
    friend class ADestructEffects;  // reads the frame's nodes for the dust of its blows (DestructDust.cpp)

public:
    ADestructBuilding();

    // The building to design (DestructCore's designers). A walk-up is a 25 x 60 ft lot of Floors storeys; a block
    // of flats is BaysX bays of 6 m between its cross walls, 12 m deep, of Floors 2.8 m storeys: the span, BaysY and
    // storey height are for the towers.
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
    UPROPERTY(EditAnywhere, Category = "Building")
    EDestructFacade Facade = EDestructFacade::Auto;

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
    UPROPERTY(VisibleAnywhere, Category = "Building")
    TObjectPtr<UInstancedStaticMeshComponent> NotchParts;  // what is beyond and in each notch (MarkDamage)
    // The facade's parts, one component for each kit mesh it uses (FDestructFacade::kMeshes).
    UPROPERTY(VisibleAnywhere, Category = "Building")
    TArray<TObjectPtr<UInstancedStaticMeshComponent>> FacadeParts;
    EDestructFacade FacadeStyle() const;  // Facade, with Auto resolved
    int32 NumFacadeParts() const;         // standing (tests)
    FString DescribeFacade() const;       // its style, and its panels whole, without glass and gone (tests)

    // --- Used by tools, the HUD and test scripts -------------------------------------------------
    // The member a hit on this building landed on, or INDEX_NONE.
    int32 MemberFromHit(const FHitResult& Hit) const;
    // The slab panel a hit landed on (a strip round a hole blown in it counts as the panel), or INDEX_NONE.
    int32 SlabFromHit(const FHitResult& Hit) const;
    EDestructMaterial SlabMaterial() const;
    double SlabThickness() const;  // m
    // C4 (ChargeKg) against slab panel Panel at a world location (cm), breaching RadiusM: a square hole as large as the
    // round breach goes through the slab, its concrete thrown out as fragments (as FlushCuts' breach; their debris
    // slots go to Fragments), and the panel is drawn as the strips round it. A breach smaller than the slab's
    // thickness only craters it. A panel with more than 40 % of it gone no longer spans and falls. Returns whether
    // the charge holed the slab.
    bool BreachSlab(int32 Panel, const FVector& WorldAt, double RadiusM, double ChargeKg, TArray<uint32>* Fragments);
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
    bool MemberIsWall(int32 Member) const;
    // The thickest plate a cutting torch meets in it (m): an I-section's web or flange, a box's wall; a solid
    // section's smaller side.
    double MemberPlate(int32 Member) const;
    EDestructMaterial MemberMaterial(int32 Member) const;
    // Take section away (tools); at zero the member is gone.
    void SetMemberRemaining(int32 Member, double Remaining);
    // Where a tool or charge takes the section away (a world point and the face it works from, Unreal axes): the
    // member is drawn with a notch there, cut in from that face as deep as the share of the section gone, WidthCm
    // along the member. The first call places it; later ones only widen it.
    void MarkDamage(int32 Member, const FVector& WorldPoint, const FVector& WorldNormal, float WidthCm);
    // A blow at a world location (N s, Unreal axes) on the nearest node.
    void ApplyImpulse(const FVector& WorldLocation, const FVector& Impulse);
    // An explosion of KgTnt of TNT at a world location (cm): every member and slab in reach takes the blast's impulse
    // on the area it shows to it (DestructCore's Physics/Blast.h). Returns the impulse given, N s.
    double ApplyBlast(const FVector& WorldLocation, double KgTnt);
    // Members whose surface is within RadiusM of a world location, with that distance (m).
    void MembersNear(const FVector& WorldLocation, double RadiusM, TArray<TPair<int32, double>>& Out) const;
    // Members cut through since the last tick become debris now, not at the next tick. Brickwork and concrete
    // within BreachM of BreachAt (cm), where ChargeKg of C4 went off against it, come away as fragments of about
    // 25 cm, thrown out from the charge (DestructCore's Physics/Blast.h, breachFragmentSpeed); their debris slots go
    // to Fragments.
    void FlushCuts(const FVector& BreachAt = FVector::ZeroVector, double BreachM = 0, double ChargeKg = 0,
                   TArray<uint32>* Fragments = nullptr);
    double MemberDensity(int32 Member) const;  // kg/m^3 of its material
    static FLinearColor MaterialColour(EDestructMaterial Material);  // as drawn
    double MemberLength(int32 Member) const;   // m
    // Column (i, j) of storey s (0 = ground storey), or INDEX_NONE. In a walk-up: wall i (0 front, 1 right, 2 rear,
    // 3 left), pier or strip j.
    int32 Column(int32 I, int32 J, int32 Storey) const;
    // The beam of a tower from grid point (i, j) at floor `Level` (1: the first above the ground) to (i + 1, j), or with
    // bAlongJ to (i, j + 1), or INDEX_NONE.
    int32 Beam(int32 I, int32 J, int32 Level, bool bAlongJ) const;
    FVector MemberCentre(int32 Member) const;  // world, cm
    // A member's ends (world, cm) and its section's local y axis (world, unit; MemberDepth is along it): for the heat a
    // fire sends it (fuel and fire streams). False if there is no such member.
    bool MemberEnds(int32 Member, FVector& A, FVector& B, FVector& LocalY) const;
    // For the fire (DestructFire.h): the frame, and points of its model (m, the core's axes) in the world (cm).
    dc::structure::DynamicFrame* FireFrame() const { return Frame.Get(); }
    FVector ModelToWorld(const FVector& ModelM) const;
    FVector WorldToModel(const FVector& WorldCm) const;
    // Inspect text: what the member is and what it's carrying.
    FString DescribeMember(int32 Member) const;

    // City maps: makes this building the archetype structure of a map record (DestructCore's ArchetypeDesigner: the
    // structural system of its era and use, fitted to its footprint and sized by load), in place of System and the
    // sizes above. Spawn the actor deferred, call this, then FinishSpawning(ArchetypeTransform()). It designs at
    // once, which takes from milliseconds (a walk-up) to tens of seconds (a supertall). Returns false, with the
    // reason logged, if the building couldn't be designed.
    bool SetBuildingRecord(const dc::map::BuildingRecord& Record);
    // The same with a design made elsewhere (the city designs on worker threads, docs/maps.md), and optionally its
    // frame already set up by PrepareFrame, which BeginPlay then takes as it is.
    // LaidOut: its facade, from PrepareFacade (else it is laid out as the building spawns).
    bool SetArchetypeDesign(TSharedPtr<dc::structure::ArchetypeBuilding> Design,
                            TSharedPtr<dc::structure::DynamicFrame> Prepared = nullptr,
                            TSharedPtr<FDestructFacadeLayout> LaidOut = nullptr);
    // The frame BeginPlay makes of a design (its static equilibrium, then 0.2 s settled), on any thread: the slow part
    // of spawning one (a brick building's stiff walls take the 0.2 s in small steps, 80-130 ms).
    static TSharedPtr<dc::structure::DynamicFrame> PrepareFrame(const dc::structure::ArchetypeBuilding& Design);
    // The design's facade (DestructFacade.cpp), laid out on that frame, on any thread. Near: the buildings that stand
    // round it, which block its windows.
    static TSharedPtr<FDestructFacadeLayout> PrepareFacade(const dc::structure::ArchetypeBuilding& Design,
                                                           const dc::structure::DynamicFrame& Prepared,
                                                           const TArray<DestructFront::FNear>& Near);
    // Where the design stands: its grid's corner in map metres as DcConvert's ToUE takes them (x east, y north, the
    // record's groundZ), turned by the grid's yaw. Identity without a record.
    FTransform ArchetypeTransform() const;
    // The archetype design's one-line summary (system, grid, code, utilisation), or empty.
    FString ArchetypeSummary() const;
    // Script commands (DestructGameMode): "archetype X Y W D FLOORS HEIGHT YEAR CLASS [YAW]" builds one from the
    // record of a W x D m rectangle with a corner at map point (X, Y) m, turned YAW degrees counter-clockwise;
    // "archetypeinfo" logs each one's design and state. False for other commands.
    static bool RunCommand(UWorld* World, const TArray<FString>& Args);

    void SetShowUtilisation(bool bShow);
    bool IsAtRest() const;
    double TotalMassTonnes() const;
    // The frame's mass still standing or lying in it (kg) and its centre (world, cm).
    double FrameMassCentre(FVector& WorldCentre) const;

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
    void DropTestDebris(int32 N, const FVector& Where, double PieceKg = 100.0);
    // What debris put on this building's members and slabs over the last debris step of Seconds: the mass
    // resting there is carried by their nodes until the next call; blows strike now.
    void SetDebrisLoads(TArrayView<const struct FDebrisLoad> Loads, double Seconds);
    // Frozen debris the frame's nodes may rest on (debris-world boxes, world metres): those frozen since the last
    // call and those gone, or with bAll every frozen piece. Only a frame that has broken takes rubble (a standing
    // one rests on its supports): WantsRubble; the first call gives it all there is (HasRubble then).
    bool WantsRubble() const { return EventCount > 0; }
    bool HasRubble() const { return bRubble; }
    void SetRubble(const std::vector<dc::physics::FrozenBox>& Frozen, const std::vector<uint32>& Gone, bool bAll);
    FString DescribeSlabs() const;   // how many stand, how many sag and how far, and that they are drawn so: for logs
    FString DescribeMotion() const;  // fastest node, top, debris load: for logs

protected:
    virtual void OnConstruction(const FTransform& Transform) override;
    virtual void BeginPlay() override;
    virtual void Tick(float DeltaSeconds) override;
    // Destroyed (a city building going back to massing): its boxes leave the debris world with it.
    virtual void EndPlay(const EEndPlayReason::Type Reason) override;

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
    int32 SpawnDebris(const FTransform& World, double MassKg, const FVector& Velocity, EDestructMaterial Material,
                      const FVector& Spin = FVector::ZeroVector);
    // A piece drawn as one of the kit's meshes (DestructKit.h); World is still its box, which is what collides.
    int32 SpawnDebris(const FTransform& World, double MassKg, const FVector& Velocity, const FKitLook& Look, EKitMesh Shape,
                      const FVector& Spin = FVector::ZeroVector);
    // The same at the end of the frame (ADestructDebris::AddPieceLater): no wait for the debris step.
    void SpawnDebrisLater(const FTransform& World, double MassKg, const FVector& Velocity, const FKitLook& Look, EKitMesh Shape,
                          const FVector& Spin, float LifeS = 0.f);
    int32 HandleEvents();  // spawns debris for the members gone; returns how many
    // Splits a piece of a member (component space, its own scale in m) that the breach reaches into fragments, those
    // within the breach thrown out; false if the breach doesn't reach it.
    // Cells are drawn as Shape (brickwork as a few bricks with its courses across local axis UpIdx, the rest as broken
    // chunks).
    bool SpawnBreached(const FTransform& Piece, double Kg, const FVector& Vel, EDestructMaterial Mat, int32 UpIdx = 2,
                       const FKitLook* Wall = nullptr);
    struct FBreach {
        FVector At = FVector::ZeroVector;  // component space, cm
        double RadiusCm = 0, ChargeKg = 0;
        TArray<uint32>* Fragments = nullptr;
    } Breach;
    int32 LevelOf(double Z) const;  // floor level at height Z (m): 0 the ground

    // Shared pointers: they destroy the solver with its full type known, wherever the last one goes.
    TSharedPtr<dc::structure::Tower> Tower;          // one of these four
    TSharedPtr<dc::structure::Walkup> WalkupDesign;
    TSharedPtr<dc::structure::Block> BlockDesign;
    TSharedPtr<dc::structure::ArchetypeBuilding> ArchetypeDesign;  // from a map record: kept through Design()
    TSharedPtr<dc::structure::DynamicFrame> Frame;
    TSharedPtr<dc::structure::DynamicFrame> PreparedFrame;  // SetArchetypeDesign's, until BeginPlay
    TSharedPtr<FDestructFacadeLayout> PreparedFacade;       // the same
    TSharedPtr<FBuildingFront> Front;                       // an archetype building's look, from its record
    static dc::structure::DynamicSettings FrameSettings();
    static void Settle(dc::structure::DynamicFrame& F);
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
    TArray<FVector2f> BandDepth;  // per node: the deepest band there running along X, and along Y (m)
    TArray<FVector3f> SlabSynced;  // slab centre at the last instance update
    // When the debris world steps on a worker (ADestructDebris::StepsAlongside), the debris drawn in a frame is
    // where the last frame's step left it: members and slabs are drawn a frame late too, with it. Their solids in
    // the debris world move at once (the step at the end of this frame takes them there).
    void DrawMember(int32 Instance, const FTransform& T);
    void DrawSlab(int32 Panel, const FTransform& T);
    void DrawNotchPart(int32 Instance, const FTransform& T);
    void DrawLate();  // last frame's moves
    bool bDrawLate = false;
    // Rubble (SetRubble): taken since the first call, from within this region of the frame's space (as built,
    // grown by its height: what falls lands within it).
    bool bRubble = false;
    FVector RubbleLo = FVector::ZeroVector, RubbleHi = FVector::ZeroVector;
    TArray<TPair<int32, FTransform>> LateMembers, LateSlabs, LateNotchParts;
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
    // Notches (MarkDamage), by member: where along it (0-1 of its drawn length), the worked face's direction in its
    // own axes, how wide; its pieces beyond the notch and in it are NotchParts' instances from First, two for each of
    // its drawn pieces (plates, joists). The member's own instances show the part before the notch.
    struct FNotch {
        float T = 0.5f;
        FVector3f Side = FVector3f(0, 1, 0);
        float WidthCm = 1.f;
        int32 First = INDEX_NONE;
    };
    TMap<int32, FNotch> Notches;
    TMap<int32, FTransform> NotchFull;  // a notched member's instance -> its whole box (for the player's collision)
    bool bNotchesDirty = false;
    // Draws member I's pieces X (component space) with its notch; false (nothing drawn) if it has none to show.
    bool DrawNotched(int32 I, const TArray<FTransform, TInlineAllocator<4>>& X);
    void RedrawNotches();
    // Member I's colour, metallic and roughness as its instances' custom data (5 floats); bFresh: of the material
    // freshly cut or broken open (the inside of a notch).
    void MemberLook(int32 I, bool bFresh, float* Out) const;
    bool bShowUtilisation = false;
    bool bColoursDirty = true;
    double ColourTimer = 0;
    // Members' and slabs' boxes in the debris world (what falling pieces land on), per instance.
    class ADestructDebris* Debris() const;
    void RemoveSolids();
    TArray<int32> InstanceSolid;
    TArray<int32> SlabSolid;
    // Holes blown through slab panels (BreachSlab): the hole in the panel's own axes (m from its centre), and the four
    // strips round it, drawn as Slabs instances from the panels' count on (four a panel, from First) with solids of
    // their own; the panel's own instance and solid go when it is first holed.
    // Or, without a hole, the quarters of a slab that has lost an edge and sags (DynamicFrame::panelSag), as last drawn.
    struct FSlabHole {
        FBox2D Hole = FBox2D(ForceInit);
        int32 First = INDEX_NONE;
        double Depth = 0, Speed = 0, Reach = 0;  // m, m/s, m
        uint8 FreeEdges = 0;
    };
    TMap<int32, FSlabHole> SlabHoles;
    TArray<int32> StripPanel;  // per strip instance (from the panels' count on): its panel
    TArray<int32> StripSolid;  // and its solid
    // The panel an instance of Slabs draws (a strip's panel), or INDEX_NONE.
    int32 PanelOfInstance(int32 Instance) const;
    void StripTransforms(const FTransform& Panel, const FBox2D& Hole, FTransform Out[4]) const;
    void SagTransforms(int32 Panel, const FTransform& T, const FSlabHole& Sag, FTransform Out[4]) const;
    void AddStrips(int32 Panel, const FTransform& T, FSlabHole& H);  // their instances, in place of the panel's own
    void DrawStrips(int32 Panel, const FTransform& T);
    TArray<uint32> DebrisNodes;  // nodes carrying debris as added mass
    double DebrisMass = 0;       // kg, all of it

    // The kit's look of each member's instances as built (surface and pattern frame, DestructKit.h); the colour is
    // MemberLook's.
    TArray<FKitLook> InstanceLook;
    void WriteLook(UInstancedStaticMeshComponent* C, int32 Instance, const FKitLook& Look) const;
    // Frame's look with MemberLook's colour (and its plain surface when utilisation is shown).
    static FKitLook WithColour(const FKitLook& Frame, const float* Colour);
    EKitSurface MemberSurface(int32 Member) const;
    // A map building's outer brick wall: its front's colour and surface; else null.
    const FKitLook* OuterWall(int32 Member) const;
    friend struct FDestructFacade;
    TSharedPtr<FDestructFacade> Facades;

    UPROPERTY()
    TObjectPtr<UStaticMesh> Cube;
    UPROPERTY()
    TObjectPtr<UMaterialInterface> StructureMaterial;
};
