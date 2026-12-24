// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// A building's facade (docs/kit.md): its era's windows, glass and cladding, drawn as instances of the kit's meshes
// on the frame and moving with it. The facade is laid out bay by bay and storey by storey; each panel hangs on the four
// frame nodes at the corners of its bay of a storey, and its parts follow them (bilinearly, so a racked panel leans).
//
// Glass breaks when its panel racks, stretches or warps further than its glazing takes, when the members round it go,
// or under a blast's pressure, and falls as shards; frames, mullions and cladding come away at larger distortions and
// pressures, as bars and chunks. Both are Jolt debris (ADestructDebris). The facade carries no load and adds none:
// the solver doesn't know it is there.
#pragma once

#include "CoreMinimal.h"
#include "DestructKit.h"

enum class EDestructFacade : uint8;

class ADestructBuilding;
struct FBuildingFront;
namespace dc::structure {
struct ArchetypeBuilding;
struct Block;
struct Model;
struct Tower;
struct Walkup;
}
namespace DestructFront {
struct FNear;
}

// A facade laid out: its panels, their parts and what the kit's components are filled with. It is worked out from the
// structure alone, so any thread may make it (the city's design threads do, docs/maps.md); the game thread only fills
// the components.
struct FDestructFacadeLayout {
    // The kit meshes the parts are drawn with, a component each (ADestructBuilding::FacadeParts). The last is the glass:
    // one-faced panes, seen only from outside, that cast no shadow and aren't in Lumen's or the ray tracing scene, so
    // the rooms behind keep their daylight and the player inside sees out.
    static constexpr EKitMesh kMeshes[] = {EKitMesh::Box, EKitMesh::BoxChamfer, EKitMesh::Cornice, EKitMesh::WindowFrame,
                                           EKitMesh::GlassPane};
    static constexpr int32 kNumMeshes = 5;
    static constexpr int32 kGlass = 4;

    enum class EKind : uint8 { Glass, Frame, Cladding };  // how a part breaks: glass first, the rest together
    struct FPart {
        FVector3f Lo, Hi;  // as built: m along the panel from its left anchors, out from their plane, up from its bottom
        FKitLook Look;
        float Kg = 0;
        uint8 Mesh = 0;  // in kMeshes
        EKind Kind = EKind::Cladding;
        EKitMesh Falls = EKitMesh::Box;  // the debris it breaks into
        bool bGone = false;
        int32 Instance = INDEX_NONE;
    };
    struct FPanel {
        uint32 N[4] = {0, 0, 0, 0};  // anchors: left bottom, right bottom, left top, right top
        float W0 = 1, H0 = 1;        // m, as the facade was laid out
        int32 First = 0, Count = 0;  // its parts, ordered by mesh
        // Racking (drift, of the storey's height) and reflected overpressure (kPa) at which its glass breaks, and at
        // which its frames and cladding come away.
        float GlassDrift = 0.01f, FrameDrift = 0.05f, GlassKPa = 6.f, FrameKPa = 30.f;
        float ArealKg = 15.f;  // its glass's mass per m^2 (what a blast's impulse throws)
        float Module = 1.5f;   // m: its widest pane's frame across it (a pane takes that share of the panel's twist)
        uint8 State = 0;       // 0 whole, 1 its glass gone, 2 all gone
        bool bGrid = false;    // its frames are a curtain wall's grid of mullions and transoms, bolted together
        bool bLate = false;
        FVector3f Synced[4];
    };

    // What to lay it out on: the structure, where its nodes stand now (component space, cm), and the designer's own
    // layout (one of the four).
    struct FSource {
        const dc::structure::Model& M;
        TFunctionRef<FVector(uint32)> Node;
        EDestructFacade Style;
        const dc::structure::Tower* Tower = nullptr;
        const dc::structure::Walkup* Walkup = nullptr;
        const dc::structure::Block* Block = nullptr;
        const dc::structure::ArchetypeBuilding* Archetype = nullptr;
        const FBuildingFront* Front = nullptr;                 // an archetype building's look
        const TArray<DestructFront::FNear>* Near = nullptr;    // what stands round it, which blocks its windows
    };
    void LayOut(const FSource& S);

    EDestructFacade Style = EDestructFacade(0);
    TArray<FPanel> Panels;
    TArray<FPart> Parts;
    TArray<FTransform> Placed;         // per part (component space)
    TMultiMap<int32, int32> PanelsOn;  // member -> the panels hanging on it
    TArray<FTransform> Instances[kNumMeshes];
    TArray<float> Data[kNumMeshes];    // the instances' custom data, kKitFloats each
    float Reach = 0;                   // m the cladding's face stands out from the outer column (or wall) lines
    double Ms = 0;                     // what laying it out took

    // The parts' places on their panel, whose anchors are at P now.
    static FTransform PartTransform(const FPanel& Pn, const FVector P[4], const FPart& Pt);
};

struct FDestructFacade {
    static constexpr int32 kGlass = FDestructFacadeLayout::kGlass;

    explicit FDestructFacade(ADestructBuilding& InB) : B(InB) {}
    // Takes a layout made for the frame as it stands, or lays the facade out now.
    void Create(TSharedPtr<FDestructFacadeLayout> Prepared = nullptr);
    void Sync(bool bAll);   // follows the frame (from SyncInstances); breaks what it has distorted too far
    void DrawLate();        // the moves Sync held back (ADestructBuilding::bDrawLate)
    void Tick();            // breaks whose time has come (a blast's wave reaches far panes later)
    void ApplyBlast(const FVector& WorldLocation, double KgTnt);
    void MemberGone(int32 Member);  // a member the facade hangs on has gone
    int32 Standing() const { return NumStanding; }
    int32 NumParts() const { return Parts.Num(); }
    int32 NumPanels() const { return Panels.Num(); }
    int32 PanelsWithoutGlass() const { return BrokenGlass; }  // (those that have lost everything too)
    int32 PanelsGone() const { return BrokenAll; }

private:
    using EKind = FDestructFacadeLayout::EKind;
    using FPart = FDestructFacadeLayout::FPart;
    using FPanel = FDestructFacadeLayout::FPanel;
    struct FBlast {
        FVector At;  // component space, cm
        double Kg;
    };
    struct FPending {
        int32 Panel;
        uint8 Want;
        double Time;
        bool bBlast;
        FBlast Blast;
    };

    void Corners(const FPanel& P, FVector Out[4]) const;  // the anchors now, component space, cm
    static FTransform PartTransform(const FPanel& Pn, const FVector P[4], const FPart& Pt) {
        return FDestructFacadeLayout::PartTransform(Pn, P, Pt);
    }
    void Place(int32 Panel, const FVector P[4]);  // its parts' transforms, drawn now or late
    void Apply(int32 Panel);
    // Breaks the panel to State Want (its glass; or everything). False if this frame's debris is spent: try again.
    bool Break(int32 Panel, uint8 Want, const FBlast* Blast);
    void Shatter(const FPart& Pt, int32 Index, const FTransform& T, const FVector& Vel, double CamM, const FBlast* Blast, double ArealKg);
    void Queue(const FPending& E);
    void Process();  // the breaks waiting whose time has come, as far as this frame's debris goes
    void Fall(const FPart& Pt, int32 Index, const FTransform& T, const FVector& Vel, double CamM, const FBlast* Blast);
    FVector BlastPush(const FTransform& T, double ArealKg, const FBlast* Blast) const;  // cm/s, component space

    ADestructBuilding& B;
    TArray<FPanel> Panels;
    TArray<FPart> Parts;
    TArray<FTransform> Placed;  // per part, as last placed (component space)
    TArray<int32> LatePanels;
    TArray<FPending> Pending;
    TMultiMap<int32, int32> PanelsOn;  // member -> the panels hanging on it
    int32 NumStanding = 0;
    // Debris spent this frame and in all (the debris world's budget: what is left over falls when there is room).
    int32 ShardsFrame = 0, PiecesFrame = 0, ShardsAll = 0, PiecesAll = 0;
    uint64 FrameNo = 0;
    int32 BrokenGlass = 0, BrokenAll = 0, LoggedGlass = 0, LoggedAll = 0;
    int32 LoggedWhy[2] = {0, 0};  // breaks logged with their cause (the first few of each kind a building)
};
