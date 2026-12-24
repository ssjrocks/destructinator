// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructFacade.h"

#include "DcConvert.h"
#include "DestructBuilding.h"
#include "DestructDebris.h"
#include "DestructFront.h"
#include "Physics/Blast.h"
#include "Structure/ArchetypeDesigner.h"
#include "Structure/BlockDesigner.h"
#include "Structure/DynamicFrame.h"
#include "Structure/TowerDesigner.h"
#include "Structure/WalkupDesigner.h"

#include "Algo/StableSort.h"
#include "Camera/PlayerCameraManager.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/World.h"
#include "HAL/IConsoleManager.h"
#include "Kismet/GameplayStatics.h"

using namespace dc::structure;

DEFINE_LOG_CATEGORY_STATIC(LogDestructFacade, Log, All);

namespace {

const FTransform kHidden(FQuat::Identity, FVector(0, 0, -100000.0), FVector(1e-3));
constexpr float kMinMove2 = 0.3f * 0.3f;  // cm^2: as SyncInstances, 3 mm isn't worth a transform update

// Debris a building's facade may throw: in one frame (more waits for the next), and in all (more just goes).
// Which facade debris goes into the debris world, to see what each kind costs: 1 glass shards, 2 frames and cladding.
TAutoConsoleVariable<int32> CVarFacadeDebris(TEXT("dc.FacadeDebris"), 3,
                                             TEXT("Facade debris kept: 1 glass shards, 2 frames and cladding, 3 both, 0 none"));
constexpr int32 kShardsPerFrame = 120, kPiecesPerFrame = 60, kShardsMax = 800, kPiecesMax = 1000;
constexpr double kSound = 340.0;  // m/s: a blast's wave reaches a pane r m off r / 340 s after the charge (near it,
                                  // faster; this is when the far panes go)

float Hash(uint32 A, uint32 B, uint32 C = 0) {
    uint32 H = A * 0x9E3779B1u ^ (B + 0x7F4A7C15u) * 0x85EBCA77u ^ (C + 0x165667B1u) * 0xC2B2AE3Du;
    H ^= H >> 15;
    H *= 0x2C1B3C6Du;
    H ^= H >> 12;
    return static_cast<float>(H & 0xFFFFFFu) / static_cast<float>(0x1000000u);
}

FKitLook Look(float R, float G, float Bl, float Metallic, float Roughness, EKitSurface Surface) {
    FKitLook L;
    L.R = R, L.G = G, L.B = Bl, L.Metallic = Metallic, L.Roughness = Roughness;
    L.Surface = Surface;
    return L;
}

// Linear albedo (and metal colours) of the facades' materials.
const FKitLook kClearGlass = Look(0.020f, 0.028f, 0.028f, 0.f, 0.05f, EKitSurface::Glass);   // float glass, greenish edge
const FKitLook kBronzeGlass = Look(0.028f, 0.021f, 0.015f, 0.f, 0.04f, EKitSurface::Glass);  // bronze-tinted, 1950s-60s
const FKitLook kBlueGlass = Look(0.015f, 0.030f, 0.036f, 0.f, 0.03f, EKitSurface::Glass);    // low-e, blue-green
const FKitLook kSpandrelGlass = Look(0.012f, 0.012f, 0.012f, 0.f, 0.08f, EKitSurface::Glass);  // opaque, insulated behind
const FKitLook kBuffBrick = Look(0.40f, 0.29f, 0.17f, 0.f, 0.9f, EKitSurface::Brick);
const FKitLook kLimestone = Look(0.50f, 0.46f, 0.38f, 0.f, 0.8f, EKitSurface::Stone);       // Indiana limestone
const FKitLook kGranite = Look(0.14f, 0.12f, 0.11f, 0.f, 0.25f, EKitSurface::Granite);      // dark, polished
const FKitLook kTerracotta = Look(0.60f, 0.53f, 0.40f, 0.f, 0.35f, EKitSurface::Terracotta);  // cream glaze
const FKitLook kBrownstone = Look(0.16f, 0.09f, 0.06f, 0.f, 0.85f, EKitSurface::Stone);
const FKitLook kGreenPaint = Look(0.025f, 0.05f, 0.035f, 0.f, 0.45f, EKitSurface::Plain);   // sashes, shopfronts
const FKitLook kDoor = Look(0.10f, 0.05f, 0.025f, 0.f, 0.6f, EKitSurface::Wood);
const FKitLook kPressedMetal = Look(0.30f, 0.27f, 0.21f, 0.15f, 0.5f, EKitSurface::Metal);  // a painted tin cornice
const FKitLook kSteelSash = Look(0.03f, 0.035f, 0.03f, 0.2f, 0.45f, EKitSurface::Metal);     // painted steel windows
const FKitLook kBronze = Look(0.22f, 0.15f, 0.09f, 0.9f, 0.35f, EKitSurface::Metal);         // dark bronze extrusions
const FKitLook kSilver = Look(0.62f, 0.63f, 0.64f, 1.f, 0.28f, EKitSurface::Metal);          // anodised aluminium
const FKitLook kBrownAlu = Look(0.10f, 0.07f, 0.045f, 0.8f, 0.4f, EKitSurface::Metal);       // 1970s bronze anodising
const FKitLook kFlashing = Look(0.55f, 0.55f, 0.55f, 1.f, 0.45f, EKitSurface::Metal);
const FKitLook kWhiteBand = Look(0.55f, 0.55f, 0.52f, 0.f, 0.8f, EKitSurface::Render);
const FKitLook kCommonBrick = Look(0.30f, 0.17f, 0.12f, 0.f, 0.9f, EKitSurface::Brick);     // party walls, plain and rough
// Map buildings' curtain walls (DestructFront.h, GlassBlue and GlassGreen), near their massing's colours.
const FKitLook kGreyGlass = Look(0.022f, 0.028f, 0.034f, 0.f, 0.04f, EKitSurface::Glass);
const FKitLook kGreenGlass = Look(0.022f, 0.032f, 0.026f, 0.f, 0.04f, EKitSurface::Glass);
const FKitLook kBlueSpandrel = Look(0.045f, 0.060f, 0.080f, 0.f, 0.12f, EKitSurface::Glass);
const FKitLook kGreenSpandrel = Look(0.050f, 0.075f, 0.060f, 0.f, 0.12f, EKitSurface::Glass);  // Lever House's green
const FKitLook kSlateAlu = Look(0.09f, 0.095f, 0.10f, 0.8f, 0.4f, EKitSurface::Metal);       // dark grey anodising
const FKitLook kPrecast = Look(0.42f, 0.40f, 0.36f, 0.f, 0.9f, EKitSurface::Precast);

// kg per m^3 of the part's box (as drawn: frames and glass stand for their real mass over the box they fill).
constexpr double kGlassKg = 1500.0;  // 6 mm of glass (15 kg/m^2) drawn 10 mm thick
constexpr double kStoneKg = 2300.0, kGraniteKg = 2700.0, kBrickKg = 1900.0, kPrecastKg = 2400.0;
constexpr double kTerracottaKg = 1000.0;  // hollow glazed blocks
constexpr double kBandKg = 1500.0;
constexpr double kFrameKg = 300.0;    // window frames: about 25 kg/m^2 of window, 8 cm deep
constexpr double kMullionKg = 600.0;  // extrusions: about 15 kg/m for a 10 x 25 cm mullion
constexpr double kSheetKg = 250.0;    // a pressed-metal cornice over its box
constexpr double kBlockKg = 1000.0;   // a party wall over its box: brick outside, hollow tile behind
constexpr double kShedKg = 100.0;     // sheeting, insulation and girts over their box (about 12 kg/m^2)

// A wall's material: its look, its weight and the debris it breaks into.
struct FWallMat {
    FKitLook Look;
    double Kg = kStoneKg;
    EKitMesh Falls = EKitMesh::Chunk;
};
FWallMat WallMat(const FKitLook& L) {
    switch (L.Surface) {
        case EKitSurface::Brick: return {L, kBrickKg, EKitMesh::BrickCluster};
        case EKitSurface::Terracotta: return {L, kTerracottaKg, EKitMesh::Chunk};
        case EKitSurface::Granite: return {L, kGraniteKg, EKitMesh::Chunk};
        case EKitSurface::Precast: return {L, kPrecastKg, EKitMesh::Chunk};
        default: return {L, kStoneKg, EKitMesh::Chunk};
    }
}

// What a masonry front is made of (Masonry1930s): the test tower's, or a map building's by its wall.
struct FMasonry {
    FWallMat Pier = WallMat(kLimestone), Spandrel = WallMat(kBuffBrick), Base = WallMat(kGranite), BaseHead = {kLimestone, kGraniteKg, EKitMesh::Chunk},
             Crown = WallMat(kTerracotta);
    int32 CrownStoreys = 2;
};
// The glass and metal of a curtain wall.
struct FCurtain {
    FKitLook Bars = kBronze, Vision = kBronzeGlass, Spandrel = kSpandrelGlass;
};

}  // namespace

FTransform FDestructFacadeLayout::PartTransform(const FPanel& Pn, const FVector P[4], const FPart& Pt) {
    // Bilinear across the panel (beyond it, carried on): the part's centre and the panel's axes there, X along it, Y out
    // and Z up; the part keeps its size.
    const FVector3f C = 0.5f * (Pt.Lo + Pt.Hi);
    const double S = C.X / Pn.W0, T = C.Z / Pn.H0;
    const FVector Bot = FMath::Lerp(P[0], P[1], S), Top = FMath::Lerp(P[2], P[3], S);
    FVector X = FMath::Lerp(P[1] - P[0], P[3] - P[2], T).GetSafeNormal(1e-6, FVector::ForwardVector);
    FVector Z = (Top - Bot).GetSafeNormal(1e-6, FVector::UpVector);
    const FVector Y = FVector::CrossProduct(Z, X).GetSafeNormal(1e-6, FVector::RightVector);
    Z = FVector::CrossProduct(X, Y);
    const FQuat Q = FMatrix(X, Y, Z, FVector::ZeroVector).ToQuat();
    return FTransform(Q, FMath::Lerp(Bot, Top, T) + Y * (C.Y * 100.0), FVector(Pt.Hi - Pt.Lo));
}

void FDestructFacadeLayout::LayOut(const FSource& Src) {
    const double T0 = FPlatformTime::Seconds();
    Style = Src.Style;
    if (Style == EDestructFacade::None) return;
    const Model& M = Src.M;

    // The faces: lines the panels hang between (one node a floor level each, bottom first; and the half width of what
    // stands on the line, m), the way out (core axes), and whether the face's corner pieces wrap round the corners.
    struct FLine {
        TArray<uint32> Nodes;
        double Half = 0;
        bool bInner = false;  // at a face's end: an inner corner (an L's), where the next face comes towards the viewer
    };
    struct FFace {
        TArray<FLine> Lines;
        Eigen::Vector3d Out = Eigen::Vector3d::UnitY();
        bool bWrap = false, bFront = true;
        bool bSolid = false;  // a brick bearing wall: no openings, its windows are set on its face
        double End = 0;       // bSolid: m from the last lines (the middles of the wall's strips) to the corners
        bool bGable = false;  // a portal frame's end wall, up to its roof's slope
    };
    TArray<FFace> Faces;
    // Nodes by where they stand (as designed, to 5 mm), lowest first.
    TMap<FIntPoint, TArray<uint32>> At;
    auto Key = [](double X, double Y) { return FIntPoint(FMath::RoundToInt(X * 200.0), FMath::RoundToInt(Y * 200.0)); };
    for (uint32 N = 0; N < M.nodes.size(); ++N) At.FindOrAdd(Key(M.nodes[N].pos.x(), M.nodes[N].pos.y())).Add(N);
    for (auto& [K, L] : At) L.Sort([&](uint32 A, uint32 C) { return M.nodes[A].pos.z() < M.nodes[C].pos.z(); });
    auto LineAt = [&](double X, double Y, double Half) {
        FLine L;
        if (const TArray<uint32>* Has = At.Find(Key(X, Y))) L.Nodes = *Has;
        L.Half = Half;
        return L;
    };
    // Members by their ends, for what each panel hangs on.
    TMap<uint64, int32> Between;
    Between.Reserve(int32(M.members.size()));
    auto Ends = [](uint32 A, uint32 C) { return (uint64(FMath::Min(A, C)) << 32) | FMath::Max(A, C); };
    for (int32 I = 0; I < int32(M.members.size()); ++I) Between.Add(Ends(M.members[I].n0, M.members[I].n1), I);
    // The widest column on the faces' lines, m.
    auto Widest = [&] {
        double W = 0;
        for (const FFace& F : Faces)
            for (const FLine& L : F.Lines)
                for (int32 K = 0; K + 1 < L.Nodes.Num(); ++K)
                    if (const int32* Mem = Between.Find(Ends(L.Nodes[K], L.Nodes[K + 1])); Mem && M.members[*Mem].role == MemberRole::Column) {
                        const Section& Sec = M.sections[M.members[*Mem].section];
                        W = FMath::Max3(W, Sec.depth, Sec.width);
                    }
        return W;
    };
    double Wall = 0;           // a wall building's facade wall, m thick (the walk-up's: per storey)
    double Out0 = 0;           // a framed building's cladding: m out from the column lines to its back
    double Band = 0, Parapet = 0.9;
    FMasonry Masonry;
    FCurtain Curtain;
    FWallMat Panel1 = WallMat(kPrecast);  // the post-war styles' wall
    FKitLook TenementTrim = kBrownstone;
    bool bBands = true;  // GlassModern: slab-edge bands (else spandrel glass over the floors' edges)
    const FBuildingFront Plain;
    const FBuildingFront& Front = Src.Front ? *Src.Front : Plain;
    int32 NumBays = 0;  // panels in all, for how many windows each gets
    if (Src.Tower) {
        const int32 NX = Src.Tower->spec.baysX, NY = Src.Tower->spec.baysY, NF = Src.Tower->spec.floors;
        auto Line = [&](int32 I, int32 J) {
            FLine L;
            for (int32 Lv = 0; Lv <= NF; ++Lv) L.Nodes.Add(Src.Tower->node(I, J, Lv));
            return L;
        };
        FFace North, South, Left, Right;
        North.Out = -Eigen::Vector3d::UnitY(), South.Out = Eigen::Vector3d::UnitY();
        Left.Out = -Eigen::Vector3d::UnitX(), Right.Out = Eigen::Vector3d::UnitX();
        North.bWrap = South.bWrap = true;
        for (int32 I = 0; I <= NX; ++I) North.Lines.Add(Line(I, 0)), South.Lines.Add(Line(I, NY));
        for (int32 J = 0; J <= NY; ++J) Left.Lines.Add(Line(0, J)), Right.Lines.Add(Line(NX, J));
        Faces = {North, South, Left, Right};
        Out0 = 0.5 * Widest() + 0.05;  // clear of the widest perimeter column, and 5 cm more
    } else if (Src.Walkup) {
        const Walkup& Wk = *Src.Walkup;
        const WalkupSpec& Sp = Wk.spec;
        const double TTop = Wk.thickness.back();
        const int32 NW = Sp.windows;
        const double Pier = (Sp.width + TTop - NW * Sp.windowWidth) / (NW + 1);  // as designWalkup lays them out
        for (const double Y : {0.0, Sp.depth}) {
            FFace F;
            F.Out = Eigen::Vector3d(0.0, Y == 0.0 ? -1.0 : 1.0, 0.0);
            F.bFront = Y == 0.0;
            for (int32 I = 0; I <= NW; ++I) F.Lines.Add(LineAt(-0.5 * TTop + 0.5 * Pier + I * (Pier + Sp.windowWidth), Y, 0.5 * Pier));
            Faces.Add(F);
        }
        Parapet = Sp.parapet;
        Band = FMath::Max(0.2, 0.5 * (Sp.storeyHeight - Sp.windowHeight));
    } else if (Src.Block) {
        const BlockSpec& Sp = Src.Block->spec;
        const double Pier = FMath::Max(0.3, Sp.bay - 2.0 * Sp.windowWidth - Sp.crossWall);  // as designBlock
        for (const double Y : {0.0, Sp.depth}) {
            FFace F;
            F.Out = Eigen::Vector3d(0.0, Y == 0.0 ? -1.0 : 1.0, 0.0);
            F.bFront = Y == 0.0;
            for (int32 W = 0; W <= Sp.bays; ++W) {
                F.Lines.Add(LineAt(W * Sp.bay, Y, 0.5 * Sp.crossWall));
                if (W < Sp.bays) F.Lines.Add(LineAt((W + 0.5) * Sp.bay, Y, 0.5 * Pier));
            }
            Faces.Add(F);
        }
        Wall = Sp.facadeWall, Parapet = Sp.parapet;
        Band = FMath::Max(0.2, Sp.storeyHeight - Sp.windowHeight);  // the spandrel, centred on each floor
    } else if (Src.Archetype) {
        // A map building: every edge between a bay built and one left out, in straight runs, is a face.
        const ArchetypeBuilding& D = *Src.Archetype;
        const std::vector<double>&GX = D.gridX, &GY = D.gridY;
        const int32 NX = int32(GX.size()) - 1, NY = int32(GY.size()) - 1;
        const bool bBrick = D.choice.archetype == Archetype::BrickJoist;
        const WalkupSpec Wk;  // its windows and storeys (designArchetype's brick buildings)
        const double Typical = D.levels.size() > 2 ? D.levels[2] - D.levels[1] : D.levels.back() - D.levels[0];
        // Along: 0 for the faces along x (on the y lines), 1 for those along y.
        for (const int32 Along : {0, 1}) {
            const std::vector<double>&A = Along ? GY : GX, &C = Along ? GX : GY;
            const int32 NA = Along ? NY : NX, NC = Along ? NX : NY;
            auto Bay = [&](int32 K, int32 Side) { return Along ? D.bay(Side, K) : D.bay(K, Side); };  // Side: which side of the line
            for (int32 J = 0; J <= NC; ++J)
                for (int32 K = 0; K < NA;) {
                    const bool bLow = Bay(K, J - 1), bHigh = Bay(K, J);
                    if (bLow == bHigh) {
                        ++K;
                        continue;
                    }
                    int32 End = K + 1;
                    while (End < NA && Bay(End, J - 1) == bLow && Bay(End, J) == bHigh) ++End;
                    FFace F;
                    const double Sign = bLow ? 1.0 : -1.0;  // out, away from the bay built
                    F.Out = Along ? Eigen::Vector3d(Sign, 0, 0) : Eigen::Vector3d(0, Sign, 0);
                    const int32 Outside = bLow ? J : J - 1;
                    const bool bInner0 = Bay(K - 1, Outside), bInner1 = Bay(End, Outside);
                    auto Line = [&](double T, double Half) { return Along ? LineAt(C[J], T, Half) : LineAt(T, C[J], Half); };
                    if (bBrick && Along == 0) {
                        // Bearing walls: a strip at the middle of each bay.
                        F.bSolid = true;
                        for (int32 I = K; I < End; ++I) F.Lines.Add(Line(0.5 * (A[I] + A[I + 1]), 0.0));
                        F.End = 0.5 * (A[1] - A[0]);
                    } else if (bBrick) {
                        // A front of piers and windows (every node line on it that stands on the ground), or a party wall.
                        for (const auto& [Pos, Nodes] : At) {
                            const Eigen::Vector3d& N = M.nodes[Nodes[0]].pos;
                            if (FMath::Abs(N.x() - C[J]) > 0.003 || N.y() < A[K] - 0.5 || N.y() > A[End] + 0.5 || N.z() > 1e-6 || Nodes.Num() < 2) continue;
                            const int32* Mem = Between.Find(Ends(Nodes[0], Nodes[1]));
                            if (!Mem) continue;
                            FLine L;
                            L.Nodes = Nodes, L.Half = 0.5 * M.sections[M.members[*Mem].section].depth;
                            F.Lines.Add(MoveTemp(L));
                        }
                    } else {
                        for (int32 I = K; I <= End; ++I) F.Lines.Add(Line(A[I], 0.0));
                        F.bWrap = Along == 0;
                        F.bGable = D.choice.archetype == Archetype::SteelPortal && Along == 1;
                    }
                    if (F.Lines.Num()) {
                        F.Lines[0].bInner = bInner0, F.Lines.Last().bInner = bInner1;
                        // Which of its fronts faces the street: one with nothing standing 9 m out from its middle.
                        if (Src.Near) {
                            const double Mid = 0.5 * (A[K] + A[End]), Off = C[J] + Sign * 9.0;
                            const Eigen::Vector3d Pt = D.toMap(Along ? Eigen::Vector3d(Off, Mid, 0) : Eigen::Vector3d(Mid, Off, 0));
                            F.bFront = DestructFront::TopAt(*Src.Near, Pt.x(), Pt.y()) < 3.0;
                        }
                        Faces.Add(MoveTemp(F));
                    }
                    K = End;
                }
        }
        if (bBrick) {
            Parapet = Wk.parapet;
            Band = FMath::Max(0.2, 0.5 * (Typical - Wk.windowHeight));
            if (Front.Wall == EFrontWall::Limestone) TenementTrim = kLimestone;
        }
        // The cladding's face comes to the footprint's outline, or as far out as clears the columns.
        double Deep = 0.3;
        const FKitLook& WallL = DestructFront::WallLook(Front.Wall);
        switch (Style) {
            case EDestructFacade::Masonry1930s:
                Deep = 0.42;
                Masonry.Pier = Masonry.Spandrel = WallMat(WallL);
                Masonry.Crown = WallMat(Front.Wall == EFrontWall::Limestone ? kLimestone : kTerracotta);
                if (Front.Wall != EFrontWall::Limestone) Masonry.Base = Masonry.BaseHead;
                if (Front.Wall == EFrontWall::Brownstone) Masonry.Crown = Masonry.Pier;
                Masonry.CrownStoreys = D.choice.floors >= 12 ? 2 : D.choice.floors >= 5 ? 1 : 0;
                break;
            case EDestructFacade::CurtainWall1960s:
                Deep = 0.25;
                if (Front.Wall == EFrontWall::GlassGreen) Curtain = {kSilver, kGreenGlass, kGreenSpandrel};
                else Curtain = {kSlateAlu, kGreyGlass, kBlueSpandrel};
                break;
            case EDestructFacade::GlassModern:
                bBands = Front.bBands;
                Curtain = Front.Wall == EFrontWall::GlassGreen ? FCurtain{kSilver, kGreenGlass, kGreenSpandrel}
                                                               : FCurtain{kSilver, kBlueGlass, kBlueSpandrel};
                break;
            case EDestructFacade::Postwar1950s:
            case EDestructFacade::Sheeting: Panel1 = WallMat(WallL); break;
            default: break;
        }
        Out0 = bBrick ? 0.0 : FMath::Max(0.5 * Widest() + 0.05, D.inset - Deep);
        Reach = float(Out0 + Deep);
        NumBays = DestructFront::PerimeterBays(D) * D.choice.floors;
    }

    TArray<int32> PartOf[kNumMeshes];
    for (FFace& F : Faces) {
        const FVector OutUE = dc::ue::DirToUE(F.Out);
        // Along the face so that its panels' frames (X along, Y out, Z up) are right-handed: X = Out x Up.
        const FVector Along = FVector::CrossProduct(OutUE, FVector::UpVector);
        F.Lines.RemoveAll([](const FLine& L) { return L.Nodes.Num() < 2; });
        F.Lines.Sort([&](const FLine& A, const FLine& C) {
            return FVector::DotProduct(Src.Node(A.Nodes[0]), Along) < FVector::DotProduct(Src.Node(C.Nodes[0]), Along);
        });
        const int32 NL = F.Lines.Num();
        // Whether the panels run against the grid's axis (which strips of a bearing wall have windows goes by the grid).
        const bool bAgainst = NL > 1 && (M.nodes[F.Lines.Last().Nodes[0]].pos - M.nodes[F.Lines[0].Nodes[0]].pos).sum() < 0;
        for (int32 A = 0; A + 1 < NL; ++A) {
            const FLine &L = F.Lines[A], &R = F.Lines[A + 1];
            const int32 NS = FMath::Min(L.Nodes.Num(), R.Nodes.Num()) - 1;
            // What stands against this bay blocks its windows up to its roof.
            double BlockedTo = -1e9;
            if (Src.Archetype && Src.Near) {
                const Eigen::Vector3d Mid = 0.5 * (M.nodes[L.Nodes[0]].pos + M.nodes[R.Nodes[0]].pos) + F.Out * (Src.Archetype->inset + 1.2);
                const Eigen::Vector3d Pt = Src.Archetype->toMap(Mid);
                BlockedTo = DestructFront::TopAt(*Src.Near, Pt.x(), Pt.y());
            }
            for (int32 S = 0; S < NS; ++S) {
                FPanel Pn;
                Pn.N[0] = L.Nodes[S], Pn.N[1] = R.Nodes[S], Pn.N[2] = L.Nodes[S + 1], Pn.N[3] = R.Nodes[S + 1];
                FVector P[4];
                for (int32 K = 0; K < 4; ++K) P[K] = Src.Node(Pn.N[K]);
                const double W = FVector::Dist(P[0], P[1]) / 100.0, H = FVector::Dist(P[0], P[2]) / 100.0;
                if (W < 0.3 || H < 1.0) continue;
                Pn.W0 = static_cast<float>(W), Pn.H0 = static_cast<float>(H);
                Pn.First = Parts.Num();
                for (int32 K = 0; K < 4; ++K) Pn.Synced[K] = FVector3f(P[K]);
                const bool bFirst = A == 0, bLast = A + 2 == NL, bTop = S + 1 == NS;
                const double HL = L.Half, HR = R.Half;
                const bool bBlocked = 0.5 * (M.nodes[Pn.N[0]].pos.z() + M.nodes[Pn.N[2]].pos.z()) < BlockedTo;

                auto Add = [&](int32 Mesh, EKind Kind, EKitMesh Falls, double U0, double U1, double W0, double W1, double V0,
                               double V1, const FKitLook& Lk, double Density) {
                    if (U1 - U0 < 0.005 || W1 - W0 < 0.002 || V1 - V0 < 0.005) return;
                    FPart Pt;
                    Pt.Lo = FVector3f(U0, W0, V0), Pt.Hi = FVector3f(U1, W1, V1);
                    Pt.Look = Lk;
                    Pt.Kg = static_cast<float>(Density * (U1 - U0) * (W1 - W0) * (V1 - V0));
                    Pt.Mesh = static_cast<uint8>(Mesh), Pt.Kind = Kind, Pt.Falls = Falls;
                    Parts.Add(Pt);
                };
                auto Clad = [&](int32 Mesh, double U0, double U1, double W0, double W1, double V0, double V1, const FWallMat& Mt) {
                    Add(Mesh, EKind::Cladding, Mt.Falls, U0, U1, W0, W1, V0, V1, Mt.Look, Mt.Kg);
                };
                auto Glass = [&](double U0, double U1, double W0, double W1, double V0, double V1, const FKitLook& Lk) {
                    Add(kGlass, EKind::Glass, EKitMesh::GlassShard, U0, U1, W0, W1, V0, V1, Lk, kGlassKg);
                };
                // A window: its frame, the glass in it and (Sill > 0) a sill of that depth out from Face.
                auto Window = [&](double U0, double U1, double V0, double V1, double Set, const FKitLook& Frame, const FKitLook& Gl,
                                  double Face, double Sill, const FKitLook& SillLook, double SillKg) {
                    Add(3, EKind::Frame, EKitMesh::WindowFrame, U0, U1, Set - 0.04, Set + 0.04, V0, V1, Frame, kFrameKg);
                    Glass(U0 + 0.03, U1 - 0.03, Set - 0.005, Set + 0.005, V0 + 0.03, V1 - 0.03, Gl);
                    if (Sill > 0)
                        Add(0, EKind::Cladding, EKitMesh::Chunk, U0 - 0.05, U1 + 0.05, Set - 0.04, Face + Sill, V0 - 0.07, V0, SillLook, SillKg);
                };
                // The extent of a run along the panel: to the next panel's, or round the corner at the face's ends (at an
                // inner corner, back to where the next face stands).
                auto Ext0 = [&](double Wrap, double NoWrap) {
                    if (!bFirst) return 0.0;
                    return L.bInner ? (F.bWrap ? NoWrap : Wrap) : (F.bWrap ? -Wrap : -NoWrap);
                };
                auto Ext1 = [&](double Wrap, double NoWrap) {
                    if (!bLast) return W;
                    return R.bInner ? W - (F.bWrap ? NoWrap : Wrap) : W + (F.bWrap ? Wrap : NoWrap);
                };
                // Where a bay's windows may begin and end: half a pier in from its column lines, and clear of the next
                // face at an inner corner.
                auto In0 = [&](double Half, double Deep) { return bFirst && L.bInner ? FMath::Max(Half, Out0 + Deep + 0.2) : Half; };
                auto In1 = [&](double Half, double Deep) { return W - (bLast && R.bInner ? FMath::Max(Half, Out0 + Deep + 0.2) : Half); };

                // A city building's glass goes round its outer corners: a pane between the last column line and the corner
                // on each face, a slim post at the corner (the wrapping face's), a mullion on the last column line.
                auto CornerPanes = [&](double Plane, double V0, double V1, const FKitLook& Lk) {
                    if (bFirst && !L.bInner) Glass(-Plane, -0.03, Plane - 0.005, Plane + 0.005, V0, V1, Lk);
                    if (bLast && !R.bInner) Glass(W + 0.03, W + Plane, Plane - 0.005, Plane + 0.005, V0, V1, Lk);
                };
                auto CornerPosts = [&](double To, double Wide, double D0, double D1, double V0, double V1, const FKitLook& Lk, bool bPosted) {
                    if (!Src.Front) return;
                    if (bLast && !bPosted) Add(0, EKind::Frame, EKitMesh::Box, W - 0.5 * Wide, W + 0.5 * Wide, D0, D1, V0, V1, Lk, kMullionKg);
                    if (!F.bWrap) return;
                    if (bFirst && !L.bInner) Add(0, EKind::Frame, EKitMesh::Box, -To, -To + Wide, D0, D1, V0, V1, Lk, kMullionKg);
                    if (bLast && !R.bInner) Add(0, EKind::Frame, EKitMesh::Box, W + To - Wide, W + To, D0, D1, V0, V1, Lk, kMullionKg);
                };

                if (bBlocked && !F.bSolid && Style != EDestructFacade::Tenement1900) {
                    // Against a neighbour: a plain wall of common brick, a little inside the lot line.
                    Pn.GlassDrift = Pn.FrameDrift = 0.045f, Pn.GlassKPa = Pn.FrameKPa = 30.f;
                    Pn.Module = static_cast<float>(W);
                    Add(0, EKind::Cladding, EKitMesh::BrickCluster, Ext0(Out0 + 0.2, Out0), Ext1(Out0 + 0.2, Out0), Out0, Out0 + 0.2, 0,
                        bTop ? H + 0.9 : H, kCommonBrick, kBlockKg);
                } else switch (Style) {
                    case EDestructFacade::Masonry1930s: {
                        // Piers on the column lines (the test tower's of limestone), spandrels between them (of buff
                        // brick), steel windows, about five to a 9 m bay, between narrower piers; a polished granite base
                        // storey; the top storeys in glazed terracotta under a crown cornice.
                        Pn.GlassDrift = 0.012f, Pn.FrameDrift = 0.045f, Pn.GlassKPa = 6.f, Pn.FrameKPa = 30.f;
                        const bool bBase = S == 0, bCrown = S + Masonry.CrownStoreys >= NS;
                        const FWallMat& PierM = bBase ? Masonry.Base : bCrown ? Masonry.Crown : Masonry.Pier;
                        const FWallMat& SpM = bBase ? Masonry.Base : bCrown ? Masonry.Crown : Masonry.Spandrel;
                        constexpr double Pw = 0.9, Dp = 0.35, Proud = 0.1, Inner = 0.4;
                        const double Face = Out0 + Dp, E = Out0 + Dp + Proud;
                        const double B0 = In0(0.5 * Pw, Dp + Proud), B1 = In1(0.5 * Pw, Dp + Proud);
                        Clad(1, bFirst ? Ext0(E, Out0) : -0.5 * Pw, B0, Out0, E, 0, H, PierM);
                        if (bLast) Clad(1, B1, Ext1(E, Out0), Out0, E, 0, H, PierM);
                        const int32 NWin = Src.Front ? DestructFront::WindowsAcross(Front, W, NumBays) : FMath::Max(1, FMath::RoundToInt((W - Pw) / 1.75));
                        const double WW = (B1 - B0 - (NWin - 1) * Inner) / NWin;
                        if (WW < 0.3) break;
                        Pn.Module = static_cast<float>(WW);
                        const double VS = bBase ? 0.6 : 0.9, VH = bBase ? H - 0.5 : H - 0.9;
                        Clad(0, B0, B1, Out0, Face, 0, VS, SpM);
                        Clad(0, B0, B1, Out0, Face, VH, H, bBase ? Masonry.BaseHead : SpM);
                        for (int32 K = 0; K < NWin; ++K) {
                            const double X0 = B0 + K * (WW + Inner), X1 = X0 + WW;
                            if (K > 0) Clad(1, X0 - Inner, X0, Out0, Face + 0.05, VS, VH, PierM);
                            Window(X0, X1, VS, VH, Out0 + 0.14, bBase ? kBronze : kSteelSash, kClearGlass, Face, bBase ? 0.0 : 0.06,
                                   kLimestone, kStoneKg);
                        }
                        if (bTop) {
                            // A parapet over the roof and the crown's cornice along it.
                            const double U0 = Ext0(E, Out0), U1 = Ext1(E, Out0);
                            const FWallMat& Cr = Masonry.Crown;
                            Clad(0, U0, U1, Out0, Face, H, H + 1.2, Cr);
                            Add(2, EKind::Cladding, EKitMesh::Cornice, U0, U1, Face - 0.1, Face + 0.55, H + 0.55, H + 1.3, Cr.Look, Cr.Kg);
                        }
                        break;
                    }
                    case EDestructFacade::CurtainWall1960s: {
                        // A stick curtain wall on a 1.5 m module: dark bronze mullions and transoms, bronze-tinted vision
                        // glass, opaque spandrel glass over the floor edges.
                        Pn.GlassDrift = 0.025f, Pn.FrameDrift = 0.06f, Pn.GlassKPa = 7.f, Pn.FrameKPa = 35.f;
                        Pn.bGrid = true;
                        constexpr double Dc = 0.25, Mw = 0.1;
                        const double E = Out0 + Dc, GW = Out0 + 0.07;
                        const int32 NM = Src.Front ? DestructFront::WindowsAcross(Front, W, NumBays) : FMath::Max(1, FMath::RoundToInt(W / 1.5));
                        const double MW = W / NM;
                        Pn.Module = static_cast<float>(MW);
                        const double VS = S == 0 ? 0.15 : 0.85, VH = H - 0.45;
                        if (Src.Front) {
                            // On a city building the spandrels run the bay in one piece, behind the mullions, and the
                            // glass goes on round the corners.
                            const double G0 = Ext0(GW, GW), G1 = Ext1(GW, GW);
                            if (S > 0)
                                Add(0, EKind::Glass, EKitMesh::GlassShard, G0, G1, GW - 0.006, GW + 0.006, -0.45, VS, Curtain.Spandrel, kGlassKg);
                            if (bTop)
                                Add(0, EKind::Glass, EKitMesh::GlassShard, G0, G1, GW - 0.006, GW + 0.006, VH, H, Curtain.Spandrel, kGlassKg);
                            CornerPanes(GW, VS + 0.03, VH - 0.03, Curtain.Vision);
                        } else {
                            for (int32 K = 0; K < NM; ++K) {
                                if (S > 0)
                                    Add(0, EKind::Glass, EKitMesh::GlassShard, K * MW + 0.03, (K + 1) * MW - 0.03, GW - 0.006, GW + 0.006, 0, VS,
                                        Curtain.Spandrel, kGlassKg);
                                Add(0, EKind::Glass, EKitMesh::GlassShard, K * MW + 0.03, (K + 1) * MW - 0.03, GW - 0.006, GW + 0.006, VH, H,
                                    Curtain.Spandrel, kGlassKg);
                            }
                        }
                        for (int32 K = 0; K < NM; ++K)
                            Glass(K * MW + 0.03, (K + 1) * MW - 0.03, GW - 0.005, GW + 0.005, VS + 0.03, VH - 0.03, Curtain.Vision);
                        const bool bPost0 = bFirst && (!Src.Front || L.bInner), bPost1 = bLast && (!Src.Front || R.bInner);
                        for (int32 K = bPost0 ? 1 : 0; K < NM; ++K)
                            Add(0, EKind::Frame, EKitMesh::Box, K * MW - 0.5 * Mw, K * MW + 0.5 * Mw, Out0, E, 0, H, Curtain.Bars, kMullionKg);
                        if (bPost0) Add(0, EKind::Frame, EKitMesh::Box, Ext0(E, Out0), FMath::Max(0.5 * Mw, Ext0(E, Out0) + Mw), Out0, E, 0, H, Curtain.Bars, kMullionKg);
                        if (bPost1) Add(0, EKind::Frame, EKitMesh::Box, FMath::Min(W - 0.5 * Mw, Ext1(E, Out0) - Mw), Ext1(E, Out0), Out0, E, 0, H, Curtain.Bars, kMullionKg);
                        CornerPosts(E, Mw, Out0, E, 0, H, Curtain.Bars, bPost1);
                        for (const double V : {VS, VH})
                            if (V > 0.2) Add(0, EKind::Frame, EKitMesh::Box, 0, W, Out0 + 0.02, Out0 + 0.14, V - 0.04, V + 0.04, Curtain.Bars, kMullionKg);
                        if (bTop) {
                            Add(0, EKind::Glass, EKitMesh::GlassShard, Ext0(E, Out0), Ext1(E, Out0), GW - 0.006, GW + 0.006, H, H + 1.0,
                                Curtain.Spandrel, kGlassKg);
                            Add(0, EKind::Frame, EKitMesh::Box, Ext0(E, Out0), Ext1(E, Out0), Out0 - 0.1, E + 0.02, H + 1.0, H + 1.08, Curtain.Bars,
                                kMullionKg);
                        }
                        break;
                    }
                    case EDestructFacade::GlassModern: {
                        // White slab-edge bands at every floor and floor-to-ceiling glass between them, with slim
                        // aluminium mullions; an office's floors are behind spandrel glass instead of the bands.
                        Pn.GlassDrift = 0.035f, Pn.FrameDrift = 0.07f, Pn.GlassKPa = 12.f, Pn.FrameKPa = 40.f;
                        Pn.bGrid = true;
                        Pn.ArealKg = 25.f;  // insulated glass units, heat-strengthened
                        constexpr double Db = 0.3, Dm = 0.17;
                        // (An office's glass stands where the bands' face would.)
                        const double Back = bBands ? 0.0 : Db - Dm;
                        const double E = Out0 + Db, GW = Out0 + Back + 0.085;
                        const double U0 = Ext0(E, Out0), U1 = Ext1(E, Out0);
                        const FKitLook& Vision = Src.Front ? Curtain.Vision : kBlueGlass;
                        if (bBands) {
                            if (S > 0) Add(0, EKind::Cladding, EKitMesh::Chunk, U0, U1, Out0, E, -0.2, 0.3, kWhiteBand, kBandKg);
                            if (bTop) Add(0, EKind::Cladding, EKitMesh::Chunk, U0, U1, Out0, E, H - 0.2, H + 0.9, kWhiteBand, kBandKg);
                        } else {
                            const double G0 = Ext0(GW, GW), G1 = Ext1(GW, GW);
                            if (S > 0) Add(0, EKind::Glass, EKitMesh::GlassShard, G0, G1, GW - 0.006, GW + 0.006, -0.2, 0.3, Curtain.Spandrel, kGlassKg);
                            if (bTop) {
                                Add(0, EKind::Glass, EKitMesh::GlassShard, G0, G1, GW - 0.006, GW + 0.006, H - 0.2, H + 0.9, Curtain.Spandrel, kGlassKg);
                                Add(0, EKind::Frame, EKitMesh::Box, U0, U1, Out0 + Back - 0.05, E + 0.02, H + 0.9, H + 0.98, Curtain.Bars, kMullionKg);
                            }
                        }
                        const int32 NM = Src.Front ? DestructFront::WindowsAcross(Front, W, NumBays) : FMath::Max(1, FMath::RoundToInt(W / 1.5));
                        const double MW = W / NM, V0 = S > 0 ? 0.3 : 0.0, V1 = H - 0.2;
                        const double B0 = bBands ? V0 : S > 0 ? -0.2 : 0.0;  // the mullions run on past the spandrels
                        Pn.Module = static_cast<float>(MW);
                        for (int32 K = 0; K < NM; ++K) Glass(K * MW + 0.02, (K + 1) * MW - 0.02, GW - 0.005, GW + 0.005, V0, V1, Vision);
                        const bool bPost0 = bFirst && (!Src.Front || L.bInner), bPost1 = bLast && (!Src.Front || R.bInner);
                        const double F1 = Out0 + Back + Dm;
                        for (int32 K = bPost0 ? 1 : 0; K < NM; ++K)
                            Add(0, EKind::Frame, EKitMesh::Box, K * MW - 0.025, K * MW + 0.025, Out0 + Back + 0.05, F1, B0, V1, kSilver, kMullionKg);
                        const double C0 = Ext0(F1, Out0), C1 = Ext1(F1, Out0);
                        if (bPost0) Add(0, EKind::Frame, EKitMesh::Box, C0, FMath::Max(0.03, C0 + 0.06), Out0, F1, B0, V1, kSilver, kMullionKg);
                        if (bPost1) Add(0, EKind::Frame, EKitMesh::Box, FMath::Min(W - 0.03, C1 - 0.06), C1, Out0, F1, B0, V1, kSilver, kMullionKg);
                        if (Src.Front) {
                            CornerPanes(GW, V0, V1, Vision);
                            CornerPosts(F1, 0.06, F1 - 0.12, F1, B0, V1, kSilver, bPost1);
                        }
                        break;
                    }
                    case EDestructFacade::Postwar1950s: {
                        // Brick (white, buff or red) with wide aluminium windows in pairs of bays; an office's or a
                        // school's wall of precast concrete, narrower windows in a tight grid. Shop windows at the street.
                        Pn.GlassDrift = 0.012f, Pn.FrameDrift = 0.045f, Pn.GlassKPa = 6.f, Pn.FrameKPa = 30.f;
                        constexpr double Dp = 0.3;
                        const double Face = Out0 + Dp;
                        const bool bGridWall = Front.Wall == EFrontWall::Concrete;
                        const int32 NWin = DestructFront::WindowsAcross(Front, W, NumBays);
                        const double Pier = bGridWall ? 0.45 : FMath::Max(0.6, W / NWin - 2.1);
                        const double B0 = In0(0.5 * Pier, Dp), B1 = In1(0.5 * Pier, Dp);
                        const double WW = (B1 - B0 - (NWin - 1) * Pier) / NWin;
                        const double VS = S == 0 ? 0.5 : bGridWall ? 0.8 : 0.9, VH = H - 0.45;
                        Pn.Module = static_cast<float>(FMath::Max(WW, 0.3));
                        const double U0 = Ext0(Face, Out0), U1 = Ext1(Face, Out0);
                        Clad(0, U0, U1, Out0, Face, S == 0 ? 0.0 : -0.45, VS, S == 0 ? WallMat(kGranite) : Panel1);
                        if (bTop) {
                            Clad(0, U0, U1, Out0, Face, VH, H + 0.9, Panel1);
                            Add(0, EKind::Frame, EKitMesh::Box, U0, U1, Out0 - 0.02, Face + 0.03, H + 0.9, H + 0.96, kFlashing, kSheetKg);
                        }
                        Clad(0, bFirst ? U0 : -0.5 * Pier, B0, Out0, Face, VS, VH, Panel1);
                        if (bLast) Clad(0, B1, U1, Out0, Face, VS, VH, Panel1);
                        if (WW < 0.3) break;
                        for (int32 K = 0; K < NWin; ++K) {
                            const double X0 = B0 + K * (WW + Pier);
                            if (K > 0) Clad(0, X0 - Pier, X0, Out0, Face, VS, VH, Panel1);
                            Window(X0, X0 + WW, VS, VH, Face - 0.14, kSilver, kClearGlass, Face, 0, kFlashing, kSheetKg);
                        }
                        break;
                    }
                    case EDestructFacade::Sheeting: {
                        // A shed: a dwarf wall of brick, coloured sheeting on girts over it, a strip of windows under the
                        // eaves; the end walls go up to the roof's slope in steps.
                        Pn.GlassDrift = 0.015f, Pn.FrameDrift = 0.08f, Pn.GlassKPa = 5.f, Pn.FrameKPa = 12.f;
                        const double Face = Out0 + 0.12;
                        const double U0 = Ext0(Face, Out0), U1 = Ext1(Face, Out0);
                        FKitLook Sheet = Panel1.Look;
                        Sheet.Surface = EKitSurface::Metal, Sheet.Roughness = 0.5f;
                        auto Skin = [&](double X0, double X1, double V0, double V1) {
                            Add(0, EKind::Cladding, EKitMesh::Box, X0, X1, Out0, Face, V0, V1, Sheet, kShedKg);
                        };
                        const double VH = H - 0.6, VS = FMath::Max(1.0, VH - 1.3);
                        Add(0, EKind::Cladding, EKitMesh::BrickCluster, U0, U1, Out0, Face + 0.1, 0, 1.0, kCommonBrick, kBrickKg);
                        const int32 NWin = DestructFront::WindowsAcross(Front, W, NumBays);
                        Pn.Module = static_cast<float>(W / NWin);
                        const int32 Step = FMath::Max(1, FMath::DivideAndRoundUp(NWin, 4));  // (sheets no wider than a lorry's load)
                        for (int32 K = 0; K < NWin; K += Step)
                            Skin(K == 0 ? U0 : K * W / NWin, K + Step >= NWin ? U1 : (K + Step) * W / NWin, 1.0, VS);
                        for (int32 K = 0; K < NWin; ++K)
                            Window(K * W / NWin, (K + 1) * W / NWin, VS, VH, Out0 + 0.06, kSilver, kClearGlass, Face, 0, kFlashing, kSheetKg);
                        Skin(U0, U1, VH, H + 0.1);
                        if (bTop && F.bGable) {
                            const double Rise = 0.5 * W * FMath::Tan(FMath::DegreesToRadians(6.0));  // as designArchetype's portals
                            constexpr int32 NG = 8;
                            for (int32 K = 0; K < NG; ++K) {
                                const double Mid = (K + 0.5) / NG;
                                Skin(K * W / NG, (K + 1) * W / NG, H + 0.1, H + 0.1 + Rise * (1.0 - FMath::Abs(2.0 * Mid - 1.0)));
                            }
                        }
                        break;
                    }
                    case EDestructFacade::Tenement1900: {
                        // Sash windows set back in the brick, brownstone sills and lintels; at the street a door and shop
                        // windows in painted cast iron; a pressed-metal cornice on brackets along the top of the front.
                        Pn.GlassDrift = 0.01f, Pn.FrameDrift = 0.04f, Pn.GlassKPa = 6.f, Pn.FrameKPa = 25.f;
                        double T2 = 0.1;
                        if (Src.Walkup) T2 = 0.5 * Src.Walkup->thickness[FMath::Min(S, int32(Src.Walkup->thickness.size()) - 1)];
                        else if (const int32* Mem = Between.Find(Ends(Pn.N[0], Pn.N[2]))) T2 = 0.5 * M.sections[M.members[*Mem].section].width;
                        const double VB = S == 0 ? 0.0 : Band, VT = H - Band;
                        if (F.bSolid) {
                            // A bearing wall in the strips it is simulated in, solid: its windows are set on its face,
                            // every second strip (the wall behind them carries on, as the design has it).
                            constexpr double WinW = 0.91;
                            Pn.Module = static_cast<float>(WinW);
                            if (!bBlocked && ((bAgainst ? NL - 2 - A : A) + (NL - 2) / 2) % 2 == 0) {
                                const double X0 = 0.5 * (W - WinW), V0 = S == 0 ? 0.9 : VB;
                                Window(X0, X0 + WinW, V0, VT, T2 + 0.015, kGreenPaint, kClearGlass, T2, 0.1, TenementTrim, kStoneKg);
                                Add(0, EKind::Cladding, EKitMesh::Chunk, X0 - 0.12, X0 + WinW + 0.12, T2, T2 + 0.08, VT, VT + 0.28, TenementTrim, kStoneKg);
                            }
                            if (bTop && !bBlocked) {
                                const double C0 = bFirst ? -F.End - T2 : 0.0, C1 = bLast ? W + F.End + T2 : W;
                                if (F.bFront) Add(2, EKind::Cladding, EKitMesh::Cornice, C0, C1, T2, T2 + 0.6, H - 0.05, H + Parapet, kPressedMetal, kSheetKg);
                                else Add(0, EKind::Cladding, EKitMesh::Chunk, C0, C1, -T2 - 0.03, T2 + 0.03, H + Parapet, H + Parapet + 0.06, TenementTrim, kStoneKg);
                            }
                            break;
                        }
                        const double U0 = HL, U1 = W - HR;
                        if (U1 - U0 < 0.4) break;  // a party wall: no openings
                        Pn.Module = static_cast<float>(U1 - U0);
                        const double Set = T2 - 0.15;  // the window, 15 cm back from the face
                        if (S == 0 && F.bFront) {
                            if (A == (NL - 1) / 2) {
                                Add(0, EKind::Frame, EKitMesh::Box, U0, U1, T2 - 0.25, T2 - 0.2, 0, 2.3, kDoor, 700.0);
                                Window(U0, U1, 2.3, VT, Set, kGreenPaint, kClearGlass, T2, 0, TenementTrim, kStoneKg);
                            } else {
                                Add(0, EKind::Frame, EKitMesh::Box, U0, U1, T2 - 0.3, T2 - 0.1, 0, 0.5, kGreenPaint, 500.0);
                                Window(U0, U1, 0.5, VT, Set, kGreenPaint, kClearGlass, T2, 0, TenementTrim, kStoneKg);
                            }
                        } else if (S == 0) {
                            // At the back of the ground storey: a painted panel up to the sill, a window over it.
                            Add(0, EKind::Frame, EKitMesh::Box, U0, U1, T2 - 0.3, T2 - 0.1, 0, 0.9, kGreenPaint, 500.0);
                            Window(U0, U1, 0.9, VT, Set, kGreenPaint, kClearGlass, T2, 0.06, TenementTrim, kStoneKg);
                        } else {
                            Window(U0, U1, VB, VT, Set, kGreenPaint, kClearGlass, T2, 0.06, TenementTrim, kStoneKg);
                        }
                        Add(0, EKind::Cladding, EKitMesh::Chunk, U0 - 0.12, U1 + 0.12, T2 - 0.05, T2 + 0.03, VT, VT + 0.28, TenementTrim, kStoneKg);
                        if (bTop) {
                            const double C0 = bFirst ? -HL : 0.0, C1 = bLast ? W + HR : W;
                            if (F.bFront) {
                                Add(2, EKind::Cladding, EKitMesh::Cornice, C0, C1, T2, T2 + 0.6, H - 0.05, H + Parapet, kPressedMetal, kSheetKg);
                                for (const double X : {0.0, 0.5 * W})
                                    Add(0, EKind::Cladding, EKitMesh::Box, X - 0.07, X + 0.07, T2, T2 + 0.45, H - 0.6, H - 0.05, kPressedMetal, 400.0);
                                if (bLast) Add(0, EKind::Cladding, EKitMesh::Box, W - 0.07, W + 0.07, T2, T2 + 0.45, H - 0.6, H - 0.05, kPressedMetal, 400.0);
                            } else {
                                Add(0, EKind::Cladding, EKitMesh::Chunk, C0, C1, -T2 - 0.03, T2 + 0.03, H + Parapet, H + Parapet + 0.06, TenementTrim,
                                    kStoneKg);
                            }
                        }
                        break;
                    }
                    case EDestructFacade::Precast1970s: {
                        // Bronze-anodised aluminium windows in the precast wall's openings, aluminium sill flashings, and
                        // a precast coping on the parapet.
                        Pn.GlassDrift = 0.012f, Pn.FrameDrift = 0.05f, Pn.GlassKPa = 6.f, Pn.FrameKPa = 25.f;
                        const double T2 = 0.5 * Wall;
                        const double U0 = HL, U1 = W - HR;
                        const double V0 = 0.5 * Band, V1 = H - 0.5 * Band;
                        Pn.Module = static_cast<float>(U1 - U0);
                        if (S == 0) Add(0, EKind::Cladding, EKitMesh::Chunk, U0, U1, -T2 + 0.02, T2 - 0.02, 0, V0, kPrecast, kPrecastKg);
                        Window(U0, U1, V0, V1, T2 - 0.085, kBrownAlu, kClearGlass, T2, 0, kPrecast, kPrecastKg);
                        Add(0, EKind::Frame, EKitMesh::Box, U0 - 0.02, U1 + 0.02, T2 - 0.05, T2 + 0.05, V0 - 0.03, V0, kFlashing, kFrameKg);
                        if (bTop)
                            Add(0, EKind::Cladding, EKitMesh::Chunk, bFirst ? -HL : 0.0, bLast ? W + HR : W, -T2 - 0.03, T2 + 0.03, H + Parapet,
                                H + Parapet + 0.06, kPrecast, kPrecastKg);
                        break;
                    }
                    default: break;
                }
                Pn.Count = Parts.Num() - Pn.First;
                if (Pn.Count == 0) continue;
                // Its parts by mesh, so each mesh's instances of a panel are one run (Apply).
                TArrayView<FPart> Mine(Parts.GetData() + Pn.First, Pn.Count);
                Algo::StableSortBy(Mine, &FPart::Mesh);
                const int32 Pid = Panels.Num();
                // What it hangs on: the members along its four edges.
                const uint32 Edges[4][2] = {{Pn.N[0], Pn.N[1]}, {Pn.N[2], Pn.N[3]}, {Pn.N[0], Pn.N[2]}, {Pn.N[1], Pn.N[3]}};
                for (const auto& E : Edges)
                    if (const int32* Mem = Between.Find(Ends(E[0], E[1]))) PanelsOn.Add(*Mem, Pid);
                Panels.Add(Pn);
                for (int32 I = Pn.First; I < Pn.First + Pn.Count; ++I) {
                    FPart& Pt = Parts[I];
                    const FTransform T = PartTransform(Pn, P, Pt);
                    DestructKit::SetFrame(Pt.Look, T);
                    Pt.Instance = Instances[Pt.Mesh].Add(T);
                    PartOf[Pt.Mesh].Add(I);
                    Placed.Add(T);
                }
            }
        }
    }
    for (int32 Mi = 0; Mi < kNumMeshes; ++Mi) {
        Data[Mi].SetNumUninitialized(PartOf[Mi].Num() * kKitFloats);
        for (int32 K = 0; K < PartOf[Mi].Num(); ++K) Parts[PartOf[Mi][K]].Look.Write(&Data[Mi][K * kKitFloats]);
    }
    Ms = (FPlatformTime::Seconds() - T0) * 1000.0;
}

void FDestructFacade::Corners(const FPanel& P, FVector Out[4]) const {
    for (int32 K = 0; K < 4; ++K) Out[K] = B.NodeLocal(P.N[K]);
}

void FDestructFacade::Create(TSharedPtr<FDestructFacadeLayout> Prepared) {
    Panels.Reset();
    Parts.Reset();
    Placed.Reset();
    LatePanels.Reset();
    Pending.Reset();
    PanelsOn.Reset();
    NumStanding = 0;
    for (UInstancedStaticMeshComponent* C : B.FacadeParts)
        if (C) C->ClearInstances();
    const EDestructFacade Style = B.FacadeStyle();
    if (Style == EDestructFacade::None || !B.Frame || B.FacadeParts.Num() != FDestructFacadeLayout::kNumMeshes || !DestructKit::IsMade()) return;
    const double T0 = FPlatformTime::Seconds();
    TSharedPtr<FDestructFacadeLayout> L = Prepared;
    if (!L || L->Style != Style) {
        L = MakeShared<FDestructFacadeLayout>();
        FBuildingFront Front;
        if (B.ArchetypeDesign) Front = DestructFront::Of(B.ArchetypeDesign->choice, B.ArchetypeDesign->seed);
        L->LayOut({B.Frame->model(), [this](uint32 N) { return B.NodeLocal(N); }, Style, B.Tower.Get(), B.WalkupDesign.Get(), B.BlockDesign.Get(),
                   B.ArchetypeDesign.Get(), B.ArchetypeDesign ? &Front : nullptr});
    }
    Panels = MoveTemp(L->Panels), Parts = MoveTemp(L->Parts), Placed = MoveTemp(L->Placed), PanelsOn = MoveTemp(L->PanelsOn);
    NumStanding = Parts.Num();
    for (int32 Mi = 0; Mi < FDestructFacadeLayout::kNumMeshes; ++Mi) {
        UInstancedStaticMeshComponent* C = B.FacadeParts[Mi];
        if (!C) continue;
        C->SetStaticMesh(DestructKit::Mesh(FDestructFacadeLayout::kMeshes[Mi]));
        C->SetMaterial(0, DestructKit::Material());
        C->SetNumCustomDataFloats(kKitFloats);
        if (Mi == kGlass) {
            // Light and Lumen's rays go through the glass (it lights the rooms); only cameras outside see it.
            C->SetCastShadow(false);
            C->bAffectDynamicIndirectLighting = false;
            C->bAffectDistanceFieldLighting = false;
            C->bVisibleInRayTracing = false;
        }
        const TArray<FTransform>& Xf = L->Instances[Mi];
        if (Xf.IsEmpty()) continue;
        C->PreAllocateInstancesMemory(Xf.Num());
        C->AddInstances(Xf, false, false, false);
        C->SetCustomData(0, Xf.Num() - 1, L->Data[Mi], false);
        C->MarkRenderStateDirty();
    }
    UE_LOG(LogDestructFacade, Log, TEXT("%s: facade %s, %d panels, %d parts (laid out in %.1f ms%s, all %.1f ms here)%s"), *B.GetName(),
           *StaticEnum<EDestructFacade>()->GetNameStringByValue(int64(Style)), Panels.Num(), Parts.Num(), L->Ms,
           L == Prepared ? TEXT(" on a worker") : TEXT(""), (FPlatformTime::Seconds() - T0) * 1000.0,
           B.ArchetypeDesign && B.ArchetypeDesign->inset > 0 && L->Reach > 0
               ? *FString::Printf(TEXT(", its face %.2f m outside the footprint"), L->Reach - B.ArchetypeDesign->inset)
               : TEXT(""));
}

void FDestructFacade::Place(int32 Pid, const FVector P[4]) {
    const FPanel& Pn = Panels[Pid];
    for (int32 I = Pn.First; I < Pn.First + Pn.Count; ++I) Placed[I] = Parts[I].bGone ? kHidden : PartTransform(Pn, P, Parts[I]);
    if (B.bDrawLate) {
        if (!Panels[Pid].bLate) {
            Panels[Pid].bLate = true;
            LatePanels.Add(Pid);
        }
    } else {
        Apply(Pid);
    }
}

void FDestructFacade::Apply(int32 Pid) {
    FPanel& Pn = Panels[Pid];
    Pn.bLate = false;
    TArray<FTransform, TInlineAllocator<32>> Run;
    for (int32 I = Pn.First; I < Pn.First + Pn.Count;) {
        const uint8 Mesh = Parts[I].Mesh;
        const int32 Start = Parts[I].Instance;
        Run.Reset();
        int32 J = I;
        for (; J < Pn.First + Pn.Count && Parts[J].Mesh == Mesh; ++J) Run.Add(Placed[J]);
        if (UInstancedStaticMeshComponent* C = B.FacadeParts[Mesh])
            C->BatchUpdateInstancesTransforms(Start, TArray<FTransform>(Run), false, false, true);
        I = J;
    }
}

void FDestructFacade::DrawLate() {
    for (const int32 Pid : LatePanels) Apply(Pid);
    LatePanels.Reset();
}

void FDestructFacade::Sync(bool bAll) {
    if (Panels.IsEmpty()) return;
    for (int32 Pid = 0; Pid < Panels.Num(); ++Pid) {
        FPanel& Pn = Panels[Pid];
        if (Pn.State >= 2) continue;
        FVector P[4];
        Corners(Pn, P);
        bool bMoved = bAll;
        for (int32 K = 0; K < 4 && !bMoved; ++K) bMoved = (FVector3f(P[K]) - Pn.Synced[K]).SizeSquared() > kMinMove2;
        if (!bMoved) continue;
        // How far it is out of square (racking: the storey's drift), stretched or squeezed along its edges, or out of its
        // plane (one corner off the others'), and whether a corner has come away from every member.
        uint8 Want = Pn.State;
        double Drift = 0, Stretch = 0, Warp = 0, PaneWarp = 0;
        // (Not "a corner node with no member left": when a connection lets go, the solver moves the member's end to a node
        // of its own, and the column still stands where the old node was. A member that has gone is MemberGone's.)
        {
            const double W = Pn.W0 * 100.0, H = Pn.H0 * 100.0;
            const double D1 = FVector::DistSquared(P[0], P[3]), D2 = FVector::DistSquared(P[1], P[2]);
            Drift = FMath::Abs(D1 - D2) / (4.0 * W) / H;
            Stretch = FMath::Max(FMath::Max(FMath::Abs(FVector::Dist(P[0], P[1]) / W - 1.0), FMath::Abs(FVector::Dist(P[2], P[3]) / W - 1.0)),
                                              FMath::Max(FMath::Abs(FVector::Dist(P[0], P[2]) / H - 1.0), FMath::Abs(FVector::Dist(P[1], P[3]) / H - 1.0)));
            const FVector Nrm = FVector::CrossProduct(P[1] - P[0], P[2] - P[0]).GetSafeNormal();
            // Warp: one corner out of the others' plane. Frames and cladding span the whole bay and take all of it; a pane
            // takes its share of the twist (bilinear: in proportion to its width), and turns rigidly with the rest.
            const double Off = FMath::Abs(FVector::DotProduct(P[3] - P[0], Nrm));
            const double Mw = FMath::Min<double>(Pn.Module * 100.0, W);
            Warp = Off / FMath::Sqrt(W * W + H * H);
            PaneWarp = Off * (Mw / W) / FMath::Sqrt(Mw * Mw + H * H);
            if (Drift > Pn.FrameDrift || Stretch > 0.06 || Warp > 0.06) Want = 2;
            else if (Want < 1 && (Drift > Pn.GlassDrift || Stretch > 0.02 || PaneWarp > 0.02)) Want = 1;
        }
        if (Want > Pn.State && LoggedWhy[Want - 1] < 6) {
            ++LoggedWhy[Want - 1];
            UE_LOG(LogDestructFacade, Log,
                   TEXT("%s: facade panel %d (nodes %u %u %u %u) breaks to %d: drift %.4f, stretch %.4f, warp %.4f (a pane's %.4f)"),
                   *B.GetName(), Pid, Pn.N[0], Pn.N[1], Pn.N[2], Pn.N[3], Want, Drift, Stretch, Warp, PaneWarp);
        }
        if (Want > Pn.State && !Break(Pid, Want, nullptr)) Queue({Pid, Want, 0.0, false, {}});
        if (Pn.State >= 2) continue;
        Place(Pid, P);
        for (int32 K = 0; K < 4; ++K) Pn.Synced[K] = FVector3f(P[K]);
    }
}

void FDestructFacade::Tick() {
    ++FrameNo;
    ShardsFrame = PiecesFrame = 0;
    if (BrokenGlass != LoggedGlass || BrokenAll != LoggedAll) {
        UE_LOG(LogDestructFacade, Log, TEXT("%s: facade: %d panels have lost their glass, %d everything (%d shards, %d pieces)"), *B.GetName(),
               BrokenGlass, BrokenAll, ShardsAll, PiecesAll);
        LoggedGlass = BrokenGlass, LoggedAll = BrokenAll;
    }
    Process();
}

void FDestructFacade::Process() {
    if (Pending.IsEmpty()) return;
    const double Now = B.GetWorld() ? B.GetWorld()->GetTimeSeconds() : 0.0;
    for (int32 K = 0; K < Pending.Num();) {
        const FPending E = Pending[K];
        if (E.Time > Now || Panels[E.Panel].State >= E.Want) {
            if (Panels[E.Panel].State >= E.Want) Pending.RemoveAtSwap(K, EAllowShrinking::No);
            else ++K;
            continue;
        }
        if (!Break(E.Panel, E.Want, E.bBlast ? &E.Blast : nullptr)) break;  // (this frame's debris is spent)
        Pending.RemoveAtSwap(K, EAllowShrinking::No);
    }
}

void FDestructFacade::Queue(const FPending& E) {
    // One break waiting a panel: the worse one, and the sooner.
    for (FPending& Has : Pending)
        if (Has.Panel == E.Panel) {
            if (E.Want > Has.Want) Has.Want = E.Want, Has.bBlast = E.bBlast, Has.Blast = E.Blast;
            Has.Time = FMath::Min(Has.Time, E.Time);
            return;
        }
    Pending.Add(E);
}

void FDestructFacade::MemberGone(int32 Member) {
    TArray<int32, TInlineAllocator<8>> On;
    PanelsOn.MultiFind(Member, On);
    for (const int32 Pid : On) {
        if (Panels[Pid].State >= 2) continue;
        if (LoggedWhy[1] < 6) {
            ++LoggedWhy[1];
            UE_LOG(LogDestructFacade, Log, TEXT("%s: facade panel %d breaks to 2: member %d along its edge has gone"), *B.GetName(), Pid, Member);
        }
        if (!Break(Pid, 2, nullptr)) Queue({Pid, 2, 0.0, false, {}});
    }
}

void FDestructFacade::ApplyBlast(const FVector& WorldLocation, double KgTnt) {
    if (Panels.IsEmpty() || KgTnt <= 0) return;
    const FVector At = B.Members->GetComponentTransform().InverseTransformPosition(WorldLocation);
    const double Reach = dc::physics::blastReach(KgTnt) * 100.0;
    const double Now = B.GetWorld() ? B.GetWorld()->GetTimeSeconds() : 0.0;
    int32 Hit = 0;
    for (int32 Pid = 0; Pid < Panels.Num(); ++Pid) {
        FPanel& Pn = Panels[Pid];
        if (Pn.State >= 2) continue;
        FVector P[4];
        Corners(Pn, P);
        const FVector Mid = 0.25 * (P[0] + P[1] + P[2] + P[3]);
        if (FVector::Dist(At, Mid) - 0.5 * FVector::Dist(P[0], P[3]) > Reach) continue;
        // The panel's nearest point to the charge, and the pressure there: the incident overpressure (Kinney & Graham),
        // reflected off the pane by as much as it faces the charge, to about twice at normal incidence (the low-pressure
        // limit; UFC 3-340-02 figure 2-193). A charge inside loads the glass from inside: it goes outward.
        const FVector X = P[1] - P[0], Z = P[2] - P[0];
        const double S = FMath::Clamp(FVector::DotProduct(At - P[0], X) / FMath::Max(X.SizeSquared(), 1.0), 0.0, 1.0);
        const double T = FMath::Clamp(FVector::DotProduct(At - P[0], Z) / FMath::Max(Z.SizeSquared(), 1.0), 0.0, 1.0);
        const FVector Near = FMath::Lerp(FMath::Lerp(P[0], P[1], S), FMath::Lerp(P[2], P[3], S), T);
        const FVector Out = FVector::CrossProduct(Z, X).GetSafeNormal();
        const FVector To = At - Near;
        const double R = FMath::Max(To.Size() / 100.0, 0.1);
        const double Cos = FMath::Abs(FVector::DotProduct(Out, To.GetSafeNormal()));
        const double KPa = dc::physics::blastOverpressure(R, KgTnt) * (1.0 + Cos) / 1e3;
        const uint8 Want = KPa > Pn.FrameKPa ? 2 : KPa > Pn.GlassKPa ? 1 : 0;
        if (Want <= Pn.State) continue;
        ++Hit;
        Queue({Pid, Want, Now + R / kSound, true, {At, KgTnt}});
    }
    if (Hit)
        UE_LOG(LogDestructFacade, Log, TEXT("%s: facade: a blast of %.1f kg TNT breaks %d panels' glass or more"), *B.GetName(), KgTnt, Hit);
    Process();  // (those it reaches at once)
}

FVector FDestructFacade::BlastPush(const FTransform& T, double ArealKg, const FBlast* Blast) const {
    if (!Blast) return FVector::ZeroVector;
    // The blast's impulse on the piece's face (reflected as its pressure is), over its mass per m^2: m/s, away from
    // the charge; capped (the impulse of a near charge is spent breaking it, Blast.h's breachFragmentSpeed covers that).
    const FVector Away = T.GetLocation() - Blast->At;
    const double R = FMath::Max(Away.Size() / 100.0, 0.1);
    const double Cos = FMath::Abs(FVector::DotProduct(T.GetRotation().GetAxisY(), Away.GetSafeNormal()));
    const double Speed = FMath::Min(dc::physics::blastImpulse(R, Blast->Kg) * (1.0 + Cos) / FMath::Max(ArealKg, 1.0), 80.0);
    return Away.GetSafeNormal() * Speed * 100.0;
}

bool FDestructFacade::Break(int32 Pid, uint8 Want, const FBlast* Blast) {
    FPanel& Pn = Panels[Pid];
    if (Want <= Pn.State) return true;
    if (ShardsFrame >= kShardsPerFrame || PiecesFrame >= kPiecesPerFrame) return false;
    FVector P[4];
    Corners(Pn, P);
    ADestructDebris* D = B.Debris();
    const FTransform& ToWorld = B.Members->GetComponentTransform();
    FVector Vel = FVector::ZeroVector;  // cm/s, component space
    for (int32 K = 0; K < 4; ++K) Vel += 0.25 * B.NodeVelocity(Pn.N[K]);
    double CamM = 1e9;
    if (const APlayerCameraManager* Cam = B.GetWorld() ? UGameplayStatics::GetPlayerCameraManager(B.GetWorld(), 0) : nullptr)
        CamM = FVector::Dist(ToWorld.InverseTransformPosition(Cam->GetCameraLocation()), 0.25 * (P[0] + P[1] + P[2] + P[3])) / 100.0;
    // Further off, a curtain wall panel's mullions and transoms come away together, as the grid they are bolted into:
    // one piece in the debris world, drawn as a frame, not a dozen 4-9 m bars (which, a thousand of them on a fallen
    // tower's pile, kept it from ever coming to rest).
    const bool bTogether = Want >= 2 && Pn.bGrid && CamM >= 30.0;
    FPart Grid;
    int32 GridFirst = INDEX_NONE, GridCount = 0;
    for (int32 I = Pn.First; I < Pn.First + Pn.Count; ++I) {
        FPart& Pt = Parts[I];
        if (Pt.bGone || (Want < 2 && Pt.Kind != EKind::Glass)) continue;
        Pt.bGone = true;
        --NumStanding;
        if (!D) continue;
        if (bTogether && Pt.Kind == EKind::Frame) {
            if (GridCount++ == 0) {
                Grid = Pt, GridFirst = I;
            } else {
                Grid.Lo = Grid.Lo.ComponentMin(Pt.Lo), Grid.Hi = Grid.Hi.ComponentMax(Pt.Hi);
                Grid.Kg += Pt.Kg;
            }
            continue;
        }
        const FTransform T = PartTransform(Pn, P, Pt);
        if (Pt.Kind == EKind::Glass) Shatter(Pt, I, T, Vel, CamM, Blast, Pn.ArealKg);
        else Fall(Pt, I, T, Vel, CamM, Blast);
    }
    if (GridCount > 0) {
        if (GridCount > 1) {
            // Torn off and falling, a grid of slender aluminium bars doesn't stay a flat 3-4 m plate: it folds about its
            // weakest bars into a bundle as long as its longest ones, here 0.6 x 0.3 m across, mass unchanged. (Left
            // flat, 160 of these light plates spanning a pile's members kept its load shifting: it took up to 120 s and
            // more to come to rest, against 17 s without the facades.)
            Grid.Falls = EKitMesh::WindowFrame;
            const FVector3f Mid = 0.5f * (Grid.Lo + Grid.Hi), Size = Grid.Hi - Grid.Lo;
            const bool bTall = Size.Z >= Size.X;
            const FVector3f Half = 0.5f * FVector3f(bTall ? FMath::Min(Size.X, 0.6f) : Size.X, FMath::Max(Size.Y, 0.3f),
                                                    bTall ? Size.Z : FMath::Min(Size.Z, 0.6f));
            Grid.Lo = Mid - Half, Grid.Hi = Mid + Half;
        }
        Fall(Grid, GridFirst, PartTransform(Pn, P, Grid), Vel, CamM, Blast);
    }
    if (Pn.State < 1) ++BrokenGlass;
    if (Want >= 2) ++BrokenAll;
    Pn.State = Want;
    Place(Pid, P);
    return true;
}

void FDestructFacade::Shatter(const FPart& Pt, int32 Index, const FTransform& T, const FVector& Vel, double CamM, const FBlast* Blast,
                              double ArealKg) {
    // Shards by how near the camera is (what can be seen breaking: past 100 m a pane is a few pixels, and goes without
    // any), within the frame's and the building's budgets.
    int32 N = CamM < 15.0 ? 6 : CamM < 40.0 ? 2 : CamM < 100.0 ? 1 : 0;
    if (!(CVarFacadeDebris.GetValueOnGameThread() & 1)) N = 0;
    N = FMath::Min(N, FMath::Min(kShardsPerFrame - ShardsFrame, kShardsMax - ShardsAll));
    if (N <= 0) return;
    const FVector S = T.GetScale3D();  // m: along, out, up
    const int32 NX = FMath::Max(1, FMath::RoundToInt(FMath::Sqrt(N * S.X / FMath::Max(S.Z, 0.05)))), NY = FMath::Max(1, FMath::DivideAndRoundUp(N, NX));
    const FQuat Q = T.GetRotation();
    const FVector EX = Q.GetAxisX(), EY = Q.GetAxisY(), EZ = Q.GetAxisZ();
    const FTransform& ToWorld = B.Members->GetComponentTransform();
    const FVector Push = BlastPush(T, ArealKg, Blast);
    for (int32 I = 0; I < NX; ++I)
        for (int32 J = 0; J < NY; ++J) {
            const uint32 H = uint32(Index) * 977u + uint32(I) * 31u + uint32(J);
            const double CU = ((I + 0.5) / NX - 0.5 + 0.3 * (Hash(H, 1) - 0.5) / NX) * S.X;
            const double CV = ((J + 0.5) / NY - 0.5 + 0.3 * (Hash(H, 2) - 0.5) / NY) * S.Z;
            const double SX = S.X / NX * (0.75 + 0.45 * Hash(H, 3)), SY = S.Z / NY * (0.75 + 0.45 * Hash(H, 4));
            const double Ang = 2.0 * UE_DOUBLE_PI * Hash(H, 5);
            const FVector XS = EX * FMath::Cos(Ang) + EZ * FMath::Sin(Ang);
            const FVector YS = FVector::CrossProduct(EY, XS);
            const FTransform Shard(FMatrix(XS, YS, EY, FVector::ZeroVector).ToQuat(), T.GetLocation() + EX * (CU * 100.0) + EZ * (CV * 100.0),
                                   FVector(SX, SY, 0.02));
            // Falling out of a racked frame, they pop out a little; a blast throws them.
            const FVector Spread = FVector(Hash(H, 6) - 0.5, Hash(H, 7) - 0.5, Hash(H, 8) - 0.5) * 60.0 + EY * (30.0 * Hash(H, 9));
            const FVector Spin = FVector(Hash(H, 10) - 0.5, Hash(H, 11) - 0.5, Hash(H, 12) - 0.5) * 12.0;
            const double Kg = SX * SY * ArealKg;
            // Falling glass shatters at the first thing it hits into fragments too small to keep: the debris world drops
            // it as soon as its velocity shows a hit, or once it has fallen to the ground (h + vz t - g t^2 / 2 = 0) and
            // 1.5 s more at the latest. (Kept as rigid plates of up to tens of kilograms until they reached the ground,
            // they knocked the collapsing frame about and left piles that took several times as long to come to rest.)
            const FVector V = Vel + Push + Spread;
            const double H0 = FMath::Max(Shard.GetLocation().Z / 100.0, 0.0), Vz = V.Z / 100.0;
            const double Life = (Vz + FMath::Sqrt(Vz * Vz + 2.0 * 9.81 * H0)) / 9.81 + 1.5;
            B.SpawnDebrisLater(Shard * ToWorld, Kg, ToWorld.TransformVectorNoScale(V), Pt.Look, EKitMesh::GlassShard,
                               ToWorld.TransformVectorNoScale(Spin), static_cast<float>(Life));
            ++ShardsFrame, ++ShardsAll;
        }
}

void FDestructFacade::Fall(const FPart& Pt, int32 Index, const FTransform& T, const FVector& Vel, double CamM, const FBlast* Blast) {
    // Cladding in pieces of about 0.8 m (stone and terracotta as broken lumps, brick still bedded in clusters); bars,
    // frames and cornices whole, or in lengths of up to 2.5 m.
    if (PiecesFrame >= kPiecesPerFrame || PiecesAll >= kPiecesMax || !(CVarFacadeDebris.GetValueOnGameThread() & 2)) return;
    const FVector S = T.GetScale3D();
    int32 NU = 1, NV = 1;
    if (Pt.Falls == EKitMesh::Chunk || Pt.Falls == EKitMesh::BrickCluster) {
        const double Size = CamM < 30.0 ? 0.8 : 2.0;  // (further off, bigger pieces: the same look for less debris)
        NU = FMath::Clamp(FMath::RoundToInt(S.X / Size), 1, 6);
        NV = FMath::Clamp(FMath::RoundToInt(S.Z / Size), 1, 6);
    } else if (CamM >= 30.0) {
        // Bars and frames whole.
    } else if (S.X >= S.Z) {
        NU = FMath::Clamp(FMath::CeilToInt(S.X / 2.5), 1, 4);
    } else {
        NV = FMath::Clamp(FMath::CeilToInt(S.Z / 2.5), 1, 4);
    }
    while (NU * NV > FMath::Max(1, FMath::Min(kPiecesPerFrame - PiecesFrame, kPiecesMax - PiecesAll))) {
        if (NU >= NV && NU > 1) --NU;
        else if (NV > 1) --NV;
        else break;
    }
    const FTransform& ToWorld = B.Members->GetComponentTransform();
    const double Areal = Pt.Kg / FMath::Max(S.X * S.Z, 0.01);
    const FVector Push = BlastPush(T, Areal, Blast);
    const FQuat Q = T.GetRotation();
    for (int32 I = 0; I < NU; ++I)
        for (int32 J = 0; J < NV; ++J) {
            const FVector Off = Q.RotateVector(FVector(((I + 0.5) / NU - 0.5) * S.X, 0.0, ((J + 0.5) / NV - 0.5) * S.Z) * 100.0);
            const FTransform Piece(Q, T.GetLocation() + Off, FVector(S.X / NU, S.Y, S.Z / NV));
            FKitLook L = Pt.Look;
            DestructKit::SetFrame(L, Piece);
            const uint32 H = uint32(Index) * 131u + uint32(I) * 7u + uint32(J);
            const FVector Spin = FVector(Hash(H, 1) - 0.5, Hash(H, 2) - 0.5, Hash(H, 3) - 0.5) * 3.0;
            B.SpawnDebrisLater(Piece * ToWorld, Pt.Kg / (NU * NV), ToWorld.TransformVectorNoScale(Vel + Push), L, Pt.Falls, ToWorld.TransformVectorNoScale(Spin));
            ++PiecesFrame, ++PiecesAll;
        }
}
