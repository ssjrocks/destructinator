// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
#include "DestructFront.h"

using dc::structure::Archetype;
using dc::structure::ArchetypeChoice;
using dc::structure::BuildingUse;

namespace DestructFront {

FBuildingFront Of(const ArchetypeChoice& C, uint32 Seed) {
    const uint32 Hash = Seed * 2654435761u >> 7;
    FBuildingFront F;
    // Pre-war walls: brownstone and red brick in the 19th century; limestone, terracotta and buff brick on tall
    // buildings; any of them, or red brick, on low ones.
    const EFrontWall Prewar = C.height >= 40.0 ? (Hash % 2 ? EFrontWall::Limestone : EFrontWall::BuffBrick)
                              : C.year < 1900  ? (Hash % 2 ? EFrontWall::Brownstone : EFrontWall::RedBrick)
                              : Hash % 3 == 0  ? EFrontWall::Limestone
                              : Hash % 3 == 1  ? EFrontWall::RedBrick
                                               : EFrontWall::BuffBrick;
    const EFrontWall Glass = Hash % 3 == 0 ? EFrontWall::GlassGreen : EFrontWall::GlassBlue;
    const EFrontWall Plain = Hash % 2 ? EFrontWall::Concrete : EFrontWall::WhiteBrick;
    switch (C.archetype) {
        case Archetype::BrickJoist:
            F.Style = EDestructFacade::Tenement1900, F.Wall = Prewar;
            break;
        case Archetype::RivetedSteel:
            F.Style = EDestructFacade::Masonry1930s, F.Wall = Prewar;
            break;
        case Archetype::SteelCoreOffice:
            // Curtain walls from the mid 1950s on the tall ones (Lever House is of 1952, Seagram of 1958); the first
            // post-war offices and low ones have brick or precast walls.
            if (C.year >= 1955 && C.height >= 45.0) {
                F.Style = C.year < 1980 ? EDestructFacade::CurtainWall1960s : EDestructFacade::GlassModern;
                F.Wall = Glass;
            } else {
                F.Style = EDestructFacade::Postwar1950s, F.Wall = C.year < 1950 ? Prewar : Plain;
            }
            break;
        case Archetype::Supertall:
            F.Style = EDestructFacade::GlassModern, F.Wall = Glass;
            break;
        case Archetype::FlatSlab:
            // Apartment houses in white, buff or red brick (the city's "white-brick buildings" of the 1950s to 70s);
            // tall ones all glass between their slabs' edges since the 1980s.
            if (C.year >= 1985 && C.height >= 45.0) {
                F.Style = EDestructFacade::GlassModern, F.Wall = Glass, F.bBands = true;
            } else {
                F.Style = EDestructFacade::Postwar1950s;
                F.Wall = C.year < 1950                                               ? Prewar
                         : C.use == BuildingUse::Residential && C.year < 1985 && Hash % 2 ? (Hash % 4 == 1 ? EFrontWall::BuffBrick : EFrontWall::RedBrick)
                         : C.use == BuildingUse::Residential                         ? EFrontWall::WhiteBrick
                                                                                     : Plain;
            }
            break;
        case Archetype::SteelPortal:
            F.Style = EDestructFacade::Sheeting, F.Wall = Plain;
            break;
    }
    return F;
}

const FKitLook& WallLook(EFrontWall Wall) {
    auto Look = [](float R, float G, float B, float Metallic, float Roughness, EKitSurface Surface) {
        FKitLook L;
        L.R = R, L.G = G, L.B = B, L.Metallic = Metallic, L.Roughness = Roughness, L.Surface = Surface;
        return L;
    };
    // Brick and stone as measured albedos of the materials (sRGB of photographs converted to linear). Curtain walls:
    // dark, part metallic, smooth (a whole wall's average, for massing).
    static const FKitLook Looks[] = {
        Look(0.035f, 0.045f, 0.055f, 0.6f, 0.12f, EKitSurface::Glass),  // glass curtain wall, blue-grey
        Look(0.05f, 0.06f, 0.05f, 0.5f, 0.15f, EKitSurface::Glass),     // glass curtain wall, green-grey
        Look(0.36f, 0.35f, 0.32f, 0.f, 0.85f, EKitSurface::Precast),    // precast concrete
        Look(0.50f, 0.48f, 0.43f, 0.f, 0.85f, EKitSurface::Brick),      // white brick
        Look(0.48f, 0.44f, 0.36f, 0.f, 0.8f, EKitSurface::Stone),       // limestone and terracotta
        Look(0.42f, 0.30f, 0.19f, 0.f, 0.85f, EKitSurface::Brick),      // buff brick
        Look(0.30f, 0.10f, 0.065f, 0.f, 0.85f, EKitSurface::Brick),     // red brick
        Look(0.16f, 0.09f, 0.065f, 0.f, 0.85f, EKitSurface::Stone),     // brownstone
    };
    static_assert(UE_ARRAY_COUNT(Looks) == int32(EFrontWall::Count));
    return Looks[FMath::Min<int32>(int32(Wall), UE_ARRAY_COUNT(Looks) - 1)];
}

int32 WindowsAcross(const FBuildingFront& Front, double W, int32 Panels) {
    double Module = 1.5;
    switch (Front.Style) {
        case EDestructFacade::Tenement1900: return 1;  // (between its brick piers)
        case EDestructFacade::Masonry1930s: return FMath::Max(1, FMath::RoundToInt((W - 0.9) / (Panels > 500 ? 2.6 : 1.75)));
        case EDestructFacade::Postwar1950s: Module = Front.Wall == EFrontWall::Concrete ? 2.1 : 3.2; break;
        case EDestructFacade::Sheeting: Module = 2.2; break;
        default: Module = Panels > 700 ? 3.0 : Panels > 350 ? 2.2 : 1.5; break;
    }
    return FMath::Max(1, FMath::RoundToInt(W / Module));
}

int32 PerimeterBays(const dc::structure::ArchetypeBuilding& D) {
    const int32 NX = int32(D.gridX.size()) - 1, NY = int32(D.gridY.size()) - 1;
    int32 N = 0;
    for (int32 J = 0; J < NY; ++J)
        for (int32 I = 0; I < NX; ++I)
            if (D.bay(I, J)) N += !D.bay(I - 1, J) + !D.bay(I + 1, J) + !D.bay(I, J - 1) + !D.bay(I, J + 1);
    return N;
}

dc::structure::ArchetypeOptions Options() {
    dc::structure::ArchetypeOptions O;
    O.insetEdge = true;
    return O;
}

FPattern PatternOf(const dc::map::BuildingRecord& R) {
    dc::structure::ArchetypeOptions O = Options();
    O.layoutOnly = true;
    const dc::structure::ArchetypeBuilding D = dc::structure::designArchetype(R, O);
    FPattern P;
    P.Front = Of(D.choice, D.seed);
    if (D.gridX.size() < 2 || D.gridY.size() < 2 || D.levels.size() < 2) return P;
    P.bDrawn = true;
    P.Yaw = D.yaw, P.Inset = D.inset;
    P.BayX = D.gridX[1] - D.gridX[0], P.BayY = D.gridY[1] - D.gridY[0];
    P.SpansY = int32(D.gridY.size()) - 1;
    P.Ground = D.levels[1], P.Typical = D.levels.size() > 2 ? D.levels[2] - D.levels[1] : D.levels[1];
    P.Floors = int32(D.levels.size()) - 1;
    P.Panels = PerimeterBays(D) * P.Floors;
    return P;
}

FWallPattern WallOf(const FPattern& P, double Len, const Eigen::Vector2d& Dir) {
    FWallPattern W;
    if (!P.bDrawn) return W;
    const bool bAlongX = FMath::Abs(Dir.x() * FMath::Cos(P.Yaw) + Dir.y() * FMath::Sin(P.Yaw)) > UE_DOUBLE_INV_SQRT_2;
    const double Clear = Len - 2.0 * P.Inset;
    if (P.Front.Style == EDestructFacade::Tenement1900) {
        constexpr double WinW = 0.91;
        if (bAlongX) {
            // A bearing wall: a window at every second joint between its strips (LayOut, bSolid).
            const int32 Strips = FMath::RoundToInt(Clear / P.BayX);
            const int32 First = ((Strips - 2) / 2) % 2;
            if (Strips < 2) return W;
            W.Pitch = 2.0 * P.BayX, W.Start = P.Inset + First * P.BayX;
            W.Bays = (Strips - 2 - First) / 2 + 1;
        } else {
            // A front: windows between piers, as many as the designer gives its spans.
            const int32 Spans = FMath::Max(1, FMath::RoundToInt(Clear / P.BayY));
            const int32 N = Spans * FMath::Max(1, FMath::RoundToInt(P.BayY / 2.54));
            const double Pier = (Len - N * WinW) / (N + 1);
            if (Pier < 0.2) return W;
            W.Pitch = Pier + WinW, W.Start = 0.5 * Pier, W.Bays = N;
        }
        return W;
    }
    const double Bay = bAlongX ? P.BayX : P.BayY;
    if (Clear < 0.4 * Bay || Clear < 1.8) return W;
    W.Bays = FMath::Max(1, FMath::RoundToInt(Clear / Bay));
    W.Start = P.Inset, W.Pitch = Clear / W.Bays;
    W.Windows = WindowsAcross(P.Front, W.Pitch, P.Panels);
    return W;
}

int32 PatternCode(const FBuildingFront& F) {
    int32 Style = 0;
    switch (F.Style) {
        case EDestructFacade::Tenement1900: Style = 1; break;
        case EDestructFacade::Masonry1930s: Style = 2; break;
        case EDestructFacade::CurtainWall1960s: Style = 3; break;
        case EDestructFacade::GlassModern: Style = F.bBands ? 5 : 4; break;
        case EDestructFacade::Postwar1950s: Style = 6; break;
        case EDestructFacade::Sheeting: Style = 7; break;
        default: return 0;
    }
    return 16 * Style + int32(F.Wall);
}

double TopAt(const FNearby& Near, double X, double Y) {
    double Top = -1e9;
    for (const FNear& N : Near) {
        bool bIn = false;
        for (size_t I = 0, J = N.Ring.size() - 1; I < N.Ring.size(); J = I++) {
            const Eigen::Vector2d &A = N.Ring[I], &B = N.Ring[J];
            if ((A.y() > Y) != (B.y() > Y) && X < A.x() + (Y - A.y()) * (B.x() - A.x()) / (B.y() - A.y())) bIn = !bIn;
        }
        if (bIn) Top = FMath::Max(Top, N.Top);
    }
    return Top;
}

}  // namespace DestructFront
