// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The modular kit buildings and debris are drawn with (docs/kit.md): a few Nanite meshes, each a 1 m unit like the
// engine's cube (so an instance's scale is its size in metres, and the debris world's box for it is the same), and
// one material, M_Kit, that draws every surface from per-instance data: brickwork, concrete, stone, terracotta,
// steel, timber, glass and painted metal, with patterns in real units that run on from one box to the next.
//
// The meshes are made in code (DestructKitBuilder.cpp, the editor's dc.MakeKit command, run by
// tools/editor/make_kit.py) and saved under /Game/Destruct/Kit; the material is made by make_kit.py.
#pragma once

#include "CoreMinimal.h"

class UMaterialInterface;
class UStaticMesh;

// The kit's meshes. Each fills the box from -50 to 50 cm on every axis (rebar may stand out of a broken end).
enum class EKitMesh : uint8 {
    Box,           // a sharp box: members, walls, slabs, glass panes, panels
    BoxChamfer,    // a box with chamfered edges: sills, lintels, copings, brackets, mullions, piers
    Cornice,       // a moulded cornice along X: Y out from the wall (the wall at -Y), Z up
    WindowFrame,   // a window's frame: a ring in the X-Z plane, bars 6 % of its size, a meeting rail across the middle
    Chunk,         // a broken lump, every face fractured
    ConcreteEnd,   // a length of concrete member broken at +X, four bars standing out of the break
    SlabEdge,      // a piece of slab (thickness along Z) broken along its +X and +Y edges
    BrickCluster,  // bricks and mortar in a stepped cluster, courses along Z, the wall's face along X
    BrickFew,      // two bricks and a broken one, with their mortar
    SteelI,        // an I-section (depth along Y, flanges across Z) torn at +X
    SteelBox,      // a hollow box section torn at +X
    TimberEnd,     // a joist or board splintered at +X, grain along X
    GlassShard,    // a broken piece of a pane, thickness along Z
    GlassPane,     // a pane in its frame: one face, looking out along +Y (from inside its back is culled: the room sees out)
    Count
};

// What M_Kit draws on a surface (custom data 5).
enum class EKitSurface : uint8 {
    Plain = 0,       // colour, metallic and roughness as given (inspect colours)
    Concrete = 1,    // cast concrete: blotches, fine aggregate, formwork joints; aggregate and bar ends where broken
    Brick = 2,       // brickwork in running bond with recessed mortar joints
    Stone = 3,       // ashlar: limestone or brownstone blocks with fine joints
    Terracotta = 4,  // glazed terracotta blocks
    Steel = 5,       // primer paint or mill scale with rust where worn; bright steel where cut or torn
    Wood = 6,        // grain along local X; boards across the face looking up
    Glass = 7,       // glazing: dark, smooth, reflective; green at a broken edge
    Metal = 8,       // painted or anodised sheet and sections
    Precast = 9,     // precast concrete panels: exposed aggregate, sealed joints at the panel's edges
    BrickUnit = 10,  // a modelled brick (debris): one brick's face, mortar where the mesh says so
    Render = 11,     // stucco or plaster
    Granite = 12,    // polished granite: speckled blocks
};

// Per-instance data M_Kit reads (kKitFloats floats): colour, metallic, roughness, surface, which local axis was up
// as built (courses and joints run across it), and where the pattern starts along the local X, Y and Z axes (m), so
// that neighbouring boxes on one face line up.
constexpr int32 kKitFloats = 10;
struct FKitLook {
    float R = 0.5f, G = 0.5f, B = 0.5f, Metallic = 0.f, Roughness = 0.8f;
    EKitSurface Surface = EKitSurface::Plain;
    uint8 Up = 2;
    FVector3f Offset = FVector3f::ZeroVector;
    void Write(float* Out) const {
        Out[0] = R, Out[1] = G, Out[2] = B, Out[3] = Metallic, Out[4] = Roughness;
        Out[5] = static_cast<float>(Surface), Out[6] = static_cast<float>(Up);
        Out[7] = Offset.X, Out[8] = Offset.Y, Out[9] = Offset.Z;
    }
};

namespace DestructKit {
// Breaks into dust and grit (masonry, concrete, stone and the like), not glass, metal or timber.
inline bool IsBrittle(EKitSurface S) {
    switch (S) {
        case EKitSurface::Concrete: case EKitSurface::Brick: case EKitSurface::Stone: case EKitSurface::Terracotta:
        case EKitSurface::Precast: case EKitSurface::BrickUnit: case EKitSurface::Render: case EKitSurface::Granite: return true;
        default: return false;
    }
}
// The kit's mesh (loaded on first use), or the engine's cube if the kit hasn't been made.
UStaticMesh* Mesh(EKitMesh Kind);
// M_Kit, or the engine's basic shape material if it hasn't been made.
UMaterialInterface* Material();
bool IsMade();  // the kit's meshes and material are there
const TCHAR* MeshName(EKitMesh Kind);
// A box's pattern as built: Look.Up gets which local axis is nearest to up (0 X, 1 Y, 2 Z) plus 3 x a bit for each
// local axis that runs against the building's axis nearest to it (M_Kit turns those round, so courses and bonds carry
// on across neighbouring boxes whichever way each was made); Look.Offset where the box's lower corner is along its
// axes, signed the same way (m). Box: component space (Z up), its scale its size in m (the 1 m unit).
void SetFrame(FKitLook& Look, const FTransform& Box);
// The pattern of a part that starts Metres further along local axis Axis than the box Look's frame was made for.
void Shift(FKitLook& Look, int32 Axis, float Metres);
// The same box with its axes renamed so that local Z is its axis UpIdx (pointing the same way) and local X the longer
// of the other two: what the debris world sees doesn't change, only which way the mesh in it faces.
FTransform WithUpAxis(const FTransform& Box, int32 UpIdx);
// The same box turned half a turn about its local axis Axis (0-2): its other two axes reversed.
FTransform HalfTurn(const FTransform& Box, int32 Axis);
}  // namespace DestructKit
