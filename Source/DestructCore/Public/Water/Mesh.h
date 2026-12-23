// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Closed triangle meshes for hulls and their compartments (docs/water.md): a hull is a closed, consistently wound
// mesh in its own frame, and a compartment is the hull cut by planes (bulkheads, decks), closed again on them.
// Everything the water code computes about a hull (volume, buoyancy, its waterplane) comes from these triangles.
//
// Units: metres. A hull's frame: x forward (to the bow), y to port, z up from the keel; triangles anticlockwise seen
// from outside, so (b - a) x (c - a) points out. The game uses Unreal's frame, mirrored in y: a hull symmetric about
// y = 0 is the same mesh, and all of the core's algebra stays right-handed (see Physics/DebrisWorld.h).
#pragma once

#include "Core/Api.h"
#include "DcEigen.h"

#include <array>
#include <vector>

namespace dc::water {

using Vec2 = Eigen::Vector2d;
using Vec3 = Eigen::Vector3d;
using Tri = std::array<int, 3>;

struct DC_API TriMesh {
    std::vector<Vec3> v;
    std::vector<Tri> t;

    double volume() const;  // enclosed (divergence theorem); negative if wound inside out
    Vec3 centroid() const;  // of the enclosed volume
    double area() const;
    Eigen::AlignedBox3d bounds() const;  // of the vertices the triangles use
    // Every edge is used once in each direction: watertight and consistently wound.
    bool closed() const;
    // Whether p is inside (generalised winding number over one half: right for any closed mesh).
    bool contains(const Vec3& p) const;
    // Merges vertices within tol of each other, drops triangles left with a repeated vertex and vertices no triangle
    // uses; remap (if given) gets each old vertex's new index (-1: dropped).
    void weld(double tol = 1e-9, std::vector<int>* remap = nullptr);
    void compact(std::vector<int>* remap = nullptr);  // drops vertices no triangle uses
};

// The part of a closed mesh on the side n.x <= d of a plane (n of unit length), closed again with a cap on the plane.
DC_API TriMesh clip(const TriMesh& m, const Vec3& n, double d);
// The part of a closed mesh inside an axis-aligned box, closed on the box's faces.
DC_API TriMesh clipBox(const TriMesh& m, const Eigen::AlignedBox3d& box);
DC_API TriMesh boxMesh(const Vec3& lo, const Vec3& hi);

// Ear clipping of a simple polygon (no holes): triangles as indices into poly, each anticlockwise (positive area)
// whichever way poly runs. Collinear vertices give zero-area triangles, so the polygon's edges all stay edges.
DC_API std::vector<Tri> triangulate(const std::vector<Vec2>& poly);

// A hull form by its table of offsets, as naval architects draw one: half-breadths y[station][waterline] (>= 0) at
// stations x (aft to fore) and waterlines z (keel up; the last is the deck edge). The hull is symmetric about y = 0,
// closed by its deck, its bottom across the keel (flat where the lowest half-breadth isn't 0) and its end sections
// (a transom where the section has area; nothing where it closes to a line, as at a stem).
struct DC_API HullForm {
    std::vector<double> x, z;
    std::vector<std::vector<double>> y;
    TriMesh mesh() const;
};

}  // namespace dc::water
