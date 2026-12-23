// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Hydrostatics by pressure integration (DESIGN.md section 8, docs/water.md): the water's pressure is integrated over
// every triangle of a hull below the water, clipped at the waterline. The pressure is linear over a triangle, so the
// force and its moment are exact for the mesh: buoyancy, heel, trim and stability come out of the hull's shape and
// its loading, at any attitude (heeled past the deck edge, capsized, under water). The same clipping gives what a
// compartment holds below its own water level, so floodwater uses it too.
//
// Units: metres, kilograms, seconds, newtons; world z up, the water's surface at z = level.
#pragma once

#include "Core/Api.h"
#include "Water/Mesh.h"

#include <functional>

namespace dc::water {

// A body's place: world = R body + p.
struct Pose {
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    Vec3 p = Vec3::Zero();
    Vec3 toWorld(const Vec3& b) const { return R * b + p; }
    Vec3 toBody(const Vec3& w) const { return R.transpose() * (w - p); }
};

// Still water. Sea water at 15 degrees C (ITTC 7.5-02-01-03): 1025.9 kg/m^3, 1.188e-6 m^2/s; fresh water 999.1 and
// 1.138e-6.
struct Water {
    double level = 0;
    double rho = 1025.9;
    double g = 9.80665;
    double nu = 1.188e-6;  // kinematic viscosity
};

// What a closed mesh at a pose has below the plane z = level, in world terms.
struct DC_API Immersion {
    double volume = 0;
    Vec3 centroid = Vec3::Zero();  // of the volume below the plane (for a hull: the centre of buoyancy)
    // The water's pressure on the mesh below the plane, integrated triangle by triangle, and its moment about the
    // point asked for. For a closed hull in still water this is Archimedes' rho g V, up, through the centroid.
    Vec3 force = Vec3::Zero(), moment = Vec3::Zero();
    double wetted = 0;  // area of the mesh below the plane
    // The plane's section through the mesh (a hull's waterplane; a compartment's free surface): its area, centroid
    // and second moments about that centroid in world axes (ixx = integral of dy^2, iyy of dx^2, ixy of dx dy).
    double planeArea = 0;
    Vec2 planeCentroid = Vec2::Zero();
    double ixx = 0, iyy = 0, ixy = 0;
};

// Called with each piece of a triangle below the surface (world, anticlockwise seen from outside).
using SubmergedVisitor = std::function<void(const Vec3& a, const Vec3& b, const Vec3& c)>;

// rho and g only scale the force and moment; with pressure false they aren't computed.
DC_API Immersion immerse(const TriMesh& m, const Pose& pose, const Water& w, const Vec3& momentAbout = Vec3::Zero(),
                         bool pressure = true, const SubmergedVisitor* visit = nullptr);

// The level (world z) at which a closed mesh at a pose holds `volume` below it, by Newton's method on the plane's
// area (the volume's derivative) kept inside a bracket; `out` gets what lies below that level.
DC_API double levelFor(const TriMesh& m, const Pose& pose, double volume, double guess, Immersion* out = nullptr);

// A floating attitude: the body's origin at height z (and x = y = 0), turned by heel about its own x axis (the +y
// side rising) and then trim about the world's y axis (bow down for trim > 0): R = Ry(trim) Rx(heel).
struct DC_API Attitude {
    double z = 0, heel = 0, trim = 0;
    Pose pose() const;
};

// Loads other than the hull's buoyancy and its own weight, for statics (floodwater, lost buoyancy): force and moment
// about the world origin at a pose, added to what is passed in.
using ExtraLoads = std::function<void(const Pose&, Vec3& force, Vec3& moment)>;

// Floats a hull of mass m (kg) with its centre of gravity at cog (body frame): finds z, and heel and trim where
// free, so the forces and moments balance. a is the first guess and the answer. False if it doesn't float (it would
// need more buoyancy than the hull has) or doesn't converge.
DC_API bool floatAt(const TriMesh& hull, double mass, const Vec3& cog, const Water& w, Attitude& a,
                    bool freeHeel = true, bool freeTrim = true, const ExtraLoads& extra = {});

// The righting lever GZ (m) at a heel: the hull is held at that heel and floated free in z (and trim if freeTrim);
// GZ is the righting moment over the weight, positive when it turns the hull back toward upright (heel 0).
// a gets the floating position. NaN if it doesn't float.
DC_API double righting(const TriMesh& hull, double mass, const Vec3& cog, const Water& w, double heel, Attitude& a,
                       bool freeTrim = true, const ExtraLoads& extra = {});

// Small-angle stability at a floating position: the metacentric heights GM (transverse, about the world x axis, and
// longitudinal) from the waterplane's second moments, BM = I / V, and the centre of buoyancy.
struct DC_API Metacentre {
    double volume = 0, gmT = 0, gmL = 0, bmT = 0, bmL = 0;
    Vec3 centreOfBuoyancy = Vec3::Zero();
};
DC_API Metacentre metacentre(const TriMesh& hull, const Vec3& cog, const Water& w, const Pose& pose);

}  // namespace dc::water
