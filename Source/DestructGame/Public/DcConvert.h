// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// DestructCore works in metres in a right-handed frame (x east, y north, z up). Unreal works in
// centimetres with y mirrored (x forward, y right, z up). Positions convert with y flipped; a frame's axes
// convert with its local y flipped too, so the result is still a proper rotation.
#pragma once

#include "CoreMinimal.h"
#include "DcEigen.h"

namespace dc::ue {

inline FVector ToUE(const Eigen::Vector3d& p) { return FVector(p.x() * 100.0, -p.y() * 100.0, p.z() * 100.0); }

inline Eigen::Vector3d ToCore(const FVector& v) { return Eigen::Vector3d(v.X / 100.0, -v.Y / 100.0, v.Z / 100.0); }

// Directions and forces: no unit change (N, N s), only the mirror.
inline FVector DirToUE(const Eigen::Vector3d& d) { return FVector(d.x(), -d.y(), d.z()); }
inline Eigen::Vector3d DirToCore(const FVector& d) { return Eigen::Vector3d(d.X, -d.Y, d.Z); }

// Member axes (columns: local x along the member, y the section's depth direction, z its width direction)
// to an Unreal rotation whose X runs along the member, Y along the depth and Z along the width.
inline FQuat AxesToUE(const Eigen::Matrix3d& a) {
    const FVector X = DirToUE(a.col(0)), Y = -DirToUE(a.col(1)), Z = DirToUE(a.col(2));
    return FMatrix(X, Y, Z, FVector::ZeroVector).ToQuat();
}

}  // namespace dc::ue
