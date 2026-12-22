// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Air blast from a high-explosive charge, for what it does to structure and debris (docs/blast.md). Distances in
// metres, charges in kg of TNT (C4 is 1.34 times TNT), impulse in Pa s.
#pragma once

#include "Core/Api.h"
#include "DcEigen.h"

namespace dc::physics {

constexpr double kAtmosphere = 101325.0;  // Pa
constexpr double kC4Tnt = 1.34;           // C4's relative effectiveness (US Army FM 3-34.214)
constexpr double kC4Gurney = 2710.0;      // m/s, the Gurney constant sqrt(2E) of Composition C-4
// A charge against a surface: the blast that would have gone into the surface is reflected off it, and the charge
// acts on the open side as one of 1.8 times its mass in free air (UFC 3-340-02, surface bursts).
constexpr double kSurfaceBurst = 1.8;

// Peak incident (side-on) overpressure, Pa, r m from kgTnt of TNT in free air (Kinney & Graham 1985).
DC_API double blastOverpressure(double r, double kgTnt);
// Incident positive-phase impulse, Pa s (Kinney & Graham 1985: scaled 117 Pa s per kg^(1/3) at 1 m/kg^(1/3)).
DC_API double blastImpulse(double r, double kgTnt);
// Net impulse per area a body takes from the blast, Pa s: reflected on its face (the reflection ratio of a shock in
// air, 2 for a weak one up to 8 for a strong one, taken for the impulse too), less the incident impulse on its back
// once the wave has wrapped round it.
DC_API double blastFaceImpulse(double r, double kgTnt);
// Closer than this the formulas don't hold (inside the fireball): distances are taken as at least this, m.
DC_API double blastNearest(double kgTnt);
// Beyond this the blast moves nothing worth stepping (scaled distance 20 m/kg^(1/3), where the net impulse is about
// 9 Pa s for 1 kg).
DC_API double blastReach(double kgTnt);
// Speed a contact charge throws the material in front of it at (Gurney, open-faced sandwich), m/s; massRatio is the
// thrown material's mass over the charge's. An upper bound: it leaves nothing for breaking the material.
DC_API double gurneySpeed(double massRatio, double gurney = kC4Gurney);
// Speed of a fragment of a breach (massKg, showing areaM2 to the charge from distance m) that chargeKg of C4 against
// the wall throws out, m/s: Gurney's open-faced sandwich for the fragment driven by its share of the charge, the
// share its solid angle is of the half of space in front of the charge, A / (2 pi r^2), at most a half. Heavy
// fragments together then take about sqrt(3)/2 sqrt(2E) of push per kg of charge, however finely it is cut up.
DC_API double breachFragmentSpeed(double chargeKg, double distance, double areaM2, double massKg,
                                  double gurney = kC4Gurney);
// The area a box (half extents along rot's axes) shows to a direction, m^2.
DC_API double boxFacingArea(const Eigen::Vector3d& half, const Eigen::Quaterniond& rot, const Eigen::Vector3d& dir);

}  // namespace dc::physics
