// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// The vessels the game has so far, built from tables of offsets (docs/water.md).
#pragma once

#include "Core/Api.h"
#include "Water/Vessel.h"

#include <string>
#include <vector>

namespace dc::water {

// Watertight compartments of a hull between transverse bulkheads at x (aft to fore), each from the keel to the deck:
// the hull clipped between neighbouring bulkheads and closed on them. Names and permeabilities aft to fore, one more
// than the bulkheads.
DC_API std::vector<Compartment> divide(const TriMesh& hull, const std::vector<double>& bulkheads,
                                       const std::vector<std::string>& names, const std::vector<double>& permeability);

// A 24 m steel workboat (a small coaster or tug-sized hull): 24 x 6.4 m, 3 m deep to its deck, round bilges, a fine
// bow and a transom stern, displacing 125 t at about 1.5 m. Five watertight compartments (aft peak, engine room,
// hold, store, fore peak), bulkheads that give way under 6 m of head, the engine room's deckhouse door open and the
// hold's hatch cover on (it gives way under 3 m of water).
DC_API HullForm workboatForm();
DC_API VesselSpec workboat();

}  // namespace dc::water
