// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Eigen, included the way Unreal wants third-party headers (warnings off inside them). In the standalone
// CMake build this is a plain include.
#pragma once

#if defined(DC_UNREAL) && DC_UNREAL
#include "HAL/Platform.h"
THIRD_PARTY_INCLUDES_START
#endif

#include <Eigen/Core>
#include <Eigen/Geometry>

#if defined(DC_UNREAL) && DC_UNREAL
THIRD_PARTY_INCLUDES_END
#endif
