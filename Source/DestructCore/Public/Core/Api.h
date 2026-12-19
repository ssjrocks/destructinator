// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// DC_API marks what the core exports. Unreal builds each module as its own shared library with symbols
// hidden by default, so other modules can only call what is exported; the CMake build needs nothing.
#pragma once

#if defined(DC_UNREAL) && DC_UNREAL
#include "HAL/Platform.h"  // DLLEXPORT / DLLIMPORT
#define DC_API DESTRUCTCORE_API
#else
#define DC_API
#endif
