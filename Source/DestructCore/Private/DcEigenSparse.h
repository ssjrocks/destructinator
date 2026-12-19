// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Eigen's sparse modules, wrapped as DcEigen.h wraps the dense ones.
#pragma once

#include "DcEigen.h"

#if defined(DC_UNREAL) && DC_UNREAL
THIRD_PARTY_INCLUDES_START
#endif

#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>

#if defined(DC_UNREAL) && DC_UNREAL
THIRD_PARTY_INCLUDES_END
#endif
