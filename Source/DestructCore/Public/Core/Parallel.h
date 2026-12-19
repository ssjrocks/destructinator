// SPDX-License-Identifier: GPL-3.0-or-later WITH AdditionRef-Destructinator-Unreal-exception
//
// Data-parallel loops for the simulation core. Inside Unreal this runs on the engine's task graph
// (ParallelFor); in the standalone build it uses a small pool of worker threads.
#pragma once

#include "Core/Api.h"

#include <cstddef>
#include <functional>

namespace dc {

// Calls fn(begin, end) on disjoint chunks of [0, n) of about `grain` items, across worker threads and the
// calling thread, and returns when all chunks are done.
DC_API void parallelFor(std::size_t n, std::size_t grain, const std::function<void(std::size_t, std::size_t)>& fn);

// Number of threads parallelFor uses (including the caller). Standalone build only: 1 runs everything
// on the calling thread. Default: two thirds of the hardware threads (DC_THREADS overrides it).
DC_API void setThreadCount(unsigned n);
DC_API unsigned threadCount();

}  // namespace dc
