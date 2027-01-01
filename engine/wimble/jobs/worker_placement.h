#pragma once

#include "wimble/core/platform.h"
#include "wimble/core/types.h"

namespace wimble {

struct WorkerPlacement {
    u32 group; // in CpuTopology::groups
    u64 mask;
};

// If all workers fit on the physical cores of one L3 group they all go there; if several groups fit, the one with the
// largest L3, the first one on a tie. Otherwise the groups are filled one after another, the largest L3 first: one worker
// per physical core in all of them, then the second threads. When everything is full it starts over.
void place_workers(const platform::CpuTopology& topology, u32 worker_count, WorkerPlacement* placements);

} // namespace wimble
