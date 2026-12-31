#pragma once

#include "wimble/core/platform.h"
#include "wimble/core/types.h"

namespace wimble {

struct WorkerPlacement {
    u32 group; // in CpuTopology::groups
    u64 mask;
};

// If all workers fit on the physical cores of one L3 group they all go there; if several groups fit, the one with the
// largest L3, the first one on a tie. Otherwise the workers are dealt out to the L3 groups in turn. A group that has as
// many workers as logical cores is full and is skipped; when all groups are full the distribution starts over in the
// same proportion.
void place_workers(const platform::CpuTopology& topology, u32 worker_count, WorkerPlacement* placements);

} // namespace wimble
