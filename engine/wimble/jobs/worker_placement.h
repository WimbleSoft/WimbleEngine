#pragma once

#include "wimble/core/platform.h"
#include "wimble/core/types.h"

namespace wimble {

struct WorkerPlacement {
    u32 group; // CpuTopology::groups içinde
    u64 mask;
};

// Worker'ları L3 gruplarına sırayla dağıtır. Mantıksal çekirdeği kadar worker alan grup dolmuştur ve atlanır,
// bütün gruplar dolunca dağıtım aynı oranla baştan sürer.
void place_workers(const platform::CpuTopology& topology, u32 worker_count, WorkerPlacement* placements);

} // namespace wimble
