#pragma once

#include "wimble/core/platform.h"
#include "wimble/core/types.h"

namespace wimble {

struct WorkerPlacement {
    u32 group; // CpuTopology::groups içinde
    u64 mask;
};

// Bütün worker'lar bir L3 grubunun fiziksel çekirdeklerine sığıyorsa hepsi oraya konur, birkaç grup uyuyorsa L3'ü en
// büyük olana, eşitlikte ilkine. Sığmıyorsa worker'lar L3 gruplarına sırayla dağıtılır. Mantıksal çekirdeği kadar worker alan grup dolmuştur ve atlanır,
// bütün gruplar dolunca dağıtım aynı oranla baştan sürer.
void place_workers(const platform::CpuTopology& topology, u32 worker_count, WorkerPlacement* placements);

} // namespace wimble
