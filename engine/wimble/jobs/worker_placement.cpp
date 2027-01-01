#include "wimble/jobs/worker_placement.h"

#include "wimble/core/assert.h"

#include <bit>

namespace wimble {

namespace {

u64 mask_for(const platform::CpuTopology& topology, const platform::CacheGroup& group, u32 members) {
    if (members > group.core_count) {
        return group.logical_mask;
    }
    u64 mask = 0;
    for (u32 i = 0; i < group.core_count; ++i) {
        const u64 core = topology.core_masks[group.first_core + i];
        mask |= core & (~core + 1);
    }
    return mask;
}

// The group with the largest L3 that all workers fit in, group_count if there is none.
u32 find_single_group(const platform::CpuTopology& topology, u32 worker_count) {
    u32 best = topology.group_count;
    for (u32 i = 0; i < topology.group_count; ++i) {
        const platform::CacheGroup& group = topology.groups[i];
        if (worker_count <= group.core_count &&
            (best == topology.group_count || group.l3_bytes > topology.groups[best].l3_bytes)) {
            best = i;
        }
    }
    return best;
}

// The largest L3 first, then the one with more cores.
bool goes_before(const platform::CacheGroup& a, const platform::CacheGroup& b) {
    return a.l3_bytes != b.l3_bytes ? a.l3_bytes > b.l3_bytes : a.core_count > b.core_count;
}

} // namespace

void place_workers(const platform::CpuTopology& topology, u32 worker_count, WorkerPlacement* placements) {
    const u32 group_count = topology.group_count;
    WIMBLE_ASSERT(group_count != 0);
    const u32 single_group = find_single_group(topology, worker_count);
    if (single_group != group_count) {
        const u64 mask = mask_for(topology, topology.groups[single_group], worker_count);
        for (u32 i = 0; i < worker_count; ++i) {
            placements[i] = {single_group, mask};
        }
        return;
    }

    u32 order[platform::max_logical_cores];
    for (u32 i = 0; i < group_count; ++i) {
        u32 at = i;
        for (; at != 0 && goes_before(topology.groups[i], topology.groups[order[at - 1]]); --at) {
            order[at] = order[at - 1];
        }
        order[at] = i;
    }

    u32 members[platform::max_logical_cores] = {};
    u32 placed = 0;
    const auto fill = [&](u32 group, u32 count) {
        for (u32 i = 0; i < count && placed < worker_count; ++i) {
            placements[placed++].group = group;
            ++members[group];
        }
    };
    while (placed < worker_count) {
        for (u32 i = 0; i < group_count; ++i) {
            fill(order[i], topology.groups[order[i]].core_count);
        }
        for (u32 i = 0; i < group_count; ++i) {
            const platform::CacheGroup& group = topology.groups[order[i]];
            fill(order[i], static_cast<u32>(std::popcount(group.logical_mask)) - group.core_count);
        }
    }
    // The mask depends on the final count in the group, so it is computed after the distribution is done.
    for (u32 i = 0; i < worker_count; ++i) {
        const u32 group = placements[i].group;
        placements[i].mask = mask_for(topology, topology.groups[group], members[group]);
    }
}

} // namespace wimble
