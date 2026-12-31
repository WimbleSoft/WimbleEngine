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

    u32 members[platform::max_logical_cores] = {};
    u32 round = 1;
    for (u32 i = 0; i < worker_count; ++i) {
        u32 group = i % group_count;
        u32 tried = 0;
        while (members[group] >= round * static_cast<u32>(std::popcount(topology.groups[group].logical_mask))) {
            group = (group + 1) % group_count;
            if (++tried == group_count) {
                tried = 0;
                ++round;
            }
        }
        ++members[group];
        placements[i].group = group;
    }
    // The mask depends on the final count in the group, so it is computed after the distribution is done.
    for (u32 i = 0; i < worker_count; ++i) {
        const u32 group = placements[i].group;
        placements[i].mask = mask_for(topology, topology.groups[group], members[group]);
    }
}

} // namespace wimble
