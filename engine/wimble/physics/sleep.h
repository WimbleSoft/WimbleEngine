#pragma once

#include "wimble/core/types.h"
#include "wimble/memory/arena.h"

#include <atomic>

namespace wimble::physics {

// The steps the body has been still in a row, stops at 255.
struct RestTimer {
    u8 strict; // below 0.05 m/s
    u8 loose; // below 0.3 m/s, only for debris in a crowd
};

// The bodies of a sleeping group form a ring, all can be reached from any of them.
struct IslandLink {
    u32 next;
    u32 previous;
    u32 island; // number of the group
};

// A sleeping group. Its size is kept separately: the ring of a group waiting for space to wake is not walked every
// step.
struct SleepingIsland {
    u32 size;
    u32 waiting; // the member whose request is held while it waits for space, or no_index
};

// The groups of awake bodies that touch each other. The items are the places of the bodies in the awake list. The root
// of a group is its smallest item: whichever worker joins what first, the result is the same.
class IslandForest {
public:
    void init(Arena& arena, u32 capacity);

    void reset(u32 i) { parents_[i].store(i, std::memory_order_relaxed); }
    // From any thread, at the same time.
    void join(u32 a, u32 b);
    // After the joins are done.
    [[nodiscard]] u32 find(u32 i) const;
    // Only from the worker that takes i: a later find(i) is a single read.
    void set_root(u32 i, u32 root) { parents_[i].store(root, std::memory_order_relaxed); }

private:
    static_assert(std::atomic<u32>::is_always_lock_free);

    [[nodiscard]] u32 find_and_shorten(u32 i);

    std::atomic<u32>* parents_ = nullptr; // an item smaller than itself, or itself if it is a root
};

} // namespace wimble::physics
