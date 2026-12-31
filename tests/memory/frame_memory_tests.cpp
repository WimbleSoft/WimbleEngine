#include "memory/budget_scope.h"
#include "memory/no_heap.h"
#include "support/test.h"
#include "wimble/core/config.h"
#include "wimble/core/platform.h"
#include "wimble/memory/frame_memory.h"

#include <cstring>
#include <string>

using namespace wimble;

TEST_CASE(frame_memory_lives_until_end_of_next_frame) {
    FrameMemory frames;
    frames.init({.slot_count = 2});
    constexpr usize bytes = 1000;

    u8* const old_data = static_cast<u8*>(frames.alloc(1, bytes));
    std::memset(old_data, 0x11, bytes);

    frames.next_frame();
    u8* const new_data = static_cast<u8*>(frames.alloc(1, bytes));
    std::memset(new_data, 0x22, bytes);
    for (usize i = 0; i < bytes; ++i) {
        REQUIRE_EQ(old_data[i], 0x11);
    }

    // At the second switch the memory of the first frame is used again, that of the second lives on.
    frames.next_frame();
    REQUIRE(frames.alloc(1, bytes) == old_data);
#if defined(WIMBLE_ASAN)
    REQUIRE(WIMBLE_ASAN_IS_POISONED(old_data + bytes));
#endif
    for (usize i = 0; i < bytes; ++i) {
        REQUIRE_EQ(new_data[i], 0x22);
    }
}

TEST_CASE(frame_memory_slots_do_not_share_memory) {
    FrameMemory frames;
    frames.init({.slot_count = 3});
    u8* data[3];
    for (u32 slot = 0; slot < 3; ++slot) {
        data[slot] = static_cast<u8*>(frames.alloc(slot, 256));
        std::memset(data[slot], static_cast<int>(slot) + 1, 256);
    }
    for (u32 slot = 0; slot < 3; ++slot) {
        REQUIRE_EQ(data[slot][0], slot + 1);
        REQUIRE_EQ(data[slot][255], slot + 1);
    }
}

TEST_CASE(frame_memory_slots_advance_separately) {
    FrameMemory frames;
    frames.init({.slot_count = 2});
    u8* const first = static_cast<u8*>(frames.alloc(0, 64));
    (void)frames.alloc(1, 64);
    REQUIRE(frames.alloc(0, 64) == first + 64);
}

TEST_CASE(frame_memory_aligns_to_16_or_as_asked) {
    FrameMemory frames;
    frames.init({.slot_count = 1});
    (void)frames.alloc(0, 1, 1);
    REQUIRE_EQ(reinterpret_cast<std::uintptr_t>(frames.alloc(0, 8)) % 16, 0);
    (void)frames.alloc(0, 1, 1);
    REQUIRE_EQ(reinterpret_cast<std::uintptr_t>(frames.alloc(0, 8, 64)) % 64, 0);
}

TEST_CASE(frame_memory_commits_up_front_then_in_64k_steps) {
    FrameMemory frames;
    frames.init({.slot_count = 1});
    const usize initial = memory_usage(MemoryTag::frame).current;
    REQUIRE_GE(initial, 2 * 256 * kib);

    const u64 calls = platform::vm_commit_call_count();
    for (int frame = 0; frame < 4; ++frame) {
        (void)frames.alloc(0, 256 * kib);
        frames.next_frame();
    }
    REQUIRE_EQ(platform::vm_commit_call_count(), calls);

    (void)frames.alloc(0, 256 * kib);
    (void)frames.alloc(0, 1);
    REQUIRE_EQ(platform::vm_commit_call_count() - calls, 1);
    REQUIRE_EQ(memory_usage(MemoryTag::frame).current - initial, 64 * kib);
}

TEST_CASE(frame_memory_returns_everything_on_destroy) {
    const test::BudgetScope scope(MemoryTag::frame, 8 * mib);
    FrameMemory frames;
    frames.init({.slot_count = 4, .initial_commit = 64 * kib});
    REQUIRE_GE(memory_usage(MemoryTag::frame).current, 8 * 64 * kib);
    frames.destroy();
    REQUIRE_EQ(memory_usage(MemoryTag::frame).current, 0);
    frames.init({.slot_count = 1, .initial_commit = 64 * kib});
    REQUIRE(frames.alloc(0, 16) != nullptr);
}

TEST_CASE(frame_memory_destructor_is_harmless_after_destroy) {
    {
        FrameMemory frames;
        frames.init({.slot_count = 2});
        frames.destroy();
    }
    REQUIRE_EQ(memory_usage(MemoryTag::frame).current, 0);
}

CHILD_CASE(child_frame_memory_over_budget) {
    set_memory_budget(MemoryTag::frame, mib);
    FrameMemory frames;
    frames.init({.slot_count = 1, .initial_commit = 64 * kib});
    for (int i = 0; i < 100; ++i) {
        (void)frames.alloc(0, 64 * kib);
    }
}

TEST_CASE(frame_memory_stops_over_budget) {
    const test::ChildResult result = test::run_child("child_frame_memory_over_budget");
    REQUIRE_EQ(result.exit_code, 3);
    REQUIRE(result.error.find("tag=frame") != std::string::npos);
    REQUIRE(result.error.find("requested=65536") != std::string::npos);
    REQUIRE(result.error.find("limit=1048576") != std::string::npos);
}

CHILD_CASE(child_frame_memory_initial_commit_over_budget) {
    set_memory_budget(MemoryTag::frame, mib);
    FrameMemory frames;
    frames.init({.slot_count = 1, .initial_commit = 2 * mib});
}

TEST_CASE(frame_memory_stops_when_initial_commit_is_over_budget) {
    test::require_child_stops("child_frame_memory_initial_commit_over_budget", "tag=frame");
}

TEST_CASE(frame_memory_can_use_the_whole_budget) {
    // Of the 16 steps one goes to the slot array, two to the first commit of two arenas.
    const test::BudgetScope scope(MemoryTag::frame, mib);
    FrameMemory frames;
    frames.init({.slot_count = 1, .initial_commit = 64 * kib});
    for (int i = 0; i < 14; ++i) {
        REQUIRE(frames.alloc(0, 64 * kib) != nullptr);
    }
}

TEST_CASE(frame_memory_does_not_touch_the_heap) {
    test::require_no_heap([] {
        FrameMemory frames;
        frames.init({.slot_count = 2});
        bool ok = true;
        for (int frame = 0; frame < 10; ++frame) {
            ok = ok && frames.alloc(1, 300 * kib) != nullptr;
            frames.next_frame();
        }
        return ok;
    });
}

#if defined(WIMBLE_ASSERTS)

CHILD_CASE(child_frame_memory_bad_slot) {
    FrameMemory frames;
    frames.init({.slot_count = 2});
    (void)frames.alloc(2, 8);
}

TEST_CASE(frame_memory_stops_on_slot_out_of_range) {
    test::require_child_stops("child_frame_memory_bad_slot", "slot < slot_count_");
}

#endif
