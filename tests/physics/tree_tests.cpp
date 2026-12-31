#include "physics/physics_support.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/sort.h"
#include "wimble/physics/tree.h"

#include <algorithm>
#include <random>
#include <vector>

using namespace wimble;
using namespace wimble::physics;

TEST_CASE(sort_keys_matches_std_sort) {
    std::mt19937_64 random(21);
    for (const u32 count : {0u, 1u, 2u, 32u, 33u, 500u, 5000u}) {
        std::vector<u64> keys(count);
        std::vector<u64> scratch(count);
        for (u64& key : keys) {
            key = random() & 0x0000FFFF0000FFFF;
        }
        std::vector<u64> expected = keys;
        std::sort(expected.begin(), expected.end());
        sort_keys(keys.data(), scratch.data(), count, 0);
        REQUIRE(keys == expected);

        // When only the upper half is compared the lower half keeps its old order.
        for (u32 i = 0; i < count; ++i) {
            keys[i] = ((random() & 0xFF) << 40) | i;
        }
        expected = keys;
        std::sort(expected.begin(), expected.end());
        sort_keys(keys.data(), scratch.data(), count, 4);
        REQUIRE(keys == expected);
    }
}

namespace {

// Runs the stages as soon as they are added.
struct Stages {
    explicit Stages(u32 worker_count) : jobs(JobSystemDesc{.worker_count = worker_count}) {
        REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 1 * mib}));
        runner.init(arena, BoxTree::max_build_stages);
    }
    template <class F>
    void run(const F& add) {
        runner.begin((*jobs).worker_count());
        add(runner);
        runner.run(*jobs);
    }

    test::JobScope jobs;
    Arena arena;
    StageRunner runner;
};

} // namespace

TEST_CASE(key_sort_matches_std_sort) {
    std::mt19937_64 random(24);
    for (const u32 worker_count : {1u, 7u}) {
        Stages stages(worker_count);
        // Sizes with an even and odd number of merge rounds, with a half full last part and with one left without a
        // partner.
        for (const u32 count : {0u, 1u, 1000u, 1024u, 1025u, 2048u, 3000u, 5000u, 9217u}) {
            std::vector<u64> keys(count);
            std::vector<u64> scratch(count);
            for (u64& key : keys) {
                key = random() & 0x00000FFF00000FFF;
            }
            std::vector<u64> expected = keys;
            std::sort(expected.begin(), expected.end());
            KeySort sort;
            stages.run([&](StageRunner& runner) { sort.add_stages(runner, keys.data(), scratch.data(), count); });
            REQUIRE(keys == expected);
        }
    }
}

TEST_CASE(tree_matches_brute_force) {
    constexpr u32 count = 2000;
    constexpr f32 world_size = 15.0f;
    std::mt19937 random(22);
    std::vector<Vec3> centers(count);
    std::vector<Vec3> extents(count);
    std::vector<Aabb> boxes(count);
    for (u32 i = 0; i < count; ++i) {
        centers[i] = test::random_vec3(random) * world_size;
        extents[i] = {test::random_between(random, 0.1f, 0.8f), test::random_between(random, 0.1f, 0.8f),
                      test::random_between(random, 0.1f, 0.8f)};
        boxes[i] = {centers[i] - extents[i], 0.0f, centers[i] + extents[i], 0.0f};
    }
    Stages stages(4);

    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 16 * mib}));
    BoxTree tree;
    tree.init(arena, count);
    std::vector<u64> keys(count);
    std::vector<u64> scratch(count);
    std::vector<u32> found;
    std::vector<u32> expected;
    u64 pairs = 0;
    for (u32 i = 0; i < count; ++i) {
        tree.insert(i);
    }
    u32 used = count;
    for (u32 step = 0; step < 100 / test::slow_divisor; ++step) {
        // Trees whose array size is and is not a multiple of eight, ones that are rebuilt and ones where only the
        // changed branches are refreshed.
        const bool build = step % 4 == 0;
        for (u32 wanted = count - step / 4 % 9; build && used != wanted;) {
            if (used > wanted) {
                tree.remove(--used);
            } else {
                tree.insert(used++);
            }
        }
        // In some steps all of them move, in some a few.
        const u32 stride = step % 4 == 2 ? 97 : 1;
        for (u32 i = step % stride; i < count; i += stride) {
            centers[i] = centers[i] + test::random_vec3(random) * 0.5f;
            boxes[i] = {centers[i] - extents[i], 0.0f, centers[i] + extents[i], 0.0f};
            if (!build && i < used) {
                tree.mark_changed(i);
            }
        }
        stages.run([&](StageRunner& runner) {
            if (build) {
                tree.add_build_stages(runner, boxes.data(), keys.data(), scratch.data());
            } else {
                tree.add_refit_stages(runner, boxes.data());
            }
        });
        const Aabb* const all = boxes.data(); // in debug the bounds check of vector slows the loop down
        for (u32 i = 0; i < used; ++i) {
            found.clear();
            tree.query(all[i], [&](u32 other) { found.push_back(other); });
            std::sort(found.begin(), found.end());
            expected.clear();
            for (u32 j = 0; j < used; ++j) {
                if (overlaps(all[i], all[j])) {
                    expected.push_back(j);
                }
            }
            REQUIRE(found == expected);
            pairs += found.size() - 1;
        }
        test::progress();
    }
    REQUIRE_GT(pairs, count);
}

TEST_CASE(tree_follows_inserts_and_removes) {
    // A tree that grows and shrinks without being rebuilt. Its size passes 8, 64 and 512 in both directions: levels are
    // added and removed.
    constexpr u32 capacity = 600;
    std::mt19937 random(25);
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 1 * mib}));
    BoxTree tree;
    tree.init(arena, capacity);
    std::vector<Aabb> boxes(capacity);
    for (Aabb& box : boxes) {
        const Vec3 center = test::random_vec3(random) * 8.0f;
        box = {center - Vec3{0.5f, 0.5f, 0.5f}, 0.0f, center + Vec3{0.5f, 0.5f, 0.5f}, 0.0f};
    }
    std::vector<u64> keys(capacity);
    std::vector<u64> scratch(capacity);
    std::vector<bool> inside(capacity, false);
    std::vector<u32> found;
    std::vector<u32> expected;
    Stages stages(2);
    constexpr u32 steps = 80;
    u32 largest = 0;
    for (u32 step = 0; step < steps; ++step) {
        const bool grows = step % 40 < 20;
        for (u32 edit = random() % 250; edit > 0; --edit) {
            const u32 id = random() % capacity;
            // There are changes in the opposite direction in between too.
            if (inside[id] == grows && edit % 32 != 0) {
                continue;
            }
            if (inside[id]) {
                tree.remove(id);
            } else {
                tree.insert(id);
            }
            inside[id] = !inside[id];
        }
        if (step == steps - 1) {
            for (u32 id = 0; id < capacity; ++id) {
                if (inside[id]) {
                    tree.remove(id);
                    inside[id] = false;
                }
            }
        }
        largest = tree.size() > largest ? tree.size() : largest;
        stages.run([&](StageRunner& runner) {
            if (step == 30) {
                tree.add_build_stages(runner, boxes.data(), keys.data(), scratch.data());
            } else {
                tree.add_refit_stages(runner, boxes.data());
            }
        });
        REQUIRE(!tree.is_stale());
        for (u32 i = step % 7; i < capacity; i += 7) {
            found.clear();
            tree.query(boxes[i], [&](u32 other) { found.push_back(other); });
            std::sort(found.begin(), found.end());
            expected.clear();
            for (u32 j = 0; j < capacity; ++j) {
                if (inside[j] && overlaps(boxes[i], boxes[j])) {
                    expected.push_back(j);
                }
            }
            REQUIRE(found == expected);
        }
    }
    REQUIRE_GT(largest, 512u);
    REQUIRE_EQ(tree.size(), 0u);
}

TEST_CASE(tree_refit_keeps_every_box) {
    // A tree built once and always refreshed gets slower but misses no box.
    constexpr u32 count = 100;
    std::mt19937 random(23);
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 1 * mib}));
    BoxTree tree;
    tree.init(arena, count);
    std::vector<Aabb> boxes(count);
    std::vector<u64> keys(count);
    std::vector<u64> scratch(count);
    Stages stages(1);
    const auto build = [&](StageRunner& runner) {
        tree.add_build_stages(runner, boxes.data(), keys.data(), scratch.data());
    };
    for (u32 i = 0; i < count; ++i) {
        tree.insert(i);
    }
    for (u32 step = 0; step < 20; ++step) {
        for (u32 i = 0; i < count; ++i) {
            const Vec3 center = test::random_vec3(random) * 20.0f;
            boxes[i] = {center - Vec3{0.5f, 0.5f, 0.5f}, 0.0f, center + Vec3{0.5f, 0.5f, 0.5f}, 0.0f};
            if (step != 0) {
                tree.mark_changed(i);
            }
        }
        if (step == 0) {
            stages.run(build);
        } else {
            stages.run([&](StageRunner& runner) { tree.add_refit_stages(runner, boxes.data()); });
        }
        for (u32 i = 0; i < count; ++i) {
            u32 hits = 0;
            tree.query(boxes[i], [&](u32 other) { hits += other == i ? 1u : 0u; });
            REQUIRE_EQ(hits, 1u);
        }
    }
    for (u32 i = 0; i < count; ++i) {
        tree.remove(i);
    }
    REQUIRE(tree.needs_build());
    stages.run(build);
    u32 hits = 0;
    tree.query(boxes[0], [&](u32) { ++hits; });
    REQUIRE_EQ(hits, 0u);
}
