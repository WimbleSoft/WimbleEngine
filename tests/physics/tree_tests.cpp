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

        // Yalnızca üst yarı karşılaştırılınca alt yarı eski sırasını korur.
        for (u32 i = 0; i < count; ++i) {
            keys[i] = ((random() & 0xFF) << 40) | i;
        }
        expected = keys;
        std::sort(expected.begin(), expected.end());
        sort_keys(keys.data(), scratch.data(), count, 4);
        REQUIRE(keys == expected);
    }
}

TEST_CASE(tree_matches_brute_force) {
    constexpr u32 count = 2000;
    constexpr f32 world_size = 15.0f;
    std::mt19937 random(22);
    std::vector<Vec3> centers(count);
    std::vector<Vec3> extents(count);
    std::vector<Aabb> boxes(count);
    std::vector<u32> ids(count);
    for (u32 i = 0; i < count; ++i) {
        centers[i] = test::random_vec3(random) * world_size;
        extents[i] = {test::random_between(random, 0.1f, 0.8f), test::random_between(random, 0.1f, 0.8f),
                      test::random_between(random, 0.1f, 0.8f)};
        ids[i] = i;
    }

    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 16 * mib}));
    BoxTree tree;
    tree.init(arena, count);
    std::vector<u64> keys(count);
    std::vector<u64> scratch(count);
    std::vector<u32> found;
    std::vector<u32> expected;
    u64 pairs = 0;
    for (u32 step = 0; step < 100 / test::slow_divisor; ++step) {
        for (u32 i = 0; i < count; ++i) {
            centers[i] = centers[i] + test::random_vec3(random) * 0.5f;
            boxes[i] = {centers[i] - extents[i], 0.0f, centers[i] + extents[i], 0.0f};
        }
        // Dizi boyu sekizin katı olan ve olmayan ağaçlar, yeniden kurulan ve yalnızca yenilenenler.
        const u32 used = count - step / 4 % 9;
        if (step % 4 == 0) {
            tree.build(boxes.data(), ids.data(), used, keys.data(), scratch.data());
        } else {
            tree.refit(boxes.data());
        }
        const Aabb* const all = boxes.data(); // debug'da vector'ün sınır denetimi döngüyü yavaşlatır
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

TEST_CASE(tree_refit_keeps_every_box) {
    // Bir kez kurulup hep yenilenen ağaç yavaşlar ama hiçbir kutuyu kaçırmaz.
    constexpr u32 count = 100;
    std::mt19937 random(23);
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 1 * mib}));
    BoxTree tree;
    tree.init(arena, count);
    std::vector<Aabb> boxes(count);
    std::vector<u32> ids(count);
    std::vector<u64> keys(count);
    std::vector<u64> scratch(count);
    for (u32 step = 0; step < 20; ++step) {
        for (u32 i = 0; i < count; ++i) {
            const Vec3 center = test::random_vec3(random) * 20.0f;
            boxes[i] = {center - Vec3{0.5f, 0.5f, 0.5f}, 0.0f, center + Vec3{0.5f, 0.5f, 0.5f}, 0.0f};
            ids[i] = i;
        }
        if (step == 0) {
            tree.build(boxes.data(), ids.data(), count, keys.data(), scratch.data());
        } else {
            tree.refit(boxes.data());
        }
        for (u32 i = 0; i < count; ++i) {
            u32 hits = 0;
            tree.query(boxes[i], [&](u32 other) { hits += other == i ? 1u : 0u; });
            REQUIRE_EQ(hits, 1u);
        }
    }
    tree.build(boxes.data(), ids.data(), 0, keys.data(), scratch.data());
    u32 hits = 0;
    tree.query(boxes[0], [&](u32) { ++hits; });
    REQUIRE_EQ(hits, 0u);
}
