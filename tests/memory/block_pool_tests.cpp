#include "memory/budget_scope.h"
#include "support/test.h"
#include "wimble/core/config.h"
#include "wimble/core/platform.h"
#include "wimble/memory/block_pool.h"
#include "wimble/memory/retire.h"

#include <algorithm>
#include <cstring>
#include <thread>
#include <vector>

using namespace wimble;

namespace {

// Havuzu sonuna kadar boşaltır, blokları adres sırasıyla döndürür.
std::vector<u8*> take_all(BlockPool& pool) {
    std::vector<u8*> blocks;
    while (void* const block = pool.alloc()) {
        blocks.push_back(static_cast<u8*>(block));
    }
    std::sort(blocks.begin(), blocks.end());
    return blocks;
}

void require_separate(const std::vector<u8*>& blocks, usize block_size) {
    for (usize i = 1; i < blocks.size(); ++i) {
        REQUIRE_GE(static_cast<usize>(blocks[i] - blocks[i - 1]), block_size);
    }
}

} // namespace

TEST_CASE(block_pool_blocks_are_aligned_and_separate) {
    BlockPool pool;
    REQUIRE(pool.init({.tag = MemoryTag::tests, .block_size = 100, .capacity = 1500}));
    REQUIRE_EQ(pool.block_size(), 128);
    const std::vector<u8*> blocks = take_all(pool);
    REQUIRE_EQ(blocks.size(), 1500);
    for (u8* const block : blocks) {
        REQUIRE_EQ(reinterpret_cast<std::uintptr_t>(block) % 64, 0);
        std::memset(block, 0xAB, pool.block_size());
    }
    require_separate(blocks, pool.block_size());
}

TEST_CASE(block_pool_reuses_freed_blocks_when_full) {
    BlockPool pool;
    REQUIRE(pool.init({.tag = MemoryTag::tests, .block_size = 64, .capacity = 10}));
    std::vector<u8*> blocks = take_all(pool);
    REQUIRE_EQ(blocks.size(), 10);
    pool.free(blocks[3]);
    pool.free(blocks[7]);
    const std::vector<u8*> again = take_all(pool);
    REQUIRE_EQ(again.size(), 2);
    REQUIRE(again[0] == blocks[3]);
    REQUIRE(again[1] == blocks[7]);
}

TEST_CASE(block_pool_commits_chunks_on_demand) {
    const test::BudgetScope scope(MemoryTag::tests, 256 * mib);
    BlockPool pool;
    REQUIRE(pool.init({.tag = MemoryTag::tests, .block_size = 16 * kib, .capacity = 1000}));
    const usize links = memory_usage(MemoryTag::tests).current;
    REQUIRE_EQ(links, platform::page_size);
    for (int i = 0; i < 4; ++i) {
        REQUIRE(pool.alloc() != nullptr);
    }
    REQUIRE_EQ(memory_usage(MemoryTag::tests).current - links, 64 * kib);
    void* const fifth = pool.alloc();
    REQUIRE(fifth != nullptr);
    REQUIRE_EQ(memory_usage(MemoryTag::tests).current - links, 128 * kib);

    // Geri verilen blok, yeni commit'ten önce kullanılır.
    pool.free(fifth);
    REQUIRE(pool.alloc() == fifth);
}

TEST_CASE(block_pool_supports_blocks_larger_than_the_step) {
    BlockPool pool;
    REQUIRE(pool.init({.tag = MemoryTag::tests, .block_size = 24 * kib, .capacity = 7, .commit_step = 16 * kib}));
    const std::vector<u8*> blocks = take_all(pool);
    REQUIRE_EQ(blocks.size(), 7);
    require_separate(blocks, 24 * kib);
    for (u8* const block : blocks) {
        std::memset(block, 0xAB, 24 * kib);
    }
}

TEST_CASE(block_pool_returns_null_when_budget_is_full) {
    const test::BudgetScope scope(MemoryTag::tests, platform::page_size + 128 * kib);
    BlockPool pool;
    REQUIRE(pool.init({.tag = MemoryTag::tests, .block_size = 16 * kib, .capacity = 1000}));
    const std::vector<u8*> blocks = take_all(pool);
    REQUIRE_EQ(blocks.size(), 8);
    pool.free(blocks[0]);
    REQUIRE(pool.alloc() == blocks[0]);
    REQUIRE(pool.alloc() == nullptr);
}

TEST_CASE(block_pool_init_fails_cleanly_over_budget) {
    const test::BudgetScope scope(MemoryTag::tests, platform::page_size);
    BlockPool pool;
    REQUIRE(!pool.init({.tag = MemoryTag::tests, .block_size = 64, .capacity = 100'000}));
    REQUIRE_EQ(memory_usage(MemoryTag::tests).current, 0);
}

TEST_CASE(block_pool_is_safe_across_threads) {
    constexpr u32 thread_count = 8;
    constexpr u32 held = 4;
    constexpr usize words = 8;
#if defined(WIMBLE_ASAN) || defined(_DEBUG)
    constexpr u32 iterations = 20'000;
#else
    constexpr u32 iterations = 200'000;
#endif
    // Kapasite tam yeter: havuz dolmadan null dönmesi de hatadır.
    BlockPool pool;
    REQUIRE(pool.init({.tag = MemoryTag::tests, .block_size = words * sizeof(u64), .capacity = thread_count * held}));

    std::vector<std::thread> threads;
    for (u32 t = 0; t < thread_count; ++t) {
        threads.emplace_back([&pool, t] {
            u64* blocks[held] = {};
            u64 stamps[held] = {};
            for (u32 i = 0; i < iterations; ++i) {
                const u32 slot = i % held;
                if (blocks[slot] != nullptr) {
                    // Aynı blok iki thread'e verildiyse damga bozulur.
                    for (usize w = 0; w < words; ++w) {
                        REQUIRE_EQ(blocks[slot][w], stamps[slot]);
                    }
                    pool.free(blocks[slot]);
                }
                blocks[slot] = static_cast<u64*>(pool.alloc());
                REQUIRE(blocks[slot] != nullptr);
                stamps[slot] = (u64{t} << 32) | i;
                for (usize w = 0; w < words; ++w) {
                    blocks[slot][w] = stamps[slot];
                }
                if (i % 1024 == 0) {
                    test::progress();
                }
            }
            for (u64* const block : blocks) {
                pool.free(block);
            }
        });
    }
    for (std::thread& thread : threads) {
        thread.join();
    }

    // Hiçbir blok kaybolmamış ya da listeye iki kez girmemiş olmalı.
    const std::vector<u8*> blocks = take_all(pool);
    REQUIRE_EQ(blocks.size(), thread_count * held);
    require_separate(blocks, pool.block_size());
}

TEST_CASE(block_pool_grows_once_across_threads) {
    constexpr u32 thread_count = 8;
    constexpr u32 per_thread = 64;
    const test::BudgetScope scope(MemoryTag::tests, 64 * mib);
    for (int turn = 0; turn < 20; ++turn) {
        BlockPool pool;
        REQUIRE(pool.init(
            {.tag = MemoryTag::tests, .block_size = 16 * kib, .capacity = thread_count * per_thread}));
        std::vector<std::vector<u8*>> taken(thread_count);
        std::vector<std::thread> threads;
        for (u32 t = 0; t < thread_count; ++t) {
            threads.emplace_back([&pool, &mine = taken[t]] {
                for (u32 i = 0; i < per_thread; ++i) {
                    void* const block = pool.alloc();
                    REQUIRE(block != nullptr);
                    mine.push_back(static_cast<u8*>(block));
                }
            });
        }
        for (std::thread& thread : threads) {
            thread.join();
        }
        std::vector<u8*> all;
        for (const std::vector<u8*>& mine : taken) {
            all.insert(all.end(), mine.begin(), mine.end());
        }
        std::sort(all.begin(), all.end());
        require_separate(all, 16 * kib);
        // Aynı aralık iki kez commit edilseydi bütçeye iki kez yazılırdı.
        REQUIRE_EQ(memory_usage(MemoryTag::tests).current,
                   platform::page_size + thread_count * per_thread * 16 * kib);
        test::progress();
    }
}

#if defined(WIMBLE_ASAN)

TEST_CASE(block_pool_poisons_free_blocks) {
    BlockPool pool;
    REQUIRE(pool.init({.tag = MemoryTag::tests, .block_size = 64, .capacity = 100}));
    u8* const block = static_cast<u8*>(pool.alloc());
    REQUIRE(block != nullptr);
    REQUIRE(!WIMBLE_ASAN_IS_POISONED(block));
    REQUIRE(!WIMBLE_ASAN_IS_POISONED(block + 63));
    REQUIRE(WIMBLE_ASAN_IS_POISONED(block + 64));
    pool.free(block);
    REQUIRE(WIMBLE_ASAN_IS_POISONED(block));
    REQUIRE(pool.alloc() == block);
    REQUIRE(!WIMBLE_ASAN_IS_POISONED(block));
    pool.destroy();
    REQUIRE(!WIMBLE_ASAN_IS_POISONED(block + 64));
}

#elif defined(WIMBLE_ASSERTS)

TEST_CASE(block_pool_fills_freed_blocks) {
    BlockPool pool;
    REQUIRE(pool.init({.tag = MemoryTag::tests, .block_size = 64, .capacity = 100}));
    u8* const block = static_cast<u8*>(pool.alloc());
    REQUIRE(block != nullptr);
    std::memset(block, 0x5A, 64);
    pool.free(block);
    REQUIRE_EQ(block[0], retired_byte);
    REQUIRE_EQ(block[63], retired_byte);
}

#endif
