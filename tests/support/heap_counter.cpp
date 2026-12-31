#include "support/heap_counter.h"

#include "wimble/core/config.h"
#include "wimble/core/log.h"
#include "wimble/core/platform.h"

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <new>

#include <crtdbg.h>
#include <malloc.h>

#if defined(_DEBUG) && !defined(WIMBLE_ASAN)
#define WIMBLE_COUNT_MALLOC
#endif

namespace {

constinit std::atomic<wimble::u64> g_new_count{0};
constinit std::atomic<wimble::u64> g_malloc_count{0};

void* require_memory(void* memory, std::size_t bytes) {
    if (memory == nullptr) {
        wimble::log_error("operator new failed: %zu bytes", bytes);
        std::fflush(nullptr);
        wimble::platform::terminate_process(3);
    }
    return memory;
}

#if defined(WIMBLE_COUNT_MALLOC)
int __cdecl count_malloc(int operation, void*, std::size_t, int block_type, long, const unsigned char*, int) {
    // _CRT_BLOCK is the CRT's own internal buffers.
    if ((operation == _HOOK_ALLOC || operation == _HOOK_REALLOC) && _BLOCK_TYPE(block_type) != _CRT_BLOCK) {
        g_malloc_count.fetch_add(1, std::memory_order_relaxed);
    }
    return 1;
}
#endif

} // namespace

// In the CRT the other forms of new and delete lead to these four.
// By the rules of the language deletes are noexcept on their own.
void* operator new(std::size_t bytes) {
    g_new_count.fetch_add(1, std::memory_order_relaxed);
    return require_memory(std::malloc(bytes), bytes);
}

void* operator new(std::size_t bytes, std::align_val_t alignment) {
    g_new_count.fetch_add(1, std::memory_order_relaxed);
    return require_memory(_aligned_malloc(bytes, static_cast<std::size_t>(alignment)), bytes);
}

void operator delete(void* memory) {
    std::free(memory);
}

void operator delete(void* memory, std::align_val_t) {
    _aligned_free(memory);
}

namespace wimble::test {

void configure_crt() {
    _set_abort_behavior(0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT);
#if defined(_DEBUG)
    for (const int type : {_CRT_WARN, _CRT_ERROR, _CRT_ASSERT}) {
        _CrtSetReportMode(type, _CRTDBG_MODE_FILE);
        _CrtSetReportFile(type, _CRTDBG_FILE_STDERR);
    }
#endif
#if defined(WIMBLE_COUNT_MALLOC)
    _CrtSetAllocHook(count_malloc);
#endif
}

u64 heap_new_count() {
    return g_new_count.load(std::memory_order_relaxed);
}

u64 heap_malloc_count() {
    return g_malloc_count.load(std::memory_order_relaxed);
}

bool heap_malloc_counted() {
#if defined(WIMBLE_COUNT_MALLOC)
    return true;
#else
    return false;
#endif
}

} // namespace wimble::test
