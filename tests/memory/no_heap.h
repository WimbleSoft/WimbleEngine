#pragma once

#include "support/heap_counter.h"
#include "support/test.h"

#include <new>

namespace wimble::test {

// body must not touch the heap and must return true.
template <class Body>
void require_no_heap(const Body& body) {
    // That the counter works is first confirmed with a deliberate allocation.
    const u64 probe = heap_new_count();
    ::operator delete(::operator new(16));
    REQUIRE_EQ(heap_new_count() - probe, 1);

    const u64 news = heap_new_count();
    const u64 mallocs = heap_malloc_count();
    const bool ok = body();
    const u64 news_after = heap_new_count();
    const u64 mallocs_after = heap_malloc_count();
    REQUIRE(ok);
    REQUIRE_EQ(news_after, news);
    REQUIRE_EQ(mallocs_after, mallocs);
}

} // namespace wimble::test
