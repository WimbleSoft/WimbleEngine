#pragma once

#include "support/test.h"
#include "wimble/core/platform.h"
#include "wimble/memory/budget.h"

namespace wimble::test {

// Changes the limit of a tag for the whole test. On exit it also checks that all memory was given back.
class BudgetScope {
public:
    BudgetScope(MemoryTag tag, usize limit) : tag_(tag), previous_limit_(memory_usage(tag).limit) {
        set_memory_budget(tag, limit);
    }
    ~BudgetScope() {
        REQUIRE_EQ(memory_usage(tag_).current, 0);
        set_memory_budget(tag_, previous_limit_);
    }
    BudgetScope(const BudgetScope&) = delete;
    BudgetScope& operator=(const BudgetScope&) = delete;

private:
    MemoryTag tag_;
    usize previous_limit_;
};

// If failed setups did not give the address range back, the 47-bit space fills up and this reservation fails.
inline void require_address_space_left() {
    constexpr usize bytes = usize{1} << 40;
    void* const base = platform::vm_reserve(bytes);
    REQUIRE(base != nullptr);
    platform::vm_release(base, bytes);
}

} // namespace wimble::test
