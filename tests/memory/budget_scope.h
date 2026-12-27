#pragma once

#include "support/test.h"
#include "wimble/memory/budget.h"

namespace wimble::test {

// Bir etiketin sınırını test boyunca değiştirir. Çıkışta bütün belleğin geri verildiğini de denetler.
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

} // namespace wimble::test
