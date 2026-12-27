#pragma once

#include "support/test.h"
#include "wimble/core/platform.h"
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

// Başarısız kurulumlar adres aralığını geri vermediyse 47 bitlik alan dolar ve bu ayırma olmaz.
inline void require_address_space_left() {
    constexpr usize bytes = usize{1} << 40;
    void* const base = platform::vm_reserve(bytes);
    REQUIRE(base != nullptr);
    platform::vm_release(base, bytes);
}

} // namespace wimble::test
