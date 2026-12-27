#pragma once

#include "wimble/core/assert.h"
#include "wimble/core/config.h"
#include "wimble/core/types.h"
#include "wimble/memory/budget.h"
#include "wimble/memory/retire.h"

#include <bit>
#include <limits>
#include <type_traits>

namespace wimble {

struct ArenaDesc {
    MemoryTag tag;
    usize reserve_bytes;
    usize initial_commit = 0;
    // İkinin kuvveti, en az bir sayfa. Bütçe bu adımlarla harcanır: sığacak bir istek de null dönebilir,
    // küçük bütçede adım küçültülür.
    usize commit_step = 64 * kib;
};

struct ArenaMark {
    usize offset;
};

// Tek thread'lidir. Bellek sıfırlanmış gelmez.
class Arena {
public:
    Arena() = default;
    ~Arena() { destroy(); }
    Arena(const Arena&) = delete;
    Arena& operator=(const Arena&) = delete;

    [[nodiscard]] bool init(const ArenaDesc& desc);
    void destroy();

    // Yer ya da bütçe yetmezse null döner ve arena değişmez.
    [[nodiscard]] void* alloc(usize bytes, usize alignment = 16) {
        WIMBLE_ASSERT(std::has_single_bit(alignment) && alignment <= 4096);
        // Taban 64 KB hizalı, bu yüzden kaydırmayı hizalamak yeter. committed_ sayfa katı ve
        // hizalama en çok bir sayfa olduğundan start <= committed_, çıkarma taşmaz.
        const usize start = align_up(offset_, alignment);
        if (bytes > committed_ - start) [[unlikely]] {
            return commit_and_alloc(start, bytes);
        }
        return take(start, bytes);
    }

    template <class T>
    [[nodiscard]] T* alloc_array(usize count) {
        static_assert(std::is_trivially_destructible_v<T>, "arena never runs destructors");
        if (count > std::numeric_limits<usize>::max() / sizeof(T)) {
            return nullptr;
        }
        return static_cast<T*>(alloc(count * sizeof(T), alignof(T)));
    }

    [[nodiscard]] ArenaMark mark() const { return {offset_}; }

    // Yalnızca sahibi tek olan arenada. mark ile rewind arasına wait, submit ya da parallel_for giremez.
    void rewind(ArenaMark target) {
        WIMBLE_ASSERT(target.offset <= offset_);
        retire_memory(base_ + target.offset, offset_ - target.offset);
        offset_ = target.offset;
    }

    // Commit edilmiş bellek korunur.
    void reset() { rewind({0}); }

    [[nodiscard]] usize used() const { return offset_; }
    [[nodiscard]] usize committed() const { return committed_; }

private:
    [[nodiscard]] void* take(usize start, usize bytes) {
        u8* const result = base_ + start;
        WIMBLE_ASAN_UNPOISON(result, bytes);
        offset_ = start + bytes;
        return result;
    }

    [[nodiscard]] void* commit_and_alloc(usize start, usize bytes);
    [[nodiscard]] bool commit_up_to(usize target);

    u8* base_ = nullptr;
    usize offset_ = 0;
    usize committed_ = 0;
    usize reserved_ = 0;
    usize commit_step_ = 0;
    MemoryTag tag_ = MemoryTag::count;
};

} // namespace wimble
