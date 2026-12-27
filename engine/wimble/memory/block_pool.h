#pragma once

#include "wimble/core/types.h"
#include "wimble/memory/budget.h"

#include <atomic>

namespace wimble {

struct BlockPoolDesc {
    MemoryTag tag;
    usize block_size; // 64'ün katına yuvarlanır
    u32 capacity;
    // İkinin kuvveti, en az bir sayfa. Bütçe bu adımlarla harcanır: sığacak bir istek de null dönebilir,
    // küçük bütçede adım küçültülür.
    usize commit_step = 64 * kib;
};

// Sabit boyutlu, 64 bayt hizalı bloklar. alloc ve free her thread'den çağrılabilir.
// Bloklar gerektikçe commit edilir, bağ dizisi (blok başına 4 bayt) kurulumda.
class BlockPool {
public:
    BlockPool() = default;
    ~BlockPool() { destroy(); }
    BlockPool(const BlockPool&) = delete;
    BlockPool& operator=(const BlockPool&) = delete;

    [[nodiscard]] bool init(const BlockPoolDesc& desc);
    // Verilmiş bloklar geçersiz olur.
    void destroy();

    // Bütün bloklar kullanımdaysa ya da bütçe yetmezse null. Bellek sıfırlanmış gelmez.
    [[nodiscard]] void* alloc();
    void free(void* block);

    [[nodiscard]] usize block_size() const { return block_size_; }

private:
    static constexpr u32 none = 0xFFFFFFFF;

    [[nodiscard]] u32 pop();
    [[nodiscard]] u32 take_fresh();
    [[nodiscard]] bool grow();

    u8* blocks_ = nullptr;
    std::atomic<u32>* links_ = nullptr;
    usize block_size_ = 0;
    usize blocks_bytes_ = 0;
    usize links_bytes_ = 0;
    usize commit_step_ = 0;
    u32 capacity_ = 0;
    MemoryTag tag_ = MemoryTag::count;

    // Alt 32 bit ilk boş blok, üst 32 bit her değişimde artan etiket (ABA'ya karşı).
    alignas(64) std::atomic<u64> head_{none};
    // Bundan küçük indeksler en az bir kez verildi.
    alignas(64) std::atomic<u32> fresh_{0};
    std::atomic<u32> committed_blocks_{0};
    std::atomic<u32> grow_lock_{0};
    usize committed_bytes_ = 0; // grow_lock_ korur
};

} // namespace wimble
