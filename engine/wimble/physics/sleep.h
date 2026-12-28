#pragma once

#include "wimble/core/types.h"
#include "wimble/memory/arena.h"

#include <atomic>

namespace wimble::physics {

// Gövdenin art arda durgun geçirdiği adımlar, 255'te durur.
struct RestTimer {
    u8 strict; // 0,05 m/s'nin altında
    u8 loose; // 0,3 m/s'nin altında, yalnızca kalabalıktaki moloz için
};

// Uyuyan grubun gövdeleri bir halkadır, herhangi birinden hepsine varılır.
struct IslandLink {
    u32 next;
    u32 previous;
    u32 island; // grubun numarası
};

// Uyuyan grup. Boyu ayrı durur: uyanmak için yer bekleyen grubun halkası her adım dolaşılmaz.
struct SleepingIsland {
    u32 size;
    u32 waiting; // yer beklerken isteği tutulan üyesi ya da no_index
};

// Uyanık gövdelerin birbirine değenlerinden oluşan grupları. Öğeler, gövdelerin uyanıklar listesindeki yerleridir.
// Grubun kökü en küçük öğesidir: hangi worker neyi önce birleştirirse birleştirsin sonuç aynıdır.
class IslandForest {
public:
    void init(Arena& arena, u32 capacity);

    void reset(u32 i) { parents_[i].store(i, std::memory_order_relaxed); }
    // Her thread'den, aynı anda.
    void join(u32 a, u32 b);
    // Birleştirmeler bittikten sonra.
    [[nodiscard]] u32 find(u32 i) const;
    // Yalnızca i'yi alan worker'dan: sonraki find(i) tek okumadır.
    void set_root(u32 i, u32 root) { parents_[i].store(root, std::memory_order_relaxed); }

private:
    static_assert(std::atomic<u32>::is_always_lock_free);

    [[nodiscard]] u32 find_and_shorten(u32 i);

    std::atomic<u32>* parents_ = nullptr; // kendinden küçük bir öğe ya da kökse kendisi
};

} // namespace wimble::physics
