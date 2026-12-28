#pragma once

#include "wimble/core/types.h"
#include "wimble/math/quat.h"
#include "wimble/math/vec.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/types.h"

#include <atomic>

namespace wimble::physics {

// Uygulanmayı bekleyenlerin üst sınırı, aşılması WIMBLE_CHECK.
inline constexpr u32 max_requests = 16384;

enum class RequestKind : u8 { force, impulse_at, set_velocity, wake, move };

struct alignas(64) RequestSlot {
    u64 key;
    BodyId body;
    u8 value[40];
    u32 stream;
    std::atomic<u16> next;
    RequestKind kind;
    bool starts_part;
};
static_assert(sizeof(RequestSlot) == 64);

// Yazarlar aynı anda çalışabilir; collect ve release adımındır. Yarım parça adıma hiç görünmez: parça, yazarı bitince
// tek seferde yayımlanır.
class RequestQueue {
public:
    static constexpr u32 none = 0xFFFF;

    void init(Arena& arena);

    [[nodiscard]] u32 take();
    void publish(u32 first, u32 last);

    // Yayımlanmış parçaları alır, (stream, key) sırasıyla dizer ve sayısını döner. Aynı anahtarlılar yayımlanma
    // sırasında kalır.
    [[nodiscard]] u32 collect();
    template <class F>
    void for_each(u32 part, const F& visit) const {
        u32 index = parts_[part];
        do {
            visit(slots_[index]);
            index = slots_[index].next.load(std::memory_order_relaxed);
        } while (index != none && !slots_[index].starts_part);
    }
    // collect'in aldıklarını boşa çıkarır.
    void release();

    [[nodiscard]] RequestSlot& slot(u32 index) { return slots_[index]; }

private:
    [[nodiscard]] bool goes_before(u32 a, u32 b) const;

    RequestSlot* slots_ = nullptr;
    u16* parts_ = nullptr; // ilk yuvaları
    u16* scratch_ = nullptr;
    u32 first_taken_ = none;
    u32 last_taken_ = none;
    // Alt 32 bit ilk boş yuva, üst 32 bit her değişimde artan etiket (ABA'ya karşı).
    alignas(64) std::atomic<u64> free_{none};
    alignas(64) std::atomic<u32> published_{none};
};

// World::requests verir, istekler nesne yok olunca kuyruğa girer. Tek thread'indir. Uygulandığı anda gövdesi ölmüş olan
// istek atlanır.
class RequestWriter {
public:
    ~RequestWriter();
    RequestWriter(const RequestWriter&) = delete;
    RequestWriter& operator=(const RequestWriter&) = delete;

    // Ağırlık merkezine, bir adım boyunca, N. Yalnızca hareketli gövdeyi etkiler; o adımda askıdaysa ya da uyanmaya yer
    // yoksa kaybolur. Aynı adımın set_velocity'sinden sonra eklenir.
    void force(BodyId body, Vec3 value);
    // N s, point dünyada. Yalnızca hareketli gövdeyi etkiler.
    void impulse_at(BodyId body, Vec3 impulse, DVec3 point);
    void set_velocity(BodyId body, Vec3 linear, Vec3 angular);
    void wake(BodyId body);
    // Kökü oraya koyar, hızı kalır. Çizim eski yeriyle arasını tamamlamaz.
    void move(BodyId body, DVec3 position, Quat rotation);

private:
    friend class World;
    RequestWriter(RequestQueue& queue, u32 stream, u64 key) : queue_(&queue), key_(key), stream_(stream) {}
    [[nodiscard]] u8* append(BodyId body, RequestKind kind);

    RequestQueue* queue_;
    u64 key_;
    u32 stream_;
    u32 first_ = RequestQueue::none;
    u32 last_ = RequestQueue::none;
};

} // namespace wimble::physics
