#pragma once

#include "wimble/core/assert.h"
#include "wimble/core/types.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/body.h"
#include "wimble/physics/collide_hull.h"
#include "wimble/physics/storage.h"

namespace wimble::physics {

struct ManifoldPoint {
    Vec3 anchor_a; // A'nın kaydındaki konuma göre, A'nın ekseninde
    Vec3 anchor_b; // B'ninkine göre, B'nin ekseninde
    f32 separation;
    f32 normal_impulse;
    u32 id;
};

// Temas yüzeyi. İmpulsları çözücü yazar, yeniden hesap aynı kimlikli noktada korur. Çözücü yalnızca bunu okur,
// çifte bakmaz. Noktaların uzaklığı son hesaptandır, çözücü güncelini kendisi bulur.
struct alignas(64) Manifold {
    ManifoldPoint points[4];
    Vec3 normal; // A'dan B'ye, A'nın ekseninde
    f32 friction_impulse[2];
    f32 twist_impulse;
    f32 friction; // iki malzemenin karışımı
    f32 restitution;
    u32 body_a;
    u32 body_b;
    u32 point_count; // çifttekiyle aynı
    u32 slot; // rengi ve o rengin listesindeki yeri, çözülmüyorsa no_index
};
static_assert(sizeof(Manifold) == 192);

// Aynı renkteki yüzeylerin hiçbir ikisi aynı hareketli gövdeye dokunmaz. Liste, lanes'lik gruplar halinde çözülür.
struct ContactColor {
    const u32* manifolds;
    u32 count;
    u32 lanes;

    [[nodiscard]] u32 batch_count() const { return (count + lanes - 1) / lanes; }
};

// Büyütülmüş kutuları değen iki şekil. B, yarıçapı küçük olandır: göreli hareket B'nin en uzak noktasıyla ölçülür
// ve büyük zeminin yarıçapı her küçük dönüşü metrelerce gösterirdi.
struct alignas(64) ContactPair {
    u32 shape_a; // no_index ise yuva boş
    u32 shape_b;
    u32 body_a;
    u32 body_b;
    // Son tam hesaptaki duruş, B'nin A'ya göresi.
    Vec3 position;
    Quat rotation;
    f32 allowed_motion; // o zamandan beri bu kadar oynadıysa yüzey yeniden hesaplanmaz
    f32 reuse_motion; // noktası olan yüzey için allowed_motion
    f32 radius_b;
    u32 manifold;
    SatCache cache;
    u8 point_count;
};
static_assert(sizeof(ContactPair) == 64);

[[nodiscard]] inline u64 pair_key(u32 shape, u32 other) {
    return shape < other ? (static_cast<u64>(shape) << 32) | other : (static_cast<u64>(other) << 32) | shape;
}

// Çiftlerin ve yüzeylerin havuzu, şekil çiftinden numaraya tablo, gövde başına çift listesi ve renkler.
// Değiştiren çağrılar tek thread'den; o sırada has da çağrılmaz.
class ContactSet {
public:
    // 0. renk taşma kümesidir: yüzeyleri aynı gövdeye dokunabilir, bu yüzden tek tek ve sırayla çözülür.
    static constexpr u32 color_count = 33;
    static constexpr u32 overflow_color = 0;

    // Yer yoksa WIMBLE_CHECK. max_awake, aynı anda çözülen hareketli gövdelerin üst sınırı.
    void init(Arena& arena, u32 max_pairs, u32 max_manifolds, u32 max_bodies, u32 max_awake);

    [[nodiscard]] bool has(u64 key) const;
    // Numaralar 0'dan başlayan sıkı bir aralıktan verilir. Yer yoksa no_index.
    u32 add(u64 key, const Shape* shapes);
    void remove(u32 index);
    void remove_all_of(u32 body);

    // Yüzeye renk verir. Renk, stop_solving'e kadar değişmez. Çözücüde yer yoksa false.
    [[nodiscard]] bool start_solving(u32 manifold, bool a_is_dynamic, bool b_is_dynamic);
    void stop_solving(u32 manifold);
    [[nodiscard]] ContactColor color(u32 index) const {
        return {color_lists_[index], color_sizes_[index], index == overflow_color ? 1u : 8u};
    }
    // Bütün renklerin gruplarının toplamı bunu aşmaz.
    [[nodiscard]] u32 batch_capacity() const { return batch_capacity_; }
    // Çözülen yüzeylerden sekmesi olanlar.
    [[nodiscard]] u32 bouncy_count() const { return bouncy_count_; }

    // Bütün çift numaraları bundan küçüktür, aradaki yuvaların bazıları boş olabilir.
    [[nodiscard]] u32 end() const { return pair_pool_.end(); }
    [[nodiscard]] u32 count() const { return pair_pool_.used(); }
    [[nodiscard]] u32 available() const {
        const u32 pairs = pair_pool_.available();
        const u32 manifolds = manifold_pool_.available();
        return pairs < manifolds ? pairs : manifolds;
    }
    [[nodiscard]] ContactPair& pair(u32 index) { return pairs_[index]; }
    [[nodiscard]] const ContactPair& pair(u32 index) const { return pairs_[index]; }
    [[nodiscard]] const ContactPair* pairs() const { return pairs_; }
    [[nodiscard]] Manifold& manifold(u32 index) { return manifolds_[index]; }
    [[nodiscard]] const Manifold& manifold(u32 index) const { return manifolds_[index]; }

private:
    static constexpr u64 empty_key = ~u64{0};

    // Bağ = çift numarası * 2 + taraf (0: A, 1: B).
    struct Links {
        u32 next[2];
        u32 previous[2];
    };

    [[nodiscard]] u32 home_slot(u64 key) const { return static_cast<u32>((key * 0x9E3779B97F4A7C15) >> key_shift_); }
    [[nodiscard]] u32 find_slot(u64 key) const;
    void link(u32 index, u32 side, u32 body);
    void unlink(u32 index, u32 side, u32 body);

    ContactPair* pairs_ = nullptr;
    Links* links_ = nullptr;
    Manifold* manifolds_ = nullptr;
    u32* body_links_ = nullptr; // gövdenin ilk bağı ya da no_index
    u64* keys_ = nullptr; // açık adresli tablo, en çok yarısı dolu
    u32* values_ = nullptr;
    u32 key_mask_ = 0;
    u32 key_shift_ = 0;
    IndexPool pair_pool_;
    IndexPool manifold_pool_;

    static constexpr u32 slot_shift = 26; // slot = renk << 26 | listedeki yer

    u32* body_colors_ = nullptr; // hareketli gövdenin kullandığı renkler: bit k, k + 1. renk
    u32* color_lists_[color_count] = {};
    u32 color_sizes_[color_count] = {};
    u32 batch_count_ = 0;
    u32 batch_capacity_ = 0;
    u32 bouncy_count_ = 0;
};

// pairs[0..8) içinden, son tam hesaptan beri yeniden hesap gerektirecek kadar oynamamış olanlar. Yalnızca lanes'teki
// çiftlere bakar. Durulmuş sahnede bütün çiftler buradan geçer, refresh_contact'e hiç gidilmez.
[[nodiscard]] u32 find_still_pairs(const ContactPair* pairs, u32 lanes, const BodyRecord* records);

// Çiftin temasını iki gövdenin bu duruşuna getirir. Az oynadıysa yalnızca uzaklıkları günceller ve true döner.
bool refresh_contact(ContactPair& pair, Manifold& manifold, const BodyRecord& a, const BodyRecord& b,
                     const Shape* shapes);

} // namespace wimble::physics
