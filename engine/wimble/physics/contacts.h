#pragma once

#include "wimble/core/assert.h"
#include "wimble/core/types.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/body.h"
#include "wimble/physics/collide_hull.h"
#include "wimble/physics/storage.h"

#include <atomic>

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

// Liste, sekizlik gruplar halinde çözülür. Taşma kümesi dışında, aynı renkteki yüzeylerin hiçbir ikisi aynı
// hareketli gövdeye dokunmaz.
struct ContactColor {
    const u32* manifolds;
    u32 count;
    bool repeats_bodies; // taşma kümesi

    [[nodiscard]] u32 batch_count() const { return (count + 7) / 8; }
};

// Renk verirken gerekenler, yan yana: renkler tek çekirdekte dağıtılır, yüzeylerin kendisi okunsa her biri ayrı bir
// önbellek kaçırması olurdu.
enum class ColorChange : u8 { none, start, stop, restart }; // restart: gövdesi uyandı, artık sabit sayılmaz
struct ColorRequest {
    u32 pair; // çağıranın, ContactSet kullanmaz
    u32 manifold;
    u32 body_a;
    u32 body_b;
    ColorChange change; // çağıranın
    bool a_is_dynamic;
    bool b_is_dynamic;
    bool bounces;

    [[nodiscard]] bool both_dynamic() const { return a_is_dynamic && b_is_dynamic; }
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

// Çiftlerin ve yüzeylerin havuzu, var olan şekil çiftlerinin tablosu, gövde başına çift listesi ve renkler.
// fill dışında değiştiren çağrılar tek thread'den; o sırada has da çağrılmaz.
class ContactSet {
public:
    // 0. renk taşma kümesidir: yüzeyleri aynı gövdeye dokunabilir, bu yüzden grupları tek çekirdekte, sırayla çözülür.
    static constexpr u32 color_count = 33;
    static constexpr u32 overflow_color = 0;

    // Yer yoksa WIMBLE_CHECK. max_awake, aynı anda çözülen hareketli gövdelerin üst sınırı.
    void init(Arena& arena, u32 max_pairs, u32 max_manifolds, u32 max_bodies, u32 max_awake);

    [[nodiscard]] bool has(u64 key) const;
    // Numaralar 0'dan başlayan sıkı bir aralıktan verilir. Yer yoksa no_index.
    u32 add(u64 key, const Shape* shapes);
    void remove(u32 index);
    void remove_all_of(u32 body);
    void remove_between(u32 body, u32 other);
    // visit(çift), gövdenin her çifti için. Sıra zamanlamaya bağlıdır, sonuca yansıtılmaz.
    template <class F>
    void for_each_of(u32 body, const F& visit) const {
        for (u32 self = body_links_[body].load(std::memory_order_relaxed); self != no_index;
             self = links_[self / 2].next[self % 2]) {
            visit(self / 2);
        }
    }

    // Toplu ekleme: reserve numaraları verir, i. çifti fill doldurur. Dolduranlar aynı anda çalışabilir; hepsi bitene
    // kadar bu nesneden başka bir şey okunmaz. Sonuç, sırayla add çağırmakla aynıdır.
    struct NewPairs {
        IndexPool::Batch pairs;
        IndexPool::Batch manifolds;
        u32 first_live;
    };
    // count, available()'ı aşamaz.
    [[nodiscard]] NewPairs reserve(u32 count);
    u32 fill(const NewPairs& reserved, u32 i, u64 key, const Shape* shapes);

    // pair ve change boş kalır. solver_index'i 0 olan gövde, yani uyuyan da, sabit sayılır.
    [[nodiscard]] ColorRequest color_request(u32 manifold, const Body* bodies, const u32* solver_index) const;
    // Yüzeye renk verir. Renk, stop_solving'e kadar değişmez. Çözücüde yer yoksa false.
    [[nodiscard]] bool start_solving(const ColorRequest& request);
    void stop_solving(u32 manifold);
    // Taşma kümesindeki yüzeye boşalan bir rengi verir. Boş renk yoksa false.
    bool leave_overflow(const ColorRequest& request);
    [[nodiscard]] ContactColor color(u32 index) const {
        return {color_lists_[index], color_sizes_[index], index == overflow_color};
    }
    // Topluca uyutma: rengin listesinden, uyanık hareketli gövdesi kalmayan yüzeyleri çıkarır. Renkler aynı anda
    // işlenebilir. Uyuyan gövdelerin maskesini forget_colors siler, sonunda finish_drop çağrılır.
    void drop_sleeping(u32 color, const Body* bodies, const u32* solver_index);
    void forget_colors(u32 body) { body_colors_[body] = 0; }
    void finish_drop();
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
    // Adımın baktığı çiftlerin numaraları, live_count() tane, sırasız ama her çalıştırmada aynı. Yeni çift buraya girer,
    // iki gövdesinden hiçbiri uyanık kalmayan çıkar.
    [[nodiscard]] const u32* live_pairs() const { return live_; }
    [[nodiscard]] u32 live_count() const { return live_count_; }
    [[nodiscard]] bool is_live(u32 index) const { return live_places_[index] != no_index; }
    void put_to_sleep(u32 index);
    // Topluca uyandırma: ayrılan yerleri set_live doldurur, birden çok thread'den.
    [[nodiscard]] u32 reserve_live(u32 count) {
        const u32 first = live_count_;
        live_count_ += count;
        return first;
    }
    void set_live(u32 place, u32 index) {
        live_[place] = index;
        live_places_[index] = place;
    }
    [[nodiscard]] Manifold& manifold(u32 index) { return manifolds_[index]; }
    [[nodiscard]] const Manifold& manifold(u32 index) const { return manifolds_[index]; }

private:
    friend struct WorldTesting;

    static constexpr u64 empty_key = ~u64{0};

    // Bağ = çift numarası * 2 + taraf (0: A, 1: B).
    struct Links {
        u32 next[2];
        u32 previous[2];
    };

    [[nodiscard]] u32 home_slot(u64 key) const { return static_cast<u32>((key * 0x9E3779B97F4A7C15) >> key_shift_); }
    [[nodiscard]] u32 find_slot(u64 key) const;
    void insert_key(u64 key);
    void link(u32 index, u32 side, u32 body);
    void unlink(u32 index, u32 side, u32 body);
    void remove_doomed();

    ContactPair* pairs_ = nullptr;
    Links* links_ = nullptr;
    Manifold* manifolds_ = nullptr;
    u32* live_ = nullptr;
    u32* live_places_ = nullptr; // çift numarasından live_ içindeki yerine, uyuyorsa no_index
    u32 live_count_ = 0;
    // İkisinin düzeni fill'lerin zamanlamasına bağlıdır, sonuca yansıtılmaz.
    std::atomic<u32>* body_links_ = nullptr; // gövdenin ilk bağı ya da no_index
    std::atomic<u64>* keys_ = nullptr; // açık adresli tablo, en çok yarısı dolu
    AtomicBits doomed_; // topluca silinecek çiftlerin sıralaması
    u32 key_mask_ = 0;
    u32 key_shift_ = 0;
    IndexPool pair_pool_;
    IndexPool manifold_pool_;

    static constexpr u32 slot_shift = 26; // slot = renk << 26 | listedeki yer

    u32* body_colors_ = nullptr; // hareketli gövdenin kullandığı renkler: bit k, k + 1. renk
    u32* color_lists_[color_count] = {};
    u32 color_sizes_[color_count] = {};
    u32 kept_bouncy_[color_count] = {}; // yalnızca drop_sleeping ile finish_drop arasında
    u32 batch_count_ = 0;
    u32 batch_capacity_ = 0;
    u32 bouncy_count_ = 0;
};

// Son tam hesaptan beri yeniden hesap gerektirecek kadar oynamamış olanlar. Yalnızca lanes'teki çiftlere bakar,
// öbürlerinin adresi okunmaz. Durulmuş sahnede bütün çiftler buradan geçer, refresh_contact'e hiç gidilmez.
[[nodiscard]] u32 find_still_pairs(const ContactPair* const (&pairs)[8], u32 lanes, const BodyRecord* records);

// Normale dik bir birim vektör, ikisi de A'nın ekseninde. Yüzeyin birinci sürtünme yönüdür, ikincisi
// cross(normal, bu). solver_prepare.cpp'deki sekizlisiyle aynı kural.
[[nodiscard]] Vec3 contact_tangent(const Vec3& normal);

// Çiftin temasını iki gövdenin bu duruşuna getirir. Az oynadıysa yalnızca uzaklıkları günceller ve true döner.
bool refresh_contact(ContactPair& pair, Manifold& manifold, const BodyRecord& a, const BodyRecord& b,
                     const Shape* shapes);

// Çifti kurulmamış iki şeklin bu duruşta temas noktası olur mu.
[[nodiscard]] bool are_touching(const Shape& a, const Shape& b, const BodyRecord& body_a, const BodyRecord& body_b);

} // namespace wimble::physics
