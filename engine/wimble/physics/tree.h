#pragma once

#include "wimble/core/simd.h"
#include "wimble/core/types.h"
#include "wimble/math/vec.h"
#include "wimble/memory/arena.h"

#include <bit>

namespace wimble::physics {

// Dolgu, kutunun tek sekizli olarak okunması içindir.
struct alignas(simd_alignment) Aabb {
    Vec3 lower;
    f32 lower_padding;
    Vec3 upper;
    f32 upper_padding;
};
static_assert(sizeof(Aabb) == 32);

[[nodiscard]] inline bool overlaps(const Aabb& a, const Aabb& b) {
    return a.lower.x <= b.upper.x && b.lower.x <= a.upper.x && a.lower.y <= b.upper.y && b.lower.y <= a.upper.y &&
           a.lower.z <= b.upper.z && b.lower.z <= a.upper.z;
}
[[nodiscard]] inline bool contains(const Aabb& outer, const Aabb& inner) {
    return outer.lower.x <= inner.lower.x && outer.lower.y <= inner.lower.y && outer.lower.z <= inner.lower.z &&
           inner.upper.x <= outer.upper.x && inner.upper.y <= outer.upper.y && inner.upper.z <= outer.upper.z;
}

// Sekiz çocuklu arama ağacı. Kutular uzaydaki sıralarına dizilir, düğümler bu sıranın ardışık sekizlileridir; bu
// yüzden çocuk adresi saklanmaz ve kutular değişince bütün düğümler tek geçişte yenilenir.
// Sorgu değiştirmez, her thread'den aynı anda yapılabilir.
class BoxTree {
public:
    // Yer yoksa WIMBLE_CHECK.
    void init(Arena& arena, u32 capacity);

    // boxes, ids içindeki numaralarla dizinlenir. keys ve scratch, count uzunluğunda çalışma alanıdır.
    void build(const Aabb* boxes, const u32* ids, u32 count, u64* keys, u64* scratch);
    // Aynı numaralar, yeni kutular. Kutular çok yer değiştirdiyse sorgular yavaşlar, sonuç değişmez.
    void refit(const Aabb* boxes);

    [[nodiscard]] u32 size() const { return count_; }

    // visit(u32 id), kutusu box'a değen her numara için. Sıra yalnızca ağaca ve box'a bağlıdır.
    template <class F>
    void query(const Aabb& box, const F& visit) const {
        if (count_ == 0) {
            return;
        }
        const Vec3W<f32x8> lower{splat<f32x8>(box.lower.x), splat<f32x8>(box.lower.y), splat<f32x8>(box.lower.z)};
        const Vec3W<f32x8> upper{splat<f32x8>(box.upper.x), splat<f32x8>(box.upper.y), splat<f32x8>(box.upper.z)};
        // Düzey başına en çok yedi düğüm bekler.
        u32 stack[7 * max_levels + 1];
        u32 depth = 0;
        stack[depth++] = (level_count_ - 1) << level_shift;
        while (depth != 0) {
            const u32 entry = stack[--depth];
            const u32 level = entry >> level_shift;
            const u32 index = entry & ((1u << level_shift) - 1);
            const Node& node = nodes_[level_first_[level] + index];
            const auto x = mask_and(less_equal(load_aligned<f32x8>(node.bounds[0]), upper.x),
                                    less_equal(lower.x, load_aligned<f32x8>(node.bounds[3])));
            const auto y = mask_and(less_equal(load_aligned<f32x8>(node.bounds[1]), upper.y),
                                    less_equal(lower.y, load_aligned<f32x8>(node.bounds[4])));
            const auto z = mask_and(less_equal(load_aligned<f32x8>(node.bounds[2]), upper.z),
                                    less_equal(lower.z, load_aligned<f32x8>(node.bounds[5])));
            u32 lanes = bits(mask_and(x, mask_and(y, z)));
            while (lanes != 0) {
                const u32 child = index * 8 + static_cast<u32>(std::countr_zero(lanes));
                lanes &= lanes - 1;
                if (level == 0) {
                    visit(ids_[child]);
                } else {
                    stack[depth++] = ((level - 1) << level_shift) | child;
                }
            }
        }
    }

private:
    static constexpr u32 max_levels = 8;
    static constexpr u32 level_shift = 28;

    // Alt x, y, z ve üst x, y, z, sekizer çocuk. Boş yuvanın altı artı, üstü eksi sonsuzdur, hiçbir kutuya değmez.
    struct alignas(64) Node {
        f32 bounds[6][8];
    };

    Node* nodes_ = nullptr;
    u32* ids_ = nullptr;
    u32 capacity_ = 0;
    u32 count_ = 0;
    u32 level_count_ = 0;
    u32 level_first_[max_levels] = {}; // 0. düzey yapraklar
    u32 level_size_[max_levels] = {};
};

} // namespace wimble::physics
