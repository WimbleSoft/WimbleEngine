#pragma once

#include "wimble/core/simd.h"
#include "wimble/core/types.h"
#include "wimble/math/vec.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/sort.h"
#include "wimble/physics/stages.h"
#include "wimble/physics/storage.h"

#include <bit>

namespace wimble::physics {

// Tek sekizli olarak okunur. Ağaç yalnızca kutuya bakar.
struct alignas(simd_alignment) Aabb {
    Vec3 lower;
    f32 sphere_radius; // ortası kutununkinde olan ve şekli de saran küre, yalnızca çift aramada
    Vec3 upper;
    f32 upper_padding;
};
static_assert(sizeof(Aabb) == 32);

[[nodiscard]] inline bool overlaps(const Aabb& a, const Aabb& b) {
    return a.lower.x <= b.upper.x && b.lower.x <= a.upper.x && a.lower.y <= b.upper.y && b.lower.y <= a.upper.y &&
           a.lower.z <= b.upper.z && b.lower.z <= a.upper.z;
}
// Ortanın iki katı kullanılır: alt ile üstün f32 toplamı, küreyi büyüten kodla hep aynı sayıdır. Milyonda birlik pay
// buradaki yuvarlama içindir.
[[nodiscard]] inline bool spheres_overlap(const Aabb& a, const Aabb& b) {
    const Vec3 twice = (a.lower + a.upper) - (b.lower + b.upper);
    const f32 reach = 2.000002f * (a.sphere_radius + b.sphere_radius);
    return dot(twice, twice) <= reach * reach;
}
[[nodiscard]] inline bool contains(const Aabb& outer, const Aabb& inner) {
    return outer.lower.x <= inner.lower.x && outer.lower.y <= inner.lower.y && outer.lower.z <= inner.lower.z &&
           inner.upper.x <= outer.upper.x && inner.upper.y <= outer.upper.y && inner.upper.z <= outer.upper.z;
}

// Alt x, y, z ve üst x, y, z, sekizer çocuk. Boş yuvanın altı artı, üstü eksi sonsuzdur, hiçbir kutuya değmez.
struct alignas(64) TreeNode {
    f32 bounds[6][8];
};
inline constexpr u32 max_tree_levels = 8;

// Düğümleri düzey düzey dizilmiş ağaçta box'a değen yaprak yuvaları, visit(u32 yuva). n. düğümün çocukları alt düzeyde
// 8n ile 8n + 7 arasıdır, 0. düzeyinkiler yaprak yuvalarıdır. level_first, düzeyin nodes içindeki ilk düğümü.
template <class F>
void visit_tree(const TreeNode* nodes, const u32* level_first, u32 level_count, const Aabb& box, const F& visit) {
    constexpr u32 level_shift = 28;
    const Vec3W<f32x8> lower{splat<f32x8>(box.lower.x), splat<f32x8>(box.lower.y), splat<f32x8>(box.lower.z)};
    const Vec3W<f32x8> upper{splat<f32x8>(box.upper.x), splat<f32x8>(box.upper.y), splat<f32x8>(box.upper.z)};
    // Düzey başına en çok yedi düğüm bekler.
    u32 stack[7 * max_tree_levels + 1];
    u32 depth = 0;
    stack[depth++] = (level_count - 1) << level_shift;
    while (depth != 0) {
        const u32 entry = stack[--depth];
        const u32 level = entry >> level_shift;
        const u32 index = entry & ((1u << level_shift) - 1);
        const TreeNode& node = nodes[level_first[level] + index];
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
                visit(child);
            } else {
                stack[depth++] = ((level - 1) << level_shift) | child;
            }
        }
    }
}

// Sekiz çocuklu arama ağacı. Kutular uzaydaki sıralarına dizilir, düğümler bu sıranın ardışık sekizlileridir; bu
// yüzden çocuk adresi saklanmaz ve değişen kutunun yalnızca üstündeki düğümler yenilenir.
// Sorgu değiştirmez, her thread'den aynı anda yapılabilir.
//
// Eklenen numara sıranın sonuna girer, çıkanın yerine sonuncusu gelir: birkaç değişiklik için yenileme yeter.
//
// Kurulum ve yenileme StageRunner'a aşama olarak eklenir. O aşamalar bitene kadar boxes, keys ve scratch yaşamalı,
// sorgu yapılmamalı.
class BoxTree {
public:
    static constexpr u32 max_levels = max_tree_levels;
    static constexpr u32 max_build_stages = 4 + KeySort::max_stages + max_levels;

    // Numaralar da capacity'den küçüktür. Yer yoksa WIMBLE_CHECK.
    void init(Arena& arena, u32 capacity);

    // Ağaç yeniden kurulana ya da yenilenene kadar sorgu yapılmaz.
    void insert(u32 id);
    void remove(u32 id);
    [[nodiscard]] bool is_stale() const { return is_stale_; }
    // Yenileme de doğru sonuç verir ama ağaç o kadar bozuldu ki sorgular yavaşlar. Süreye değil sayıya bakar: ağacın
    // sırası her çalıştırmada aynı kalır.
    [[nodiscard]] bool needs_build() const { return wear_ > count_; }
    void count_moves(u32 moved) { wear_ += moved; }
    [[nodiscard]] u32 size() const { return count_; }

    // boxes numarayla dizinlenir. keys ve scratch, size() uzunluğunda çalışma alanıdır.
    void add_build_stages(StageRunner& runner, const Aabb* boxes, u64* keys, u64* scratch);
    // Kutusu değişen numara. Her thread'den, yenileme aşamalarından önce.
    void mark_changed(u32 id) { changed_[0].set_once(slots_[id] / 8); }
    // Yalnızca işaretlenenlerin, eklenenlerin ve çıkanların dalları.
    void add_refit_stages(StageRunner& runner, const Aabb* boxes);

    // visit(u32 id), kutusu box'a değen her numara için. Sıra yalnızca ağaca ve box'a bağlıdır.
    template <class F>
    void query(const Aabb& box, const F& visit) const {
        WIMBLE_ASSERT(!is_stale_, "tree is queried before it is updated");
        if (count_ == 0) {
            return;
        }
        visit_tree(nodes_, level_first_, level_count_, box, [&](u32 slot) { visit(ids_[slot]); });
    }

private:
    using Node = TreeNode;

    // Bir worker'ın gördüğü merkezlerin sınırları.
    struct alignas(64) Range {
        Vec3 lower;
        Vec3 upper;
    };
    struct Level {
        BoxTree* tree;
        u32 number;
    };

    template <void (BoxTree::*Function)(u32 begin, u32 end, u32 worker)>
    static void stage(void* context, u32 begin, u32 end, u32 worker) {
        (static_cast<BoxTree*>(context)->*Function)(begin, end, worker);
    }

    void update_levels();
    void measure(u32 begin, u32 end, u32 worker);
    void choose_grid(u32, u32, u32);
    void write_keys(u32 begin, u32 end, u32 worker);
    void read_keys(u32 begin, u32 end, u32 worker);
    static void refit_nodes(void* context, u32 begin, u32 end, u32 worker);
    static void refit_changed_nodes(void* context, u32 begin, u32 end, u32 worker);
    void refit(u32 level, u32 index);

    Node* nodes_ = nullptr;
    u32* ids_ = nullptr; // sıradaki yerinden numaraya
    u32* slots_ = nullptr; // numaradan sıradaki yerine
    u32 capacity_ = 0;
    u32 count_ = 0;
    u32 peak_count_ = 0; // son kurulumdan ya da yenilemeden beri en çok, işaretler buna kadar uzanır
    u32 wear_ = 0; // son kurulumdan beri
    bool is_stale_ = false;
    u32 level_count_ = 0;
    u32 level_first_[max_levels] = {}; // 0. düzey yapraklar; üst sınıra göre, ağaç büyüyünce düğümler taşınmaz
    u32 level_size_[max_levels] = {};
    AtomicBits changed_[max_levels]; // düzey başına, kutusu değişen düğümler

    // Aşamalar sürerken kullanılanlar.
    const Aabb* boxes_ = nullptr;
    u64* keys_ = nullptr;
    Vec3 grid_lower_{};
    f32 grid_scale_ = 0.0f;
    Level levels_[max_levels] = {};
    KeySort sort_;
    Range ranges_[JobSystem::max_workers] = {};
};

} // namespace wimble::physics
