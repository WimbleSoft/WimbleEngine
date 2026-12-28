#pragma once

#include "wimble/core/types.h"
#include "wimble/math/vec.h"
#include "wimble/physics/tree.h"
#include "wimble/physics/types.h"

namespace wimble::physics {

// Üçgenin kenarının komşusuyla yaptığı açı. 5 derecenin altı düz, komşusu olmayan açık.
enum class MeshEdge : u8 { flat, concave, convex, open };

struct MeshTriangle {
    u32 vertices[3]; // ön yüzden bakınca saatin tersine
    u32 neighbors[3]; // k. köşeden sonrakine giden kenarın öbür yanındaki üçgen, açıksa no_index
    Vec3 normal;
    MeshEdge edges[3];
    u8 material; // modelin has_materials'ı yoksa okunmaz
};

// Temas hesabının okuduğu biçim.
struct TriangleView {
    Vec3 corners[3];
    Vec3 normal;
    Vec3 across[3]; // kenarın öbür yanındaki üçgenin normali, açıksa sıfır
    MeshEdge edges[3];
};

// Yalnızca sabit gövdenin şekli olur. Üçgenler tek yüzlüdür: ağırlık merkezi arkada kalan cisme değmezler.
// cook_mesh yazar, dizileri çağıranın belleğindedir.
struct TriangleMesh {
    Vec3 bounds_center;
    f32 radius; // kökünden en uzak köşeye
    Vec3 bounds_extent;
    u32 vertex_count;
    u32 triangle_count;
    u32 level_count;
    u32 level_first[max_tree_levels];
    const Vec3* vertices;
    const MeshTriangle* triangles; // ağacın yaprak sırasında
    const TreeNode* nodes;
    bool has_materials; // değilse şeklin malzemesi geçerlidir

    [[nodiscard]] static bool is_owned(u32) { return true; }
    [[nodiscard]] TriangleView view(u32 index) const;
    // visit(üçgenin numarası), kutusu box'a değen her üçgen için, hep aynı sırayla.
    template <class F>
    void query(const Aabb& box, const F& visit) const {
        visit_tree(nodes, level_first, level_count, box, visit);
    }
};

// corner kenarın bir köşesi, opposite komşu üçgenin kenarda olmayan köşesi.
[[nodiscard]] MeshEdge classify_edge(const Vec3& normal, const Vec3& across, const Vec3& corner, const Vec3& opposite);

// Üçgenden cisme bakan bir normal o üçgen için geçerli mi. Komşu üçgenin yüzüne düşen normal cismi kenara taktırırdı.
enum class NormalUse : u8 {
    as_is,
    own, // düz ya da içbükey kenar: üçgenin kendi normali kullanılmalı
    beyond, // dışbükey kenarı aşıp komşunun alanına geçmiş, temas komşunundur
};
[[nodiscard]] NormalUse check_normal(const TriangleView& triangle, const Vec3& normal);

} // namespace wimble::physics
