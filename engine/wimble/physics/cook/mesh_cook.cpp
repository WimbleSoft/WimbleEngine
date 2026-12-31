#include "wimble/physics/cook/mesh_cook.h"

#include "wimble/core/assert.h"
#include "wimble/physics/cook/tree_cook.h"
#include "wimble/physics/sort.h"
#include "wimble/physics/types.h"

#include <bit>
#include <cmath>

namespace wimble::physics {

namespace {

constexpr u32 max_triangles = 1u << 24; // the eight levels of the 8-wide tree
constexpr f64 min_sine = 1e-5; // the normal of a triangle thinner than this is nothing but rounding

bool is_finite(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

u32 mix(u32 hash, u32 value) {
    hash = (hash ^ value) * 0x9E3779B1u;
    return hash ^ (hash >> 15);
}

// Returns zero for a triangle without area.
Vec3 triangle_normal(const Vec3& a, const Vec3& b, const Vec3& c) {
    const f64 u[3] = {static_cast<f64>(b.x) - a.x, static_cast<f64>(b.y) - a.y, static_cast<f64>(b.z) - a.z};
    const f64 v[3] = {static_cast<f64>(c.x) - a.x, static_cast<f64>(c.y) - a.y, static_cast<f64>(c.z) - a.z};
    const f64 n[3] = {u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]};
    const f64 w[3] = {v[0] - u[0], v[1] - u[1], v[2] - u[2]};
    const f64 size = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    f64 longest = u[0] * u[0] + u[1] * u[1] + u[2] * u[2];
    const f64 second = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
    const f64 third = w[0] * w[0] + w[1] * w[1] + w[2] * w[2];
    longest = second > longest ? second : longest;
    longest = third > longest ? third : longest;
    if (!(size > min_sine * longest)) {
        return {};
    }
    return {static_cast<f32>(n[0] / size), static_cast<f32>(n[1] / size), static_cast<f32>(n[2] / size)};
}

// All corners at the same place are linked to the one with the smallest number.
bool weld(Arena& arena, const Vec3* vertices, u32 count, u32* remap) {
    const u32 size = std::bit_ceil(2 * count);
    u32* table = arena.alloc_array<u32>(size);
    if (table == nullptr) {
        return false;
    }
    for (u32 i = 0; i < size; ++i) {
        table[i] = no_index;
    }
    for (u32 i = 0; i < count; ++i) {
        const Vec3& p = vertices[i];
        // Minus zero turns into plus zero.
        u32 slot = mix(mix(mix(0, std::bit_cast<u32>(p.x + 0.0f)), std::bit_cast<u32>(p.y + 0.0f)),
                       std::bit_cast<u32>(p.z + 0.0f)) &
                   (size - 1);
        while (table[slot] != no_index) {
            const Vec3& other = vertices[table[slot]];
            if (other.x == p.x && other.y == p.y && other.z == p.z) {
                break;
            }
            slot = (slot + 1) & (size - 1);
        }
        if (table[slot] == no_index) {
            table[slot] = i;
        }
        remap[i] = table[slot];
    }
    return true;
}

// neighbors first holds the edge number (3 * triangle + edge).
bool connect(Arena& arena, MeshTriangle* triangles, u32 count) {
    struct Edge {
        u32 first;
        u32 second;
        u32 uses;
    };
    const u32 size = std::bit_ceil(6 * count);
    Edge* table = arena.alloc_array<Edge>(size);
    if (table == nullptr) {
        return false;
    }
    for (u32 i = 0; i < size; ++i) {
        table[i] = {no_index, no_index, 0};
    }
    const auto from = [&](u32 edge) { return triangles[edge / 3].vertices[edge % 3]; };
    const auto to = [&](u32 edge) { return triangles[edge / 3].vertices[(edge % 3 + 1) % 3]; };
    for (u32 edge = 0; edge < 3 * count; ++edge) {
        const u32 a = from(edge);
        const u32 b = to(edge);
        u32 slot = mix(mix(0, a < b ? a : b), a < b ? b : a) & (size - 1);
        while (table[slot].uses != 0) {
            const u32 first = table[slot].first;
            if ((from(first) == a && to(first) == b) || (from(first) == b && to(first) == a)) {
                break;
            }
            slot = (slot + 1) & (size - 1);
        }
        Edge& entry = table[slot];
        (entry.uses == 0 ? entry.first : entry.second) = edge;
        ++entry.uses;
    }
    for (u32 i = 0; i < size; ++i) {
        const Edge& entry = table[i];
        if (entry.uses == 2 && from(entry.first) == to(entry.second)) {
            triangles[entry.first / 3].neighbors[entry.first % 3] = entry.second;
            triangles[entry.second / 3].neighbors[entry.second % 3] = entry.first;
        }
    }
    return true;
}

Bounds triangle_bounds(const Vec3* vertices, const MeshTriangle& triangle) {
    Bounds bounds = empty_bounds;
    for (const u32 vertex : triangle.vertices) {
        include(bounds, vertices[vertex]);
    }
    return bounds;
}

const TriangleMesh* cook(Arena& arena, const Vec3* vertices, u32 vertex_count, const u32* indices,
                         u32 triangle_count, const u8* materials) {
    const u32 node_capacity = tree_node_count(triangle_count);
    TriangleMesh* mesh = arena.alloc_array<TriangleMesh>(1);
    Vec3* own_vertices = arena.alloc_array<Vec3>(vertex_count);
    MeshTriangle* triangles = arena.alloc_array<MeshTriangle>(triangle_count);
    TreeNode* nodes = static_cast<TreeNode*>(arena.alloc(node_capacity * sizeof(TreeNode), alignof(TreeNode)));

    const ArenaMark scratch = arena.mark();
    u32* remap = arena.alloc_array<u32>(vertex_count);
    MeshTriangle* unsorted = arena.alloc_array<MeshTriangle>(triangle_count);
    u32* places = arena.alloc_array<u32>(triangle_count);
    u64* keys = arena.alloc_array<u64>(triangle_count);
    u64* key_scratch = arena.alloc_array<u64>(triangle_count);
    if (mesh == nullptr || own_vertices == nullptr || triangles == nullptr || nodes == nullptr || remap == nullptr ||
        unsorted == nullptr || places == nullptr || keys == nullptr || key_scratch == nullptr ||
        !weld(arena, vertices, vertex_count, remap)) {
        return nullptr;
    }

    u32 count = 0;
    Bounds bounds = empty_bounds;
    for (u32 i = 0; i < triangle_count; ++i) {
        const u32 a = remap[indices[3 * i]];
        const u32 b = remap[indices[3 * i + 1]];
        const u32 c = remap[indices[3 * i + 2]];
        const Vec3 normal = triangle_normal(vertices[a], vertices[b], vertices[c]);
        if (normal.x == 0.0f && normal.y == 0.0f && normal.z == 0.0f) {
            continue;
        }
        unsorted[count++] = {{a, b, c},
                             {no_index, no_index, no_index},
                             normal,
                             {MeshEdge::open, MeshEdge::open, MeshEdge::open},
                             materials != nullptr ? materials[i] : u8{0}};
        include(bounds, vertices[a]);
        include(bounds, vertices[b]);
        include(bounds, vertices[c]);
    }
    if (count == 0 || !connect(arena, unsorted, count)) {
        return nullptr;
    }

    for (u32 i = 0; i < count; ++i) {
        keys[i] = leaf_key(triangle_bounds(vertices, unsorted[i]), bounds, i);
    }
    sort_keys(keys, key_scratch, count, 0);
    for (u32 i = 0; i < count; ++i) {
        places[static_cast<u32>(keys[i])] = i;
    }

    for (u32 i = 0; i < vertex_count; ++i) {
        own_vertices[i] = vertices[i];
    }
    for (u32 i = 0; i < count; ++i) {
        MeshTriangle triangle = unsorted[static_cast<u32>(keys[i])];
        for (u32 k = 0; k < 3; ++k) {
            if (triangle.neighbors[k] == no_index) {
                continue;
            }
            const u32 other_edge = triangle.neighbors[k] % 3;
            const MeshTriangle& other = unsorted[triangle.neighbors[k] / 3];
            triangle.neighbors[k] = places[triangle.neighbors[k] / 3];
            triangle.edges[k] = classify_edge(triangle.normal, other.normal, vertices[triangle.vertices[k]],
                                              vertices[other.vertices[(other_edge + 2) % 3]]);
        }
        triangles[i] = triangle;
    }

    *mesh = TriangleMesh{};
    mesh->bounds_center = bounds.lower * 0.5f + bounds.upper * 0.5f;
    mesh->vertex_count = vertex_count;
    mesh->triangle_count = count;
    mesh->vertices = own_vertices;
    mesh->triangles = triangles;
    mesh->nodes = nodes;
    mesh->has_materials = materials != nullptr;
    const Vec3 above = bounds.upper - mesh->bounds_center;
    const Vec3 under = mesh->bounds_center - bounds.lower;
    mesh->bounds_extent = {above.x > under.x ? above.x : under.x, above.y > under.y ? above.y : under.y,
                           above.z > under.z ? above.z : under.z};
    for (u32 i = 0; i < count; ++i) {
        for (const u32 vertex : triangles[i].vertices) {
            const f32 distance = length(vertices[vertex]);
            mesh->radius = distance > mesh->radius ? distance : mesh->radius;
        }
    }
    if (!std::isfinite(mesh->radius) || !is_finite(mesh->bounds_extent)) {
        return nullptr;
    }
    mesh->level_count = build_tree(nodes, mesh->level_first, count,
                                   [mesh](u32 leaf) { return triangle_bounds(mesh->vertices, mesh->triangles[leaf]); });
    arena.rewind(scratch);
    return mesh;
}

} // namespace

const TriangleMesh* cook_mesh(Arena& arena, const Vec3* vertices, u32 vertex_count, const u32* indices,
                              u32 triangle_count, const u8* materials) {
    if (vertices == nullptr || indices == nullptr || vertex_count == 0 || vertex_count > (1u << 30) ||
        triangle_count == 0 || triangle_count > max_triangles) {
        return nullptr;
    }
    for (u32 i = 0; i < vertex_count; ++i) {
        if (!is_finite(vertices[i])) {
            return nullptr;
        }
    }
    for (u32 i = 0; i < 3 * triangle_count; ++i) {
        if (indices[i] >= vertex_count) {
            return nullptr;
        }
    }
    for (u32 i = 0; materials != nullptr && i < triangle_count; ++i) {
        WIMBLE_CHECK(materials[i] < max_materials, "material %u of triangle %u is outside the table",
                     static_cast<u32>(materials[i]), i);
    }
    const ArenaMark start = arena.mark();
    const TriangleMesh* mesh = cook(arena, vertices, vertex_count, indices, triangle_count, materials);
    if (mesh == nullptr) {
        arena.rewind(start);
    }
    return mesh;
}

} // namespace wimble::physics
