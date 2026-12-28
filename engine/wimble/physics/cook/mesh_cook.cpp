#include "wimble/physics/cook/mesh_cook.h"

#include "wimble/physics/sort.h"
#include "wimble/physics/types.h"

#include <bit>
#include <cmath>
#include <limits>

namespace wimble::physics {

namespace {

constexpr u32 max_triangles = 1u << 24; // sekizli ağacın sekiz düzeyi
constexpr f32 flat_cosine = 0.9961947f; // 5 derece
constexpr f32 folded_cosine = -0.999f;
constexpr f64 min_sine = 1e-5; // bundan ince üçgenin normali yuvarlamadan ibarettir

bool is_finite(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

u32 mix(u32 hash, u32 value) {
    hash = (hash ^ value) * 0x9E3779B1u;
    return hash ^ (hash >> 15);
}

// Alansız üçgende sıfır döner.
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

struct Bounds {
    Vec3 lower;
    Vec3 upper;
};
constexpr f32 infinity = std::numeric_limits<f32>::infinity();
constexpr Bounds empty_bounds{{infinity, infinity, infinity}, {-infinity, -infinity, -infinity}};

void include(Bounds& bounds, const Vec3& p) {
    bounds.lower = {p.x < bounds.lower.x ? p.x : bounds.lower.x, p.y < bounds.lower.y ? p.y : bounds.lower.y,
                    p.z < bounds.lower.z ? p.z : bounds.lower.z};
    bounds.upper = {p.x > bounds.upper.x ? p.x : bounds.upper.x, p.y > bounds.upper.y ? p.y : bounds.upper.y,
                    p.z > bounds.upper.z ? p.z : bounds.upper.z};
}

// Aynı yerdeki köşelerin hepsi en küçük numaralısına bağlanır.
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
        // Eksi sıfır artı sıfıra döner.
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

// neighbors önce kenar numarasını (3 * üçgen + kenar) tutar.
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

u32 spread(u32 value) {
    value = (value | (value << 16)) & 0x030000FFu;
    value = (value | (value << 8)) & 0x0300F00Fu;
    value = (value | (value << 4)) & 0x030C30C3u;
    return (value | (value << 2)) & 0x09249249u;
}

u32 grid_step(f32 value, f32 lower, f32 upper) {
    const f32 size = upper - lower;
    const f32 step = size > 0.0f ? (value - lower) / size * 1023.0f : 0.0f;
    return step > 0.0f ? (step < 1023.0f ? static_cast<u32>(step) : 1023u) : 0u;
}

Bounds triangle_bounds(const Vec3* vertices, const MeshTriangle& triangle) {
    Bounds bounds = empty_bounds;
    for (const u32 vertex : triangle.vertices) {
        include(bounds, vertices[vertex]);
    }
    return bounds;
}

void set_bounds(TreeNode& node, u32 lane, const Bounds& bounds) {
    const f32 values[6] = {bounds.lower.x, bounds.lower.y, bounds.lower.z,
                           bounds.upper.x, bounds.upper.y, bounds.upper.z};
    for (u32 axis = 0; axis < 6; ++axis) {
        node.bounds[axis][lane] = values[axis];
    }
}

void build_tree(TriangleMesh& mesh, TreeNode* nodes) {
    u32 node_count = 0;
    u32 children = mesh.triangle_count;
    do {
        const u32 level = mesh.level_count++;
        mesh.level_first[level] = node_count;
        const u32 level_nodes = (children + 7) / 8;
        for (u32 slot = 0; slot < level_nodes * 8; ++slot) {
            Bounds bounds = empty_bounds;
            if (slot < children && level == 0) {
                bounds = triangle_bounds(mesh.vertices, mesh.triangles[slot]);
            } else if (slot < children) {
                const TreeNode& child = nodes[mesh.level_first[level - 1] + slot];
                for (u32 lane = 0; lane < 8; ++lane) {
                    include(bounds, {child.bounds[0][lane], child.bounds[1][lane], child.bounds[2][lane]});
                    include(bounds, {child.bounds[3][lane], child.bounds[4][lane], child.bounds[5][lane]});
                }
            }
            set_bounds(nodes[node_count + slot / 8], slot % 8, bounds);
        }
        node_count += level_nodes;
        children = level_nodes;
    } while (children != 1);
}

const TriangleMesh* cook(Arena& arena, const Vec3* vertices, u32 vertex_count, const u32* indices,
                         u32 triangle_count) {
    u32 node_capacity = 0;
    u32 level_nodes = triangle_count;
    do {
        level_nodes = (level_nodes + 7) / 8;
        node_capacity += level_nodes;
    } while (level_nodes != 1);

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
                             {MeshEdge::open, MeshEdge::open, MeshEdge::open}};
        include(bounds, vertices[a]);
        include(bounds, vertices[b]);
        include(bounds, vertices[c]);
    }
    if (count == 0 || !connect(arena, unsorted, count)) {
        return nullptr;
    }

    // Yakın üçgenler ağaçta yan yana dursun.
    for (u32 i = 0; i < count; ++i) {
        const Bounds box = triangle_bounds(vertices, unsorted[i]);
        const Vec3 middle = box.lower * 0.5f + box.upper * 0.5f;
        const u32 code = spread(grid_step(middle.x, bounds.lower.x, bounds.upper.x)) |
                         (spread(grid_step(middle.y, bounds.lower.y, bounds.upper.y)) << 1) |
                         (spread(grid_step(middle.z, bounds.lower.z, bounds.upper.z)) << 2);
        keys[i] = (static_cast<u64>(code) << 32) | i;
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
            const f32 cosine = dot(triangle.normal, other.normal);
            const Vec3 opposite = vertices[other.vertices[(other_edge + 2) % 3]];
            const bool below = dot(triangle.normal, opposite - vertices[triangle.vertices[k]]) < 0.0f;
            triangle.edges[k] = cosine > flat_cosine               ? MeshEdge::flat
                                : below || cosine < folded_cosine ? MeshEdge::convex
                                                                  : MeshEdge::concave;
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
    build_tree(*mesh, nodes);
    arena.rewind(scratch);
    return mesh;
}

} // namespace

const TriangleMesh* cook_mesh(Arena& arena, const Vec3* vertices, u32 vertex_count, const u32* indices,
                              u32 triangle_count) {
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
    const ArenaMark start = arena.mark();
    const TriangleMesh* mesh = cook(arena, vertices, vertex_count, indices, triangle_count);
    if (mesh == nullptr) {
        arena.rewind(start);
    }
    return mesh;
}

} // namespace wimble::physics
