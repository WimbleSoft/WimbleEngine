#include "wimble/physics/tiles.h"

#include "wimble/physics/collide_round.h"

#include <limits>

namespace wimble::physics {

f32 Terrain::height_at(f32 x, f32 z) const {
    const i32 cell_x = cells_between(x, x, 0, tile_size - 1).last;
    const i32 cell_z = cells_between(z, z, 0, tile_size - 1).last;
    if (is_hole(cell_x, cell_z)) {
        return -std::numeric_limits<f32>::infinity();
    }
    const f32 along_x = x - static_cast<f32>(cell_x);
    const f32 along_z = z - static_cast<f32>(cell_z);
    const f32 start = height(cell_x, cell_z);
    const f32 end = height(cell_x + 1, cell_z + 1);
    if (along_z >= along_x) {
        const f32 corner = height(cell_x, cell_z + 1);
        return start + (corner - start) * along_z + (end - corner) * along_x;
    }
    const f32 corner = height(cell_x + 1, cell_z);
    return start + (corner - start) * along_x + (end - corner) * along_z;
}

bool Terrain::cell_touches(i32 x, i32 z, const Aabb& box) const {
    if (is_hole(x, z)) {
        return false;
    }
    const f32 corners[4] = {height(x, z), height(x + 1, z), height(x, z + 1), height(x + 1, z + 1)};
    f32 low = corners[0];
    f32 high = corners[0];
    for (const f32 corner : corners) {
        low = corner < low ? corner : low;
        high = corner > high ? corner : high;
    }
    return low <= box.upper.y && high >= box.lower.y;
}

bool Terrain::touches(const Aabb& box) const {
    const CellRange along_x = cells_between(box.lower.x, box.upper.x, 0, tile_size - 1);
    const CellRange along_z = cells_between(box.lower.z, box.upper.z, 0, tile_size - 1);
    for (i32 z = along_z.first; z <= along_z.last; ++z) {
        for (i32 x = along_x.first; x <= along_x.last; ++x) {
            if (cell_touches(x, z, box)) {
                return true;
            }
        }
    }
    return false;
}

Vec3 Terrain::normal(i32 x, i32 z, bool second) const {
    const f32 start = height(x, z);
    const f32 end = height(x + 1, z + 1);
    if (second) {
        const f32 corner = height(x + 1, z);
        return normalize(Vec3{start - corner, 1.0f, corner - end});
    }
    const f32 corner = height(x, z + 1);
    return normalize(Vec3{corner - end, 1.0f, start - corner});
}

TriangleView Terrain::view(u32 triangle) const {
    // The cell and triangle on the other side of edge k, and that triangle's corner that is not on the edge. All
    // relative to this cell.
    struct Neighbor {
        i32 x;
        i32 z;
        bool second;
        i32 corner_x;
        i32 corner_z;
    };
    static constexpr Neighbor neighbors[2][3] = {
        {{-1, 0, true, -1, 0}, {0, 1, true, 1, 2}, {0, 0, true, 1, 0}},
        {{0, 0, false, 0, 1}, {1, 0, false, 2, 1}, {0, -1, false, 0, -1}},
    };
    const i32 cell = static_cast<i32>(triangle / 2);
    const i32 x = cell % tile_cells - 1;
    const i32 z = cell / tile_cells - 1;
    const bool second = triangle % 2 != 0;
    const auto corner = [this](i32 corner_x, i32 corner_z) -> Vec3 {
        return {static_cast<f32>(corner_x), height(corner_x, corner_z), static_cast<f32>(corner_z)};
    };

    TriangleView result{};
    result.corners[0] = corner(x, z);
    result.corners[1] = second ? corner(x + 1, z + 1) : corner(x, z + 1);
    result.corners[2] = second ? corner(x + 1, z) : corner(x + 1, z + 1);
    result.normal = normal(x, z, second);
    for (u32 k = 0; k < 3; ++k) {
        const Neighbor& other = neighbors[second ? 1 : 0][k];
        if (is_hole(x + other.x, z + other.z)) {
            result.edges[k] = MeshEdge::open;
            continue;
        }
        result.across[k] = normal(x + other.x, z + other.z, other.second);
        result.edges[k] = classify_edge(result.normal, result.across[k], result.corners[k],
                                        corner(x + other.corner_x, z + other.corner_z));
    }
    return result;
}

Aabb Tile::part_box(u32 leaf) const {
    const f32(&bounds)[6][8] = nodes[level_first[0] + leaf / 8].bounds;
    const u32 lane = leaf % 8;
    Aabb box{};
    box.lower = {bounds[0][lane], bounds[1][lane], bounds[2][lane]};
    box.upper = {bounds[3][lane], bounds[4][lane], bounds[5][lane]};
    box.sphere_radius = bounds_radius(shapes[leaf + 1]);
    return box;
}

bool Tile::touches(u32 shape, const Aabb& box) const {
    if (shape == 0) {
        return terrain.touches(box);
    }
    const Aabb part = part_box(shape - 1);
    return overlaps(part, box) && spheres_overlap(part, box);
}

} // namespace wimble::physics
