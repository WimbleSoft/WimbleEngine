#include "wimble/physics/query.h"

#include "wimble/core/assert.h"
#include "wimble/physics/sweep.h"
#include "wimble/physics/world.h"

#include <bit>
#include <cmath>
#include <limits>

namespace wimble::physics {

namespace {

constexpr u32 group_size = 8;

bool is_finite(const DVec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

struct Path {
    DVec3 direction;
    f64 length; // eksiyse sorgu geçersiz
};
Path make_path(const DVec3& start, const Vec3& direction, f32 max_distance) {
    const DVec3 wide = to_dvec3(direction);
    const f64 size = length(wide);
    if (!is_finite(start) || !(size > 0.0) || !std::isfinite(size) || !(max_distance >= 0.0f)) {
        return {{}, -1.0};
    }
    return {wide * (1.0 / size), static_cast<f64>(max_distance < max_query_distance ? max_distance : max_query_distance)};
}

bool make_caster(const Ray& ray, Caster& caster) {
    const Path path = make_path(ray.origin, ray.direction, ray.max_distance);
    if (path.length < 0.0) {
        return false;
    }
    caster = cast_sphere(ray.origin, path.direction, path.length, 0.0);
    return true;
}

bool make_shape(const QueryShape& shape, const DVec3& position, const Path& path, Caster& caster) {
    WIMBLE_CHECK(shape.type == ShapeType::sphere || shape.type == ShapeType::capsule ||
                     (shape.type == ShapeType::hull && shape.hull != nullptr),
                 "a query needs a sphere, a capsule or a hull");
    const bool is_round = shape.type != ShapeType::hull;
    if (path.length < 0.0 || !(std::abs(length(shape.rotation) - 1.0f) <= 0.01f) ||
        (is_round && !(shape.radius >= 0.0f && std::isfinite(shape.radius) && shape.half_height >= 0.0f &&
                       std::isfinite(shape.half_height)))) {
        return false;
    }
    caster = cast_shape(shape.type, {shape.radius, shape.half_height}, shape.hull, position, shape.rotation,
                        path.direction, path.length);
    return true;
}

bool make_caster(const SweepQuery& query, Caster& caster) {
    return make_shape(query.shape, query.position, make_path(query.position, query.direction, query.max_distance),
                      caster);
}

// out hep en küçük numaraları, sırayla tutar. found, bundan önce bulunanlar.
void keep_smallest(BodyId* out, u32 capacity, u32 found, BodyId id) {
    u32 place = found < capacity ? found : capacity;
    if (place == capacity) {
        if (capacity == 0 || out[capacity - 1].index < id.index) {
            return;
        }
        --place;
    }
    for (; place > 0 && out[place - 1].index > id.index; --place) {
        out[place] = out[place - 1];
    }
    out[place] = id;
}

} // namespace

// casters[i] için results[i]. masks'ı 0 olana bakılmaz. jointed_body verilirse onun eklemle bağlı olduğu gövdeler
// atlanır. Aday sırası ağaçların durumuna bağlıdır, seçilen değil: eşitlikte gövde, sonra şekil numarasına bakılır.
void World::cast_group(const Caster* casters, const u32* masks, u32 count, CastResult* results,
                       u32 jointed_body) const {
    BoxRay rays[group_size];
    f64 limits[group_size] = {};
    u32 fixed = 0;
    u32 moving = 0;
    u32 dynamic = 0;
    for (u32 i = 0; i < count; ++i) {
        results[i].body = no_index;
        if ((masks[i] & query_all) == 0) {
            continue;
        }
        rays[i] = make_box_ray(casters[i].start, casters[i].direction, casters[i].lower, casters[i].upper);
        limits[i] = casters[i].length;
        fixed |= (masks[i] & query_fixed) != 0 ? 1u << i : 0u;
        dynamic |= (masks[i] & query_dynamic) != 0 ? 1u << i : 0u;
        moving |= (masks[i] & (query_dynamic | query_kinematic)) != 0 ? 1u << i : 0u;
    }

    const auto try_shape = [&](u32 number, u32 body, u32 hits) {
        for (; hits != 0; hits &= hits - 1) {
            const u32 i = static_cast<u32>(std::countr_zero(hits));
            CastResult& best = results[i];
            SurfaceHit found{};
            if (!cast(casters[i], all_shapes_[number], records()[body], limits[i], found)) {
                continue;
            }
            if (best.body == no_index || found.distance < best.surface.distance || body < best.body ||
                (body == best.body && number < best.shape)) {
                best = {found, body, number};
                limits[i] = found.distance;
            }
        }
    };
    static_tree_.cast_now(fat_boxes_, rays, fixed, limits, [&](u32 number, u32 hits) {
        const u32 body = shapes_[number].body;
        if (jointed_body == no_index || !joints_.connects(bodies_, jointed_body, body)) {
            try_shape(number, body, hits);
        }
    });

    if (fixed != 0 && tile_count_ != 0) {
        // Yakın karo önce: bulduğu, uzaktakileri eler.
        struct TileHit {
            f32 distance;
            u32 slot;
        };
        TileHit order[tile_slots];
        u32 found = 0;
        BoxRay tile_rays[group_size];
        const auto enter_tile = [&](u32 slot) {
            const DVec3& corner = records()[desc_.max_bodies + slot].position;
            for (u32 left = fixed; left != 0; left &= left - 1) {
                const u32 i = static_cast<u32>(std::countr_zero(left));
                tile_rays[i] = rays[i];
                place_box_ray(tile_rays[i], casters[i].start - corner, casters[i].lower, casters[i].upper);
            }
        };
        for (u32 slot = 0; slot < tile_slots; ++slot) {
            if (tiles_[slot] == nullptr) {
                continue;
            }
            enter_tile(slot);
            f32 nearest = std::numeric_limits<f32>::infinity();
            for (u32 left = fixed; left != 0; left &= left - 1) {
                const u32 i = static_cast<u32>(std::countr_zero(left));
                const f32 distance = distance_to_box(tile_rays[i], tiles_[slot]->lower, tiles_[slot]->upper);
                nearest = static_cast<f64>(distance) <= limits[i] && distance < nearest ? distance : nearest;
            }
            if (nearest == std::numeric_limits<f32>::infinity()) {
                continue;
            }
            u32 place = found++;
            for (; place > 0 && order[place - 1].distance > nearest; --place) {
                order[place] = order[place - 1];
            }
            order[place] = {nearest, slot};
        }
        for (u32 k = 0; k < found; ++k) {
            const u32 slot = order[k].slot;
            const Tile& tile = *tiles_[slot];
            const u32 body = desc_.max_bodies + slot;
            enter_tile(slot);
            if (tile.part_count != 0) {
                visit_tree_along(tile.nodes, tile.level_first, tile.level_count, tile_rays, fixed, limits,
                                 [&](u32 leaf, u32 hits) { try_shape(tile_shape_number(slot, leaf + 1), body, hits); });
            }
            u32 above = 0;
            for (u32 left = tile.has_terrain ? fixed : 0u; left != 0; left &= left - 1) {
                const u32 i = static_cast<u32>(std::countr_zero(left));
                const f32 distance = distance_to_box(tile_rays[i], tile.lower, tile.upper);
                above |= static_cast<f64>(distance) <= limits[i] ? 1u << i : 0u;
            }
            try_shape(tile_shape_number(slot, 0), body, above);
        }
    }

    moving_tree_.cast_now(fat_boxes_, rays, moving, limits, [&](u32 number, u32 hits) {
        const u32 body = shapes_[number].body;
        const u32 type_bit = 1u << static_cast<u32>(bodies_[body].type);
        u32 wanted = 0;
        for (u32 left = hits; left != 0; left &= left - 1) {
            const u32 i = static_cast<u32>(std::countr_zero(left));
            wanted |= (masks[i] & type_bit) != 0 ? 1u << i : 0u;
        }
        try_shape(number, body, wanted);
    });
    sleeping_tree_.cast_now(fat_boxes_, rays, dynamic, limits,
                            [&](u32 number, u32 hits) { try_shape(number, shapes_[number].body, hits); });
}

Hit World::make_hit(const CastResult& result) const {
    Hit hit;
    if (result.body == no_index) {
        return hit;
    }
    const Shape& shape = all_shapes_[result.shape];
    hit.hit = true;
    if (result.body < desc_.max_bodies) {
        hit.body = {result.body, bodies_[result.body].generation};
    }
    hit.position = result.surface.position;
    hit.normal = to_vec3(result.surface.normal);
    hit.distance = static_cast<f32>(result.surface.distance);
    hit.material = shape.material.id;
    if (shape.type == ShapeType::terrain) {
        const u8* const materials = shape.terrain->materials;
        hit.material = materials != nullptr ? materials[result.surface.triangle / 2] : u8{0};
    }
    return hit;
}

template <class Query>
void World::cast_all(const Query* queries, Hit* hits, u32 count) const {
    WIMBLE_CHECK(bodies_ != nullptr, "physics world is not initialized");
    for (u32 first = 0; first < count; first += group_size) {
        const u32 size = count - first < group_size ? count - first : group_size;
        Caster casters[group_size];
        u32 masks[group_size] = {};
        CastResult results[group_size];
        for (u32 i = 0; i < size; ++i) {
            masks[i] = make_caster(queries[first + i], casters[i]) ? queries[first + i].mask : 0u;
        }
        cast_group(casters, masks, size, results, no_index);
        for (u32 i = 0; i < size; ++i) {
            hits[first + i] = make_hit(results[i]);
        }
    }
}

void World::raycast(const Ray* rays, Hit* hits, u32 count) const {
    cast_all(rays, hits, count);
}

void World::sweep(const SweepQuery* sweeps, Hit* hits, u32 count) const {
    cast_all(sweeps, hits, count);
}

u32 World::overlap(const OverlapQuery& query, BodyId* out, u32 capacity) const {
    WIMBLE_CHECK(bodies_ != nullptr, "physics world is not initialized");
    Caster caster;
    if (!make_shape(query.shape, query.position, make_path(query.position, {0.0f, 1.0f, 0.0f}, 0.0f), caster)) {
        return 0;
    }
    // Payı f32'ye yuvarlamayı ve kürelerin karşılaştırmasını örter.
    const auto box_from = [&caster](const DVec3& corner) {
        const DVec3 start = caster.start - corner;
        const DVec3 lower = start + caster.lower;
        const DVec3 upper = start + caster.upper;
        const f64 pad = 1e-3 + 1e-6 * length(start);
        const DVec3 around{pad, pad, pad};
        Aabb box{};
        box.lower = to_vec3(lower - around);
        box.upper = to_vec3(upper + around);
        box.sphere_radius = static_cast<f32>(0.5 * length(upper - lower) + 4.0 * pad);
        return box;
    };
    const auto touches = [&](u32 number, u32 body) {
        return is_touching(caster, all_shapes_[number], records()[body]);
    };

    u32 found = 0;
    const auto visit = [&](u32 number) {
        const u32 body = shapes_[number].body;
        if ((query.mask & (1u << static_cast<u32>(bodies_[body].type))) == 0 || !touches(number, body)) {
            return;
        }
        // Çok şekilli gövdeyi zincirinde değen ilk şekli sayar.
        for (u32 other = bodies_[body].first_shape; other != number; other = shapes_[other].next) {
            if (touches(other, body)) {
                return;
            }
        }
        keep_smallest(out, capacity, found, {body, bodies_[body].generation});
        ++found;
    };
    const Aabb box = box_from({});
    if ((query.mask & query_fixed) != 0) {
        static_tree_.query_now(fat_boxes_, box, visit);
    }
    moving_tree_.query_now(fat_boxes_, box, visit);
    sleeping_tree_.query_now(fat_boxes_, box, visit);

    bool on_tile = false;
    for (u32 slot = 0; slot < tile_slots && (query.mask & query_fixed) != 0 && tile_count_ != 0 && !on_tile; ++slot) {
        if (tiles_[slot] == nullptr) {
            continue;
        }
        const u32 body = desc_.max_bodies + slot;
        tiles_[slot]->query(box_from(records()[body].position), [&](u32 shape) {
            on_tile = on_tile || touches(tile_shape_number(slot, shape), body);
        });
    }
    if (on_tile) {
        if (found < capacity) {
            out[found] = {};
        }
        ++found;
    }
    return found;
}

} // namespace wimble::physics
