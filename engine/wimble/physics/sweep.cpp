#include "wimble/physics/sweep.h"

#include "wimble/physics/mesh.h"
#include "wimble/physics/tiles.h"
#include "wimble/physics/tree.h"

#include <cmath>
#include <limits>

namespace wimble::physics {

namespace {

constexpr f64 touch_distance = 1e-6; // a sweep stops this far before
constexpr f64 seam_slack = 1e-6; // the tile's border and the cell ranges

struct Frame {
    DVec3 origin;
    DVec3 x;
    DVec3 y;
    DVec3 z;
};

Frame make_frame(const Quat& q, const DVec3& origin) {
    const f64 x = static_cast<f64>(q.x);
    const f64 y = static_cast<f64>(q.y);
    const f64 z = static_cast<f64>(q.z);
    const f64 w = static_cast<f64>(q.w);
    const f64 s = 2.0 / (x * x + y * y + z * z + w * w);
    return {origin,
            {1.0 - s * (y * y + z * z), s * (x * y + w * z), s * (x * z - w * y)},
            {s * (x * y - w * z), 1.0 - s * (x * x + z * z), s * (y * z + w * x)},
            {s * (x * z + w * y), s * (y * z - w * x), 1.0 - s * (x * x + y * y)}};
}
DVec3 turn_out(const Frame& frame, const DVec3& v) {
    return frame.x * v.x + frame.y * v.y + frame.z * v.z;
}
DVec3 turn_in(const Frame& frame, const DVec3& v) {
    return {dot(frame.x, v), dot(frame.y, v), dot(frame.z, v)};
}

Frame shape_frame(const Shape& shape, const BodyRecord& record) {
    const Frame body = make_frame(record.rotation, record.position);
    const Frame own = make_frame(shape.rotation, to_dvec3(shape.offset));
    return {body.origin + turn_out(body, own.origin), turn_out(body, own.x), turn_out(body, own.y),
            turn_out(body, own.z)};
}

DVec3 opposite(const DVec3& v) {
    return {-v.x, -v.y, -v.z};
}

void set_bounds(Caster& caster) {
    DVec3 lower = caster.points[0];
    DVec3 upper = caster.points[0];
    for (u32 i = 1; i < caster.point_count; ++i) {
        const DVec3& p = caster.points[i];
        lower = {p.x < lower.x ? p.x : lower.x, p.y < lower.y ? p.y : lower.y, p.z < lower.z ? p.z : lower.z};
        upper = {p.x > upper.x ? p.x : upper.x, p.y > upper.y ? p.y : upper.y, p.z > upper.z ? p.z : upper.z};
    }
    const DVec3 around{caster.radius, caster.radius, caster.radius};
    caster.lower = lower - around;
    caster.upper = upper + around;
}

// The same body in the axes of the shape. Unused points are not copied.
void move_into(const Frame& frame, const Caster& caster, Caster& local) {
    local.start = turn_in(frame, caster.start - frame.origin);
    local.direction = turn_in(frame, caster.direction);
    local.length = caster.length;
    local.point_count = caster.point_count;
    local.radius = caster.radius;
    local.center = turn_in(frame, caster.center);
    local.shrinks = caster.shrinks;
    for (u32 i = 0; i < caster.point_count; ++i) {
        local.points[i] = turn_in(frame, caster.points[i]);
    }
    set_bounds(local);
}

bool is_ray(const Caster& caster) {
    return caster.point_count == 1 && caster.radius == 0.0;
}

// --- Distance of two point sets ---

struct Points {
    const DVec3* points;
    u32 count;
};

u32 farthest(const DVec3* points, u32 count, const DVec3& direction) {
    u32 best = 0;
    f64 most = dot(points[0], direction);
    for (u32 i = 1; i < count; ++i) {
        const f64 along = dot(points[i], direction);
        if (along > most) {
            most = along;
            best = i;
        }
    }
    return best;
}

struct SimplexCorner {
    DVec3 between; // from the target's point to the body's
    DVec3 on_target;
    u32 from_caster;
    u32 from_target;
};

DVec3 blend(const DVec3 (&corners)[3], const f64 (&weights)[3]) {
    return corners[0] * weights[0] + corners[1] * weights[1] + corners[2] * weights[2];
}

// The weights of the triangle's point closest to the origin.
void nearest_weights(const DVec3 (&p)[3], f64 (&weights)[3]) {
    const auto put = [&weights](f64 a, f64 b, f64 c) {
        weights[0] = a;
        weights[1] = b;
        weights[2] = c;
    };
    const DVec3 ab = p[1] - p[0];
    const DVec3 ac = p[2] - p[0];
    const f64 d1 = -dot(ab, p[0]);
    const f64 d2 = -dot(ac, p[0]);
    if (d1 <= 0.0 && d2 <= 0.0) {
        return put(1.0, 0.0, 0.0);
    }
    const f64 d3 = -dot(ab, p[1]);
    const f64 d4 = -dot(ac, p[1]);
    if (d3 >= 0.0 && d4 <= d3) {
        return put(0.0, 1.0, 0.0);
    }
    const f64 beside_c = d1 * d4 - d3 * d2;
    if (beside_c <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        const f64 along = d1 / (d1 - d3);
        return put(1.0 - along, along, 0.0);
    }
    const f64 d5 = -dot(ab, p[2]);
    const f64 d6 = -dot(ac, p[2]);
    if (d6 >= 0.0 && d5 <= d6) {
        return put(0.0, 0.0, 1.0);
    }
    const f64 beside_b = d5 * d2 - d1 * d6;
    if (beside_b <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        const f64 along = d2 / (d2 - d6);
        return put(1.0 - along, 0.0, along);
    }
    const f64 beside_a = d3 * d6 - d5 * d4;
    if (beside_a <= 0.0 && d4 - d3 >= 0.0 && d5 - d6 >= 0.0) {
        const f64 along = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return put(0.0, 1.0 - along, along);
    }
    const f64 sum = beside_a + beside_b + beside_c;
    if (!(sum > 0.0)) {
        return put(1.0, 0.0, 0.0);
    }
    return put(beside_a / sum, beside_b / sum, beside_c / sum);
}

struct Simplex {
    SimplexCorner corners[4];
    f64 weights[4];
    u32 count;
};

// Gives the point closest to the origin and drops the corners that have no part in it. Returns zero if the origin is
// inside.
DVec3 reduce(Simplex& simplex) {
    if (simplex.count == 1) {
        simplex.weights[0] = 1.0;
        return simplex.corners[0].between;
    }
    // With two corners the third is a copy of the first, its weight is added to it.
    static constexpr u32 faces[4][4] = {{0, 1, 2, 3}, {0, 1, 3, 2}, {0, 2, 3, 1}, {1, 2, 3, 0}};
    const u32 face_count = simplex.count == 4 ? 4u : 1u;
    DVec3 best{};
    f64 best_square = std::numeric_limits<f64>::infinity();
    f64 best_weights[3] = {};
    u32 best_face = 4;
    for (u32 face = 0; face < face_count; ++face) {
        const u32(&f)[4] = faces[face];
        const u32 third = simplex.count == 2 ? 0u : f[2];
        const DVec3 p[3] = {simplex.corners[f[0]].between, simplex.corners[f[1]].between,
                            simplex.corners[third].between};
        if (face_count == 4) {
            const DVec3 normal = cross(p[1] - p[0], p[2] - p[0]);
            const DVec3 across = simplex.corners[f[3]].between - p[0];
            const f64 inside = dot(normal, across);
            const f64 origin = -dot(normal, p[0]);
            // A flat tetrahedron has no inside, all of its faces are checked: if it seemed to have one, a distant body
            // would hit.
            const bool is_flat = inside * inside <= 1e-20 * dot(normal, normal) * dot(across, across);
            if (!is_flat && inside * origin > 0.0) {
                continue;
            }
        }
        f64 weights[3];
        nearest_weights(p, weights);
        const DVec3 nearest = blend(p, weights);
        const f64 square = dot(nearest, nearest);
        if (square < best_square) {
            best_square = square;
            best = nearest;
            best_face = face;
            for (u32 k = 0; k < 3; ++k) {
                best_weights[k] = weights[k];
            }
        }
    }
    if (best_face == 4) {
        return {};
    }
    if (simplex.count == 2) {
        best_weights[0] += best_weights[2];
        best_weights[2] = 0.0;
    }
    const Simplex old = simplex;
    simplex.count = 0;
    for (u32 k = 0; k < 3; ++k) {
        if (best_weights[k] > 0.0) {
            simplex.corners[simplex.count] = old.corners[faces[best_face][k]];
            simplex.weights[simplex.count++] = best_weights[k];
        }
    }
    return best;
}

struct Separation {
    f64 distance; // does not exceed the true distance, 0 if touching
    DVec3 normal; // from the target to the body
    DVec3 on_target;
};

// GJK. shift is where the body's points have moved to.
Separation separate(const Caster& caster, const DVec3& shift, const Points& target) {
    Simplex simplex{};
    const auto corner = [&](u32 from_caster, u32 from_target) -> SimplexCorner {
        const DVec3& on_target = target.points[from_target];
        return {caster.points[from_caster] + shift - on_target, on_target, from_caster, from_target};
    };
    simplex.corners[0] = corner(0, 0);
    simplex.weights[0] = 1.0;
    simplex.count = 1;
    DVec3 between = simplex.corners[0].between;
    Separation result{0.0, {}, target.points[0]};
    for (u32 round = 0; round < 64; ++round) {
        const f64 square = dot(between, between);
        if (square < 1e-24) {
            return {0.0, {}, result.on_target};
        }
        const f64 size = std::sqrt(square);
        const SimplexCorner next = corner(farthest(caster.points, caster.point_count, opposite(between)),
                                          farthest(target.points, target.count, between));
        const f64 along = dot(between, next.between);
        result.distance = along > 0.0 ? along / size : 0.0;
        result.normal = between * (1.0 / size);
        result.on_target = {};
        for (u32 i = 0; i < simplex.count; ++i) {
            result.on_target = result.on_target + simplex.corners[i].on_target * simplex.weights[i];
        }
        if (square - along <= 1e-12 * square) {
            return result;
        }
        for (u32 i = 0; i < simplex.count; ++i) {
            if (simplex.corners[i].from_caster == next.from_caster &&
                simplex.corners[i].from_target == next.from_target) {
                return result;
            }
        }
        simplex.corners[simplex.count++] = next;
        between = reduce(simplex);
        // It no longer gets closer because of rounding.
        if (dot(between, between) >= square) {
            return result;
        }
    }
    return result;
}

// The separating plane is valid along the path: the body cannot touch before it reaches the plane, then it is checked
// again. It never goes past the true touch. Everything is in the target's axes.
bool cast_points(const Caster& caster, const Points& target, f64 target_radius, f64 limit, SurfaceHit& hit) {
    f64 radius = caster.radius + target_radius;
    f64 distance = 0.0;
    Separation apart{};
    for (u32 round = 0; round < 64; ++round) {
        apart = separate(caster, caster.start + caster.direction * distance, target);
        f64 gap = apart.distance - radius;
        if (round == 0 && gap <= 0.0) {
            if (!caster.shrinks) {
                hit.distance = 0.0;
                hit.position = apart.on_target + apart.normal * target_radius;
                hit.normal = opposite(caster.direction);
                return true;
            }
            const f64 left = apart.distance - target_radius;
            if (left <= touch_distance) {
                return false; // the center is already inside, a job for the contact solver
            }
            radius = target_radius + 0.5 * left;
            gap = 0.5 * left;
        }
        const f64 closing = -dot(caster.direction, apart.normal);
        if (closing <= 0.0) {
            return false;
        }
        if (gap <= touch_distance) {
            break;
        }
        // If it went to the exact point of touching the normal could not be found.
        distance += (gap - 0.5 * touch_distance) / closing;
        if (distance > limit) {
            return false;
        }
    }
    hit.distance = distance;
    hit.position = apart.on_target + apart.normal * target_radius;
    hit.normal = apart.normal;
    return true;
}

// --- Ray ---

// A ray that starts inside.
bool hit_at_start(const Caster& ray, SurfaceHit& hit) {
    hit.distance = 0.0;
    hit.position = ray.start;
    hit.normal = opposite(ray.direction);
    return true;
}

bool ray_sphere(const Caster& ray, const DVec3& center, f64 radius, f64 limit, SurfaceHit& hit) {
    const DVec3 from = ray.start - center;
    // Measured from the place closest to the center: for a ray from far away the difference of squares would swallow
    // the millimeter.
    const f64 closest = -dot(from, ray.direction);
    const DVec3 past = from + ray.direction * closest;
    const f64 inside = radius * radius - dot(past, past);
    if (inside < 0.0) {
        return false;
    }
    const f64 distance = closest - std::sqrt(inside);
    if (distance < 0.0 || distance > limit) {
        return false;
    }
    const DVec3 out = from + ray.direction * distance;
    hit.distance = distance;
    hit.position = ray.start + ray.direction * distance;
    hit.normal = out * (1.0 / radius);
    return true;
}

bool ray_round(const Caster& ray, const RoundShape& round, f64 limit, SurfaceHit& hit) {
    const f64 radius = static_cast<f64>(round.radius);
    const f64 half = static_cast<f64>(round.half_height);
    const DVec3& o = ray.start;
    const DVec3& d = ray.direction;
    const f64 beside = o.y > half ? half : (o.y < -half ? -half : o.y);
    const DVec3 from{o.x, o.y - beside, o.z};
    if (dot(from, from) <= radius * radius) {
        return hit_at_start(ray, hit);
    }
    if (half == 0.0) {
        return ray_sphere(ray, {}, radius, limit, hit);
    }
    const f64 across = d.x * d.x + d.z * d.z;
    f64 cap = d.y > 0.0 ? -half : half;
    if (across > 1e-20) {
        const f64 closest = -(o.x * d.x + o.z * d.z) / across;
        const f64 x = o.x + d.x * closest;
        const f64 z = o.z + d.z * closest;
        const f64 inside = radius * radius - (x * x + z * z);
        if (inside < 0.0) {
            return false;
        }
        const f64 distance = closest - std::sqrt(inside / across);
        const f64 y = o.y + d.y * distance;
        if (std::abs(y) <= half) {
            if (distance < 0.0 || distance > limit) {
                return false;
            }
            hit.distance = distance;
            hit.position = o + d * distance;
            hit.normal = {hit.position.x / radius, 0.0, hit.position.z / radius};
            return true;
        }
        cap = y > 0.0 ? half : -half;
    }
    return ray_sphere(ray, {0.0, cap, 0.0}, radius, limit, hit);
}

bool ray_hull(const Caster& ray, const Hull& hull, f64 limit, SurfaceHit& hit) {
    f64 enter = -std::numeric_limits<f64>::infinity();
    f64 leave = std::numeric_limits<f64>::infinity();
    u32 face = 0;
    for (u32 i = 0; i < hull.face_count; ++i) {
        const DVec3 normal = to_dvec3(get_lane(hull.normals, i));
        const f64 inside = static_cast<f64>(hull.offsets[i]) - dot(normal, ray.start);
        const f64 speed = dot(normal, ray.direction);
        if (speed == 0.0) {
            if (inside < 0.0) {
                return false;
            }
            continue;
        }
        const f64 crossing = inside / speed;
        if (speed < 0.0 && crossing > enter) {
            enter = crossing;
            face = i;
        } else if (speed > 0.0 && crossing < leave) {
            leave = crossing;
        }
    }
    if (enter > leave || leave < 0.0 || enter > limit) {
        return false;
    }
    if (enter <= 0.0) {
        return hit_at_start(ray, hit);
    }
    hit.distance = enter;
    hit.position = ray.start + ray.direction * enter;
    hit.normal = to_dvec3(get_lane(hull.normals, face));
    return true;
}

// --- Triangle ---

// The edge values are the exact opposites of each other in two neighboring triangles: a ray that hits the shared edge
// cannot slip between them.
bool ray_triangle(const Caster& ray, const DVec3 (&corners)[3], const DVec3& normal, f64 speed, f64 limit,
                  SurfaceHit& hit) {
    const DVec3 p[3] = {corners[0] - ray.start, corners[1] - ray.start, corners[2] - ray.start};
    for (u32 k = 0; k < 3; ++k) {
        if (dot(ray.direction, cross(p[k], p[(k + 1) % 3])) > 0.0) {
            return false;
        }
    }
    const f64 distance = dot(normal, p[0]) / speed;
    if (!(distance >= 0.0 && distance <= limit)) {
        return false;
    }
    hit.distance = distance;
    hit.position = ray.start + ray.direction * distance;
    hit.normal = normal * (1.0 / length(normal));
    return true;
}

bool cast_triangle(const Caster& caster, const Vec3 (&source)[3], f64 limit, SurfaceHit& hit) {
    const DVec3 corners[3] = {to_dvec3(source[0]), to_dvec3(source[1]), to_dvec3(source[2])};
    const DVec3 normal = cross(corners[1] - corners[0], corners[2] - corners[0]);
    const f64 speed = dot(normal, caster.direction);
    if (speed >= 0.0) {
        return false;
    }
    if (is_ray(caster)) {
        return ray_triangle(caster, corners, normal, speed, limit, hit);
    }
    if (dot(normal, caster.start + caster.center - corners[0]) <= 0.0) {
        return false;
    }
    return cast_points(caster, {corners, 3}, 0.0, limit, hit);
}

// At the same distance the triangle with the smaller number stays: the order the tree is walked in can depend on how
// the rays are grouped.
void keep_nearer(const SurfaceHit& found, u32 triangle, bool& any, SurfaceHit& hit) {
    if (!any || found.distance < hit.distance || (found.distance == hit.distance && triangle < hit.triangle)) {
        hit = found;
        hit.triangle = triangle;
        any = true;
    }
}

bool cast_mesh(const Caster& caster, const TriangleMesh& mesh, f64 limit, SurfaceHit& hit) {
    const BoxRay ray = make_box_ray(caster.start, caster.direction, caster.lower, caster.upper);
    bool any = false;
    visit_tree_along(mesh.nodes, mesh.level_first, mesh.level_count, &ray, 1, &limit, [&](u32 triangle, u32) {
        const u32(&numbers)[3] = mesh.triangles[triangle].vertices;
        const Vec3 corners[3] = {mesh.vertices[numbers[0]], mesh.vertices[numbers[1]], mesh.vertices[numbers[2]]};
        SurfaceHit found{};
        if (cast_triangle(caster, corners, limit, found)) {
            keep_nearer(found, triangle, any, hit);
            limit = hit.distance;
        }
    });
    return any;
}

// --- Terrain ---

// Reduces [begin, end] to the part where start + direction * t stays between lower and upper. False if nothing is left.
bool clip(f64 start, f64 direction, f64 lower, f64 upper, f64& begin, f64& end) {
    if (std::abs(direction) < 1e-12) {
        return start >= lower && start <= upper && begin <= end;
    }
    const f64 first = (lower - start) / direction;
    const f64 second = (upper - start) / direction;
    const f64 enter = first < second ? first : second;
    const f64 leave = first < second ? second : first;
    begin = enter > begin ? enter : begin;
    end = leave < end ? leave : end;
    return begin <= end;
}

struct Span {
    f64 lower;
    f64 upper;
};
// The space the body takes on one axis between begin and end.
Span span_between(f64 start, f64 direction, f64 lower, f64 upper, f64 begin, f64 end) {
    const f64 a = start + direction * begin;
    const f64 b = start + direction * end;
    return {(a < b ? a : b) + lower - seam_slack, (a < b ? b : a) + upper + seam_slack};
}
CellRange cells_in(const Span& span) {
    const f64 low = span.lower > -1.0 ? span.lower : -1.0;
    const f64 high = span.upper < tile_size ? span.upper : static_cast<f64>(tile_size);
    return {static_cast<i32>(std::floor(low)), static_cast<i32>(std::floor(high))};
}

void cell_corners(const Terrain& terrain, i32 x, i32 z, bool second, Vec3 (&corners)[3]) {
    const auto corner = [&terrain](i32 corner_x, i32 corner_z) -> Vec3 {
        return {static_cast<f32>(corner_x), terrain.height(corner_x, corner_z), static_cast<f32>(corner_z)};
    };
    corners[0] = corner(x, z);
    corners[1] = second ? corner(x + 1, z + 1) : corner(x, z + 1);
    corners[2] = second ? corner(x + 1, z) : corner(x + 1, z + 1);
}

// The surface at the tile's border: the neighbor's cells are tried too, so no gap the size of the rounding is left
// between two tiles.
bool is_on_tile(const DVec3& p) {
    return p.x >= -seam_slack && p.x <= tile_size + seam_slack && p.z >= -seam_slack && p.z <= tile_size + seam_slack;
}

// Column by column on the axis where the path is long. In a column only the cells that match the height at that moment
// are looked at.
bool cast_terrain(const Caster& caster, const Terrain& terrain, f64 limit, SurfaceHit& hit) {
    const DVec3& o = caster.start;
    const DVec3& d = caster.direction;
    const DVec3& lower = caster.lower;
    const DVec3& upper = caster.upper;
    f64 begin = 0.0;
    f64 end = limit;
    if (!clip(o.y, d.y, static_cast<f64>(terrain.lowest) - upper.y - seam_slack,
              static_cast<f64>(terrain.highest) - lower.y + seam_slack, begin, end) ||
        !clip(o.x, d.x, -upper.x - seam_slack, tile_size - lower.x + seam_slack, begin, end) ||
        !clip(o.z, d.z, -upper.z - seam_slack, tile_size - lower.z + seam_slack, begin, end)) {
        return false;
    }
    const bool along_x = std::abs(d.x) >= std::abs(d.z);
    const f64 start = along_x ? o.x : o.z;
    const f64 speed = along_x ? d.x : d.z;
    const f64 least = along_x ? lower.x : lower.z;
    const f64 most = along_x ? upper.x : upper.z;
    const CellRange columns = cells_in(span_between(start, speed, least, most, begin, end));
    bool any = false;
    for (i32 i = 0; i <= columns.last - columns.first; ++i) {
        const i32 column = speed < 0.0 ? columns.last - i : columns.first + i;
        f64 from = begin;
        f64 to = end;
        if (!clip(start, speed, column - most - seam_slack, column + 1 - least + seam_slack, from, to)) {
            continue;
        }
        if (from > limit) {
            break;
        }
        const CellRange cells = cells_in(along_x ? span_between(o.z, d.z, lower.z, upper.z, from, to)
                                                 : span_between(o.x, d.x, lower.x, upper.x, from, to));
        const Span heights = span_between(o.y, d.y, lower.y, upper.y, from, to);
        for (i32 cell = cells.first; cell <= cells.last; ++cell) {
            const i32 x = along_x ? column : cell;
            const i32 z = along_x ? cell : column;
            if (terrain.is_hole(x, z)) {
                continue;
            }
            const f32 around[4] = {terrain.height(x, z), terrain.height(x + 1, z), terrain.height(x, z + 1),
                                   terrain.height(x + 1, z + 1)};
            f32 low = around[0];
            f32 high = around[0];
            for (const f32 height : around) {
                low = height < low ? height : low;
                high = height > high ? height : high;
            }
            if (static_cast<f64>(low) > heights.upper || static_cast<f64>(high) < heights.lower) {
                continue;
            }
            for (u32 second = 0; second < 2; ++second) {
                Vec3 corners[3];
                cell_corners(terrain, x, z, second != 0, corners);
                SurfaceHit found{};
                if (cast_triangle(caster, corners, limit, found) && is_on_tile(found.position)) {
                    keep_nearer(found, static_cast<u32>((z + 1) * tile_cells + x + 1) * 2 + second, any, hit);
                    limit = hit.distance;
                }
            }
        }
    }
    return any;
}

Points hull_points(const Hull& hull, DVec3 (&points)[Hull::vertex_capacity]) {
    for (u32 i = 0; i < hull.vertex_count; ++i) {
        points[i] = to_dvec3(get_lane(hull.vertices, i));
    }
    return {points, hull.vertex_count};
}

} // namespace

Caster cast_sphere(const DVec3& start, const DVec3& direction, f64 length, f64 radius) {
    Caster caster;
    caster.start = start;
    caster.direction = direction;
    caster.length = length;
    caster.point_count = 1;
    caster.radius = radius;
    caster.center = {};
    caster.shrinks = false;
    caster.points[0] = {};
    set_bounds(caster);
    return caster;
}

Caster cast_shape(ShapeType type, const RoundShape& round, const Hull* hull, const DVec3& start, const Quat& rotation,
                  const DVec3& direction, f64 length) {
    Caster caster = cast_sphere(start, direction, length, 0.0);
    const Frame frame = make_frame(rotation, {});
    if (type == ShapeType::hull) {
        DVec3 points[Hull::vertex_capacity];
        caster.point_count = hull_points(*hull, points).count;
        for (u32 i = 0; i < caster.point_count; ++i) {
            caster.points[i] = turn_out(frame, points[i]);
        }
        caster.center = turn_out(frame, to_dvec3(hull->center));
    } else {
        caster.radius = static_cast<f64>(round.radius);
        if (type == ShapeType::capsule) {
            caster.points[0] = frame.y * static_cast<f64>(round.half_height);
            caster.points[1] = opposite(caster.points[0]);
            caster.point_count = 2;
        }
    }
    set_bounds(caster);
    return caster;
}

bool cast(const Caster& caster, const Shape& shape, const BodyRecord& record, f64 limit, SurfaceHit& hit) {
    const Frame frame = shape_frame(shape, record);
    Caster local;
    move_into(frame, caster, local);
    hit.triangle = 0;
    bool found = false;
    switch (shape.type) {
    case ShapeType::sphere:
    case ShapeType::capsule: {
        if (is_ray(local)) {
            found = ray_round(local, shape.round, limit, hit);
            break;
        }
        const f64 half = static_cast<f64>(shape.round.half_height);
        const DVec3 ends[2] = {{0.0, half, 0.0}, {0.0, -half, 0.0}};
        found = cast_points(local, {ends, half > 0.0 ? 2u : 1u}, static_cast<f64>(shape.round.radius), limit, hit);
        break;
    }
    case ShapeType::hull: {
        if (is_ray(local)) {
            found = ray_hull(local, *shape.hull, limit, hit);
            break;
        }
        DVec3 points[Hull::vertex_capacity];
        found = cast_points(local, hull_points(*shape.hull, points), 0.0, limit, hit);
        break;
    }
    case ShapeType::mesh:
        found = cast_mesh(local, *shape.mesh, limit, hit);
        break;
    case ShapeType::terrain:
        found = cast_terrain(local, *shape.terrain, limit, hit);
        break;
    }
    if (found) {
        hit.position = frame.origin + turn_out(frame, hit.position);
        hit.normal = turn_out(frame, hit.normal);
    }
    return found;
}

bool is_touching(const Caster& caster, const Shape& shape, const BodyRecord& record) {
    Caster local;
    move_into(shape_frame(shape, record), caster, local);
    const auto touches = [&local](const Points& target, f64 radius) {
        return separate(local, local.start, target).distance <= local.radius + radius;
    };
    if (shape.type == ShapeType::sphere || shape.type == ShapeType::capsule) {
        const f64 half = static_cast<f64>(shape.round.half_height);
        const DVec3 ends[2] = {{0.0, half, 0.0}, {0.0, -half, 0.0}};
        return touches({ends, half > 0.0 ? 2u : 1u}, static_cast<f64>(shape.round.radius));
    }
    if (shape.type == ShapeType::hull) {
        DVec3 points[Hull::vertex_capacity];
        return touches(hull_points(*shape.hull, points), 0.0);
    }

    bool found = false;
    const auto try_triangle = [&](const Vec3 (&source)[3]) {
        const DVec3 corners[3] = {to_dvec3(source[0]), to_dvec3(source[1]), to_dvec3(source[2])};
        found = found || touches({corners, 3}, 0.0);
    };
    constexpr f32 pad = 1e-3f;
    Aabb box{};
    box.lower = to_vec3(local.start + local.lower) - Vec3{pad, pad, pad};
    box.upper = to_vec3(local.start + local.upper) + Vec3{pad, pad, pad};
    if (shape.type == ShapeType::mesh) {
        const TriangleMesh& mesh = *shape.mesh;
        mesh.query(box, [&](u32 triangle) {
            const u32(&numbers)[3] = mesh.triangles[triangle].vertices;
            try_triangle({mesh.vertices[numbers[0]], mesh.vertices[numbers[1]], mesh.vertices[numbers[2]]});
        });
    } else {
        shape.terrain->query(box, [&](u32 triangle) {
            if (Terrain::is_owned(triangle)) {
                const i32 cell = static_cast<i32>(triangle / 2);
                Vec3 corners[3];
                cell_corners(*shape.terrain, cell % tile_cells - 1, cell / tile_cells - 1, triangle % 2 != 0, corners);
                try_triangle(corners);
            }
        });
    }
    return found;
}

} // namespace wimble::physics
