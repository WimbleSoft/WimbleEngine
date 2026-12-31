#include "wimble/physics/cook/hull_cook.h"

#include <cmath>

namespace wimble::physics {

namespace {

constexpr u32 work_vertices = 64; // including those that later end up inside a face and are dropped
constexpr u32 work_faces = 2 * work_vertices;
constexpr u8 no_face = 0xFF;
constexpr f64 grid_half_size = 524288.0; // 2^19
constexpr f64 max_tolerance = 0.0005;
constexpr f64 relative_tolerance = 0.0001;
constexpr f64 min_inner_radius = 0.0001;

struct Point {
    f64 x;
    f64 y;
    f64 z;
};
Point operator+(const Point& a, const Point& b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
Point operator-(const Point& a, const Point& b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
Point operator*(const Point& a, f64 s) {
    return {a.x * s, a.y * s, a.z * s};
}
f64 dot(const Point& a, const Point& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
Point cross(const Point& a, const Point& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
Point widen(const Vec3& v) {
    return {static_cast<f64>(v.x), static_cast<f64>(v.y), static_cast<f64>(v.z)};
}
Vec3 narrow(const Point& p) {
    return {static_cast<f32>(p.x), static_cast<f32>(p.y), static_cast<f32>(p.z)};
}
bool is_finite(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

// The points snap to a grid of 2^20 steps. The triple product of the differences fits in 2^63: which side of a face a
// point is on is found with integers, without error, and rounding cannot break the hull.
struct Grid {
    i64 x;
    i64 y;
    i64 z;
};
Grid operator-(const Grid& a, const Grid& b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
i64 dot(const Grid& a, const Grid& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
Grid cross(const Grid& a, const Grid& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
f64 length(const Grid& a) {
    const Point p{static_cast<f64>(a.x), static_cast<f64>(a.y), static_cast<f64>(a.z)};
    return std::sqrt(dot(p, p));
}

struct Bounds {
    Point lower;
    Point upper;
};

class HullCooker {
public:
    HullCooker(const Vec3* points, u32 count, const Bounds& bounds, f64 half_size)
        : points_(points), count_(count), center_((bounds.lower + bounds.upper) * 0.5),
          scale_(grid_half_size / half_size) {
        const f64 relative = 2.0 * half_size * relative_tolerance;
        const f64 tolerance = (relative < max_tolerance ? relative : max_tolerance) * scale_;
        tolerance_ = tolerance > 2.0 ? tolerance : 2.0; // the grid's own rounding
        for (auto& row : face_of_) {
            for (u8& face : row) {
                face = no_face;
            }
        }
    }

    [[nodiscard]] bool build() { return start() && expand(); }
    void merge_faces();
    [[nodiscard]] bool write(Hull& hull) const;

private:
    struct Face {
        u8 vertices[3];
        bool alive;
        Grid normal; // not unit
        f64 length;
    };

    [[nodiscard]] Grid grid(u32 point) const {
        const Point p = (widen(points_[point]) - center_) * scale_;
        return {static_cast<i64>(std::floor(p.x + 0.5)), static_cast<i64>(std::floor(p.y + 0.5)),
                static_cast<i64>(std::floor(p.z + 0.5))};
    }

    // The point with the highest score. Of equals, the one farthest from the middle: a point in the middle of an edge
    // or face must not become a corner.
    template <class Score>
    [[nodiscard]] u32 farthest(const Score& score, f64& best) const {
        best = score(grid(0));
        for (u32 i = 1; i < count_; ++i) {
            const f64 value = score(grid(i));
            best = value > best ? value : best;
        }
        u32 chosen = 0;
        i64 reach = -1;
        for (u32 i = 0; i < count_; ++i) {
            const Grid p = grid(i);
            const i64 square = dot(p, p);
            if (square > reach && score(p) >= best - tolerance_) {
                reach = square;
                chosen = i;
            }
        }
        return chosen;
    }

    [[nodiscard]] f64 distance(const Face& face, const Grid& p) const {
        return static_cast<f64>(dot(face.normal, p - vertices_[face.vertices[0]])) / face.length;
    }

    u32 add_vertex(u32 point) {
        vertices_[vertex_count_] = grid(point);
        sources_[vertex_count_] = point;
        return vertex_count_++;
    }
    void add_face(u32 a, u32 b, u32 c) {
        u32 slot = 0;
        while (faces_[slot].alive) {
            ++slot;
        }
        Face& face = faces_[slot];
        face = {{static_cast<u8>(a), static_cast<u8>(b), static_cast<u8>(c)},
                true,
                cross(vertices_[b] - vertices_[a], vertices_[c] - vertices_[a]),
                0.0};
        face.length = length(face.normal);
        face_of_[a][b] = static_cast<u8>(slot);
        face_of_[b][c] = static_cast<u8>(slot);
        face_of_[c][a] = static_cast<u8>(slot);
    }

    [[nodiscard]] bool start();
    [[nodiscard]] bool expand();
    void insert(u32 point);
    void grow_loop(u32 seed, u8* loop, u32& size, bool* taken) const;

    const Vec3* points_;
    u32 count_;
    Point center_;
    f64 scale_;
    f64 tolerance_ = 0.0;

    Grid vertices_[work_vertices] = {};
    u32 sources_[work_vertices] = {};
    u32 vertex_count_ = 0;
    Face faces_[work_faces] = {};
    u8 face_of_[work_vertices][work_vertices]; // the face of a directed edge

    // The corners of the merged faces, one after another.
    u8 loops_[3 * work_faces] = {};
    u32 loop_first_[work_faces + 1] = {};
    u32 loop_count_ = 0;
};

bool HullCooker::start() {
    const f64 min_thickness = 4.0 * tolerance_;
    f64 best = 0.0;
    const u32 a = farthest([](const Grid& p) { return length(p); }, best);
    const Grid at_a = grid(a);
    const u32 b = farthest([&](const Grid& p) { return length(p - at_a); }, best);
    if (best <= min_thickness) {
        return false;
    }
    const Grid along = grid(b) - at_a;
    const f64 along_length = length(along);
    const u32 c = farthest([&](const Grid& p) { return length(cross(along, p - at_a)) / along_length; }, best);
    if (best <= min_thickness) {
        return false;
    }
    const Grid normal = cross(along, grid(c) - at_a);
    const f64 normal_length = length(normal);
    const u32 d = farthest(
        [&](const Grid& p) { return std::abs(static_cast<f64>(dot(normal, p - at_a))) / normal_length; }, best);
    if (best <= min_thickness) {
        return false;
    }

    const bool above = dot(normal, grid(d) - at_a) > 0;
    const u32 v0 = add_vertex(a);
    const u32 v1 = add_vertex(above ? c : b);
    const u32 v2 = add_vertex(above ? b : c);
    const u32 v3 = add_vertex(d);
    add_face(v0, v1, v2);
    add_face(v1, v0, v3);
    add_face(v2, v1, v3);
    add_face(v0, v2, v3);
    return true;
}

bool HullCooker::expand() {
    const auto outside = [&](const Grid& p) {
        f64 largest = -1e30;
        for (const Face& face : faces_) {
            if (face.alive) {
                const f64 value = distance(face, p);
                largest = value > largest ? value : largest;
            }
        }
        return largest;
    };
    for (;;) {
        f64 best = 0.0;
        const u32 point = farthest(outside, best);
        if (best <= tolerance_) {
            return true;
        }
        if (vertex_count_ == work_vertices) {
            return false;
        }
        insert(point);
    }
}

// The faces the point sees are removed, each edge on their boundary makes a new face with the point.
void HullCooker::insert(u32 point) {
    const u32 vertex = add_vertex(point);
    bool visible[work_faces] = {};
    for (u32 i = 0; i < work_faces; ++i) {
        const Face& face = faces_[i];
        visible[i] = face.alive && dot(face.normal, vertices_[vertex] - vertices_[face.vertices[0]]) > 0;
    }
    u8 border[3 * work_faces][2];
    u32 border_count = 0;
    for (u32 i = 0; i < work_faces; ++i) {
        for (u32 k = 0; visible[i] && k < 3; ++k) {
            const u8 from = faces_[i].vertices[k];
            const u8 to = faces_[i].vertices[(k + 1) % 3];
            if (!visible[face_of_[to][from]]) {
                border[border_count][0] = from;
                border[border_count][1] = to;
                ++border_count;
            }
        }
    }
    for (u32 i = 0; i < work_faces; ++i) {
        if (visible[i]) {
            Face& face = faces_[i];
            for (u32 k = 0; k < 3; ++k) {
                face_of_[face.vertices[k]][face.vertices[(k + 1) % 3]] = no_face;
            }
            face.alive = false;
        }
    }
    for (u32 i = 0; i < border_count; ++i) {
        add_face(border[i][0], border[i][1], vertex);
    }
}

// Grows the face with neighbors that do not deviate from its plane. The boundary always stays a single ring.
void HullCooker::grow_loop(u32 seed, u8* loop, u32& size, bool* taken) const {
    const Face& base = faces_[seed];
    taken[seed] = true;
    size = 3;
    for (u32 k = 0; k < 3; ++k) {
        loop[k] = base.vertices[k];
    }
    for (u32 i = 0; i < size;) {
        const u32 next = (i + 1) % size;
        const u32 index = face_of_[loop[next]][loop[i]];
        const Face& face = faces_[index];
        bool fits = !taken[index] && static_cast<f64>(face.normal.x) * static_cast<f64>(base.normal.x) +
                                             static_cast<f64>(face.normal.y) * static_cast<f64>(base.normal.y) +
                                             static_cast<f64>(face.normal.z) * static_cast<f64>(base.normal.z) >
                                         0.0;
        u8 opposite = 0;
        for (const u8 vertex : face.vertices) {
            fits = fits && std::abs(distance(base, vertices_[vertex])) <= tolerance_;
            if (vertex != loop[i] && vertex != loop[next]) {
                opposite = vertex;
            }
        }
        u32 place = size;
        for (u32 k = 0; k < size; ++k) {
            if (loop[k] == opposite) {
                place = k;
            }
        }
        u32 removed = size;
        if (place != size) {
            // The opposite corner is already in the ring: only if it is adjacent does the corner between stay inside.
            if (size > 3 && place == (i + size - 1) % size) {
                removed = i;
            } else if (size > 3 && place == (next + 1) % size) {
                removed = next;
            } else {
                fits = false;
            }
        }
        if (!fits) {
            ++i;
            continue;
        }
        taken[index] = true;
        if (removed == size) {
            for (u32 k = size; k > i + 1; --k) {
                loop[k] = loop[k - 1];
            }
            loop[i + 1] = opposite;
            ++size;
        } else {
            for (u32 k = removed; k + 1 < size; ++k) {
                loop[k] = loop[k + 1];
            }
            --size;
        }
        i = 0;
    }
}

void HullCooker::merge_faces() {
    bool taken[work_faces] = {};
    for (;;) {
        u32 seed = work_faces;
        for (u32 i = 0; i < work_faces; ++i) {
            if (faces_[i].alive && !taken[i] && (seed == work_faces || faces_[i].length > faces_[seed].length)) {
                seed = i;
            }
        }
        if (seed == work_faces) {
            return;
        }
        u8 loop[work_vertices + 1];
        u32 size = 0;
        grow_loop(seed, loop, size, taken);
        const u32 first = loop_first_[loop_count_];
        for (u32 k = 0; k < size; ++k) {
            loops_[first + k] = loop[k];
        }
        loop_first_[++loop_count_] = first + size;
    }
}

bool HullCooker::write(Hull& hull) const {
    // Corners left inside merged faces are dropped.
    bool used[work_vertices] = {};
    for (u32 i = 0; i < loop_first_[loop_count_]; ++i) {
        used[loops_[i]] = true;
    }
    u8 numbers[work_vertices] = {};
    u32 vertex_count = 0;
    for (u32 i = 0; i < vertex_count_; ++i) {
        if (used[i]) {
            if (vertex_count == Hull::vertex_capacity) {
                return false;
            }
            numbers[i] = static_cast<u8>(vertex_count);
            set_lane(hull.vertices, vertex_count++, points_[sources_[i]]);
        }
    }
    hull.vertex_count = vertex_count;
    for (u32 i = vertex_count; i < Hull::vertex_capacity; ++i) {
        set_lane(hull.vertices, i, get_lane(hull.vertices, 0));
    }
    for (f32& offset : hull.offsets) {
        offset = unused_face_offset;
    }

    const auto corner = [&](u32 number) { return widen(get_lane(hull.vertices, number)) - center_; };
    HullFaceBuilder builder(hull);
    f64 six_volumes = 0.0;
    Point moment{};
    f64 squares[6] = {}; // xx, yy, zz, xy, yz, zx
    for (u32 face = 0; face < loop_count_; ++face) {
        u8 loop[Hull::vertex_capacity] = {};
        const u32 size = loop_first_[face + 1] - loop_first_[face];
        for (u32 k = 0; k < size; ++k) {
            loop[k] = numbers[loops_[loop_first_[face] + k]];
        }

        Point area{};
        const Point a = corner(loop[0]);
        for (u32 k = 1; k + 1 < size; ++k) {
            const Point b = corner(loop[k]);
            const Point c = corner(loop[k + 1]);
            area = area + cross(b - a, c - a);
            const f64 six = dot(a, cross(b, c));
            const Point sum = a + b + c;
            six_volumes += six;
            moment = moment + sum * six;
            squares[0] += six * (a.x * a.x + b.x * b.x + c.x * c.x + sum.x * sum.x);
            squares[1] += six * (a.y * a.y + b.y * b.y + c.y * c.y + sum.y * sum.y);
            squares[2] += six * (a.z * a.z + b.z * b.z + c.z * c.z + sum.z * sum.z);
            squares[3] += six * (a.x * a.y + b.x * b.y + c.x * c.y + sum.x * sum.y);
            squares[4] += six * (a.y * a.z + b.y * b.z + c.y * c.z + sum.y * sum.z);
            squares[5] += six * (a.z * a.x + b.z * b.x + c.z * c.x + sum.z * sum.x);
        }
        const f64 area_length = std::sqrt(dot(area, area));
        if (!(area_length > 0.0)) {
            return false;
        }
        const Vec3 normal = narrow(area * (1.0 / area_length));
        f64 offset = dot(widen(normal), widen(points_[0]));
        for (u32 i = 1; i < count_; ++i) {
            const f64 reach = dot(widen(normal), widen(points_[i]));
            offset = reach > offset ? reach : offset;
        }
        builder.add(loop, size, normal, static_cast<f32>(offset));
    }

    const f64 volume = six_volumes / 6.0;
    if (!(volume > 0.0)) {
        return false;
    }
    const Point center = moment * (1.0 / (4.0 * six_volumes)); // relative to center_
    const f64 xx = squares[0] / 120.0 - volume * center.x * center.x;
    const f64 yy = squares[1] / 120.0 - volume * center.y * center.y;
    const f64 zz = squares[2] / 120.0 - volume * center.z * center.z;
    const f32 xy = static_cast<f32>(-(squares[3] / 120.0 - volume * center.x * center.y));
    const f32 yz = static_cast<f32>(-(squares[4] / 120.0 - volume * center.y * center.z));
    const f32 zx = static_cast<f32>(-(squares[5] / 120.0 - volume * center.z * center.x));
    hull.volume = static_cast<f32>(volume);
    hull.center = narrow(center + center_);
    hull.inertia.cx = {static_cast<f32>(yy + zz), xy, zx};
    hull.inertia.cy = {xy, static_cast<f32>(xx + zz), yz};
    hull.inertia.cz = {zx, yz, static_cast<f32>(xx + yy)};

    f64 inner = 1e30;
    for (u32 face = 0; face < hull.face_count; ++face) {
        const f64 reach = static_cast<f64>(hull.offsets[face]) -
                          dot(widen(get_lane(hull.normals, face)), widen(hull.center));
        inner = reach < inner ? reach : inner;
    }
    hull.inner_radius = static_cast<f32>(inner);

    hull.bounds_center = narrow(center_);
    for (u32 i = 0; i < count_; ++i) {
        const Vec3 from_center = points_[i] - hull.bounds_center;
        const f32 reach[3] = {std::abs(from_center.x), std::abs(from_center.y), std::abs(from_center.z)};
        hull.bounds_extent.x = reach[0] > hull.bounds_extent.x ? reach[0] : hull.bounds_extent.x;
        hull.bounds_extent.y = reach[1] > hull.bounds_extent.y ? reach[1] : hull.bounds_extent.y;
        hull.bounds_extent.z = reach[2] > hull.bounds_extent.z ? reach[2] : hull.bounds_extent.z;
        const f32 distance_to_center = wimble::length(from_center);
        hull.bounds_radius = distance_to_center > hull.bounds_radius ? distance_to_center : hull.bounds_radius;
        const f32 distance_to_root = wimble::length(points_[i]);
        hull.radius = distance_to_root > hull.radius ? distance_to_root : hull.radius;
    }
    // With very small or very large sizes the limit of f32 is exceeded.
    return inner >= min_inner_radius && hull.volume > 0.0f && std::isfinite(hull.volume) &&
           std::isfinite(hull.radius) && is_finite(hull.center) && hull.inertia.cx.x > 0.0f &&
           hull.inertia.cy.y > 0.0f && hull.inertia.cz.z > 0.0f && is_finite(hull.inertia.cx) &&
           is_finite(hull.inertia.cy) && is_finite(hull.inertia.cz);
}

} // namespace

const Hull* cook_hull(Arena& arena, const Vec3* points, u32 count) {
    if (points == nullptr || count < 4) {
        return nullptr;
    }
    Bounds bounds{widen(points[0]), widen(points[0])};
    for (u32 i = 0; i < count; ++i) {
        if (!is_finite(points[i])) {
            return nullptr;
        }
        const Point p = widen(points[i]);
        bounds.lower = {p.x < bounds.lower.x ? p.x : bounds.lower.x, p.y < bounds.lower.y ? p.y : bounds.lower.y,
                        p.z < bounds.lower.z ? p.z : bounds.lower.z};
        bounds.upper = {p.x > bounds.upper.x ? p.x : bounds.upper.x, p.y > bounds.upper.y ? p.y : bounds.upper.y,
                        p.z > bounds.upper.z ? p.z : bounds.upper.z};
    }
    const Point size = bounds.upper - bounds.lower;
    f64 half_size = size.x > size.y ? size.x : size.y;
    half_size = 0.5 * (size.z > half_size ? size.z : half_size);
    if (!(half_size > min_inner_radius)) {
        return nullptr;
    }

    HullCooker cooker(points, count, bounds, half_size);
    if (!cooker.build()) {
        return nullptr;
    }
    cooker.merge_faces();

    const ArenaMark mark = arena.mark();
    Hull* hull = static_cast<Hull*>(arena.alloc(sizeof(Hull), alignof(Hull)));
    if (hull == nullptr) {
        return nullptr;
    }
    *hull = Hull{};
    if (!cooker.write(*hull)) {
        arena.rewind(mark);
        return nullptr;
    }
    return hull;
}

} // namespace wimble::physics
