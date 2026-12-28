#include "wimble/physics/collide_hull.h"

#include "wimble/core/simd.h"
#include "wimble/math/mat3.h"
#include "wimble/physics/types.h"

#include <cmath>
#include <utility>

namespace wimble::physics {

namespace {

// Kenar teması tek noktadır, yüzünki dörde kadar: kenar ancak belirgin biçimde iyiyse seçilir.
constexpr f32 edge_preference = 0.0025f;
// Eşit iki yüzden hep aynısı seçilsin, yoksa noktaların kimliği her hesapta değişirdi.
constexpr f32 face_preference = 0.0005f;
// Üst üste duran eş kutularda köşe tam kırpma düzlemindedir. Pay, yuvarlamanın onu kesişime çevirmesini önler.
constexpr f32 clip_slop = 0.0005f;
constexpr f32 depth_tolerance = 0.0005f;
constexpr f32 min_area = 1e-8f;
// Neredeyse paralel iki kenarın ekseni yuvarlama hatasından ibarettir, sinüsün karesi.
constexpr f32 min_edge_sine_squared = 4e-6f;

using Wide3 = Vec3W<f32x8>;

struct alignas(64) FramePoints {
    f32 at[3][Hull::vertex_capacity];
};

struct WideRotation {
    Wide3 cx;
    Wide3 cy;
    Wide3 cz;
};

Wide3 splat3(const Vec3& v) {
    return {splat<f32x8>(v.x), splat<f32x8>(v.y), splat<f32x8>(v.z)};
}

WideRotation widen(const Mat3& m) {
    return {splat3(m.cx), splat3(m.cy), splat3(m.cz)};
}

Wide3 turn(const WideRotation& m, const Wide3& v) {
    return {fma(m.cz.x, v.z, fma(m.cy.x, v.y, m.cx.x * v.x)), fma(m.cz.y, v.z, fma(m.cy.y, v.y, m.cx.y * v.x)),
            fma(m.cz.z, v.z, fma(m.cy.z, v.y, m.cx.z * v.x))};
}

void transform_vertices(const Hull& hull, const Mat3& rotation, const Vec3& position, FramePoints& out) {
    const WideRotation wide_rotation = widen(rotation);
    const Wide3 wide_position = splat3(position);
    for (u32 i = 0; i < hull.vertex_count; i += 8) {
        store_lanes(out.at, i, turn(wide_rotation, load_lanes(hull.vertices, i)) + wide_position);
    }
}

struct Range {
    f32 lower;
    f32 upper;
};

Range project(const f32 (&points)[3][Hull::vertex_capacity], u32 count, const Vec3& axis) {
    const Wide3 wide_axis = splat3(axis);
    f32x8 lower = dot(wide_axis, load_lanes(points, 0));
    f32x8 upper = lower;
    for (u32 i = 8; i < count; i += 8) {
        const f32x8 distance = dot(wide_axis, load_lanes(points, i));
        lower = min(lower, distance);
        upper = max(upper, distance);
    }
    alignas(simd_alignment) f32 lowers[8];
    alignas(simd_alignment) f32 uppers[8];
    store(lowers, lower);
    store(uppers, upper);
    Range range{lowers[0], uppers[0]};
    for (u32 lane = 1; lane < 8; ++lane) {
        range.lower = lowers[lane] < range.lower ? lowers[lane] : range.lower;
        range.upper = uppers[lane] > range.upper ? uppers[lane] : range.upper;
    }
    return range;
}

// Şeritler yüzler, döngü noktalar üzerinde: yatay en küçük aramak gerekmez.
FaceQuery query_faces(const Hull& hull, const FramePoints& points, u32 point_count) {
    FaceQuery best{no_separation, 0};
    for (u32 first = 0; first < hull.face_count; first += 8) {
        const Wide3 normal = load_lanes(hull.normals, first);
        f32x8 nearest = splat<f32x8>(-no_separation);
        for (u32 i = 0; i < point_count; ++i) {
            nearest = min(nearest, dot(normal, splat3(get_lane(points.at, i))));
        }
        alignas(simd_alignment) f32 separations[8];
        store(separations, nearest - load_aligned<f32x8>(hull.offsets + first));
        for (u32 lane = 0; lane < 8 && first + lane < hull.face_count; ++lane) {
            if (separations[lane] > best.separation) {
                best = {separations[lane], first + lane};
            }
        }
    }
    return best;
}

// Bir kenar çifti ancak Gauss haritasındaki yayları kesişiyorsa en yakın eksen olabilir. E = sol x sağ olduğundan
// kesişme, yüz normallerinin öbür kenarın yönüyle çarpımlarının işaretinden okunur. Eksenin A'dan dışarı bakan
// yönü de aynı işaretten çıkar.
EdgeQuery query_edges(const Hull& a, const Hull& b, const Mat3& rotation, const Vec3& position) {
    struct alignas(64) FrameEdges {
        f32 points[3][Hull::edge_capacity];
        f32 directions[3][Hull::edge_capacity];
        f32 left[3][Hull::edge_capacity];
        f32 right[3][Hull::edge_capacity];
    };
    FrameEdges edges;
    const WideRotation wide_rotation = widen(rotation);
    const Wide3 wide_position = splat3(position);
    for (u32 i = 0; i < b.edge_count; i += 8) {
        store_lanes(edges.points, i, turn(wide_rotation, load_lanes(b.edge_points, i)) + wide_position);
        store_lanes(edges.directions, i, turn(wide_rotation, load_lanes(b.edge_directions, i)));
        store_lanes(edges.left, i, turn(wide_rotation, load_lanes(b.edge_left, i)));
        store_lanes(edges.right, i, turn(wide_rotation, load_lanes(b.edge_right, i)));
    }

    alignas(simd_alignment) static constexpr f32 lane_numbers[8] = {0.0f, 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f};
    const f32x8 lane_number = load_aligned<f32x8>(lane_numbers);
    const f32x8 zero = splat<f32x8>(0.0f);
    const f32x8 min_square = splat<f32x8>(min_edge_sine_squared);
    f32x8 best = splat<f32x8>(no_separation);
    f32x8 best_a = zero;
    f32x8 best_b = zero;
    for (u32 i = 0; i < a.edge_count; ++i) {
        const Wide3 point_a = splat3(get_lane(a.edge_points, i));
        const Wide3 direction_a = splat3(get_lane(a.edge_directions, i));
        const Wide3 left_a = splat3(get_lane(a.edge_left, i));
        const Wide3 right_a = splat3(get_lane(a.edge_right, i));
        const f32x8 number_a = splat<f32x8>(static_cast<f32>(i));
        for (u32 j = 0; j < b.edge_count; j += 8) {
            const Wide3 direction_b = load_lanes(edges.directions, j);
            const f32x8 left_a_b = dot(left_a, direction_b);
            const f32x8 right_a_b = dot(right_a, direction_b);
            const f32x8 left_b_a = dot(load_lanes(edges.left, j), direction_a);
            const f32x8 right_b_a = dot(load_lanes(edges.right, j), direction_a);
            const auto crossing = mask_and(less(left_a_b * right_a_b, zero),
                                           mask_and(less(left_b_a * right_b_a, zero), less(left_b_a * right_a_b, zero)));

            const Wide3 axis = cross(direction_a, direction_b);
            const f32x8 square = dot(axis, axis);
            const f32x8 along = dot(axis, load_lanes(edges.points, j) - point_a) / sqrt(max(square, min_square));
            const f32x8 separation = select(less(left_a_b, zero), neg(along), along);

            const auto better = mask_and(mask_and(crossing, less(min_square, square)), less(best, separation));
            best = select(better, separation, best);
            best_a = select(better, number_a, best_a);
            best_b = select(better, lane_number + splat<f32x8>(static_cast<f32>(j)), best_b);
        }
    }

    alignas(simd_alignment) f32 separations[8];
    alignas(simd_alignment) f32 numbers_a[8];
    alignas(simd_alignment) f32 numbers_b[8];
    store(separations, best);
    store(numbers_a, best_a);
    store(numbers_b, best_b);
    u32 chosen = 0;
    for (u32 lane = 1; lane < 8; ++lane) {
        if (separations[lane] > separations[chosen]) {
            chosen = lane;
        }
    }
    return {separations[chosen], static_cast<u32>(numbers_a[chosen]), static_cast<u32>(numbers_b[chosen])};
}

// Kenar çiftinin A'dan B'ye bakan birim ekseni, A'nın ekseninde.
Vec3 edge_axis(const Hull& a, u32 edge_a, const Vec3& direction_b) {
    const Vec3 axis = normalize(cross(get_lane(a.edge_directions, edge_a), direction_b));
    return dot(get_lane(a.edge_left, edge_a), direction_b) < 0.0f ? -axis : axis;
}

f32 cached_separation(const Hull& a, const Hull& b, const Mat3& rotation, const Vec3& position,
                      const SatCache& cache) {
    FramePoints points;
    switch (cache.axis) {
    case SatAxis::face_a:
        transform_vertices(b, rotation, position, points);
        return project(points.at, b.vertex_count, get_lane(a.normals, cache.a)).lower - a.offsets[cache.a];
    case SatAxis::face_b: {
        const Mat3 inverse = transpose(rotation);
        transform_vertices(a, inverse, -(inverse * position), points);
        return project(points.at, a.vertex_count, get_lane(b.normals, cache.b)).lower - b.offsets[cache.b];
    }
    case SatAxis::edge: {
        const Vec3 axis = edge_axis(a, cache.a, rotation * get_lane(b.edge_directions, cache.b));
        transform_vertices(b, rotation, position, points);
        return project(points.at, b.vertex_count, axis).lower - project(a.vertices, a.vertex_count, axis).upper;
    }
    default:
        return no_separation;
    }
}

// in ve out, köşeye gelen ve köşeden çıkan çokgen kenarının etiketi: gelen yüzün yarım kenarı ya da
// clip_label + kırpan yüzün yarım kenarı.
struct ClipVertex {
    Vec3 position;
    u16 in;
    u16 out;
};
constexpr u32 clip_label = 256;
constexpr u32 label_bits = 9;
constexpr u32 id_flipped = 1u << (2 * label_bits);
constexpr u32 id_edges = 1u << (2 * label_bits + 1);

// 32 köşeli yüz ve 32 kırpma düzlemi en çok 64 köşe verir, kalanı yuvarlama için.
constexpr u32 polygon_capacity = 80;
struct Polygon {
    ClipVertex vertices[polygon_capacity];
    u32 count = 0;

    void add(const Vec3& position, u32 in, u32 out) {
        if (count < polygon_capacity) {
            vertices[count++] = {position, static_cast<u16>(in), static_cast<u16>(out)};
        }
    }
};

void clip_polygon(const Polygon& polygon, const Vec3& normal, f32 offset, u32 label, Polygon& out) {
    out.count = 0;
    if (polygon.count == 0) {
        return;
    }
    f32 distance = dot(normal, polygon.vertices[0].position) - offset;
    const f32 first_distance = distance;
    for (u32 i = 0; i < polygon.count; ++i) {
        const bool last = i + 1 == polygon.count;
        const ClipVertex& vertex = polygon.vertices[i];
        const ClipVertex& next = polygon.vertices[last ? 0 : i + 1];
        const f32 next_distance = last ? first_distance : dot(normal, next.position) - offset;
        const bool inside = distance <= 0.0f;
        const bool next_inside = next_distance <= 0.0f;
        if (inside) {
            out.add(vertex.position, vertex.in, vertex.out);
        }
        if (inside != next_inside) {
            const f32 t = distance / (distance - next_distance);
            const Vec3 crossing = vertex.position + (next.position - vertex.position) * t;
            if (inside) {
                out.add(crossing, vertex.out, label);
            } else {
                out.add(crossing, label, vertex.out);
            }
        }
        distance = next_distance;
    }
}

// En derin nokta hep kalır, öbürleri alanı en büyük yapacak biçimde seçilir. Dönen: seçilen sayısı.
u32 choose_points(const ClipVertex* vertices, const f32* separations, u32 count, const Vec3& normal,
                  u32 (&chosen)[4]) {
    if (count <= 4) {
        for (u32 i = 0; i < count; ++i) {
            chosen[i] = i;
        }
        return count;
    }
    const auto area = [&](u32 p, u32 q, u32 r) {
        return dot(normal, cross(vertices[q].position - vertices[p].position,
                                 vertices[r].position - vertices[p].position));
    };

    u32 a = 0;
    for (u32 i = 1; i < count; ++i) {
        if (separations[i] < separations[a] - depth_tolerance) {
            a = i;
        }
    }
    u32 b = a;
    f32 farthest = 0.0f;
    for (u32 i = 0; i < count; ++i) {
        const Vec3 difference = vertices[i].position - vertices[a].position;
        const f32 square = dot(difference, difference);
        if (square > farthest) {
            farthest = square;
            b = i;
        }
    }
    chosen[0] = a;
    if (b == a) {
        return 1;
    }
    chosen[1] = b;

    u32 c = a;
    f32 largest = min_area;
    for (u32 i = 0; i < count; ++i) {
        const f32 size = std::abs(area(a, b, i));
        if (size > largest) {
            largest = size;
            c = i;
        }
    }
    if (c == a) {
        return 2;
    }
    chosen[2] = c;

    if (area(a, b, c) < 0.0f) {
        std::swap(a, b);
    }
    u32 d = a;
    f32 outside = min_area;
    for (u32 i = 0; i < count; ++i) {
        const f32 sides[3] = {-area(a, b, i), -area(b, c, i), -area(c, a, i)};
        for (const f32 side : sides) {
            if (side > outside) {
                outside = side;
                d = i;
            }
        }
    }
    if (d == a) {
        return 3;
    }
    chosen[3] = d;
    return 4;
}

// rotation ve position, incident'in reference'a göre duruşu. flipped: reference, B'dir.
void build_face_contact(const Hull& reference, u32 face, const Hull& incident, const Mat3& rotation,
                        const Vec3& position, bool flipped, HullContact& contact) {
    const Vec3 normal = get_lane(reference.normals, face);
    const Mat3 inverse = transpose(rotation);
    const Vec3 normal_in_incident = inverse * normal;

    // Karşıdaki yüz: normali en ters olan.
    u32 incident_face = 0;
    f32 most_opposed = 2.0f;
    const Wide3 wide_normal = splat3(normal_in_incident);
    for (u32 first = 0; first < incident.face_count; first += 8) {
        alignas(simd_alignment) f32 cosines[8];
        store(cosines, dot(load_lanes(incident.normals, first), wide_normal));
        for (u32 lane = 0; lane < 8 && first + lane < incident.face_count; ++lane) {
            if (cosines[lane] < most_opposed) {
                most_opposed = cosines[lane];
                incident_face = first + lane;
            }
        }
    }

    Polygon buffers[2];
    Polygon* polygon = &buffers[0];
    Polygon* clipped = &buffers[1];
    const u32 incident_start = incident.face_edge[incident_face];
    u32 half_edge = incident_start;
    u32 previous = 0;
    do {
        polygon->add(rotation * get_lane(incident.vertices, incident.half_edge_origin[half_edge]) + position, previous,
                     half_edge);
        previous = half_edge;
        half_edge = incident.half_edge_next[half_edge];
    } while (half_edge != incident_start);
    polygon->vertices[0].in = static_cast<u16>(previous);

    const u32 reference_start = reference.face_edge[face];
    half_edge = reference_start;
    do {
        const Vec3 stored = get_lane(reference.edge_directions, half_edge / 2);
        const Vec3 direction = (half_edge & 1) != 0 ? -stored : stored;
        const Vec3 side = cross(direction, normal);
        const f32 offset =
            dot(side, get_lane(reference.vertices, reference.half_edge_origin[half_edge])) + clip_slop;
        clip_polygon(*polygon, side, offset, clip_label + half_edge, *clipped);
        std::swap(polygon, clipped);
        half_edge = reference.half_edge_next[half_edge];
    } while (half_edge != reference_start);

    f32 separations[polygon_capacity];
    u32 count = 0;
    for (u32 i = 0; i < polygon->count; ++i) {
        const f32 separation = dot(normal, polygon->vertices[i].position) - reference.offsets[face];
        if (separation <= contact_margin) {
            polygon->vertices[count] = polygon->vertices[i];
            separations[count] = separation;
            ++count;
        }
    }

    u32 chosen[4] = {};
    contact.normal = flipped ? -normal_in_incident : normal;
    contact.point_count = choose_points(polygon->vertices, separations, count, normal, chosen);
    for (u32 i = 0; i < contact.point_count; ++i) {
        const ClipVertex& vertex = polygon->vertices[chosen[i]];
        const f32 separation = separations[chosen[i]];
        const Vec3 on_incident = inverse * (vertex.position - position);
        const Vec3 on_reference = vertex.position - normal * separation;
        const u32 id = vertex.in | (static_cast<u32>(vertex.out) << label_bits) | (flipped ? id_flipped : 0u);
        contact.points[i] = {flipped ? on_incident : on_reference, flipped ? on_reference : on_incident, separation, id};
    }
}

f32 clamp(f32 value, f32 upper) {
    return value > 0.0f ? (value < upper ? value : upper) : 0.0f;
}

f32 edge_length(const Hull& hull, u32 edge) {
    return length(get_lane(hull.vertices, hull.half_edge_origin[2 * edge + 1]) - get_lane(hull.edge_points, edge));
}

void build_edge_contact(const Hull& a, const Hull& b, const Mat3& rotation, const Vec3& position,
                        const EdgeQuery& edge, HullContact& contact) {
    const Vec3 point_a = get_lane(a.edge_points, edge.edge_a);
    const Vec3 direction_a = get_lane(a.edge_directions, edge.edge_a);
    const Vec3 local_point_b = get_lane(b.edge_points, edge.edge_b);
    const Vec3 local_direction_b = get_lane(b.edge_directions, edge.edge_b);
    const Vec3 direction_b = rotation * local_direction_b;

    // İki doğrunun en yakın noktaları. Paralel çift sorguda elendiği için payda sıfır olmaz.
    const Vec3 between = rotation * local_point_b + position - point_a;
    const f32 cosine = dot(direction_a, direction_b);
    const f32 along_a = dot(between, direction_a);
    const f32 along_b = dot(between, direction_b);
    const Vec3 axis = cross(direction_a, direction_b);
    const f32 t_a = (along_a - cosine * along_b) / dot(axis, axis);
    const f32 t_b = cosine * t_a - along_b;

    contact.normal = edge_axis(a, edge.edge_a, direction_b);
    contact.separation = edge.separation;
    contact.point_count = 1;
    contact.points[0] = {point_a + direction_a * clamp(t_a, edge_length(a, edge.edge_a)),
                         local_point_b + local_direction_b * clamp(t_b, edge_length(b, edge.edge_b)), edge.separation,
                         edge.edge_a | (edge.edge_b << label_bits) | id_edges};
}

HullSeparation find_separation_with(const Hull& a, const Hull& b, const Mat3& rotation, const Vec3& position,
                                    f32 margin) {
    HullSeparation result{{no_separation, 0}, {no_separation, 0}, {no_separation, 0, 0}};
    FramePoints points;
    transform_vertices(b, rotation, position, points);
    result.face_a = query_faces(a, points, b.vertex_count);
    if (result.face_a.separation > margin) {
        return result;
    }
    const Mat3 inverse = transpose(rotation);
    transform_vertices(a, inverse, -(inverse * position), points);
    result.face_b = query_faces(b, points, a.vertex_count);
    if (result.face_b.separation > margin) {
        return result;
    }
    result.edge = query_edges(a, b, rotation, position);
    return result;
}

} // namespace

HullSeparation find_separation(const Hull& a, const Hull& b, const Quat& rotation, const Vec3& position, f32 margin) {
    return find_separation_with(a, b, mat3_from_quat(rotation), position, margin);
}

HullContact collide_hulls(const Hull& a, const Hull& b, const Quat& rotation, const Vec3& position, SatCache& cache) {
    HullContact contact{};
    const Mat3 turned = mat3_from_quat(rotation);
    if (cache.axis != SatAxis::none && cache.axis != SatAxis::reference_b) {
        contact.separation = cached_separation(a, b, turned, position, cache);
        if (contact.separation > contact_margin) {
            return contact;
        }
    }

    const HullSeparation found = find_separation_with(a, b, turned, position, contact_margin);
    if (found.face_a.separation > contact_margin) {
        cache = {SatAxis::face_a, static_cast<u8>(found.face_a.face), 0};
        contact.separation = found.face_a.separation;
        return contact;
    }
    if (found.face_b.separation > contact_margin) {
        cache = {SatAxis::face_b, 0, static_cast<u8>(found.face_b.face)};
        contact.separation = found.face_b.separation;
        return contact;
    }
    if (found.edge.separation > contact_margin) {
        cache = {SatAxis::edge, static_cast<u8>(found.edge.edge_a), static_cast<u8>(found.edge.edge_b)};
        contact.separation = found.edge.separation;
        return contact;
    }

    const f32 bias = cache.axis == SatAxis::reference_b ? -face_preference : face_preference;
    const bool use_b = found.face_b.separation > found.face_a.separation + bias;
    const f32 face_separation = use_b ? found.face_b.separation : found.face_a.separation;
    cache = {};
    if (found.edge.separation > face_separation + edge_preference) {
        build_edge_contact(a, b, turned, position, found.edge, contact);
        return contact;
    }

    contact.separation = face_separation;
    if (use_b) {
        cache.axis = SatAxis::reference_b;
        const Mat3 inverse = transpose(turned);
        build_face_contact(b, found.face_b.face, a, inverse, -(inverse * position), true, contact);
    } else {
        build_face_contact(a, found.face_a.face, b, turned, position, false, contact);
    }
    // Yüzler yan yana kalıp kırpma boş dönebilir, oysa kenarlar birbirine değiyor olabilir.
    if (contact.point_count == 0 && found.edge.separation > no_separation) {
        build_edge_contact(a, b, turned, position, found.edge, contact);
    }
    return contact;
}

} // namespace wimble::physics
