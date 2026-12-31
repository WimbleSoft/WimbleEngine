#pragma once

#include "wimble/core/types.h"
#include "wimble/math/quat.h"
#include "wimble/math/vec.h"
#include "wimble/physics/types.h"

// World's queries. They can be called from any thread at the same time while no step is running, they do not change the
// world and do not allocate memory.
namespace wimble::physics {

// mask: which types of bodies to look at. Tiles are static.
inline constexpr u32 query_fixed = 1u << static_cast<u32>(BodyType::fixed);
inline constexpr u32 query_kinematic = 1u << static_cast<u32>(BodyType::kinematic);
inline constexpr u32 query_dynamic = 1u << static_cast<u32>(BodyType::dynamic);
inline constexpr u32 query_all = query_fixed | query_kinematic | query_dynamic;

// Nothing farther than this is searched, infinity comes down to this too.
inline constexpr f32 max_query_distance = 1e6f;

// The direction does not have to be unit, the distance is always in meters. A query with a zero direction, a negative
// distance or a NaN in it hits nothing.
struct Ray {
    DVec3 origin{};
    Vec3 direction{};
    f32 max_distance = max_query_distance;
    u32 mask = query_all;
};

// Sphere, capsule or hull. The capsule is on its own Y axis. The hull must live until the query ends.
struct QueryShape {
    ShapeType type = ShapeType::sphere;
    f32 radius = 0.0f;
    f32 half_height = 0.0f;
    const Hull* hull = nullptr;
    Quat rotation{0.0f, 0.0f, 0.0f, 1.0f};
};

struct SweepQuery {
    QueryShape shape;
    DVec3 position{}; // the shape's origin, at the start
    Vec3 direction{};
    f32 max_distance = max_query_distance;
    u32 mask = query_all;
};

struct OverlapQuery {
    QueryShape shape;
    DVec3 position{};
    u32 mask = query_all;
};

// The first place touched. At equal distance the body with the smaller number wins, tiles come last. A query that
// starts inside a convex shape hits it at distance 0 and its normal is the opposite of the direction. Triangle meshes
// and terrain are one-sided: what comes from behind passes through them.
struct Hit {
    BodyId body; // an invalid id on a tile
    DVec3 position{}; // on the surface of the shape touched
    Vec3 normal{}; // outward from the shape touched
    f32 distance = 0.0f; // from the start, in a sweep the path traveled by the shape's origin
    u8 material = 0; // material of the triangle, cell or shape touched
    bool hit = false;
};

} // namespace wimble::physics
