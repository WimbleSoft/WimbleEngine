#include "physics/scene_world.h"

#include "crowd/random.h"

#include "physics/drum.h"
#include "physics/ragdoll.h"
#include "physics/rubble.h"
#include "physics/scenes.h"
#include "physics/terrain.h"

#include "wimble/core/assert.h"
#include "wimble/core/log.h"
#include "wimble/memory/budget.h"
#include "wimble/physics/cook/hull_cook.h"
#include "wimble/physics/cook/mesh_cook.h"
#include "wimble/physics/cook/tile_cook.h"
#include "wimble/physics/hull.h"
#include "wimble/physics/mass.h"
#include "wimble/physics/tiles.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string_view>

namespace samples::physics {

using namespace wimble;
using namespace wimble::physics;
namespace format = physics_scene;

namespace {

constexpr u32 scene_steps = 600;

void store(f32 (&target)[3], const Vec3& v) {
    target[0] = v.x;
    target[1] = v.y;
    target[2] = v.z;
}
void store(f32 (&target)[4], const Quat& q) {
    target[0] = q.x;
    target[1] = q.y;
    target[2] = q.z;
    target[3] = q.w;
}
Vec3 load(const f32 (&v)[3]) {
    return {v[0], v[1], v[2]};
}
Quat load(const f32 (&q)[4]) {
    return {q[0], q[1], q[2], q[3]};
}

// Writes the bodies and joints of the functions that build the scenes into the tables of the file.
class SceneWriter {
public:
    explicit SceneWriter(SceneData& scene) : scene_(scene) {}

    // The points of every hull that is not a box, before it is used.
    void describe_hull(const Hull* hull, const Vec3* points, u32 count) {
        format::Geometry geometry{};
        geometry.kind = format::geometry_hull;
        geometry.first_vertex = static_cast<u32>(scene_.vertices.size() / 3);
        geometry.vertex_count = count;
        for (u32 i = 0; i < count; ++i) {
            scene_.vertices.insert(scene_.vertices.end(), {points[i].x, points[i].y, points[i].z});
        }
        hulls_.push_back({hull, static_cast<u32>(scene_.geometries.size())});
        scene_.geometries.push_back(geometry);
    }

    void add_valley() {
        format::Geometry geometry{};
        geometry.kind = format::geometry_height_field;
        geometry.samples_x = 2 * tile_size + 1;
        geometry.samples_z = 2 * tile_size + 1;
        geometry.cell_size = 1.0f;
        for (i32 z = -tile_size; z <= tile_size; ++z) {
            for (i32 x = -tile_size; x <= tile_size; ++x) {
                // Rounded to the tile's step like cook_tile does: both engines must see the same surface.
                const f64 height = static_cast<f64>(valley_height(static_cast<f32>(x), static_cast<f32>(z)));
                scene_.heights.push_back(static_cast<f32>(std::floor(height * 128.0 + 0.5) / 128.0));
            }
        }
        format::Shape shape{};
        shape.geometry = add_geometry(geometry);
        shape.material = add_material(0);
        store(shape.rotation, Quat{0.0f, 0.0f, 0.0f, 1.0f});
        format::Body body{};
        body.type = format::body_fixed;
        body.position[0] = -static_cast<f64>(tile_size);
        body.position[2] = -static_cast<f64>(tile_size);
        store(body.rotation, Quat{0.0f, 0.0f, 0.0f, 1.0f});
        body.first_shape = static_cast<u32>(scene_.shapes.size());
        body.shape_count = 1;
        scene_.shapes.push_back(shape);
        scene_.bodies.push_back(body);
    }

    BodyId add(const BodyDesc& desc) {
        format::Body body{};
        body.type = desc.type == BodyType::fixed       ? format::body_fixed
                    : desc.type == BodyType::kinematic ? format::body_kinematic
                                                       : format::body_dynamic;
        body.flags = desc.sweeps ? 0u : static_cast<u32>(format::body_no_sweep);
        body.position[0] = desc.position.x;
        body.position[1] = desc.position.y;
        body.position[2] = desc.position.z;
        store(body.rotation, desc.rotation);
        store(body.velocity, desc.velocity);
        store(body.angular_velocity, desc.angular_velocity);
        if (desc.type == BodyType::dynamic) {
            const MassProperties mass = body_mass(desc.shapes, desc.shape_count);
            body.mass = mass.mass;
            store(body.center, mass.center);
            const f32 inertia[6] = {mass.inertia.cx.x, mass.inertia.cy.y, mass.inertia.cz.z,
                                    mass.inertia.cy.x, mass.inertia.cz.y, mass.inertia.cz.x};
            std::memcpy(body.inertia, inertia, sizeof(inertia));
        }
        body.first_shape = static_cast<u32>(scene_.shapes.size());
        body.shape_count = desc.shape_count;
        for (u32 i = 0; i < desc.shape_count; ++i) {
            const ShapeDesc& source = desc.shapes[i];
            format::Shape shape{};
            shape.geometry = geometry_of(source);
            shape.material = add_material(source.material);
            shape.density = source.density;
            store(shape.offset, source.offset);
            store(shape.rotation, source.rotation);
            scene_.shapes.push_back(shape);
        }
        scene_.bodies.push_back(body);
        return {static_cast<u32>(scene_.bodies.size()) - 1, 1};
    }

    JointId add(const SphericalDesc& desc) {
        format::Joint joint = common_joint(desc);
        joint.kind = format::joint_spherical;
        joint.cone = desc.cone;
        joint.twist = desc.twist;
        return add_joint(joint);
    }
    JointId add(const HingeDesc& desc) {
        format::Joint joint = common_joint(desc);
        joint.kind = format::joint_hinge;
        joint.lower = desc.lower;
        joint.upper = desc.upper;
        return add_joint(joint);
    }

    BodySink body_sink() {
        return {this, [](void* context, const BodyDesc& body) { (void)static_cast<SceneWriter*>(context)->add(body); }};
    }
    RagdollSink ragdoll_sink() {
        return {this, [](void* context, const BodyDesc& body) { return static_cast<SceneWriter*>(context)->add(body); },
                [](void* context, const SphericalDesc& joint) { return static_cast<SceneWriter*>(context)->add(joint); },
                [](void* context, const HingeDesc& joint) { return static_cast<SceneWriter*>(context)->add(joint); }};
    }

private:
    struct KnownHull {
        const Hull* hull;
        u32 geometry;
    };

    u32 add_geometry(const format::Geometry& geometry) {
        for (usize i = 0; i < scene_.geometries.size(); ++i) {
            if (std::memcmp(&scene_.geometries[i], &geometry, sizeof(geometry)) == 0) {
                return static_cast<u32>(i);
            }
        }
        scene_.geometries.push_back(geometry);
        return static_cast<u32>(scene_.geometries.size()) - 1;
    }

    // There is no world here and so no table: all of the scenes use the default material.
    u32 add_material(u8 material) {
        WIMBLE_CHECK(material == 0, "scene writer only knows the default material, not %u", static_cast<u32>(material));
        if (scene_.materials.empty()) {
            scene_.materials.push_back({Material{}.friction, Material{}.restitution});
        }
        return 0;
    }

    u32 geometry_of(const ShapeDesc& shape) {
        format::Geometry geometry{};
        if (shape.type == ShapeType::sphere || shape.type == ShapeType::capsule) {
            geometry.kind = shape.type == ShapeType::sphere ? format::geometry_sphere : format::geometry_capsule;
            geometry.radius = shape.radius;
            geometry.half_height = shape.type == ShapeType::capsule ? shape.half_height : 0.0f;
            return add_geometry(geometry);
        }
        WIMBLE_CHECK(shape.type == ShapeType::hull, "scene file cannot describe shape type %u",
                     static_cast<u32>(shape.type));
        for (const KnownHull& known : hulls_) {
            if (known.hull == shape.hull) {
                return known.geometry;
            }
        }
        const Hull box = make_box(shape.hull->bounds_extent);
        bool same = shape.hull->vertex_count == box.vertex_count;
        for (u32 i = 0; same && i < box.vertex_count; ++i) {
            const Vec3 a = get_lane(shape.hull->vertices, i);
            const Vec3 b = get_lane(box.vertices, i);
            same = a.x == b.x && a.y == b.y && a.z == b.z;
        }
        WIMBLE_CHECK(same, "scene has a hull that is neither a box nor described");
        geometry.kind = format::geometry_box;
        store(geometry.half_extents, shape.hull->bounds_extent);
        return add_geometry(geometry);
    }

    template <class Desc>
    static format::Joint common_joint(const Desc& desc) {
        format::Joint joint{};
        joint.body_a = desc.a.index;
        joint.body_b = desc.b.index;
        store(joint.anchor_a, desc.anchor_a);
        store(joint.anchor_b, desc.anchor_b);
        store(joint.frame_a, desc.frame_a);
        store(joint.frame_b, desc.frame_b);
        joint.friction_torque = desc.friction_torque;
        return joint;
    }

    JointId add_joint(const format::Joint& joint) {
        scene_.joints.push_back(joint);
        return {static_cast<u32>(scene_.joints.size()) - 1, 1};
    }

    SceneData& scene_;
    std::vector<KnownHull> hulls_;
};

u32 count_or(usize count, u32 least) {
    return std::max(static_cast<u32>(count), least);
}

WorldDesc world_for(const SceneData& scene) {
    WorldDesc desc;
    desc.max_bodies = count_or(scene.bodies.size(), 2048);
    desc.max_awake = desc.max_bodies;
    desc.max_shapes = count_or(scene.shapes.size(), 2048);
    desc.max_pairs = 98304;
    desc.max_manifolds = 32768;
    desc.max_joints = count_or(scene.joints.size(), 2048);
    desc.gravity = scene.header.gravity;
    desc.allow_sleep = false;
    for (const format::Geometry& geometry : scene.geometries) {
        desc.has_tiles = desc.has_tiles || geometry.kind == format::geometry_height_field;
    }
    return desc;
}

bool is_height_field(const SceneData& scene, const format::Body& body) {
    return scene.geometries[scene.shapes[body.first_shape].geometry].kind == format::geometry_height_field;
}

} // namespace

void vary_scene(SceneData& scene, u32 variation) {
    if (variation == 0) {
        return;
    }
    // Bodies connected by joints get the offset of the first one of them, otherwise the joints would start open.
    std::vector<u32> first(scene.bodies.size());
    for (u32 i = 0; i < first.size(); ++i) {
        first[i] = i;
    }
    const auto find = [&](u32 body) {
        while (first[body] != body) {
            body = first[body];
        }
        return body;
    };
    for (const format::Joint& joint : scene.joints) {
        const u32 a = find(joint.body_a);
        const u32 b = find(joint.body_b);
        first[std::max(a, b)] = std::min(a, b);
    }
    for (u32 i = 0; i < scene.bodies.size(); ++i) {
        format::Body& body = scene.bodies[i];
        if (body.type != format::body_dynamic) {
            continue;
        }
        for (u32 axis = 0; axis < 3; ++axis) {
            const f32 unit = crowd::random_unit(find(i), variation * 3 + axis);
            body.position[axis] += largest_variation * (2.0 * unit - 1.0);
        }
    }
    scene.header.content_id = scene_content_id(scene);
}

bool make_scene(const char* name, SceneData& scene) {
    scene = {};
    const std::string_view wanted = name;
    SceneWriter writer(scene);
    Arena arena;
    RubbleGeometry rubble{};
    if (wanted == "S2" || wanted == "S4") {
        constexpr usize arena_bytes = 16 * mib;
        check_memory(arena.init({.tag = MemoryTag::samples, .reserve_bytes = arena_bytes}), MemoryTag::samples,
                     arena_bytes);
        rubble = cook_rubble(arena);
        for (u32 i = 0; i < stone_kinds; ++i) {
            writer.describe_hull(rubble.stones[i], rubble.stone_points[i], rubble.stone_point_counts[i]);
        }
    }
    if (wanted == "S1") {
        constexpr u32 pyramids = 36;
        constexpr u32 base = 10;
        constexpr u32 boxes = base * (base + 1) / 2;
        build_pyramids(writer.body_sink(), pyramids, base);
        for (u32 pyramid = 1; pyramid <= pyramids; ++pyramid) {
            scene.bodies[static_cast<usize>(pyramid) * boxes].flags |= format::body_track_drift; // body 0 is the ground
        }
    } else if (wanted == "S2") {
        build_drum(writer.body_sink(), rubble, 2000);
    } else if (wanted == "S3") {
        writer.add_valley();
        drop_ragdolls(writer.ragdoll_sink(), 160, true);
    } else if (wanted == "S4") {
        writer.add_valley();
        drop_stones(writer.body_sink(), rubble, 2000, true);
    } else {
        log_error("unknown physics scene '%s'", name);
        return false;
    }
    std::memcpy(scene.header.name, name, wanted.size());
    scene.header.step_seconds = 1.0 / 60.0;
    scene.header.step_count = scene_steps;
    scene.header.gravity = WorldDesc{}.gravity;
    scene.header.content_id = scene_content_id(scene);
    return true;
}

bool SceneWorld::init(const SceneData& scene, JobSystem& jobs, u32 substeps, bool spread_fast_contacts) {
    if (std::abs(scene.header.step_seconds - 1.0 / 60.0) > 1e-9) {
        log_error("scene steps by %g s, the engine only by 1/60 s", scene.header.step_seconds);
        return false;
    }
    if (scene.materials.size() > max_materials) {
        log_error("scene has %zu materials, the engine takes at most %u", scene.materials.size(), max_materials);
        return false;
    }
    constexpr usize arena_bytes = 128 * mib;
    check_memory(geometry_.init({.tag = MemoryTag::physics_geometry, .reserve_bytes = arena_bytes}),
                 MemoryTag::physics_geometry, arena_bytes);
    if (!cook_geometries(scene)) {
        return false;
    }
    WorldDesc desc = world_for(scene);
    desc.substeps = substeps;
    desc.spread_fast_contacts = spread_fast_contacts;
    world_.init(desc);
    for (usize i = 0; i < scene.materials.size(); ++i) {
        const format::Material& material = scene.materials[i];
        world_.set_material(static_cast<u8>(i), {.friction = material.friction, .restitution = material.restitution});
    }

    u32 tiles = 0;
    for (const format::Body& body : scene.bodies) {
        if (is_height_field(scene, body)) {
            if (!place_height_field(scene, body)) {
                return false;
            }
            const format::Geometry& geometry = scene.geometries[scene.shapes[body.first_shape].geometry];
            tiles += (geometry.samples_x / tile_size) * (geometry.samples_z / tile_size);
        }
    }
    // Tiles arrive two per step. They are waited for while the world is empty, otherwise bodies whose tile is late
    // would hang in the air for a step.
    for (u32 i = 0; i < tiles; i += 2) {
        world_.step(jobs);
    }

    for (const format::Body& body : scene.bodies) {
        format::Pose pose{};
        std::memcpy(pose.position, body.position, sizeof(pose.position));
        std::memcpy(pose.rotation, body.rotation, sizeof(pose.rotation));
        first_poses_.push_back(pose);
        if (is_height_field(scene, body)) {
            bodies_.push_back({});
        } else {
            add_body(scene, body);
        }
    }
    for (const format::Joint& joint : scene.joints) {
        if (bodies_[joint.body_a].generation == 0 || bodies_[joint.body_b].generation == 0) {
            log_error("a joint is attached to the height field");
            return false;
        }
        add_joint(joint);
    }
    return true;
}

bool SceneWorld::cook_geometries(const SceneData& scene) {
    const auto point = [&scene](u32 index) {
        const f32* const v = scene.vertices.data() + static_cast<usize>(index) * 3;
        return Vec3{v[0], v[1], v[2]};
    };
    for (const format::Geometry& geometry : scene.geometries) {
        const Hull* hull = nullptr;
        const TriangleMesh* mesh = nullptr;
        std::vector<Vec3> points;
        if (geometry.kind == format::geometry_hull || geometry.kind == format::geometry_mesh) {
            for (u32 i = 0; i < geometry.vertex_count; ++i) {
                points.push_back(point(geometry.first_vertex + i));
            }
        }
        bool cooked = true;
        if (geometry.kind == format::geometry_box) {
            Hull* const box = static_cast<Hull*>(geometry_.alloc(sizeof(Hull), alignof(Hull)));
            cooked = box != nullptr;
            if (cooked) {
                *box = make_box(load(geometry.half_extents));
            }
            hull = box;
        } else if (geometry.kind == format::geometry_hull) {
            hull = cook_hull(geometry_, points.data(), geometry.vertex_count);
            cooked = hull != nullptr;
        } else if (geometry.kind == format::geometry_mesh) {
            mesh = cook_mesh(geometry_, points.data(), geometry.vertex_count,
                             scene.indices.data() + geometry.first_index, geometry.index_count / 3);
            cooked = mesh != nullptr;
        }
        if (!cooked) {
            log_error("geometry %zu of the scene cannot be cooked", hulls_.size());
            return false;
        }
        hulls_.push_back(hull);
        meshes_.push_back(mesh);
    }
    return true;
}

bool SceneWorld::place_height_field(const SceneData& scene, const format::Body& body) {
    const format::Shape& shape = scene.shapes[body.first_shape];
    const format::Geometry& geometry = scene.geometries[shape.geometry];
    const f64 corner_x = body.position[0] / tile_size;
    const f64 corner_z = body.position[2] / tile_size;
    const auto is_identity = [](const f32 (&q)[4]) {
        return q[0] == 0.0f && q[1] == 0.0f && q[2] == 0.0f && q[3] == 1.0f;
    };
    const Vec3 offset = load(shape.offset);
    if (body.type != format::body_fixed || body.shape_count != 1 || !is_identity(body.rotation) ||
        !is_identity(shape.rotation) || offset.x != 0.0f || offset.y != 0.0f || offset.z != 0.0f ||
        geometry.cell_size != 1.0f || geometry.samples_x % tile_size != 1 || geometry.samples_z % tile_size != 1 ||
        corner_x != std::floor(corner_x) || corner_z != std::floor(corner_z) || body.position[1] != 0.0) {
        log_error("height field does not lie on the %d m tiles", tile_size);
        return false;
    }

    const i32 last_x = static_cast<i32>(geometry.samples_x) - 1;
    const i32 last_z = static_cast<i32>(geometry.samples_z) - 1;
    const f32* const heights = scene.heights.data() + geometry.first_height;
    std::vector<f32> samples(static_cast<usize>(tile_samples) * tile_samples);
    for (i32 tile_z = 0; tile_z < last_z / tile_size; ++tile_z) {
        for (i32 tile_x = 0; tile_x < last_x / tile_size; ++tile_x) {
            // The tile's border needs the neighbor's samples too, outside the map the last sample continues.
            for (i32 z = 0; z < tile_samples; ++z) {
                for (i32 x = 0; x < tile_samples; ++x) {
                    const i32 from_x = std::clamp(tile_x * tile_size + x - 1, 0, last_x);
                    const i32 from_z = std::clamp(tile_z * tile_size + z - 1, 0, last_z);
                    samples[static_cast<usize>(z * tile_samples + x)] =
                        heights[static_cast<usize>(from_z) * geometry.samples_x + static_cast<usize>(from_x)];
                }
            }
            TileDesc desc;
            desc.heights = samples.data();
            desc.terrain = static_cast<u8>(shape.material);
            const Tile* const tile = cook_tile(geometry_, desc);
            if (tile == nullptr || !world_.set_tile(static_cast<i32>(corner_x) + tile_x,
                                                    static_cast<i32>(corner_z) + tile_z, tile)) {
                log_error("height field tile %d, %d does not fit", tile_x, tile_z);
                return false;
            }
        }
    }
    return true;
}

void SceneWorld::add_body(const SceneData& scene, const format::Body& source) {
    std::vector<ShapeDesc> shapes;
    for (u32 i = 0; i < source.shape_count; ++i) {
        const format::Shape& from = scene.shapes[source.first_shape + i];
        const format::Geometry& geometry = scene.geometries[from.geometry];
        ShapeDesc shape;
        switch (geometry.kind) {
        case format::geometry_sphere:
            shape.type = ShapeType::sphere;
            break;
        case format::geometry_capsule:
            shape.type = ShapeType::capsule;
            break;
        case format::geometry_mesh:
            shape.type = ShapeType::mesh;
            break;
        default:
            shape.type = ShapeType::hull;
            break;
        }
        shape.radius = geometry.radius;
        shape.half_height = geometry.half_height;
        shape.hull = hulls_[from.geometry];
        shape.mesh = meshes_[from.geometry];
        shape.offset = load(from.offset);
        shape.rotation = load(from.rotation);
        shape.density = from.density;
        shape.material = static_cast<u8>(from.material);
        shapes.push_back(shape);
    }
    BodyDesc body;
    body.type = source.type == format::body_fixed       ? BodyType::fixed
                : source.type == format::body_kinematic ? BodyType::kinematic
                                                        : BodyType::dynamic;
    body.position = {source.position[0], source.position[1], source.position[2]};
    body.rotation = load(source.rotation);
    body.velocity = load(source.velocity);
    body.angular_velocity = load(source.angular_velocity);
    body.shapes = shapes.data();
    body.shape_count = source.shape_count;
    body.sweeps = (source.flags & format::body_no_sweep) == 0;
    const BodyId id = world_.create_body(body);
    WIMBLE_CHECK(id.generation != 0, "scene does not fit into the physics world");
    bodies_.push_back(id);
}

void SceneWorld::add_joint(const format::Joint& source) {
    const auto create = [&](auto desc) {
        desc.a = bodies_[source.body_a];
        desc.b = bodies_[source.body_b];
        desc.anchor_a = load(source.anchor_a);
        desc.anchor_b = load(source.anchor_b);
        desc.frame_a = load(source.frame_a);
        desc.frame_b = load(source.frame_b);
        desc.friction_torque = source.friction_torque;
        WIMBLE_CHECK(world_.create_joint(desc).generation != 0, "scene does not fit into the physics world");
    };
    if (source.kind == format::joint_spherical) {
        SphericalDesc desc;
        desc.cone = source.cone;
        desc.twist = source.twist;
        create(desc);
    } else {
        HingeDesc desc;
        desc.lower = source.lower;
        desc.upper = source.upper;
        create(desc);
    }
}

void SceneWorld::append_frame(u32 step, RecordData& record) const {
    record.frame_steps.push_back(step);
    for (usize i = 0; i < bodies_.size(); ++i) {
        format::Pose pose = first_poses_[i];
        if (bodies_[i].generation != 0) {
            const BodyState state = world_.state(bodies_[i]);
            pose.position[0] = state.position.x;
            pose.position[1] = state.position.y;
            pose.position[2] = state.position.z;
            store(pose.rotation, state.rotation);
        }
        record.poses.push_back(pose);
    }
}

} // namespace samples::physics
