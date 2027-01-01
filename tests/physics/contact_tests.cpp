#include "physics/physics_support.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/contacts.h"
#include "wimble/physics/solver_contact.h"

#include <cmath>
#include <map>
#include <random>
#include <set>
#include <vector>

using namespace wimble;
using namespace wimble::physics;

namespace {

Shape make_shape(const Hull& hull, u32 body) {
    Shape shape{};
    shape.hull = &hull;
    shape.rotation = test::no_rotation;
    shape.body = body;
    shape.next = no_index;
    shape.radius = hull.radius;
    return shape;
}

BodyRecord at(const DVec3& position, const Quat& rotation = test::no_rotation) {
    BodyRecord record{};
    record.position = position;
    record.rotation = rotation;
    return record;
}

// A single pair and the set that holds it.
struct OnePair {
    OnePair(const Hull& a, const Hull& b) : shapes{make_shape(a, 0), make_shape(b, 1)} {
        REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 1 * mib}));
        contacts.init(arena, 4, 4, 2, 2);
        REQUIRE_EQ(contacts.add(pair_key(0, 1), shapes), 0u);
        REQUIRE_EQ(pair().manifold, no_index);
        pair().manifold = contacts.take_manifolds(1)[0];
    }
    ContactPair& pair() { return contacts.pair(0); }
    Manifold& manifold() { return contacts.manifold(contacts.pair(0).manifold); }
    bool refresh(const BodyRecord& a, const BodyRecord& b, bool spread = false) {
        return refresh_contact(pair(), manifold(), a, b, shapes, spread);
    }

    Shape shapes[2];
    Arena arena;
    ContactSet contacts;
};

} // namespace

TEST_CASE(contact_set_matches_reference) {
    constexpr u32 shape_count = 60;
    constexpr u32 capacity = 300;
    const Hull hull = make_box({0.5f, 0.5f, 0.5f});
    std::vector<Shape> shapes;
    for (u32 i = 0; i < shape_count; ++i) {
        shapes.push_back(make_shape(hull, i / 2));
    }
    Arena arena;
    REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 1 * mib}));
    ContactSet contacts;
    contacts.init(arena, capacity, capacity, shape_count / 2, shape_count / 2);

    std::mt19937 random(31);
    std::map<u64, u32> reference;
    const auto forget = [&](u32 index) {
        reference.erase(pair_key(contacts.pair(index).shape_a, contacts.pair(index).shape_b));
    };
    for (u32 step = 0; step < 20'000 / test::slow_divisor; ++step) {
        const u32 a = random() % shape_count;
        const u32 b = random() % shape_count;
        const u64 key = pair_key(a, b);
        const u32 action = random() % 100;
        if (action == 0) {
            const u32 body = a / 2;
            std::vector<u32> removed;
            for (const auto& [other, index] : reference) {
                if (shapes[other >> 32].body == body || shapes[other & 0xFFFFFFFF].body == body) {
                    removed.push_back(index);
                }
            }
            for (const u32 index : removed) {
                forget(index);
            }
            contacts.remove_all_of(body);
        } else if (a / 2 == b / 2) {
            continue;
        } else if (reference.contains(key)) {
            const u32 index = reference[key];
            if (action < 50) {
                forget(index);
                contacts.remove(index);
            }
        } else {
            const u32 index = contacts.add(key, shapes.data());
            REQUIRE_EQ(index == no_index, reference.size() == capacity);
            if (index != no_index) {
                reference[key] = index;
                REQUIRE_EQ(contacts.pair(index).manifold, no_index);
                if (action % 2 == 0) {
                    // Like a touching pair: remove must give its surface back.
                    const u32 manifold = contacts.take_manifolds(1)[0];
                    contacts.manifold(manifold) = {};
                    contacts.manifold(manifold).slot = no_index;
                    contacts.pair(index).manifold = manifold;
                }
            }
        }
        REQUIRE_EQ(contacts.count(), reference.size());
        REQUIRE_EQ(contacts.has(key), reference.contains(key));
    }
    REQUIRE_GT(reference.size(), 0u);
    std::set<u32> manifolds;
    u32 touching = 0;
    for (const auto& [key, index] : reference) {
        REQUIRE(contacts.has(key));
        const ContactPair& pair = contacts.pair(index);
        REQUIRE_EQ(pair_key(pair.shape_a, pair.shape_b), key);
        if (pair.manifold != no_index) {
            manifolds.insert(pair.manifold);
            ++touching;
        }
    }
    REQUIRE_GT(touching, 0u);
    REQUIRE_EQ(manifolds.size(), touching);
    REQUIRE_EQ(contacts.available_manifolds(), capacity - touching);
}

TEST_CASE(contact_is_measured_from_the_larger_shape) {
    const Hull small = make_box({0.2f, 0.2f, 0.2f});
    const Hull ground = make_box({50.0f, 0.5f, 50.0f});
    OnePair test_pair(small, ground);
    REQUIRE_EQ(test_pair.pair().shape_a, 1u);

    // A rotation of 0.57 degrees moves the corner of the small box by a few millimeters, the end of the floor by half a
    // meter.
    REQUIRE(!test_pair.refresh(at({0.0, 0.0, 0.0}), at({10.0, 0.7, 0.0})));
    REQUIRE_EQ(test_pair.pair().point_count, 4u);
    REQUIRE(test_pair.refresh(at({0.0, 0.0, 0.0}),
                              at({10.0, 0.7, 0.0}, test::rotation_about({0.0f, 1.0f, 0.0f}, 0.01f))));
}

TEST_CASE(contact_reuse_updates_distance) {
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    OnePair test_pair(box, box);
    const BodyRecord lower = at({1000.0, 0.0, 0.0});
    REQUIRE(!test_pair.refresh(lower, at({1000.0, 1.010, 0.0})));
    REQUIRE_EQ(test_pair.pair().point_count, 4u);
    for (u32 i = 0; i < 4; ++i) {
        test_pair.manifold().points[i].normal_impulse = static_cast<f32>(i + 1);
    }
    // Up to 20 mm only the distance is updated, beyond that the surface.
    REQUIRE(test_pair.refresh(lower, at({1000.015, 1.002, 0.0})));
    for (const ManifoldPoint& point : test_pair.manifold().points) {
        REQUIRE_LE(std::abs(point.separation - 0.002f), 1e-5f);
    }
    REQUIRE(!test_pair.refresh(lower, at({1000.025, 1.002, 0.0})));
    // The motion is measured from the last full computation, not from the first.
    REQUIRE(test_pair.refresh(lower, at({1000.040, 1.002, 0.0})));
}

TEST_CASE(contact_keeps_impulses_of_matching_points) {
    const Hull lower_box = make_box({1.0f, 0.5f, 1.0f});
    const Hull upper_box = make_box({0.5f, 0.5f, 0.5f});
    OnePair test_pair(lower_box, upper_box);
    const BodyRecord lower = at({0.0, 0.0, 0.0});
    REQUIRE(!test_pair.refresh(lower, at({0.0, 1.0, 0.0})));
    REQUIRE_EQ(test_pair.pair().point_count, 4u);
    u32 ids[4];
    for (u32 i = 0; i < 4; ++i) {
        ManifoldPoint& point = test_pair.manifold().points[i];
        ids[i] = point.id;
        REQUIRE_EQ(point.normal_impulse, 0.0f);
        point.normal_impulse = static_cast<f32>(i + 1);
    }
    // The corners of a box that slides and turns a little are the same corners.
    REQUIRE(!test_pair.refresh(lower,
                               at({0.1, 1.0, 0.05}, test::rotation_about({0.0f, 1.0f, 0.0f}, 0.05f))));
    REQUIRE_EQ(test_pair.pair().point_count, 4u);
    for (const ManifoldPoint& point : test_pair.manifold().points) {
        u32 matches = 0;
        for (u32 i = 0; i < 4; ++i) {
            if (ids[i] == point.id) {
                REQUIRE_EQ(point.normal_impulse, static_cast<f32>(i + 1));
                ++matches;
            }
        }
        REQUIRE_EQ(matches, 1u);
    }
    // A surface that separated and touches again does not carry the old impulse.
    REQUIRE(!test_pair.refresh(lower, at({0.0, 2.0, 0.0})));
    REQUIRE_EQ(test_pair.pair().point_count, 0u);
    REQUIRE(!test_pair.refresh(lower, at({0.0, 1.0, 0.0})));
    REQUIRE_EQ(test_pair.pair().point_count, 4u);
    for (const ManifoldPoint& point : test_pair.manifold().points) {
        REQUIRE_EQ(point.normal_impulse, 0.0f);
    }
}

TEST_CASE(contact_keeps_the_friction_direction) {
    // A small box leaning at about 45 degrees on the edge of a large crate. When the x of the normal passes 0.7 the
    // tangent flips.
    const Hull crate = make_box({1.0f, 1.0f, 1.0f});
    const Hull box = make_box({0.2f, 0.2f, 0.2f});
    OnePair test_pair(crate, box);
    const auto refresh_leaning = [&](f32 normal_x) {
        const f32 angle = std::acos(normal_x);
        const Vec3 normal{std::cos(angle), std::sin(angle), 0.0f};
        test_pair.pair().allowed_motion = -1.0f; // it must be recomputed even if it moves little
        REQUIRE(!test_pair.refresh(at({}), at(DVec3{1.0, 1.0, 0.0} + normal * 0.2f,
                                              test::rotation_about({0.0f, 0.0f, 1.0f}, angle))));
        REQUIRE_GT(test_pair.pair().point_count, 0u);
        REQUIRE_LE(length(test_pair.manifold().normal - normal), 1e-4f);
    };
    const auto friction = [&] {
        const Manifold& manifold = test_pair.manifold();
        const Vec3 tangent = contact_tangent(manifold.normal);
        return tangent * manifold.friction_impulse[0] +
               cross(manifold.normal, tangent) * manifold.friction_impulse[1];
    };
    refresh_leaning(0.699f);
    const Vec3 old_tangent = contact_tangent(test_pair.manifold().normal);
    test_pair.manifold().friction_impulse[0] = 3.0f;
    test_pair.manifold().friction_impulse[1] = 1.0f;
    const Vec3 before = friction();
    refresh_leaning(0.701f);
    REQUIRE_LT(dot(old_tangent, contact_tangent(test_pair.manifold().normal)), 0.5f);
    REQUIRE_LT(length(friction() - before), 0.02f);
}

namespace {

struct FrictionPatch {
    Vec3 center_a;
    Vec3 center_b;
    Vec3 tangent;
    f32 twist_limit;
};

// A box with a half size of 0.1 m on a static box whose top is at y = 0.5. Its +x edge is low and is gap above the
// surface. The load of the previous step is only on its -x edge.
FrictionPatch prepare_friction(f32 tilt, f32 gap) {
    const Hull lower_box = make_box({1.0f, 0.5f, 1.0f});
    const Hull upper_box = make_box({0.1f, 0.1f, 0.1f});
    OnePair test_pair(lower_box, upper_box);
    const f32 height = 0.5f + gap + 0.1f * (std::cos(tilt) + std::sin(tilt));
    const BodyRecord records[2] = {
        at({0.0, 0.0, 0.0}),
        at({0.0, static_cast<f64>(height), 0.0}, test::rotation_about({0.0f, 0.0f, 1.0f}, -tilt))};
    REQUIRE(!test_pair.refresh(records[0], records[1]));
    REQUIRE_EQ(test_pair.pair().point_count, 4u);
    for (ManifoldPoint& point : test_pair.manifold().points) {
        point.normal_impulse = point.anchor_a.x < 0.0f ? 2.0f : 0.0f;
    }

    Body bodies[2] = {};
    bodies[1].type = BodyType::dynamic;
    BodyInertia inertias[2] = {};
    inertias[1] = {1.0f, {6.0f, 6.0f, 6.0f, 0.0f, 0.0f, 0.0f}, 0.0f};
    const u32 solver_index[2] = {0, 1};
    constexpr f32 substep = 1.0f / 240.0f;
    const Material materials[1] = {{.friction = 0.5f}};
    const ContactSources sources{records,
                                 inertias,
                                 solver_index,
                                 make_softness(30.0f, 10.0f, substep),
                                 make_softness(60.0f, 5.0f, substep),
                                 1.0f / substep,
                                 materials};
    REQUIRE(test_pair.contacts.start_solving(
        test_pair.contacts.color_request(test_pair.pair().manifold, bodies, solver_index)));
    const ContactColor color = test_pair.contacts.color(32); // one with a static body starts from the top
    REQUIRE_EQ(color.count, 1u);

    ContactBatch<f32x8> batch{};
    const auto first_lane = [](const f32x8& value) {
        f32 lanes[8];
        store(lanes, value);
        return lanes[0];
    };
    prepare_contacts(sources, test_pair.contacts, color, &batch, 0, 1);
    const auto first_vector = [&first_lane](const Vec3W<f32x8>& value) {
        return Vec3{first_lane(value.x), first_lane(value.y), first_lane(value.z)};
    };
    const Vec3 tangent = first_vector(batch.tangent);
    REQUIRE_LE(length(tangent - contact_tangent(test_pair.manifold().normal)), 1e-5f);
    return {first_vector(batch.center_a), first_vector(batch.center_b), tangent, first_lane(batch.twist_limit)};
}

} // namespace

TEST_CASE(friction_acts_between_the_touching_points) {
    // A box resting flat: the middle of the four corners even if the load is on one edge, the twist arm is the distance
    // of the corners. The same when all corners are farther than 5 mm.
    for (const f32 gap : {0.0f, 0.01f}) {
        const FrictionPatch flat = prepare_friction(0.0f, gap);
        REQUIRE_LE(std::abs(flat.center_a.x), 1e-4f);
        REQUIRE_LE(std::abs(flat.twist_limit - 0.5f * 0.1f * std::sqrt(2.0f)), 1e-4f);
    }
    // The far edge is 2.5 mm up, its weight is half.
    const f32 tilt = 0.0125f;
    const f32 near_x = 0.1f * (std::cos(tilt) - std::sin(tilt));
    const f32 far_x = -0.1f * (std::cos(tilt) + std::sin(tilt));
    REQUIRE_LE(std::abs(prepare_friction(tilt, 0.0f).center_a.x - (2.0f * near_x + far_x) / 3.0f), 1e-4f);
}

TEST_CASE(friction_acts_at_the_edge_of_a_tilted_box) {
    // The other edge of a box tilted by 5 degrees is 17 mm up, still a point of the surface. Friction is at the middle
    // of the touching edge, the twist arm is half of the edge.
    const f32 tilt = 5.0f * 0.0174532925f;
    const FrictionPatch patch = prepare_friction(tilt, 0.0f);
    const f32 edge_x = 0.1f * (std::cos(tilt) - std::sin(tilt));
    REQUIRE_LE(length(patch.center_a - Vec3{edge_x, 0.5f, 0.0f}), 1e-3f);
    REQUIRE_LE(length(patch.center_b - Vec3{edge_x, -0.1f * (std::cos(tilt) + std::sin(tilt)), 0.0f}), 1e-3f);
    REQUIRE_LE(std::abs(patch.twist_limit - 0.5f * 0.1f), 1e-3f);
}

TEST_CASE(contact_without_points_waits_for_the_gap) {
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    OnePair test_pair(box, box);
    const BodyRecord lower = at({0.0, 0.0, 0.0});
    REQUIRE(!test_pair.refresh(lower, at({0.0, 1.1, 0.0})));
    REQUIRE_EQ(test_pair.pair().point_count, 0u);
    // The gap is 100 mm: no contact can arise until it has come 80 mm closer.
    REQUIRE(test_pair.refresh(lower, at({0.0, 1.03, 0.0})));
    REQUIRE(!test_pair.refresh(lower, at({0.0, 1.015, 0.0})));
    REQUIRE_EQ(test_pair.pair().point_count, 4u);
}

TEST_CASE(contact_on_one_edge_is_renewed_sooner) {
    // One is turned 45 degrees around z, the other around x: two edges cross at a single point. A body pressing like
    // this can roll, and if 20 mm were waited for another corner would go in meanwhile.
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    OnePair test_pair(box, box);
    constexpr f32 eighth = 0.785398163f;
    const BodyRecord lower = at({0.0, 0.0, 0.0}, test::rotation_about({0.0f, 0.0f, 1.0f}, eighth));
    const Quat upper = test::rotation_about({1.0f, 0.0f, 0.0f}, eighth);
    const f64 height = std::sqrt(2.0) - 0.001;
    REQUIRE(!test_pair.refresh(lower, at({0.0, height, 0.0}, upper)));
    REQUIRE_EQ(test_pair.pair().point_count, 1u);
    REQUIRE(test_pair.refresh(lower, at({0.003, height, 0.0}, upper)));
    REQUIRE(!test_pair.refresh(lower, at({0.008, height, 0.0}, upper)));
}

TEST_CASE(fast_contact_reaches_the_side_that_lands) {
    // The upper box stands on one edge, its other edge is 94 mm up, farther than a usual contact
    // looks, and comes down within the step.
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    constexpr f32 tilt = 0.095f;
    const f64 height = 0.5 + 0.5 * (std::cos(tilt) + std::sin(tilt)) - 0.001;
    const BodyRecord lower = at({0.0, 0.0, 0.0});
    BodyRecord upper = at({0.0, height, 0.0}, test::rotation_about({0.0f, 0.0f, 1.0f}, tilt));
    const auto count_points = [&](bool spread, u32& raised) {
        OnePair test_pair(box, box);
        REQUIRE(!test_pair.refresh(lower, upper, spread));
        raised = 0;
        for (u32 i = 0; i < test_pair.pair().point_count; ++i) {
            raised += test_pair.manifold().points[i].separation > 0.05f ? 1u : 0u;
        }
        return test_pair.pair().point_count;
    };
    u32 raised = 0;
    upper.angular_velocity = {0.0f, 0.0f, -7.0f};
    REQUIRE_EQ(count_points(false, raised), 2u);
    REQUIRE_EQ(raised, 0u);
    REQUIRE_EQ(count_points(true, raised), 4u);
    REQUIRE_EQ(raised, 2u);
    // A slow pair does not pay for it.
    upper.angular_velocity = {};
    REQUIRE_EQ(count_points(true, raised), 2u);
}

TEST_CASE(contact_uses_shape_offsets) {
    // Both bodies are rotated and their shapes are off center, but the shapes are on top of each other in the world.
    const Hull lower_box = make_box({0.6f, 0.5f, 0.6f});
    const Hull upper_box = make_box({0.5f, 0.5f, 0.5f});
    OnePair test_pair(lower_box, upper_box);
    std::mt19937 random(32);
    for (u32 i = 0; i < 2; ++i) {
        test_pair.shapes[i].offset = test::random_vec3(random);
        test_pair.shapes[i].rotation = test::random_rotation(random);
    }
    // The body's pose that puts the shape at the given place aligned with the axes.
    const auto place = [&](u32 shape, const DVec3& center) {
        const Quat rotation = conjugate(test_pair.shapes[shape].rotation);
        return at(center + -rotate(rotation, test_pair.shapes[shape].offset), rotation);
    };
    const BodyRecord lower = place(0, {5.0, 0.0, 0.0});
    const BodyRecord upper = place(1, {5.0, 0.995, 0.0});
    REQUIRE(!test_pair.refresh(lower, upper));
    REQUIRE_EQ(test_pair.pair().point_count, 4u);
    const Vec3 normal = rotate(lower.rotation, test_pair.manifold().normal);
    REQUIRE_LE(std::abs(normal.y - 1.0f), 1e-5f);
    for (const ManifoldPoint& point : test_pair.manifold().points) {
        REQUIRE_LE(std::abs(point.separation + 0.005f), 1e-5f);
        const Vec3 on_lower = to_vec3((lower.position + rotate(lower.rotation, point.anchor_a)) - DVec3{5.0, 0.0, 0.0});
        const Vec3 on_upper = to_vec3((upper.position + rotate(upper.rotation, point.anchor_b)) - DVec3{5.0, 0.0, 0.0});
        REQUIRE_LE(std::abs(on_lower.y - 0.5f), 1e-5f);
        REQUIRE_LE(std::abs(on_upper.y - 0.495f), 1e-5f);
        REQUIRE_LE(std::abs(std::abs(on_upper.x) - 0.5f), 0.001f);
        REQUIRE_LE(std::abs(on_lower.x - on_upper.x), 1e-5f);
    }
}
