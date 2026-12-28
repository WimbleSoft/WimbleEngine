#include "physics/physics_support.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/physics/mass.h"
#include "wimble/physics/world.h"

#include <cmath>
#include <random>
#include <vector>

using namespace wimble;
using namespace wimble::physics;

namespace {

constexpr Vec3 z_axis{0.0f, 0.0f, 1.0f};

BodyId add_with_material(World& world, const Hull& hull, BodyType type, const DVec3& position, const Quat& rotation,
                         const Material& material, f32 density = 1000.0f, const Vec3& velocity = {}) {
    ShapeDesc shape;
    shape.hull = &hull;
    shape.material = material;
    shape.density = density;
    BodyDesc body;
    body.type = type;
    body.position = position;
    body.rotation = rotation;
    body.velocity = velocity;
    body.shapes = &shape;
    body.shape_count = 1;
    return world.create_body(body);
}

WorldDesc weightless() {
    WorldDesc desc = test::small_world();
    desc.gravity = 0.0f;
    return desc;
}

bool is_finite(const BodyState& state) {
    return std::isfinite(state.position.x) && std::isfinite(state.position.y) && std::isfinite(state.position.z) &&
           std::isfinite(length(state.rotation)) && std::isfinite(length(state.velocity)) &&
           std::isfinite(length(state.angular_velocity));
}

// Eğimdeki kutunun yokuş aşağı aldığı yol.
f64 slide_distance(f32 degrees, u32 steps) {
    const Hull ground = make_box({20.0f, 0.5f, 5.0f});
    const Hull box = make_box({0.5f, 0.25f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    const Quat slope = test::rotation_about(z_axis, -degrees * 0.0174532925f);
    const Material material{.friction = 0.5f};
    add_with_material(world, ground, BodyType::fixed, {}, slope, material);
    const DVec3 start = DVec3{} + rotate(slope, {-10.0f, 0.75f, 0.0f});
    const BodyId id = add_with_material(world, box, BodyType::dynamic, start, slope, material);
    for (u32 i = 0; i < steps; ++i) {
        world.step(*jobs);
    }
    const Vec3 moved = to_vec3(world.state(id).position - start);
    return dot(moved, rotate(slope, {1.0f, 0.0f, 0.0f}));
}

} // namespace

TEST_CASE(friction_slope) {
    // tan(26,57) = 0,5: bunun altında durur, üstünde g (sin a - 0,5 cos a) ile hızlanır.
    REQUIRE_LT(std::abs(slide_distance(25.5f, 600)), 0.01);
    const f64 slid = slide_distance(35.0f, 120);
    REQUIRE_GE(slid, 3.22 * 0.98);
    REQUIRE_LE(slid, 3.22 * 1.02);
}

TEST_CASE(twist_friction_stops_a_spinning_box) {
    // Tek sürtünme noktası dönmeyi görmez, burulma satırı olmasa kutu yerinde sonsuza kadar dönerdi.
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    test::add_body(world, ground, BodyType::fixed, {});
    const BodyId id =
        test::add_body(world, box, BodyType::dynamic, {0.0, 1.0, 0.0}, test::no_rotation, {}, {0.0f, 5.0f, 0.0f});
    for (u32 i = 0; i < 120; ++i) {
        world.step(*jobs);
    }
    REQUIRE_LT(length(world.state(id).angular_velocity), 0.01f);
    REQUIRE_GT(std::abs(world.state(id).rotation.y), 0.05f);
}

TEST_CASE(rest_gap) {
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    for (const f32 half : {0.1f, 0.5f, 1.5f}) {
        const Hull box = make_box({half, half, half});
        World world;
        world.init(test::small_world());
        test::add_body(world, ground, BodyType::fixed, {});
        const BodyId id = test::add_body(world, box, BodyType::dynamic, {0.0, 0.5 + half + 0.1, 0.0});
        for (u32 i = 0; i < 180; ++i) {
            world.step(*jobs);
        }
        const f64 gap = world.state(id).position.y - half - 0.5;
        REQUIRE_GE(gap, -0.002);
        REQUIRE_LE(gap, 0.0005);
        REQUIRE_LT(length(world.state(id).velocity), 0.001f);
    }
}

TEST_CASE(heavy_on_light) {
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    const Hull rubble = make_box({0.1f, 0.1f, 0.1f}); // 0,008 m3
    const Hull load = make_box({1.0f, 0.25f, 1.0f}); // 2 m3
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    test::add_body(world, ground, BodyType::fixed, {0.0, -0.5, 0.0});
    for (const f64 x : {-0.8, 0.8}) {
        for (const f64 z : {-0.8, 0.8}) {
            add_with_material(world, rubble, BodyType::dynamic, {x, 0.1, z}, test::no_rotation, {}, 1250.0f);
        }
    }
    const BodyId heavy =
        add_with_material(world, load, BodyType::dynamic, {0.0, 0.45, 0.0}, test::no_rotation, {}, 750.0f);
    f64 lowest = 0.45;
    for (u32 i = 0; i < 180; ++i) {
        world.step(*jobs);
        const BodyState state = world.state(heavy);
        lowest = std::fmin(lowest, state.position.y);
        if (i >= 120) {
            REQUIRE_LT(length(state.velocity), 0.01f);
        }
    }
    REQUIRE_GT(lowest, 0.45 - 0.02);
}

TEST_CASE(momentum) {
    // Boşlukta birbirine giren 200 cisim: iç kuvvetler toplam momentumu değiştirmez.
    constexpr u32 count = 200;
    const Hull boxes[2] = {make_box({0.4f, 0.3f, 0.5f}), make_box({0.2f, 0.6f, 0.3f})};
    std::mt19937 random(51);
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    World world;
    world.init(weightless());
    std::vector<BodyId> bodies;
    std::vector<f64> masses;
    for (u32 i = 0; i < count; ++i) {
        const Vec3 place = test::random_vec3(random) * 5.0f;
        const Quat rotation = test::random_rotation(random);
        const Vec3 velocity = place * -0.4f + test::random_vec3(random) + Vec3{1.0f, 0.0f, 0.0f};
        bodies.push_back(
            test::add_body(world, boxes[i % 2], BodyType::dynamic, DVec3{} + place, rotation, velocity));
        masses.push_back(1000.0 * static_cast<f64>(boxes[i % 2].volume));
    }
    struct Total {
        DVec3 momentum;
        f64 magnitude;
    };
    const auto total = [&] {
        Total result{};
        for (u32 i = 0; i < count; ++i) {
            const Vec3 v = world.state(bodies[i]).velocity;
            result.momentum.x += masses[i] * static_cast<f64>(v.x);
            result.momentum.y += masses[i] * static_cast<f64>(v.y);
            result.momentum.z += masses[i] * static_cast<f64>(v.z);
            result.magnitude += masses[i] * static_cast<f64>(length(v));
        }
        return result;
    };
    const Total before = total();
    u32 most_manifolds = 0;
    for (u32 i = 0; i < 600 / test::slow_divisor; ++i) {
        world.step(*jobs);
        most_manifolds = world.stats().manifolds > most_manifolds ? world.stats().manifolds : most_manifolds;
    }
    const DVec3 drift = total().momentum - before.momentum;
    REQUIRE_GT(most_manifolds, 50u);
    REQUIRE_LT(std::sqrt(drift.x * drift.x + drift.y * drift.y + drift.z * drift.z), 1e-4 * before.magnitude);
}

TEST_CASE(spinning_rod) {
    const Hull rod = make_box({1.0f, 0.05f, 0.1f});
    ShapeDesc shape;
    shape.hull = &rod;
    const MassProperties mass = body_mass(&shape, 1);
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(weightless());
    // Ortanca eksene (z) yakın dönüş kararsızdır: jiroskop terimi çubuğu takla attırır.
    const BodyId id =
        test::add_body(world, rod, BodyType::dynamic, {}, test::no_rotation, {}, {0.5f, 0.3f, 10.0f});
    const auto energy = [&] {
        const BodyState state = world.state(id);
        const Vec3 spin = rotate(conjugate(state.rotation), state.angular_velocity);
        return 0.5f * dot(spin, mass.inertia * spin);
    };
    const f32 before = energy();
    f32 most_turned = 0.0f;
    for (u32 i = 0; i < 600; ++i) {
        world.step(*jobs);
        REQUIRE_LE(energy(), before * 1.01f);
        const Vec3 spin = rotate(conjugate(world.state(id).rotation), world.state(id).angular_velocity);
        most_turned = std::fmax(most_turned, std::abs(spin.x));
    }
    REQUIRE_GT(energy(), 0.0f);
    REQUIRE_GT(most_turned, 1.0f);
}

TEST_CASE(restitution) {
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init(test::small_world());
    const Material bouncy{.friction = 0.6f, .restitution = 0.5f};
    add_with_material(world, ground, BodyType::fixed, {0.0, -0.5, 0.0}, test::no_rotation, {});
    const BodyId id = add_with_material(world, box, BodyType::dynamic, {0.0, 1.5, 0.0}, test::no_rotation, bouncy);
    bool landed = false;
    f64 highest = 0.0;
    for (u32 i = 0; i < 55; ++i) {
        world.step(*jobs);
        const BodyState state = world.state(id);
        landed = landed || state.velocity.y > 0.0f;
        highest = landed ? std::fmax(highest, state.position.y - 0.5) : 0.0;
    }
    REQUIRE(landed);
    // Yaklaşma hızı temasın kurulduğu adımın başındakidir (4,25 m/s), alt adımlar da 4 mm düşürür: tepe 0,226 m.
    REQUIRE_GE(highest, 0.22);
    REQUIRE_LE(highest, 0.27);
    // Eşiğin altına inince sekme biter.
    for (u32 i = 0; i < 180; ++i) {
        world.step(*jobs);
    }
    REQUIRE_LT(length(world.state(id).velocity), 0.01f);
}

TEST_CASE(kinematic_body_pushes_without_slowing) {
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init(weightless());
    const BodyId pusher =
        test::add_body(world, box, BodyType::kinematic, {}, test::no_rotation, {1.0f, 0.0f, 0.0f});
    const BodyId pushed = test::add_body(world, box, BodyType::dynamic, {1.5, 0.0, 0.0});
    for (u32 i = 0; i < 120; ++i) {
        world.step(*jobs);
    }
    REQUIRE_EQ(world.state(pusher).velocity.x, 1.0f);
    REQUIRE_LE(std::abs(world.state(pusher).position.x - 2.0), 1e-3);
    REQUIRE_GE(world.state(pushed).velocity.x, 0.99f);
    REQUIRE_GE(world.state(pushed).position.x - world.state(pusher).position.x, 0.98);
}

TEST_CASE(exact_overlap_is_finite) {
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init(test::small_world());
    test::add_body(world, ground, BodyType::fixed, {});
    std::vector<BodyId> bodies;
    for (u32 i = 0; i < 3; ++i) {
        bodies.push_back(test::add_body(world, box, BodyType::dynamic, {0.0, 1.0, 0.0}));
    }
    for (u32 i = 0; i < 120; ++i) {
        world.step(*jobs);
        for (const BodyId id : bodies) {
            const BodyState state = world.state(id);
            REQUIRE(is_finite(state));
            REQUIRE_LT(length(state.velocity), 20.0f);
        }
    }
    // Ayrılmış olmalılar.
    const Vec3 between = to_vec3(world.state(bodies[0]).position - world.state(bodies[1]).position);
    REQUIRE_GT(length(between), 0.9f);
}

TEST_CASE(destroy_in_stack_is_clean) {
    const Hull ground = make_box({10.0f, 0.5f, 10.0f});
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init(test::small_world());
    test::add_body(world, ground, BodyType::fixed, {});
    std::vector<BodyId> bodies;
    for (u32 i = 0; i < 5; ++i) {
        bodies.push_back(test::add_body(world, box, BodyType::dynamic, {0.0, 1.0 + i, 0.0}));
    }
    for (u32 i = 0; i < 60; ++i) {
        world.step(*jobs);
    }
    REQUIRE_EQ(world.stats().manifolds, 5u);
    world.destroy_body(bodies[2]);
    world.step(*jobs);
    REQUIRE_EQ(world.stats().manifolds, 3u);
    for (u32 i = 0; i < 180; ++i) {
        world.step(*jobs);
    }
    // Üsttekiler bir kutu boyu iner.
    REQUIRE_EQ(world.stats().manifolds, 4u);
    REQUIRE_LE(std::abs(world.state(bodies[4]).position.y - 4.0), 0.01);
    REQUIRE_LE(std::abs(world.state(bodies[0]).position.y - 1.0), 0.01);
}

namespace {

// Büyük hareketli levhanın üstünde ve altında 32'den çok kutu: renkler tükenir, taşma kümesi dolar.
struct PlateScene {
    void fill(World& world) const {
        test::add_body(world, ground, BodyType::fixed, {0.0, -0.5, 0.0});
        for (u32 layer = 0; layer < 2; ++layer) {
            for (u32 i = 0; i < 49; ++i) {
                test::add_body(world, box, BodyType::dynamic,
                               {(i % 7) * 1.1 - 3.3, 0.25 + layer * 1.05, (i / 7) * 1.1 - 3.3});
            }
        }
        test::add_body(world, plate, BodyType::dynamic, {0.0, 0.775, 0.0});
        // Dünyayı dağıtan cisim: temaslar doğar, kaybolur, renkler değişir.
        test::add_body(world, plate, BodyType::dynamic, {0.0, 4.0, 0.0},
                       test::rotation_about({0.0f, 0.0f, 1.0f}, 0.4f), {0.0f, -4.0f, 0.0f});
    }

    Hull ground = make_box({20.0f, 0.5f, 20.0f});
    Hull box = make_box({0.25f, 0.25f, 0.25f});
    Hull plate = make_box({4.0f, 0.25f, 4.0f});
};

void require_disjoint_colors(const World& world, u32 fixed_body, std::vector<u32>& seen, u32& stamp) {
    const ContactSet& contacts = world.contacts();
    u32 listed = 0;
    for (u32 index = 0; index < ContactSet::color_count; ++index) {
        const ContactColor color = contacts.color(index);
        listed += color.count;
        ++stamp;
        for (u32 i = 0; i < color.count; ++i) {
            const Manifold& manifold = contacts.manifold(color.manifolds[i]);
            REQUIRE_GT(manifold.point_count, 0u);
            for (const u32 body : {manifold.body_a, manifold.body_b}) {
                if (index == ContactSet::overflow_color || body == fixed_body) {
                    continue;
                }
                REQUIRE_NE(seen[body], stamp);
                seen[body] = stamp;
            }
        }
    }
    // Noktası olan her yüzey tam bir listededir.
    REQUIRE_EQ(listed, world.stats().manifolds);
}

} // namespace

TEST_CASE(colors_are_disjoint) {
    const PlateScene scene;
    test::JobScope jobs(JobSystemDesc{.worker_count = 4});
    World world;
    world.init(test::small_world());
    scene.fill(world);
    std::vector<u32> seen(test::small_world().max_bodies, 0);
    u32 stamp = 0;
    u32 most_overflow = 0;
    u32 started = 0;
    u32 ended = 0;
    for (u32 i = 0; i < 300 / test::slow_divisor; ++i) {
        if (i % 100 == 10) {
            // Üst katın bir sütunu levhadan kopar, bir sütunu komşusuna çarpar.
            for (u32 row = 0; row < 7; ++row) {
                world.set_velocity({56 + row * 7, 1}, {0.0f, 6.0f, 0.0f}, {});
                world.set_velocity({54 + row * 7, 1}, {-6.0f, 0.0f, 0.0f}, {});
            }
        }
        if (i == 20) {
            world.destroy_body({5, 1});
            world.destroy_body({60, 1});
        }
        world.step(*jobs);
        require_disjoint_colors(world, 0, seen, stamp);
        most_overflow =
            world.stats().overflow_manifolds > most_overflow ? world.stats().overflow_manifolds : most_overflow;
        started += i > 10 ? world.stats().new_pairs : 0;
        ended += world.stats().ended_pairs;
    }
    REQUIRE_GT(most_overflow, 32u);
    REQUIRE_GT(started, 0u);
    REQUIRE_GT(ended, 0u);
    REQUIRE_EQ(world.stats().dropped_manifolds, 0u);
}

TEST_CASE(overflow_solves_the_same_with_any_workers) {
    const PlateScene scene;
    u64 expected = 0;
    for (const u32 worker_count : {1u, 7u}) {
        test::JobScope jobs(JobSystemDesc{.worker_count = worker_count});
        World world;
        world.init(test::small_world());
        scene.fill(world);
        for (u32 i = 0; i < 100 / test::slow_divisor; ++i) {
            world.step(*jobs);
        }
        REQUIRE_GT(world.stats().overflow_manifolds, 0u);
        if (worker_count == 1) {
            expected = world.state_hash();
        }
        REQUIRE_EQ(world.state_hash(), expected);
    }
}
