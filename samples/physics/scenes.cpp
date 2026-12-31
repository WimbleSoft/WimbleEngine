#include "physics/scenes.h"

#include "wimble/core/assert.h"
#include "wimble/physics/hull.h"

namespace samples::physics {

using namespace wimble;
using namespace wimble::physics;

namespace {

// Bodies do not copy the shape, so a box whose size does not change stays for the whole program.
const Hull& unit_box() {
    static const Hull box = make_box({0.5f, 0.5f, 0.5f});
    return box;
}
// Enough for every scene: the ground is the same whatever the distance between the pyramids.
constexpr f32 ground_half_size = 100.0f;
const Hull& ground_box() {
    static const Hull box = make_box({ground_half_size, 0.5f, ground_half_size});
    return box;
}

const Hull& thrown_box() {
    static const Hull box = make_box({thrown_box_half_size, thrown_box_half_size, thrown_box_half_size});
    return box;
}

void add_box(const BodySink& world, const Hull& hull, BodyType type, const DVec3& position, f32 density = 1000.0f,
             const Vec3& velocity = {}) {
    ShapeDesc shape;
    shape.hull = &hull;
    shape.density = density;
    BodyDesc body;
    body.type = type;
    body.position = position;
    body.velocity = velocity;
    body.shapes = &shape;
    body.shape_count = 1;
    world.add(body);
}

void add_pyramid(const BodySink& world, f64 center_x, f64 center_z, u32 base) {
    for (u32 row = 0; row < base; ++row) {
        const u32 count = base - row;
        for (u32 i = 0; i < count; ++i) {
            add_box(world, unit_box(), BodyType::dynamic, {center_x + i - 0.5 * (count - 1), 0.5 + row, center_z});
        }
    }
}

} // namespace

BodySink::BodySink(World& world)
    : context_(&world), add_([](void* context, const BodyDesc& body) {
          const BodyId id = static_cast<World*>(context)->create_body(body);
          WIMBLE_CHECK(id.generation != 0, "scene does not fit into the physics world");
      }) {}

void build_pyramids(const BodySink& world, u32 pyramids, u32 base) {
    u32 columns = 1;
    while (columns * columns < pyramids) {
        ++columns;
    }
    const f64 spacing_x = base + 2.0;
    const f64 spacing_z = 3.0;
    const f64 middle = 0.5 * (columns - 1);
    WIMBLE_CHECK(0.5 * columns * spacing_x < ground_half_size && 0.5 * columns * spacing_z < ground_half_size,
                 "%u pyramids do not fit on the ground", pyramids);

    add_box(world, ground_box(), BodyType::fixed, {0.0, -0.5, 0.0});
    for (u32 pyramid = 0; pyramid < pyramids; ++pyramid) {
        add_pyramid(world, (pyramid % columns - middle) * spacing_x, (pyramid / columns - middle) * spacing_z, base);
    }
}

void topple_pyramids(World& world, u32 pyramids, u32 base) {
    const u32 boxes = base * (base + 1) / 2;
    for (u32 pyramid = 0; pyramid < pyramids; ++pyramid) {
        for (u32 i = 0; i < base; ++i) {
            world.set_velocity({1 + pyramid * boxes + i, 1}, {0.0f, 0.0f, 20.0f}, {});
        }
    }
}

void throw_boxes(const BodySink& world, f64 front_z) {
    // They travel 1 m per step, so the first contact can be deep. At the end of step 20 they are 25 cm into the front
    // face: the overlap at the sides is larger, and the contact normal stays in the direction of motion.
    const f64 start_z = front_z + 19.75 + 1.0;
    // The top of the arc is at that moment too: the cube meets the sixth and seventh rows, between y = 5 and 7,
    // exactly.
    constexpr f64 start_y = 6.0 - 0.538;
    constexpr f32 rise_speed = 3.27f;
    constexpr f64 column_spacing = 12.0;
    constexpr f32 density = 62.5f; // 500 kg in 8 cubic meters
    for (u32 i = 0; i < thrown_box_count; ++i) {
        const f64 x = (i - 0.5 * (thrown_box_count - 1)) * column_spacing;
        add_box(world, thrown_box(), BodyType::dynamic, {x, start_y, start_z}, density, {0.0f, rise_speed, -60.0f});
    }
}

u32 run_until_asleep(World& world, JobSystem& jobs, u32 most_steps) {
    u32 steps = 0;
    while (steps < most_steps && world.awake_count() != 0) {
        world.step(jobs);
        ++steps;
    }
    return steps;
}

void build_sleeping_field(World& world, JobSystem& jobs, u32 piles, u32 balls, bool has_ground) {
    constexpr u32 columns = 40;
    constexpr u32 rows = 50;
    constexpr f64 spacing_x = 4.8;
    constexpr f64 spacing_z = 3.0;
    constexpr u32 pile_base = 4;
    constexpr u32 piles_at_once = 400;
    WIMBLE_CHECK(piles <= columns * rows && balls <= rows / 5, "%u piles and %u balls do not fit on the ground", piles,
                 balls);
    const auto row_z = [](u32 row) { return (row - 0.5 * (rows - 1)) * spacing_z; };

    if (!has_ground) {
        add_box(world, ground_box(), BodyType::fixed, {0.0, -0.5, 0.0});
    }
    for (u32 pile = 0; pile < piles; ++pile) {
        add_pyramid(world, (pile % columns - 0.5 * (columns - 1)) * spacing_x, row_z(pile / columns), pile_base);
        if ((pile + 1) % piles_at_once == 0 || pile + 1 == piles) {
            run_until_asleep(world, jobs, 1200);
            WIMBLE_CHECK(world.awake_count() == 0, "%u bodies did not fall asleep", world.awake_count());
        }
    }

    for (u32 i = 0; i < balls; ++i) {
        ShapeDesc shape;
        shape.type = ShapeType::sphere;
        shape.radius = 0.3f;
        BodyDesc ball;
        ball.position = {-90.0, 0.3, row_z(i * 5) + 0.5 * spacing_z};
        ball.velocity = {5.0f, 0.0f, 0.0f};
        ball.shapes = &shape;
        ball.shape_count = 1;
        WIMBLE_CHECK(world.create_body(ball).generation != 0, "scene does not fit into the physics world");
    }
}

WorldDesc pyramid_world() {
    WorldDesc desc;
    desc.max_bodies = 2048;
    desc.max_awake = 2048;
    desc.max_shapes = 2048;
    desc.max_pairs = 32768;
    desc.max_manifolds = 32768;
    desc.allow_sleep = false;
    return desc;
}

} // namespace samples::physics
