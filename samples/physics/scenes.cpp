#include "physics/scenes.h"

#include "wimble/core/assert.h"
#include "wimble/physics/hull.h"

namespace samples::physics {

using namespace wimble;
using namespace wimble::physics;

namespace {

// Gövdeler şekli kopyalamaz, bu yüzden boyu değişmeyen kutu program boyunca durur.
const Hull& unit_box() {
    static const Hull box = make_box({0.5f, 0.5f, 0.5f});
    return box;
}
// Her sahneye yeter: piramitlerin arası ne olursa olsun zemin aynı.
constexpr f32 ground_half_size = 100.0f;
const Hull& ground_box() {
    static const Hull box = make_box({ground_half_size, 0.5f, ground_half_size});
    return box;
}

const Hull& thrown_box() {
    static const Hull box = make_box({thrown_box_half_size, thrown_box_half_size, thrown_box_half_size});
    return box;
}

void add_box(World& world, const Hull& hull, BodyType type, const DVec3& position, f32 density = 1000.0f,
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
    const BodyId id = world.create_body(body);
    WIMBLE_CHECK(id.generation != 0, "scene does not fit into the physics world");
}

} // namespace

void build_pyramids(World& world, u32 pyramids, u32 base) {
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
        const f64 center_x = (pyramid % columns - middle) * spacing_x;
        const f64 center_z = (pyramid / columns - middle) * spacing_z;
        for (u32 row = 0; row < base; ++row) {
            const u32 count = base - row;
            for (u32 i = 0; i < count; ++i) {
                add_box(world, unit_box(), BodyType::dynamic,
                        {center_x + i - 0.5 * (count - 1), 0.5 + row, center_z});
            }
        }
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

void throw_boxes(World& world) {
    // Adımda 1 m yol alırlar, bu yüzden ilk temas derin olabilir. 20. adımın sonunda S1'in ön yüzüne (z = 8) 25 cm girmiş
    // olurlar: yanlardaki örtüşme daha büyüktür ve temasın normali hareketin yönünde kalır.
    constexpr f64 start_z = 8.0 + 19.75 + 1.0;
    // Yayın tepesi de o andadır: küp altıncı ve yedinci sıraları, y = 5 ile 7 arasını, tam karşılar.
    constexpr f64 start_y = 6.0 - 0.538;
    constexpr f32 rise_speed = 3.27f;
    constexpr f64 column_spacing = 12.0;
    constexpr f32 density = 62.5f; // 8 metreküpte 500 kg
    for (u32 i = 0; i < thrown_box_count; ++i) {
        const f64 x = (i - 0.5 * (thrown_box_count - 1)) * column_spacing;
        add_box(world, thrown_box(), BodyType::dynamic, {x, start_y, start_z}, density, {0.0f, rise_speed, -60.0f});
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
