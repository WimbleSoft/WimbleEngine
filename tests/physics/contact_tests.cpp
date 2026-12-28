#include "physics/physics_support.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/contacts.h"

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

// Tek çift ve onu tutan küme.
struct OnePair {
    OnePair(const Hull& a, const Hull& b) : shapes{make_shape(a, 0), make_shape(b, 1)} {
        REQUIRE(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 1 * mib}));
        contacts.init(arena, 4, 4, 2, 2);
        REQUIRE_EQ(contacts.add(pair_key(0, 1), shapes), 0u);
    }
    ContactPair& pair() { return contacts.pair(0); }
    Manifold& manifold() { return contacts.manifold(contacts.pair(0).manifold); }
    bool refresh(const BodyRecord& a, const BodyRecord& b) {
        return refresh_contact(pair(), manifold(), a, b, shapes);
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
            }
        }
        REQUIRE_EQ(contacts.count(), reference.size());
        REQUIRE_EQ(contacts.has(key), reference.contains(key));
    }
    REQUIRE_GT(reference.size(), 0u);
    std::set<u32> manifolds;
    for (const auto& [key, index] : reference) {
        REQUIRE(contacts.has(key));
        const ContactPair& pair = contacts.pair(index);
        REQUIRE_EQ(pair_key(pair.shape_a, pair.shape_b), key);
        manifolds.insert(pair.manifold);
    }
    REQUIRE_EQ(manifolds.size(), reference.size());
}

TEST_CASE(contact_is_measured_from_the_larger_shape) {
    const Hull small = make_box({0.2f, 0.2f, 0.2f});
    const Hull ground = make_box({50.0f, 0.5f, 50.0f});
    OnePair test_pair(small, ground);
    REQUIRE_EQ(test_pair.pair().shape_a, 1u);

    // 0,57 derece dönüş küçük kutunun köşesini birkaç milimetre oynatır, zeminin ucunu yarım metre.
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
    // 20 mm'ye kadar yalnızca uzaklık yenilenir, daha fazlasında yüzey.
    REQUIRE(test_pair.refresh(lower, at({1000.015, 1.002, 0.0})));
    for (const ManifoldPoint& point : test_pair.manifold().points) {
        REQUIRE_LE(std::abs(point.separation - 0.002f), 1e-5f);
    }
    REQUIRE(!test_pair.refresh(lower, at({1000.025, 1.002, 0.0})));
    // Hareket ilk tam hesaptan değil, sonuncusundan ölçülür.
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
    // Biraz kayıp dönen kutunun köşeleri aynı köşelerdir.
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
    // Ayrılıp yeniden değen yüzey eski impulsu taşımaz.
    REQUIRE(!test_pair.refresh(lower, at({0.0, 2.0, 0.0})));
    REQUIRE_EQ(test_pair.pair().point_count, 0u);
    REQUIRE(!test_pair.refresh(lower, at({0.0, 1.0, 0.0})));
    REQUIRE_EQ(test_pair.pair().point_count, 4u);
    for (const ManifoldPoint& point : test_pair.manifold().points) {
        REQUIRE_EQ(point.normal_impulse, 0.0f);
    }
}

TEST_CASE(contact_without_points_waits_for_the_gap) {
    const Hull box = make_box({0.5f, 0.5f, 0.5f});
    OnePair test_pair(box, box);
    const BodyRecord lower = at({0.0, 0.0, 0.0});
    REQUIRE(!test_pair.refresh(lower, at({0.0, 1.1, 0.0})));
    REQUIRE_EQ(test_pair.pair().point_count, 0u);
    // Boşluk 100 mm: 80 mm yaklaşana kadar temas kurulamaz.
    REQUIRE(test_pair.refresh(lower, at({0.0, 1.03, 0.0})));
    REQUIRE(!test_pair.refresh(lower, at({0.0, 1.015, 0.0})));
    REQUIRE_EQ(test_pair.pair().point_count, 4u);
}

TEST_CASE(contact_uses_shape_offsets) {
    // İki gövde de dönük ve şekilleri merkezden kaymış, ama şekiller dünyada üst üste duruyor.
    const Hull lower_box = make_box({0.6f, 0.5f, 0.6f});
    const Hull upper_box = make_box({0.5f, 0.5f, 0.5f});
    OnePair test_pair(lower_box, upper_box);
    std::mt19937 random(32);
    for (u32 i = 0; i < 2; ++i) {
        test_pair.shapes[i].offset = test::random_vec3(random);
        test_pair.shapes[i].rotation = test::random_rotation(random);
    }
    // Gövdenin duruşu, şekli verilen yere eksenlerine hizalı koyacak biçimde.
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
