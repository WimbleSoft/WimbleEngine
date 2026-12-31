#include "ecs/ecs_support.h"
#include "support/test.h"
#include "wimble/ecs/component.h"
#include "wimble/ecs/world.h"

#include <string>
#include <utility>
#include <vector>

using namespace wimble;

namespace {

struct Named {
    u32 value;
};
struct OtherNamed {
    u32 value;
};
struct EmptyNamed {};

} // namespace

TEST_CASE(ecs_component_registration_is_repeatable) {
    const u32 index = register_component<Named>("a");
    const u32 other = register_component<EmptyNamed>("b");
    REQUIRE_NE(index, other);
    REQUIRE_EQ(register_component<Named>("a"), index);
    REQUIRE_EQ(component_index<Named>(), index);
    // The id can be used in saved files, the hash must not change: the published value of FNV-1a.
    REQUIRE_EQ(component_info(index).id, 0xAF63DC4C8601EC8Cu);
    REQUIRE_EQ(component_info(index).size, sizeof(Named));
    REQUIRE_EQ(component_info(other).size, 0);
}

// --- Cases expected to end the process ---

CHILD_CASE(child_ecs_name_used_by_two_types) {
    register_component<Named>("shared_name");
    register_component<OtherNamed>("shared_name");
}

CHILD_CASE(child_ecs_type_with_two_names) {
    register_component<Named>("first_name");
    register_component<Named>("second_name");
}

TEST_CASE(ecs_component_names_must_be_unique) {
    test::require_child_stops("child_ecs_name_used_by_two_types", "'shared_name' collides with 'shared_name'");
    test::require_child_stops("child_ecs_type_with_two_names", "'first_name' is registered again as 'second_name'");
}

namespace {

template <u32 N>
struct Numbered {
    u32 value;
};

using RegisterFunction = u32 (*)(const char* name);

template <u32... Ns>
std::vector<RegisterFunction> numbered_registrations(std::integer_sequence<u32, Ns...>) {
    return {&register_component<Numbered<Ns>>...};
}

} // namespace

CHILD_CASE(child_ecs_registers_every_component) {
    const std::vector<RegisterFunction> functions =
        numbered_registrations(std::make_integer_sequence<u32, max_components + 1>{});
    std::vector<std::string> names;
    for (usize i = 0; i < functions.size(); ++i) {
        names.push_back("numbered_" + std::to_string(i));
    }
    for (u32 i = 0; i < max_components; ++i) {
        REQUIRE_EQ(functions[i](names[i].c_str()), i);
    }

    // The word borders of the mask and the last component.
    World world;
    world.init();
    const Entity entity =
        world.create_entity(Numbered<0>{10}, Numbered<63>{73}, Numbered<64>{74}, Numbered<255>{265});
    world.remove<Numbered<63>>(entity);
    REQUIRE(!world.has<Numbered<63>>(entity));
    REQUIRE(!world.has<Numbered<191>>(entity));
    REQUIRE_EQ(world.get<Numbered<0>>(entity).value, 10);
    REQUIRE_EQ(world.get<Numbered<64>>(entity).value, 74);
    REQUIRE_EQ(world.get<Numbered<255>>(entity).value, 265);
    const auto matching = world.query<const Numbered<255>, With<Numbered<64>>, Without<Numbered<63>>>();
    REQUIRE_EQ(matching.entity_count(), 1);
    const auto excluded = world.query<const Numbered<255>, Without<Numbered<64>>>();
    REQUIRE_EQ(excluded.entity_count(), 0);
    // Two entities differ only in the later words of the mask, the query must look at the last word too.
    world.create_entity(Numbered<0>{1});
    REQUIRE_EQ((world.query<const Numbered<0>>().entity_count()), 2);
    REQUIRE_EQ((world.query<const Numbered<0>, With<Numbered<255>>>().entity_count()), 1);
    REQUIRE_EQ((world.query<const Numbered<0>, With<Numbered<254>>>().entity_count()), 0);
    REQUIRE_EQ((world.query<const Numbered<0>, Without<Numbered<255>>>().entity_count()), 1);

    functions[max_components](names[max_components].c_str());
}

TEST_CASE(ecs_component_limit_is_256_types) {
    test::require_child_stops("child_ecs_registers_every_component", "exceeds the limit of 256 types");
}
