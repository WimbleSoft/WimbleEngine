#include "wimble/ecs/component.h"

namespace wimble {

namespace {

constinit ComponentInfo g_components[max_components] = {};
constinit u32 g_component_count = 0;

// FNV-1a.
u64 hash_name(const char* name) {
    u64 hash = 0xCBF29CE484222325;
    for (; *name != '\0'; ++name) {
        hash ^= static_cast<u8>(*name);
        hash *= 0x100000001B3;
    }
    return hash;
}

} // namespace

u32 detail::register_component(u32 current, const char* name, usize size) {
    const u64 id = hash_name(name);
    if (current != unregistered_component) {
        const ComponentInfo& known = g_components[current];
        WIMBLE_CHECK(known.id == id, "component '%s' is registered again as '%s'", known.name, name);
        return current;
    }
    for (u32 i = 0; i < g_component_count; ++i) {
        WIMBLE_CHECK(g_components[i].id != id, "component name '%s' collides with '%s'", name, g_components[i].name);
    }
    WIMBLE_CHECK(g_component_count < max_components, "component '%s' exceeds the limit of %u types", name,
                 max_components);
    g_components[g_component_count] = {name, id, static_cast<u32>(size)};
    return g_component_count++;
}

const ComponentInfo& component_info(u32 component) {
    WIMBLE_CHECK(component < g_component_count, "component type is not registered");
    return g_components[component];
}

} // namespace wimble
