#pragma once

#include "support/job_scope.h"
#include "wimble/core/types.h"
#include "wimble/ecs/schedule.h"
#include "wimble/ecs/world.h"

namespace wimble::test {

// The shared components of the tests. None has padding bytes, the hash looks at all bytes.
struct Id {
    u64 value;
};
struct Number {
    u64 value;
};
struct Position {
    f32 x;
    f32 z;
};
struct Velocity {
    f32 x;
    f32 z;
};
struct Bytes3 {
    u8 values[3];
};
struct Aligned {
    alignas(64) u8 values[64];
};
struct Large {
    u32 values[750]; // a few fit in a chunk
};
struct Huge {
    u8 values[9000]; // one fits in a chunk
};
struct Tag {};
struct OtherTag {};

// Called at the start of each test, repeating it does no harm.
void register_components();

// The entity handles and component bytes in chunk order.
[[nodiscard]] u64 digest(const World& world);

// Do the entity table and the chunk rows point at each other, do the counts match, is there an empty chunk left.
void require_consistent(const World& world);

// Runs a single system named "suspect" in a world with one entity. body(SystemContext&, World&, Entity). The components
// must already be registered.
template <class F>
void run_one_system(const SystemAccess& access, const F& body) {
    JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init();
    const Entity entity = world.create_entity(Number{1});
    Schedule schedule;
    schedule.init(world, *jobs);
    World* const target = &world;
    schedule.add_system("suspect", access, [target, entity, &body](SystemContext& context) {
        body(context, *target, entity);
    });
    schedule.build();
    schedule.update();
}

} // namespace wimble::test
