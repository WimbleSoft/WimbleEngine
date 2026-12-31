// Cases expected to end the process: the structural lock, the limits, the setup order and handles from the wrong owner.
// What is tried briefly in a module's own test is in that file.
#include "ecs/ecs_support.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/ecs/schedule.h"

#include <atomic>
#include <optional>
#include <thread>

using namespace wimble;
using test::Id;
using test::Number;
using test::Tag;

// --- Structural lock ---

namespace {

int g_object = 0;

} // namespace

CHILD_CASE(child_ecs_adds_in_a_system) {
    test::register_components();
    test::run_one_system(SystemAccess(), [](SystemContext&, World& world, Entity entity) { world.add<Tag>(entity); });
}

CHILD_CASE(child_ecs_removes_in_a_system) {
    test::register_components();
    test::run_one_system(SystemAccess(),
                         [](SystemContext&, World& world, Entity entity) { world.remove<Number>(entity); });
}

CHILD_CASE(child_ecs_adds_a_resource_in_a_system) {
    test::register_components();
    test::run_one_system(SystemAccess(),
                         [](SystemContext&, World& world, Entity) { (void)world.add_resource("late", g_object); });
}

CHILD_CASE(child_ecs_destroys_in_for_each_chunk) {
    test::register_components();
    World world;
    world.init();
    const Entity entity = world.create_entity(Number{1});
    world.for_each_chunk(world.query<const Number>(),
                         [&](const ChunkView&, const Number*) { world.destroy_entity(entity); });
}

// The end of the inner iteration must not release the lock of the outer one.
CHILD_CASE(child_ecs_destroys_after_an_inner_iteration) {
    test::register_components();
    World world;
    world.init();
    world.create_entity(Number{1});
    const auto numbers = world.query<const Number>();
    world.for_each(numbers, [&](Entity entity, const Number&) {
        world.for_each(numbers, [](Entity, const Number&) {});
        world.destroy_entity(entity);
    });
}

CHILD_CASE(child_ecs_world_destroyed_while_iterating) {
    test::register_components();
    World world;
    world.init();
    world.create_entity(Number{1});
    world.for_each(world.query<const Number>(), [&world](Entity, const Number&) { world.destroy(); });
}

CHILD_CASE(child_ecs_updates_while_iterating) {
    test::register_components();
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init();
    world.create_entity(Number{1});
    Schedule schedule;
    schedule.init(world, *jobs);
    schedule.build();
    world.for_each(world.query<const Number>(), [&](Entity, const Number&) { schedule.update(); });
}

TEST_CASE(ecs_every_structural_change_is_locked) {
    test::require_child_stops("child_ecs_adds_in_a_system", "component added while systems run");
    test::require_child_stops("child_ecs_removes_in_a_system", "component removed while systems run");
    test::require_child_stops("child_ecs_adds_a_resource_in_a_system", "resource added while systems run");
    test::require_child_stops("child_ecs_destroys_in_for_each_chunk", "entity destroyed while systems run");
    test::require_child_stops("child_ecs_destroys_after_an_inner_iteration", "entity destroyed while systems run");
    test::require_child_stops("child_ecs_world_destroyed_while_iterating", "world destroyed while systems run");
    test::require_child_stops("child_ecs_updates_while_iterating", "schedule updated while systems run");
}

// --- Limits and setup order ---

CHILD_CASE(child_ecs_system_added_after_build) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init();
    Schedule schedule;
    schedule.init(world, *jobs);
    schedule.build();
    schedule.add_system("late", SystemAccess(), [](SystemContext&) {});
}

CHILD_CASE(child_ecs_too_many_systems) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init();
    Schedule schedule;
    schedule.init(world, *jobs, {.max_systems = 1});
    schedule.add_system("fits", SystemAccess(), [](SystemContext&) {});
    schedule.add_system("one too many", SystemAccess(), [](SystemContext&) {});
}

CHILD_CASE(child_ecs_update_before_build) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init();
    Schedule schedule;
    schedule.init(world, *jobs);
    schedule.update();
}

CHILD_CASE(child_ecs_world_init_twice) {
    World world;
    world.init();
    world.init();
}

CHILD_CASE(child_ecs_too_many_archetypes) {
    test::register_components();
    World world;
    world.init({.max_archetypes = 2});
    world.create_entity(Number{});
    world.create_entity(Tag{});
    world.create_entity(Number{}, Tag{});
}

CHILD_CASE(child_ecs_too_many_resources) {
    World world;
    world.init();
    static int objects[World::max_resources + 1];
    for (int& object : objects) {
        (void)world.add_resource("resource", object);
    }
}

TEST_CASE(ecs_limits_and_setup_order_are_checked) {
    test::require_child_stops("child_ecs_system_added_after_build", "'late' added after build");
    test::require_child_stops("child_ecs_too_many_systems", "'one too many' exceeds the limit of 1");
    test::require_child_stops("child_ecs_update_before_build", "schedule is not built");
    test::require_child_stops("child_ecs_world_init_twice", "world is already initialized");
    test::require_child_stops("child_ecs_too_many_archetypes", "world is full: 2 archetypes");
    test::require_child_stops("child_ecs_too_many_resources", "exceeds the limit of 64");
}

// --- Another worker ---

namespace {

// While the system's body waits, a job that is not part of the system calls use(SystemContext&, Commands&) on another
// worker.
template <class F>
void run_in_a_foreign_job(const F& use) {
    test::JobScope jobs(JobSystemDesc{.worker_count = 2});
    World world;
    world.init();
    JobSystem* const system = &*jobs;
    Schedule schedule;
    schedule.init(world, *jobs);
    schedule.add_system("suspect", SystemAccess(), [&use, system](SystemContext& context) {
        std::atomic<bool> started{false};
        JobCounter counter;
        const F* const function = &use;
        SystemContext* const target = &context;
        Commands* const commands = &context.commands();
        std::atomic<bool>* const flag = &started;
        system->submit(&counter, [function, target, commands, flag](u32) {
            flag->store(true);
            (*function)(*target, *commands);
        });
        // wait could run the job on this worker, so first the other one is expected to take it.
        while (!started.load()) {
            std::this_thread::yield();
        }
        system->wait(counter);
    });
    schedule.build();
    schedule.update();
}

} // namespace

CHILD_CASE(child_ecs_parallel_for_from_a_foreign_job) {
    run_in_a_foreign_job(
        [](SystemContext& context, Commands&) { context.parallel_for(1, 1, [](usize, usize, Commands&) {}); });
}

TEST_CASE(ecs_context_belongs_to_its_system) {
    test::require_child_stops("child_ecs_parallel_for_from_a_foreign_job", "outside its body and parts");
}

#if defined(WIMBLE_ASSERTS)

CHILD_CASE(child_ecs_records_from_another_worker) {
    run_in_a_foreign_job([](SystemContext&, Commands& commands) { commands.create_entity(); });
}

TEST_CASE(ecs_commands_are_recorded_by_their_worker) {
    test::require_child_stops("child_ecs_records_from_another_worker", "commands recorded from another worker");
}

// --- Going around the context ---

CHILD_CASE(child_ecs_for_each_around_the_context) {
    test::register_components();
    test::run_one_system(SystemAccess(), [](SystemContext&, World& world, Entity) {
        world.for_each(Query<>(), [](Entity) {});
    });
}

CHILD_CASE(child_ecs_for_each_chunk_around_the_context) {
    test::register_components();
    test::run_one_system(SystemAccess(), [](SystemContext&, World& world, Entity) {
        world.for_each_chunk(Query<>(), [](const ChunkView&) {});
    });
}

TEST_CASE(ecs_systems_iterate_through_their_context) {
    test::require_child_stops("child_ecs_for_each_around_the_context", "systems iterate through SystemContext");
    test::require_child_stops("child_ecs_for_each_chunk_around_the_context", "systems iterate through SystemContext");
}

// --- Someone else's PendingEntity ---

CHILD_CASE(child_ecs_pending_entity_of_an_earlier_update) {
    test::register_components();
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init();
    std::optional<PendingEntity> kept;
    Schedule schedule;
    schedule.init(world, *jobs);
    schedule.add_system("suspect", SystemAccess(), [&kept](SystemContext& context) {
        // Since the arena is reset, the stream of the second round is at the same address as the first one's.
        const PendingEntity created = context.commands().create_entity(Id{1});
        if (kept) {
            context.commands().add<Number>(*kept, {7});
        }
        kept = created;
    });
    schedule.build();
    schedule.update();
    schedule.update();
}

CHILD_CASE(child_ecs_pending_entity_of_another_schedule) {
    test::register_components();
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init();
    std::optional<PendingEntity> kept;
    // Both writers have number 1, only their memory is separate.
    Schedule first;
    first.init(world, *jobs);
    first.add_system("first", SystemAccess(),
                     [&kept](SystemContext& context) { kept = context.commands().create_entity(Id{1}); });
    first.build();
    Schedule second;
    second.init(world, *jobs);
    second.add_system("second", SystemAccess(),
                      [&kept](SystemContext& context) { context.commands().add<Number>(*kept, {7}); });
    second.build();
    first.update();
    second.update();
}

TEST_CASE(ecs_pending_entity_is_only_used_by_its_writer) {
    test::require_child_stops("child_ecs_pending_entity_of_an_earlier_update", "belongs to other commands");
    test::require_child_stops("child_ecs_pending_entity_of_another_schedule", "belongs to other commands");
}

// --- Query of another world ---

CHILD_CASE(child_ecs_query_of_another_world) {
    test::register_components();
    World first;
    World second;
    first.init();
    second.init();
    first.create_entity(Number{1});
    second.for_each(first.query<const Number>(), [](Entity, const Number&) {});
}

// Even if the same object is initialized again it is a new world.
CHILD_CASE(child_ecs_query_from_before_destroy) {
    test::register_components();
    World world;
    world.init();
    const auto old = world.query<const Number>();
    world.destroy();
    world.init();
    world.for_each_chunk(old, [](const ChunkView&, const Number*) {});
}

CHILD_CASE(child_ecs_query_of_a_destroyed_world) {
    test::register_components();
    World world;
    world.init();
    const auto old = world.query<const Number>();
    world.destroy();
    world.for_each(old, [](Entity, const Number&) {});
}

CHILD_CASE(child_ecs_system_uses_a_query_of_another_world) {
    test::register_components();
    test::JobScope jobs(JobSystemDesc{.worker_count = 1});
    World first;
    World second;
    first.init();
    second.init();
    const auto numbers = first.query<const Number>();
    Schedule schedule;
    schedule.init(second, *jobs);
    schedule.add_system("suspect", SystemAccess().read<Number>(), [numbers](SystemContext& context) {
        context.for_each(numbers, [](Entity, const Number&) {});
    });
    schedule.build();
    schedule.update();
}

TEST_CASE(ecs_query_is_only_used_in_its_world) {
    for (const char* const name :
         {"child_ecs_query_of_another_world", "child_ecs_query_from_before_destroy",
          "child_ecs_query_of_a_destroyed_world", "child_ecs_system_uses_a_query_of_another_world"}) {
        test::require_child_stops(name, "query belongs to another world");
    }
}

// --- Unregistered component ---

namespace {

struct NeverRegistered {
    int value;
};

} // namespace

CHILD_CASE(child_ecs_unregistered_component) {
    World world;
    world.init();
    world.create_entity(NeverRegistered{1});
}

TEST_CASE(ecs_unregistered_component_is_caught) {
    test::require_child_stops("child_ecs_unregistered_component", "is not registered");
}

#endif
