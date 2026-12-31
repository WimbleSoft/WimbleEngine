#pragma once

#include "wimble/core/assert.h"
#include "wimble/core/types.h"
#include "wimble/ecs/commands.h"
#include "wimble/ecs/component.h"
#include "wimble/ecs/entity.h"
#include "wimble/ecs/query.h"
#include "wimble/ecs/world.h"
#include "wimble/jobs/job_system.h"
#include "wimble/jobs/task_graph.h"
#include "wimble/memory/arena.h"

#include <atomic>
#include <new>
#include <type_traits>

namespace wimble {

class Schedule;
class SystemContext;

// Everything a system touches. Write includes read.
class SystemAccess {
public:
    template <class... Ts>
    SystemAccess& read() {
        (reads_.add(component_index<Ts>()), ...);
        return *this;
    }
    template <class... Ts>
    SystemAccess& write() {
        (writes_.add(component_index<Ts>()), ...);
        return *this;
    }
    template <class T>
    SystemAccess& read(const Resource<T>& resource) {
        resource_reads_ |= u64{1} << resource.index;
        return *this;
    }
    template <class T>
    SystemAccess& write(const Resource<T>& resource) {
        resource_writes_ |= u64{1} << resource.index;
        return *this;
    }

    [[nodiscard]] bool can_read(u32 component) const { return reads_.test(component) || writes_.test(component); }
    [[nodiscard]] bool can_write(u32 component) const { return writes_.test(component); }
    [[nodiscard]] bool can_read_resource(u32 index) const {
        return (((resource_reads_ | resource_writes_) >> index) & 1) != 0;
    }
    [[nodiscard]] bool can_write_resource(u32 index) const { return ((resource_writes_ >> index) & 1) != 0; }

    // There is no conflict if both read.
    [[nodiscard]] bool conflicts_with(const SystemAccess& other) const {
        return writes_.intersects(other.writes_) || writes_.intersects(other.reads_) ||
               reads_.intersects(other.writes_) ||
               (resource_writes_ & (other.resource_reads_ | other.resource_writes_)) != 0 ||
               (resource_reads_ & other.resource_writes_) != 0;
    }

private:
    ComponentMask reads_;
    ComponentMask writes_;
    u64 resource_reads_ = 0;
    u64 resource_writes_ = 0;
};

struct SystemId {
    u32 index;
};

struct SystemTimes {
    u64 wall_ns; // from start to end, including the jobs of other systems run while waiting
    u64 work_ns; // total of the body and the parts, waits excluded
};

namespace detail {

using SystemFunction = void (*)(const void* body, SystemContext& context);

struct alignas(64) SystemRecord {
    const char* name;
    SystemAccess access;
    SystemFunction function;
    const void* body;
    Schedule* schedule;
    u32 order;
    u64 wall_ns = 0;
    std::atomic<u64> work_ns{0};
};

} // namespace detail

// The system body's only door to the world, valid only while the body runs. A checked build catches undeclared access.
// Iteration and read calls can also be made from inside the parts.
class SystemContext {
public:
    SystemContext(const SystemContext&) = delete;
    SystemContext& operator=(const SystemContext&) = delete;

    // --- Iterating on the calling thread ---

    // function(const ChunkView&, Ts*...)
    template <class... Terms, class F>
    void for_each_chunk(const Query<Terms...>& query, const F& function) const {
        check_access(query);
        detail::visit_chunks(typename Query<Terms...>::Data{}, *query.state_, 0, detail::all_chunks, function);
    }
    // function(Entity, Ts&...)
    template <class... Terms, class F>
    void for_each(const Query<Terms...>& query, const F& function) const {
        check_access(query);
        detail::visit_rows(typename Query<Terms...>::Data{}, *query.state_, 0, detail::all_chunks, function);
    }
    // Chunk index of the query, the same signature as for_each_chunk. index < query.chunk_count().
    template <class... Terms, class F>
    void visit_chunk(const Query<Terms...>& query, usize index, const F& function) const {
        check_access(query);
        WIMBLE_ASSERT(index < query.chunk_count());
        detail::visit_chunks(typename Query<Terms...>::Data{}, *query.state_, index, index + 1, function);
    }

    // --- Parallel ---

    // The parts are the ranges [k * grain, min((k + 1) * grain, count)), and it returns when all are done.
    // function(usize begin, usize end, Commands&). It can also be called from inside a part, then the given writer is
    // closed. Inside a system this is used instead of JobSystem::parallel_for, otherwise the times come out short.
    template <class F>
    void parallel_for(usize count, usize grain, const F& function) {
        run_parts(
            count, grain,
            [](const void* body, usize begin, usize end, Commands& commands) {
                (*static_cast<const F*>(body))(begin, end, commands);
            },
            &function);
    }
    // function(const ChunkView&, Ts*..., Commands&). grain is a chunk count.
    template <class... Terms, class F>
    void parallel_for_each_chunk(const Query<Terms...>& query, usize grain, const F& function) {
        check_access(query);
        const QueryState* const state = query.state_;
        parallel_for(query.chunk_count(), grain, [state, &function](usize begin, usize end, Commands& commands) {
            detail::visit_chunks(typename Query<Terms...>::Data{}, *state, begin, end,
                                 [&function, &commands](const ChunkView& chunk, auto*... arrays) {
                                     function(chunk, arrays..., commands);
                                 });
        });
    }
    // function(Entity, Ts&..., Commands&). grain is a chunk count again.
    template <class... Terms, class F>
    void parallel_for_each(const Query<Terms...>& query, usize grain, const F& function) {
        check_access(query);
        const QueryState* const state = query.state_;
        parallel_for(query.chunk_count(), grain, [state, &function](usize begin, usize end, Commands& commands) {
            detail::visit_rows(typename Query<Terms...>::Data{}, *state, begin, end,
                               [&function, &commands](Entity entity, auto&... components) {
                                   function(entity, components..., commands);
                               });
        });
    }

    // --- Single access ---

    // get<const T> counts as a read, get<T> as a write.
    template <class T>
    [[nodiscard]] T& get(Entity entity) const {
        check_component<T>();
        return world_->component<T>(entity);
    }
    template <class T>
    [[nodiscard]] const T& read(const Resource<T>& resource) const {
        WIMBLE_ASSERT(system_->access.can_read_resource(resource.index),
                      "system '%s' reads resource '%s' without declaring it", system_->name,
                      world_->resource_name(resource.index));
        return *resource.object;
    }
    template <class T>
    [[nodiscard]] T& write(const Resource<T>& resource) const {
        WIMBLE_ASSERT(system_->access.can_write_resource(resource.index),
                      "system '%s' writes resource '%s' without declaring it", system_->name,
                      world_->resource_name(resource.index));
        return *resource.object;
    }

    // The body's own writer. Its commands are applied after those of the previous parallel call and before those of the
    // next. Closed inside the parts.
    [[nodiscard]] Commands& commands();

private:
    friend class Schedule;

    using PartFunction = void (*)(const void* body, usize begin, usize end, Commands& commands);

    SystemContext(World& world, JobSystem& jobs, detail::SystemRecord& system, detail::WorkerCommands* workers)
        : world_(&world), jobs_(&jobs), system_(&system), workers_(workers) {}

    void run_parts(usize count, usize grain, PartFunction function, const void* body);

    // Every iteration goes through here: does the query belong to this world, are its components declared.
    template <class... Terms>
    void check_access(const Query<Terms...>& query) const {
        world_->check_query(query);
        check_components(typename Query<Terms...>::Data{});
    }
    template <class... Ts>
    void check_components(detail::TypeList<Ts...>) const {
        (check_component<Ts>(), ...);
    }
    template <class T>
    void check_component() const {
        [[maybe_unused]] const u32 component = component_index<std::remove_const_t<T>>();
        if constexpr (std::is_const_v<T>) {
            WIMBLE_ASSERT(system_->access.can_read(component), "system '%s' reads component '%s' without declaring it",
                          system_->name, component_info(component).name);
        } else {
            WIMBLE_ASSERT(system_->access.can_write(component),
                          "system '%s' writes component '%s' without declaring it", system_->name,
                          component_info(component).name);
        }
    }

    World* world_;
    JobSystem* jobs_;
    detail::SystemRecord* system_;
    detail::WorkerCommands* workers_;
    detail::SystemPart* body_ = nullptr;
    u32 call_ = 0;
};

struct ScheduleDesc {
    u32 max_systems = 256;
    // Committed up front per worker. Which worker records how many commands changes from frame to frame; if all
    // commands of a frame fit here, nothing is ever committed while running.
    usize command_commit = 64 * kib;
};

// Set up once: init, add_system calls, build, then any number of updates. Conflicting systems keep the order they were
// added in, the others can run at the same time. The world and the job system must outlive it.
class Schedule {
public:
    Schedule() = default;
    ~Schedule();
    Schedule(const Schedule&) = delete;
    Schedule& operator=(const Schedule&) = delete;

    void init(World& world, JobSystem& jobs, const ScheduleDesc& desc = {});

    // body(SystemContext&). Stored by copy, its destructor is not called. name must stay valid.
    template <class F>
    SystemId add_system(const char* name, const SystemAccess& access, const F& body) {
        static_assert(std::is_trivially_destructible_v<F>, "system bodies are never destroyed");
        void* const memory = allocate(sizeof(F), alignof(F));
        new (memory) F(body);
        return add(name, access,
                   [](const void* stored, SystemContext& context) { (*static_cast<const F*>(stored))(context); },
                   memory);
    }

    void build();

    // From a worker of the job system. Runs all systems, then applies the recorded commands in order.
    void update();

    // The ones below are about the last update.
    [[nodiscard]] SystemTimes times(SystemId system) const;
    [[nodiscard]] u64 skipped_commands() const { return skipped_commands_; }

private:
    [[nodiscard]] void* allocate(usize bytes, usize alignment);
    SystemId add(const char* name, const SystemAccess& access, detail::SystemFunction function, const void* body);
    void init_command_arena(Arena& arena) const;
    void run_system(detail::SystemRecord& system, u32 worker);
    void apply_commands();
    void apply(detail::CommandHeader& header);

    World* world_ = nullptr;
    JobSystem* jobs_ = nullptr;
    Arena storage_;
    TaskGraph graph_;
    detail::SystemRecord* systems_ = nullptr;
    detail::WorkerCommands* workers_ = nullptr;
    usize command_commit_ = 0; // starting size per worker
    u32 worker_count_ = 0;
    u32 system_count_ = 0;
    u32 max_systems_ = 0;
    bool built_ = false;
    u64 skipped_commands_ = 0;
};

} // namespace wimble
