#include "wimble/ecs/schedule.h"

#include "wimble/core/platform.h"
#include "wimble/memory/budget.h"

namespace wimble {

namespace {

constexpr usize storage_reserve_bytes = 64 * mib;
constexpr usize command_reserve_bytes = 256 * mib; // per worker, address space only

bool is_before(const detail::StreamKey& a, const detail::StreamKey& b) {
    if (a.system != b.system) {
        return a.system < b.system;
    }
    if (a.call != b.call) {
        return a.call < b.call;
    }
    return a.begin < b.begin;
}

detail::CommandStream* merge(detail::CommandStream* a, detail::CommandStream* b) {
    detail::CommandStream* first = nullptr;
    detail::CommandStream** tail = &first;
    while (a != nullptr && b != nullptr) {
        detail::CommandStream*& smaller = is_before(b->key, a->key) ? b : a;
        *tail = smaller;
        tail = &smaller->next;
        smaller = smaller->next;
    }
    *tail = a != nullptr ? a : b;
    return first;
}

// Merge sort on a linked list, needs no extra memory.
detail::CommandStream* sort_streams(detail::CommandStream* list) {
    detail::CommandStream* sorted[32] = {}; // list i is empty or 2^i long
    while (list != nullptr) {
        detail::CommandStream* run = list;
        list = list->next;
        run->next = nullptr;
        u32 i = 0;
        for (; sorted[i] != nullptr; ++i) {
            run = merge(sorted[i], run);
            sorted[i] = nullptr;
        }
        sorted[i] = run;
    }
    detail::CommandStream* result = nullptr;
    for (detail::CommandStream* const run : sorted) {
        result = merge(run, result);
    }
    return result;
}

} // namespace

namespace detail {

// The section of a system that runs as one job: its body or one parallel part. It registers as the worker's current
// part. Other jobs run by a waiting worker are nested on the stack, so the registration unwinds like the stack too.
class SystemPart {
public:
    SystemPart(const SystemContext& context, SystemRecord& system, WorkerCommands& slot, const JobSystem& jobs,
               u32 worker, u32 call, usize begin, bool open)
        : context_(&context), system_(&system), slot_(&slot), previous_(slot.current),
          commands_(slot, jobs, worker, {system.order, call, begin}, open), resumed_at_(platform::now_ns()) {
        slot.current = this;
    }
    ~SystemPart() {
        slot_->current = previous_;
        active_ns_ += platform::now_ns() - resumed_at_;
        system_->work_ns.fetch_add(active_ns_, std::memory_order_relaxed);
    }
    SystemPart(const SystemPart&) = delete;
    SystemPart& operator=(const SystemPart&) = delete;

    [[nodiscard]] const SystemContext* context() const { return context_; }
    [[nodiscard]] Commands& commands() { return commands_; }

    // While the part waits in a parallel_for its writer is closed and its time does not run.
    void suspend() {
        was_open_ = commands_.open_;
        commands_.open_ = false;
        active_ns_ += platform::now_ns() - resumed_at_;
    }
    void resume() {
        resumed_at_ = platform::now_ns();
        commands_.open_ = was_open_;
    }
    void begin_call(u32 call) { commands_.begin_stream({system_->order, call, 0}); }

private:
    const SystemContext* context_;
    SystemRecord* system_;
    WorkerCommands* slot_;
    SystemPart* previous_;
    Commands commands_;
    u64 resumed_at_;
    u64 active_ns_ = 0;
    bool was_open_ = false;
};

} // namespace detail

// --- SystemContext ---

Commands& SystemContext::commands() {
    return body_->commands();
}

void SystemContext::run_parts(usize count, usize grain, PartFunction function, const void* body) {
    detail::SystemPart* const outer = workers_[jobs_->worker_index()].current;
    WIMBLE_CHECK(outer != nullptr && outer->context() == this,
                 "system '%s' opened a parallel_for outside its body and parts", system_->name);
    // Inner calls can come from several parts at once: they take no number and cannot record commands.
    const bool nested = outer != body_;
    const u32 call = nested ? 0 : ++call_;
    outer->suspend();
    jobs_->parallel_for(count, grain, [&](usize begin, usize end, u32 worker) {
        detail::SystemPart part(*this, *system_, workers_[worker], *jobs_, worker, call, begin, !nested);
        function(body, begin, end, part.commands());
    });
    outer->resume();
    if (!nested) {
        outer->begin_call(++call_);
    }
}

// --- Schedule ---

Schedule::~Schedule() {
    for (u32 i = 0; i < worker_count_; ++i) {
        workers_[i].~WorkerCommands();
    }
}

void Schedule::init(World& world, JobSystem& jobs, const ScheduleDesc& desc) {
    WIMBLE_CHECK(world_ == nullptr, "schedule is already initialized");
    WIMBLE_CHECK(jobs.worker_count() != 0, "job system is not running");
    check_memory(storage_.init({.tag = MemoryTag::ecs, .reserve_bytes = storage_reserve_bytes}), MemoryTag::ecs,
                 storage_reserve_bytes);
    world_ = &world;
    jobs_ = &jobs;
    max_systems_ = desc.max_systems;
    command_commit_ = desc.command_commit;
    systems_ = static_cast<detail::SystemRecord*>(
        allocate(desc.max_systems * sizeof(detail::SystemRecord), alignof(detail::SystemRecord)));

    const u32 worker_count = jobs.worker_count();
    workers_ = static_cast<detail::WorkerCommands*>(
        allocate(worker_count * sizeof(detail::WorkerCommands), alignof(detail::WorkerCommands)));
    for (; worker_count_ < worker_count; ++worker_count_) {
        detail::WorkerCommands* const worker = new (&workers_[worker_count_]) detail::WorkerCommands;
        init_command_arena(worker->arena);
    }
}

void Schedule::init_command_arena(Arena& arena) const {
    check_memory(arena.init({.tag = MemoryTag::commands,
                             .reserve_bytes = command_reserve_bytes,
                             .initial_commit = command_commit_}),
                 MemoryTag::commands, command_commit_);
}

void* Schedule::allocate(usize bytes, usize alignment) {
    WIMBLE_CHECK(world_ != nullptr, "schedule is not initialized");
    void* const memory = storage_.alloc(bytes, alignment);
    check_memory(memory != nullptr, MemoryTag::ecs, bytes);
    return memory;
}

SystemId Schedule::add(const char* name, const SystemAccess& access, detail::SystemFunction function,
                       const void* body) {
    WIMBLE_CHECK(!built_, "system '%s' added after build", name);
    WIMBLE_CHECK(system_count_ < max_systems_, "system '%s' exceeds the limit of %u", name, max_systems_);
    new (&systems_[system_count_]) detail::SystemRecord{name, access, function, body, this, system_count_};
    return {system_count_++};
}

void Schedule::build() {
    WIMBLE_CHECK(world_ != nullptr && !built_, "schedule is not initialized or already built");
    u32 dependency_count = 0;
    for (u32 after = 0; after < system_count_; ++after) {
        for (u32 before = 0; before < after; ++before) {
            dependency_count += systems_[before].access.conflicts_with(systems_[after].access) ? 1u : 0u;
        }
    }
    check_memory(graph_.init(storage_, system_count_, dependency_count), MemoryTag::ecs,
                 dependency_count * sizeof(u32));
    // The node number is the same as the system number.
    for (u32 i = 0; i < system_count_; ++i) {
        graph_.add_task(
            [](void* context, u32 worker) {
                detail::SystemRecord& system = *static_cast<detail::SystemRecord*>(context);
                system.schedule->run_system(system, worker);
            },
            &systems_[i]);
    }
    for (u32 after = 0; after < system_count_; ++after) {
        for (u32 before = 0; before < after; ++before) {
            if (systems_[before].access.conflicts_with(systems_[after].access)) {
                graph_.add_dependency({before}, {after});
            }
        }
    }
    graph_.build();
    built_ = true;
}

void Schedule::update() {
    WIMBLE_CHECK(built_, "schedule is not built");
    world_->check_unlocked("schedule updated");
    world_->running_ = true;
    graph_.run(*jobs_);
    world_->running_ = false;
    apply_commands();
}

void Schedule::run_system(detail::SystemRecord& system, u32 worker) {
    const u64 start = platform::now_ns();
    system.work_ns.store(0, std::memory_order_relaxed);
    {
        SystemContext context(*world_, *jobs_, system, workers_);
        detail::SystemPart body(context, system, workers_[worker], *jobs_, worker, 0, 0, true);
        context.body_ = &body;
        system.function(system.body, context);
    }
    system.wall_ns = platform::now_ns() - start;
}

SystemTimes Schedule::times(SystemId system) const {
    WIMBLE_CHECK(system.index < system_count_, "unknown system %u", system.index);
    const detail::SystemRecord& record = systems_[system.index];
    return {record.wall_ns, record.work_ns.load(std::memory_order_relaxed)};
}

// --- Applying commands ---

void Schedule::apply_commands() {
    skipped_commands_ = 0;
    detail::CommandStream* streams = nullptr;
    for (u32 i = 0; i < worker_count_; ++i) {
        while (workers_[i].streams != nullptr) {
            detail::CommandStream* const stream = workers_[i].streams;
            workers_[i].streams = stream->next;
            stream->next = streams;
            streams = stream;
        }
    }
    for (const detail::CommandStream* stream = sort_streams(streams); stream != nullptr; stream = stream->next) {
        for (detail::CommandBlock* block = stream->first; block != nullptr; block = block->next) {
            u8* position = reinterpret_cast<u8*>(block + 1);
            u8* const end = position + block->used;
            while (position != end) {
                detail::CommandHeader& header = *reinterpret_cast<detail::CommandHeader*>(position);
                apply(header);
                position += header.bytes;
            }
        }
    }
    // Each arena keeps memory for the largest update it has seen. If a big load fell on a different worker each time,
    // the total would be multiplied by the worker count. So when half of the budget is full, grown arenas shrink to
    // their starting size. The limits: if a single update needs more than the budget the process still stops, and the
    // budget is shared by all Schedules in the process.
    const MemoryUsage usage = memory_usage(MemoryTag::commands);
    const bool crowded = usage.current > usage.limit / 2;
    for (u32 i = 0; i < worker_count_; ++i) {
        Arena& arena = workers_[i].arena;
        arena.reset();
        if (crowded && arena.committed() > command_commit_) {
            arena.destroy();
            init_command_arena(arena);
        }
    }
}

void Schedule::apply(detail::CommandHeader& header) {
    if (header.kind == detail::CommandKind::create) {
        detail::CreateCommand& command = reinterpret_cast<detail::CreateCommand&>(header);
        command.result = world_->create(reinterpret_cast<const ComponentValue*>(&command + 1), command.count);
        return;
    }
    const detail::ComponentCommand& command = reinterpret_cast<const detail::ComponentCommand&>(header);
    const Entity entity = command.pending != nullptr ? command.pending->result : command.entity;
    if (!world_->is_alive(entity)) {
        ++skipped_commands_;
        return;
    }
    if (header.kind == detail::CommandKind::destroy) {
        world_->destroy_entity(entity);
    } else if (header.kind == detail::CommandKind::add) {
        world_->add_component(entity, command.component, command.value);
    } else {
        world_->remove_component(entity, command.component);
    }
}

} // namespace wimble
