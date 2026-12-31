#pragma once

#include "wimble/core/types.h"
#include "wimble/ecs/component.h"
#include "wimble/ecs/entity.h"
#include "wimble/ecs/world.h"
#include "wimble/jobs/job_system.h"
#include "wimble/memory/arena.h"

#include <cstring>
#include <new>
#include <type_traits>

namespace wimble {

namespace detail {

class SystemPart;

enum class CommandKind : u32 { create, destroy, add, remove };

// Records are 8-byte aligned, bytes is the distance to the next record, values included.
struct CommandHeader {
    CommandKind kind;
    u32 bytes;
};

// Followed by count ComponentValues, and after them the values.
struct alignas(8) CreateCommand {
    CommandHeader header;
    Entity result; // written when applied, invalid until then
    u32 count;
};

// destroy, add and remove. The value sits after the record.
struct ComponentCommand {
    CommandHeader header;
    Entity entity;
    const CreateCommand* pending; // if not null the target is its result
    const void* value;
    u32 component;
};

struct CommandBlock {
    CommandBlock* next;
    usize used;
};

// The order of applying. call: even for what the system body records, parallel calls take a single odd number.
struct StreamKey {
    u32 system;
    u32 call;
    u64 begin; // first item of the part
};

struct CommandStream {
    StreamKey key;
    CommandStream* next;
    CommandBlock* first;
};

// Per worker. While one part waits, the same worker can record for other parts, so the streams are linked blocks taken
// from the arena. The arena is reset after applying.
struct alignas(64) WorkerCommands {
    Arena arena;
    CommandStream* streams = nullptr;
    SystemPart* current = nullptr; // the innermost part this worker is running
    u64 last_writer = 0; // number of the last writer made with this memory, also grows between updates
};

template <class T>
inline constexpr usize stored_bytes = std::is_empty_v<T> ? 0 : align_up(sizeof(T), 8);

} // namespace detail

// The entity that will exist once the commands are applied. It can only be a target for later commands of the writer
// that returned it.
class PendingEntity {
private:
    friend class Commands;

    PendingEntity(const detail::CreateCommand* command, const detail::WorkerCommands* memory, u64 writer)
        : command_(command), memory_(memory), writer_(writer) {}

    const detail::CreateCommand* command_;
    // The writer's identity. An address in the arena would not be enough: a reset arena gives the same address in the
    // next update.
    const detail::WorkerCommands* memory_;
    u64 writer_;
};

// Records structural changes, Schedule::update applies them when all systems are done. Used only in the part it was
// given to: a parallel_for opened inside the part cannot record. A command for a dead entity is skipped.
class Commands {
public:
    Commands(const Commands&) = delete;
    Commands& operator=(const Commands&) = delete;

    template <class... Ts>
    PendingEntity create_entity(const Ts&... components) {
        static_assert(detail::are_distinct<Ts...>, "a component is given twice");
        constexpr usize count = sizeof...(Ts);
        constexpr usize bytes = sizeof(detail::CreateCommand) + count * sizeof(ComponentValue) +
                                (usize{0} + ... + detail::stored_bytes<Ts>);
        u8* const memory = record(bytes);
        const auto* const command = new (memory) detail::CreateCommand{
            {detail::CommandKind::create, static_cast<u32>(bytes)}, {}, static_cast<u32>(count)};
        [[maybe_unused]] u8* value = memory + sizeof(detail::CreateCommand);
        [[maybe_unused]] u8* data = value + count * sizeof(ComponentValue);
        (store(value, data, components), ...);
        return {command, memory_, writer_};
    }

    void destroy_entity(Entity entity) { push(detail::CommandKind::destroy, entity, nullptr, 0, 0); }
    void destroy_entity(PendingEntity entity) {
        push(detail::CommandKind::destroy, {}, resolve(entity), 0, 0);
    }

    template <class T>
    void add(Entity entity, const T& value) {
        push_value(entity, nullptr, value);
    }
    template <class T>
    void add(PendingEntity entity, const T& value) {
        push_value({}, resolve(entity), value);
    }
    // Zeroed.
    template <class T>
    void add(Entity entity) {
        push(detail::CommandKind::add, entity, nullptr, component_index<T>(), 0);
    }
    template <class T>
    void add(PendingEntity entity) {
        push(detail::CommandKind::add, {}, resolve(entity), component_index<T>(), 0);
    }

    template <class T>
    void remove(Entity entity) {
        push(detail::CommandKind::remove, entity, nullptr, component_index<T>(), 0);
    }
    template <class T>
    void remove(PendingEntity entity) {
        push(detail::CommandKind::remove, {}, resolve(entity), component_index<T>(), 0);
    }

private:
    friend class detail::SystemPart;

    Commands(detail::WorkerCommands& memory, const JobSystem& jobs, u32 worker, const detail::StreamKey& key, bool open)
        : memory_(&memory), writer_(++memory.last_writer), jobs_(&jobs), key_(key), worker_(worker), open_(open) {}

    template <class T>
    static void store(u8*& value, u8*& data, [[maybe_unused]] const T& component) {
        new (value) ComponentValue{component_index<T>(), data};
        if constexpr (!std::is_empty_v<T>) {
            std::memcpy(data, &component, sizeof(T));
        }
        value += sizeof(ComponentValue);
        data += detail::stored_bytes<T>;
    }

    template <class T>
    void push_value(Entity entity, const detail::CreateCommand* pending, [[maybe_unused]] const T& value) {
        [[maybe_unused]] void* const target =
            push(detail::CommandKind::add, entity, pending, component_index<T>(), detail::stored_bytes<T>);
        if constexpr (!std::is_empty_v<T>) {
            std::memcpy(target, &value, sizeof(T));
        }
    }

    [[nodiscard]] const detail::CreateCommand* resolve(const PendingEntity& entity) const {
        WIMBLE_ASSERT(entity.memory_ == memory_ && entity.writer_ == writer_,
                      "pending entity belongs to other commands");
        return entity.command_;
    }

    // Returns the place where the value will be written, null if value_bytes is 0.
    void* push(detail::CommandKind kind, Entity entity, const detail::CreateCommand* pending, u32 component,
               usize value_bytes);
    [[nodiscard]] u8* record(usize bytes);
    [[nodiscard]] void* allocate(usize bytes);
    void add_block(usize bytes);
    // Later commands are sorted with the new key.
    void begin_stream(const detail::StreamKey& key);

    detail::WorkerCommands* memory_;
    u64 writer_; // unique within memory_
    const JobSystem* jobs_;
    detail::StreamKey key_;
    // Opened on the first command, a part that records no command uses no memory.
    detail::CommandStream* stream_ = nullptr;
    detail::CommandBlock* block_ = nullptr;
    usize block_left_ = 0;
    u32 worker_;
    bool open_;
};

} // namespace wimble
