#pragma once

#include "wimble/core/types.h"
#include "wimble/math/quat.h"
#include "wimble/math/vec.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/types.h"

#include <atomic>

namespace wimble::physics {

// The upper limit of those waiting to be applied, exceeding it is a WIMBLE_CHECK.
inline constexpr u32 max_requests = 16384;

enum class RequestKind : u8 { force, impulse_at, set_velocity, wake, move };

struct alignas(64) RequestSlot {
    u64 key;
    BodyId body;
    u8 value[40];
    u32 stream;
    std::atomic<u16> next;
    RequestKind kind;
    bool starts_part;
};
static_assert(sizeof(RequestSlot) == 64);

// Writers can run at the same time; collect and release belong to the step. The step never sees half a part: a part is
// published in one go when its writer is done.
class RequestQueue {
public:
    static constexpr u32 none = 0xFFFF;

    void init(Arena& arena);

    [[nodiscard]] u32 take();
    void publish(u32 first, u32 last);

    // Takes the published parts, lays them out in (stream, key) order and returns their count. Those with the same key
    // stay in the order they were published.
    [[nodiscard]] u32 collect();
    template <class F>
    void for_each(u32 part, const F& visit) const {
        u32 index = parts_[part];
        do {
            visit(slots_[index]);
            index = slots_[index].next.load(std::memory_order_relaxed);
        } while (index != none && !slots_[index].starts_part);
    }
    // Frees what collect took.
    void release();

    [[nodiscard]] RequestSlot& slot(u32 index) { return slots_[index]; }

private:
    [[nodiscard]] bool goes_before(u32 a, u32 b) const;

    RequestSlot* slots_ = nullptr;
    u16* parts_ = nullptr; // their first slots
    u16* scratch_ = nullptr;
    u32 first_taken_ = none;
    u32 last_taken_ = none;
    // The low 32 bits are the first empty slot, the high 32 bits a tag that grows with every change (against ABA).
    alignas(64) std::atomic<u64> free_{none};
    alignas(64) std::atomic<u32> published_{none};
};

// Given by World::requests, the requests enter the queue when the object is destroyed. It belongs to one thread. A
// request whose body is dead when it is applied is skipped.
class RequestWriter {
public:
    ~RequestWriter();
    RequestWriter(const RequestWriter&) = delete;
    RequestWriter& operator=(const RequestWriter&) = delete;

    // On the center of mass, for one step, N. Affects only a moving body; lost if it is suspended in that step or there
    // is no space to wake it. Added after the set_velocity of the same step.
    void force(BodyId body, Vec3 value);
    // N s, point is in the world. Affects only a moving body.
    void impulse_at(BodyId body, Vec3 impulse, DVec3 point);
    void set_velocity(BodyId body, Vec3 linear, Vec3 angular);
    void wake(BodyId body);
    // Puts the origin there, the velocity stays. Drawing does not interpolate from its old place.
    void move(BodyId body, DVec3 position, Quat rotation);

private:
    friend class World;
    RequestWriter(RequestQueue& queue, u32 stream, u64 key) : queue_(&queue), key_(key), stream_(stream) {}
    [[nodiscard]] u8* append(BodyId body, RequestKind kind);

    RequestQueue* queue_;
    u64 key_;
    u32 stream_;
    u32 first_ = RequestQueue::none;
    u32 last_ = RequestQueue::none;
};

} // namespace wimble::physics
