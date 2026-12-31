#include "wimble/physics/requests.h"

#include "wimble/core/assert.h"
#include "wimble/physics/storage.h"
#include "wimble/physics/world.h"

#include <cmath>
#include <cstring>

namespace wimble::physics {

namespace {

static_assert(max_requests < RequestQueue::none);

u64 next_head(u64 old, u32 index) {
    return (((old >> 32) + 1) << 32) | index;
}

} // namespace

void RequestQueue::init(Arena& arena) {
    slots_ = require_array<RequestSlot>(arena, max_requests);
    parts_ = require_array<u16>(arena, max_requests);
    scratch_ = require_array<u16>(arena, max_requests);
    for (u32 i = 0; i < max_requests; ++i) {
        slots_[i].next.store(static_cast<u16>(i + 1 < max_requests ? i + 1 : none), std::memory_order_relaxed);
    }
    first_taken_ = none;
    last_taken_ = none;
    free_.store(0, std::memory_order_relaxed);
    published_.store(none, std::memory_order_relaxed);
}

u32 RequestQueue::take() {
    u64 head = free_.load(std::memory_order_acquire);
    for (;;) {
        const u32 index = static_cast<u32>(head);
        WIMBLE_CHECK(index != none, "more than %u physics requests are waiting", max_requests);
        // If someone else took the slot meanwhile the value read is stale, and since the tag has changed the swap does
        // not happen either.
        const u32 next = slots_[index].next.load(std::memory_order_relaxed);
        if (free_.compare_exchange_weak(head, next_head(head, next), std::memory_order_acquire,
                                        std::memory_order_acquire)) {
            return index;
        }
    }
}

void RequestQueue::publish(u32 first, u32 last) {
    u32 head = published_.load(std::memory_order_relaxed);
    do {
        slots_[last].next.store(static_cast<u16>(head), std::memory_order_relaxed);
    } while (!published_.compare_exchange_weak(head, first, std::memory_order_release, std::memory_order_relaxed));
}

bool RequestQueue::goes_before(u32 a, u32 b) const {
    const RequestSlot& x = slots_[a];
    const RequestSlot& y = slots_[b];
    return x.stream != y.stream ? x.stream < y.stream : x.key < y.key;
}

u32 RequestQueue::collect() {
    if (published_.load(std::memory_order_relaxed) == none) {
        return 0;
    }
    first_taken_ = published_.exchange(none, std::memory_order_acquire);
    u32 count = 0;
    for (u32 index = first_taken_; index != none; index = slots_[index].next.load(std::memory_order_relaxed)) {
        if (slots_[index].starts_part) {
            parts_[count++] = static_cast<u16>(index);
        }
        last_taken_ = index;
    }
    // The one published last is at the head.
    for (u32 i = 0; i < count / 2; ++i) {
        const u16 other = parts_[count - 1 - i];
        parts_[count - 1 - i] = parts_[i];
        parts_[i] = other;
    }
    // Merge sort that keeps the order of equals.
    for (u32 width = 1; width < count; width *= 2) {
        for (u32 begin = 0; begin < count; begin += 2 * width) {
            const u32 middle = begin + width < count ? begin + width : count;
            const u32 end = begin + 2 * width < count ? begin + 2 * width : count;
            u32 left = begin;
            u32 right = middle;
            for (u32 i = begin; i < end; ++i) {
                const bool take_right = left == middle || (right < end && goes_before(parts_[right], parts_[left]));
                scratch_[i] = take_right ? parts_[right++] : parts_[left++];
            }
        }
        u16* const sorted = scratch_;
        scratch_ = parts_;
        parts_ = sorted;
    }
    return count;
}

void RequestQueue::release() {
    u64 head = free_.load(std::memory_order_relaxed);
    do {
        slots_[last_taken_].next.store(static_cast<u16>(static_cast<u32>(head)), std::memory_order_relaxed);
    } while (!free_.compare_exchange_weak(head, next_head(head, first_taken_), std::memory_order_release,
                                          std::memory_order_relaxed));
}

RequestWriter::~RequestWriter() {
    if (first_ != RequestQueue::none) {
        queue_->publish(first_, last_);
    }
}

u8* RequestWriter::append(BodyId body, RequestKind kind) {
    const u32 index = queue_->take();
    RequestSlot& slot = queue_->slot(index);
    slot.key = key_;
    slot.stream = stream_;
    slot.body = body;
    slot.kind = kind;
    slot.starts_part = first_ == RequestQueue::none;
    if (slot.starts_part) {
        first_ = index;
    } else {
        queue_->slot(last_).next.store(static_cast<u16>(index), std::memory_order_relaxed);
    }
    last_ = index;
    return slot.value;
}

void RequestWriter::force(BodyId body, Vec3 value) {
    std::memcpy(append(body, RequestKind::force), &value, sizeof(value));
}

void RequestWriter::impulse_at(BodyId body, Vec3 impulse, DVec3 point) {
    u8* const target = append(body, RequestKind::impulse_at);
    std::memcpy(target, &point, sizeof(point));
    std::memcpy(target + sizeof(point), &impulse, sizeof(impulse));
}

void RequestWriter::set_velocity(BodyId body, Vec3 linear, Vec3 angular) {
    u8* const target = append(body, RequestKind::set_velocity);
    std::memcpy(target, &linear, sizeof(linear));
    std::memcpy(target + sizeof(linear), &angular, sizeof(angular));
}

void RequestWriter::wake(BodyId body) {
    (void)append(body, RequestKind::wake);
}

void RequestWriter::move(BodyId body, DVec3 position, Quat rotation) {
    static_assert(sizeof(position) + sizeof(rotation) == sizeof(RequestSlot::value));
    u8* const target = append(body, RequestKind::move);
    std::memcpy(target, &position, sizeof(position));
    std::memcpy(target + sizeof(position), &rotation, sizeof(rotation));
}

RequestWriter World::requests(u32 stream, u64 key) {
    WIMBLE_CHECK(bodies_ != nullptr, "physics world is not initialized");
    return RequestWriter(requests_, stream, key);
}

void World::apply_request(const RequestSlot& request) {
    const BodyId id = request.body;
    if (!is_valid(id)) {
        return;
    }
    const Body& body = bodies_[id.index];
    const BodyRecord& record = records()[id.index];
    switch (request.kind) {
    case RequestKind::force: {
        Vec3 value;
        std::memcpy(&value, request.value, sizeof(value));
        WIMBLE_CHECK(std::isfinite(value.x) && std::isfinite(value.y) && std::isfinite(value.z),
                     "body force is not finite");
        if (is_dynamic(id.index)) {
            request_wake(id.index);
            has_forces_ = true;
        }
        break;
    }
    case RequestKind::impulse_at: {
        DVec3 point;
        Vec3 impulse;
        std::memcpy(&point, request.value, sizeof(point));
        std::memcpy(&impulse, request.value + sizeof(point), sizeof(impulse));
        if (is_dynamic(id.index)) {
            const Vec3 torque =
                rotate(conjugate(record.rotation), cross(to_vec3(point - record.position), impulse));
            const f32(&inverse)[6] = body.inverse_inertia; // xx, yy, zz, xy, xz, yz
            const Vec3 turn{inverse[0] * torque.x + inverse[3] * torque.y + inverse[4] * torque.z,
                            inverse[3] * torque.x + inverse[1] * torque.y + inverse[5] * torque.z,
                            inverse[4] * torque.x + inverse[5] * torque.y + inverse[2] * torque.z};
            set_velocity(id, record.velocity + impulse * body.inverse_mass,
                         record.angular_velocity + rotate(record.rotation, turn));
        }
        break;
    }
    case RequestKind::set_velocity: {
        Vec3 linear;
        Vec3 angular;
        std::memcpy(&linear, request.value, sizeof(linear));
        std::memcpy(&angular, request.value + sizeof(linear), sizeof(angular));
        set_velocity(id, linear, angular);
        break;
    }
    case RequestKind::wake:
        wake(id);
        break;
    case RequestKind::move: {
        DVec3 position;
        Quat rotation;
        std::memcpy(&position, request.value, sizeof(position));
        std::memcpy(&rotation, request.value + sizeof(position), sizeof(rotation));
        move_body(id.index, position, rotation);
        break;
    }
    }
}

// At the start of the step, on one core. Without requests its cost is one read.
void World::apply_requests() {
    request_parts_ = requests_.collect();
    if (request_parts_ == 0) {
        return;
    }
    for (u32 i = 0; i < request_parts_; ++i) {
        requests_.for_each(i, [this](const RequestSlot& request) { apply_request(request); });
    }
    if (!has_forces_) {
        requests_.release();
    }
}

// After the requested wake-ups and before the pair search, on one core: only then is it known who will move in this
// step, and the contact prediction sees the force too. If one that stays suspended or finds no space to wake kept the
// force, it would build up over the steps and the body would shoot off when released.
void World::apply_forces() {
    for (u32 i = 0; i < request_parts_; ++i) {
        requests_.for_each(i, [this](const RequestSlot& request) {
            const u32 index = request.body.index;
            if (request.kind != RequestKind::force || !is_valid(request.body) || !is_dynamic(index) ||
                solver_index_[index] == 0 || (desc_.has_tiles && !has_ground(index))) {
                return;
            }
            Vec3 value;
            std::memcpy(&value, request.value, sizeof(value));
            BodyRecord& record = records_[current_][index];
            record.velocity = record.velocity + value * (bodies_[index].inverse_mass * step_dt);
            cover_motion(index);
        });
    }
    requests_.release();
    has_forces_ = false;
}

} // namespace wimble::physics
