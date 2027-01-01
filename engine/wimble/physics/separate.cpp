#include "wimble/physics/contacts.h"
#include "wimble/physics/tuning.h"
#include "wimble/physics/world.h"

#include <bit>

// Contact points are chosen once per step. A stone that turns fast can land on another corner within the step, and the
// solver does not see that. Searching several times per step would cost the whole scene for about one such pair in two
// thousand. Instead, at the end of the step the few pairs that are too deep are found and pushed apart. Two cheap tests
// leave only about ten pairs for the full computation: how far the pair has moved, and the separation along the axis it
// had.
namespace wimble::physics {

namespace {

constexpr u32 blocks_per_part = 16;
// A few are measured by the worker that is there already.
constexpr u32 near_pairs_per_part = 16;

Vec3 turn_by(const Body& body, const Quat& rotation, const Vec3& torque) {
    const Vec3 local = rotate(conjugate(rotation), torque);
    const f32* const inverse = body.inverse_inertia;
    return rotate(rotation, Vec3{inverse[0] * local.x + inverse[3] * local.y + inverse[4] * local.z,
                                 inverse[3] * local.x + inverse[1] * local.y + inverse[5] * local.z,
                                 inverse[4] * local.x + inverse[5] * local.y + inverse[2] * local.z});
}

} // namespace

// After the events: they read the points the solver has used.
void World::start_separation(u32, u32, u32) {
    runner_.set_phase(phase_find_deep);
    runner_.add(&World::stage<&World::find_deep_pairs>, this, (contacts_.live_count() + 7) / 8, blocks_per_part);
    runner_.set_phase(phase_separate);
    runner_.add(&World::stage<&World::start_rounds>, this, 1, 1);
}

// Those attached to a jointed body go on and pull it through its neighbor, so it stays where the solver left it.
bool World::is_free(u32 body) const {
    return is_dynamic(body) && bodies_[body].first_joint == no_index && !is_held(body);
}

// surface is filled only if it returns true.
bool World::is_too_deep(const ContactPair& pair, CurrentSurface& surface) const {
    if (pair.separation < -tuning::created_depth) {
        return false;
    }
    const BodyRecord& a = next_records()[pair.body_a];
    const BodyRecord& b = next_records()[pair.body_b];
    const Manifold* const manifold = pair.manifold != no_index ? &contacts_.manifold(pair.manifold) : nullptr;
    if (known_axis_separation(pair, manifold, a, b, all_shapes_, -tuning::separated_depth) >=
        -tuning::separated_depth) {
        return false;
    }
    surface = find_current_surface(pair, a, b, all_shapes_);
    if (surface.separation >= -tuning::separated_depth) {
        return false;
    }
    // The shortest way out of something thin can be its other side: they go back to the side on which they were at the
    // start of the step. A moves too, so the direction is taken in its axes.
    const BodyRecord& old_a = records()[pair.body_a];
    const Vec3 way_out = rotate(old_a.rotation, rotate(conjugate(a.rotation), surface.normal));
    const BodyRecord& old_b = records()[pair.body_b];
    return separation_along(pair, old_a, old_b, all_shapes_, way_out) >
           separation_along(pair, old_a, old_b, all_shapes_, -way_out);
}

void World::find_deep_pairs(u32 begin, u32 end, u32 worker) {
    const u32 pair_count = contacts_.live_count();
    for (u32 block = begin; block < end; ++block) {
        const u32* const numbers = contacts_.live_pairs() + static_cast<usize>(block) * 8;
        const ContactPair* pairs[8] = {};
        u32 lanes = 0;
        for (u32 lane = 0; lane < 8 && block * 8 + lane < pair_count; ++lane) {
            const ContactPair& pair = contacts_.pair(numbers[lane]);
            pairs[lane] = &pair;
            const bool moves = lively_.test(pair.body_a) || lively_.test(pair.body_b);
            lanes |= moves && !pair.has_mesh() ? 1u << lane : 0u;
        }
        if (lanes == 0) {
            continue;
        }
        u32 left = find_deep_candidates(pairs, lanes, next_records(), tuning::separated_depth);
        for (; left != 0; left &= left - 1) {
            const u32 lane = static_cast<u32>(std::countr_zero(left));
            const ContactPair& pair = *pairs[lane];
            CurrentSurface surface;
            if ((is_free(pair.body_a) || is_free(pair.body_b)) && is_too_deep(pair, surface)) {
                near_.set(numbers[lane]);
                ++workers_[worker].deep_pairs;
            }
        }
    }
}

void World::start_rounds(u32, u32, u32) {
    for (u32 i = 0; i < worker_count_; ++i) {
        stats_.deep_pairs += workers_[i].deep_pairs;
    }
    if (stats_.deep_pairs == 0) {
        end_step(0, 1, 0);
        return;
    }
    separation_round_ = 0;
    add_separation_round();
}

void World::add_separation_round() {
    const u32 pair_end = contacts_.end();
    near_pair_count_ = 0;
    near_.for_each(pair_end, [this](u32 number) {
        if (near_pair_count_ < near_pair_capacity_) {
            near_pairs_[near_pair_count_++].number = number;
        }
    });
    near_.clear(pair_end);
    runner_.set_phase(phase_find_deep);
    runner_.add(&World::stage<&World::measure_near_pairs>, this, near_pair_count_, near_pairs_per_part);
    runner_.set_phase(phase_separate);
    runner_.add(&World::stage<&World::push_near_pairs>, this, 1, 1);
}

void World::measure_near_pairs(u32 begin, u32 end, u32) {
    for (u32 i = begin; i < end; ++i) {
        NearPair& near = near_pairs_[i];
        const ContactPair& pair = contacts_.pair(near.number);
        const BodyRecord& a = next_records()[pair.body_a];
        const BodyRecord& b = next_records()[pair.body_b];
        near.is_too_deep = pair.has_mesh() || (is_deep_candidate(pair, a, b, tuning::separated_depth) &&
                                               is_too_deep(pair, near.surface));
    }
}

// Like a contact impulse, but it changes the pose and not the velocity: the contact of the next step has the right
// corner and takes the velocity. True if a body has moved.
bool World::push_apart(const CurrentSurface& surface, u32 index_a, u32 index_b) {
    const bool moves_a = is_free(index_a);
    const bool moves_b = is_free(index_b);
    if (surface.point_count == 0 || (!moves_a && !moves_b)) {
        return false;
    }
    const Body& body_a = bodies_[index_a];
    const Body& body_b = bodies_[index_b];
    BodyRecord& a = next_records()[index_a];
    BodyRecord& b = next_records()[index_b];
    u32 lowest = 0;
    f32 lowest_separation = surface.point_separation(0, a, b);
    for (u32 i = 1; i < surface.point_count; ++i) {
        const f32 separation = surface.point_separation(i, a, b);
        if (separation < lowest_separation) {
            lowest = i;
            lowest_separation = separation;
        }
    }
    const f32 unseen = lowest_separation - surface.separation; // the lowest point stands for the deepest corner
    const Vec3 normal = surface.normal;
    const f32 mass_a = moves_a ? body_a.inverse_mass : 0.0f;
    const f32 mass_b = moves_b ? body_b.inverse_mass : 0.0f;
    for (u32 i = 0; i < surface.point_count; ++i) {
        const f32 separation = surface.point_separation(i, a, b) - (i == lowest ? unseen : 0.0f);
        if (separation >= -tuning::remaining_depth) {
            continue;
        }
        const Vec3 arm_a = cross(rotate(a.rotation, surface.anchors_a[i]), normal);
        const Vec3 arm_b = cross(rotate(b.rotation, surface.anchors_b[i]), normal);
        const Vec3 turn_a = moves_a ? turn_by(body_a, a.rotation, arm_a) : Vec3{};
        const Vec3 turn_b = moves_b ? turn_by(body_b, b.rotation, arm_b) : Vec3{};
        const f32 size =
            (-tuning::remaining_depth - separation) / (mass_a + mass_b + dot(arm_a, turn_a) + dot(arm_b, turn_b));
        a.position = a.position + normal * (-size * mass_a);
        b.position = b.position + normal * (size * mass_b);
        a.rotation = moves_a ? integrate(a.rotation, turn_a, -size) : a.rotation;
        b.rotation = moves_b ? integrate(b.rotation, turn_b, size) : b.rotation;
    }
    if (moves_a) {
        pushed_.set_once(index_a);
    }
    if (moves_b) {
        pushed_.set_once(index_b);
    }
    return true;
}

// In number order on one core: there are a few at a time, and each sees the pushes before it.
void World::push_near_pairs(u32, u32, u32) {
    bool moved = false;
    for (u32 i = 0; i < near_pair_count_; ++i) {
        const NearPair& near = near_pairs_[i];
        if (!near.is_too_deep) {
            continue;
        }
        const ContactPair& pair = contacts_.pair(near.number);
        if (!pair.has_mesh()) {
            moved = push_apart(near.surface, pair.body_a, pair.body_b) || moved;
            continue;
        }
        // The known points are enough to keep a body from being pushed through the ground.
        contacts_.for_each_manifold(pair, [&](u32 manifold) {
            const CurrentSurface surface = move_surface(contacts_.manifold(manifold), next_records()[pair.body_a],
                                                        next_records()[pair.body_b]);
            moved = (surface.separation < -tuning::separated_depth && push_apart(surface, pair.body_a, pair.body_b)) ||
                    moved;
        });
    }

    const u32 body_end = body_pool_.end();
    if (moved) {
        // A pushed body may now be too deep in another neighbor.
        const bool is_last = ++separation_round_ == tuning::separation_rounds;
        pushed_.for_each(body_end, [this, is_last](u32 body) {
            separated_.set_once(body);
            if (!is_last) {
                contacts_.for_each_of(body, [this](u32 number) { near_.set_once(number); });
            }
        });
        pushed_.clear(body_end);
        if (!is_last) {
            add_separation_round();
            return;
        }
    }
    separated_.for_each(body_end, [this](u32 body) {
        ++stats_.separated_bodies;
        // A neighbor can push it through a thin wall or the ground. Like after the solver, the whole path of the step
        // is checked.
        const BodyRecord& from = records()[body];
        BodyRecord& to = next_records()[body];
        if (bodies_[body].sweeps) {
            stop_at_surface(body, from, to);
        }
        if (tile_count_ != 0 && lift_above_terrain(body, from, to)) {
            ++stats_.lifted_bodies;
        }
        for (u32 number = bodies_[body].first_shape; number != no_index; number = shapes_[number].next) {
            stats_.moved_shapes += cover_shape(number, to) ? 1u : 0u;
        }
    });
    separated_.clear(body_end);
    end_step(0, 1, 0);
}

} // namespace wimble::physics
