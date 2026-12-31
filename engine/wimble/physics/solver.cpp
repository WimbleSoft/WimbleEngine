#include "wimble/physics/world.h"

#include <bit>

namespace wimble::physics {

namespace {

// One pass over a group takes about 0.085 us, one synchronization 0.3 us (computed from S1). A color with this many
// groups finishes sooner on one core than synchronizing all workers.
constexpr u32 single_part_batches = 8;
constexpr u32 batches_per_part = 4;
// Small colors are solved one after another, always on the same core. When the chain reaches this length the next color
// is opened to everyone, otherwise a scene made of small colors would stay on one core entirely.
constexpr u32 max_chained_batches = 16;
constexpr u32 batches_per_small_part = 2;
// Overflowed surfaces per step for which a free color is searched.
constexpr u32 overflow_retries = 64;
constexpr u32 change_words_per_part = 4;
constexpr u32 body_groups_per_part = 4;
constexpr u32 finish_grain = 32;
constexpr u32 settle_grain = 128;

} // namespace

// The solver's stages, one set per W.
struct World::SolverStages {
    StageFunction begin_bodies;
    StageFunction integrate_velocities;
    StageFunction integrate_positions;
    StageFunction prepare;
    StageFunction warm_start;
    StageFunction solve;
    StageFunction relax;
    StageFunction relax_and_store;
    StageFunction bounce_and_store;
    StageFunction prepare_joints;
    StageFunction warm_start_joints;
    StageFunction solve_joints;
    StageFunction relax_joints;
    StageFunction relax_and_store_joints;

    template <class W>
    static JointBatch<W>* joint_batches_of(const World& world) {
        return static_cast<JointBatch<W>*>(world.joint_batches_);
    }

    template <class W>
    static ContactBatch<W>* batches_of(const SolverRun& run) {
        return static_cast<ContactBatch<W>*>(run.world->batches_) + run.first_batch;
    }

    // Splits the groups [begin, end) by color. visit(color, first group of the color, begin, end), the last two
    // relative to the color.
    template <class W, class F>
    static void for_each_color(const SolverRun& run, u32 begin, u32 end, const F& visit) {
        const World& world = *run.world;
        for (u32 index = run.first_color; index < run.end_color; ++index) {
            const ContactColor color = world.contacts_.color(index);
            const u32 first = world.color_first_batch_[index] - run.first_batch;
            const u32 last = first + color.batch_count();
            const u32 from = begin > first ? begin : first;
            const u32 to = end < last ? end : last;
            if (from < to) {
                visit(color, batches_of<W>(run) + first, from - first, to - first);
            }
        }
    }

    template <class W>
    static void store_run(const SolverRun& run, u32 begin, u32 end) {
        for_each_color<W>(run, begin, end, [&](const ContactColor& color, ContactBatch<W>* batches, u32 from, u32 to) {
            store_impulses(run.world->contacts_, color, batches, from, to);
        });
    }

    template <class W>
    static SolverStages make() {
        SolverStages stages{};
        // The first substep's velocity integration is here and the warm start at the end of the preparation: the bodies
        // and groups are already in the cache then, and two rounds of synchronization are saved. The preparation reads
        // the velocities from the record, so the order is not broken.
        stages.begin_bodies = [](void* context, u32 begin, u32 end, u32) {
            World& world = *static_cast<World*>(context);
            const SolverBodies& bodies = world.solver_;
            physics::begin_bodies<W>(bodies, begin, end);
            if (world.desc_.has_tiles) {
                world.hold_suspended(begin * 8, end * 8);
            }
            physics::integrate_velocities<W>(bodies, begin, end);
        };
        stages.integrate_velocities = [](void* context, u32 begin, u32 end, u32) {
            physics::integrate_velocities<W>(static_cast<World*>(context)->solver_, begin, end);
        };
        stages.integrate_positions = [](void* context, u32 begin, u32 end, u32) {
            physics::integrate_positions<W>(static_cast<World*>(context)->solver_, begin, end);
        };
        stages.prepare = [](void* context, u32 begin, u32 end, u32) {
            const SolverRun& run = *static_cast<const SolverRun*>(context);
            const World& world = *run.world;
            for_each_color<W>(run, begin, end,
                              [&](const ContactColor& color, ContactBatch<W>* batches, u32 from, u32 to) {
                                  prepare_contacts(world.contact_sources_, world.contacts_, color, batches, from, to);
                                  for (u32 i = from; i < to; ++i) {
                                      batches[i].total_impulse = splat<W>(0.0f);
                                  }
                              });
            warm_start_contacts<W>(batches_of<W>(run), world.solver_bodies_, begin, end);
        };
        stages.warm_start = [](void* context, u32 begin, u32 end, u32) {
            const SolverRun& run = *static_cast<const SolverRun*>(context);
            warm_start_contacts<W>(batches_of<W>(run), run.world->solver_bodies_, begin, end);
        };
        stages.solve = [](void* context, u32 begin, u32 end, u32) {
            const SolverRun& run = *static_cast<const SolverRun*>(context);
            solve_contacts(batches_of<W>(run), run.world->solver_bodies_, begin, end, true);
        };
        stages.relax = [](void* context, u32 begin, u32 end, u32) {
            const SolverRun& run = *static_cast<const SolverRun*>(context);
            solve_contacts(batches_of<W>(run), run.world->solver_bodies_, begin, end, false);
        };
        stages.relax_and_store = [](void* context, u32 begin, u32 end, u32) {
            const SolverRun& run = *static_cast<const SolverRun*>(context);
            solve_contacts(batches_of<W>(run), run.world->solver_bodies_, begin, end, false);
            store_run<W>(run, begin, end);
        };
        stages.bounce_and_store = [](void* context, u32 begin, u32 end, u32) {
            const SolverRun& run = *static_cast<const SolverRun*>(context);
            apply_restitution(batches_of<W>(run), run.world->solver_bodies_, begin, end);
            store_run<W>(run, begin, end);
        };
        stages.prepare_joints = [](void* context, u32 begin, u32 end, u32) {
            const SolverRun& run = *static_cast<const SolverRun*>(context);
            const World& world = *run.world;
            JointBatch<W>* const batches = joint_batches_of<W>(world);
            physics::prepare_joints(world.joint_sources_, world.joints_, batches, run.first_batch + begin,
                                    run.first_batch + end);
            physics::warm_start_joints<W>(batches, world.solver_bodies_, run.first_batch + begin,
                                          run.first_batch + end);
        };
        stages.warm_start_joints = [](void* context, u32 begin, u32 end, u32) {
            const SolverRun& run = *static_cast<const SolverRun*>(context);
            physics::warm_start_joints<W>(joint_batches_of<W>(*run.world), run.world->solver_bodies_,
                                          run.first_batch + begin, run.first_batch + end);
        };
        stages.solve_joints = [](void* context, u32 begin, u32 end, u32) {
            const SolverRun& run = *static_cast<const SolverRun*>(context);
            physics::solve_joints(run.world->joint_sources_, joint_batches_of<W>(*run.world),
                                  run.world->solver_bodies_, run.first_batch + begin, run.first_batch + end, true);
        };
        stages.relax_joints = [](void* context, u32 begin, u32 end, u32) {
            const SolverRun& run = *static_cast<const SolverRun*>(context);
            physics::solve_joints(run.world->joint_sources_, joint_batches_of<W>(*run.world),
                                  run.world->solver_bodies_, run.first_batch + begin, run.first_batch + end, false);
        };
        stages.relax_and_store_joints = [](void* context, u32 begin, u32 end, u32) {
            const SolverRun& run = *static_cast<const SolverRun*>(context);
            JointBatch<W>* const batches = joint_batches_of<W>(*run.world);
            physics::solve_joints(run.world->joint_sources_, batches, run.world->solver_bodies_,
                                  run.first_batch + begin, run.first_batch + end, false);
            physics::store_joint_impulses<W>(run.world->joints_, batches, run.first_batch + begin,
                                             run.first_batch + end);
        };
        return stages;
    }
};

// Ended pairs and those whose surface changed are processed in number order: the colors stay independent of timing.
void World::remove_ended_pairs(u32, u32, u32) {
    const u32 end = contacts_.end();
    ended_.for_each(end, [this](u32 index) {
        contacts_.remove(index);
        ++stats_.ended_pairs;
    });
    if (stats_.ended_pairs != 0) {
        ended_.clear(end);
    }
    // The surfaces of the ones that woke join those that will get a color, the count comes after them.
    if (sleeping_count_ == 0 || !wake_islands()) {
        count_color_changes(0, 1, 0);
    }
}

void World::count_color_changes(u32, u32, u32) {
    // With the place of each word known up front the list is filled in parallel and still stays in number order.
    const u32 words = AtomicBits::words_for(contacts_.manifold_end());
    color_change_count_ = 0;
    for (u32 i = 0; i < words; ++i) {
        color_change_first_[i] = color_change_count_;
        color_change_count_ += static_cast<u32>(std::popcount(changed_.word(i)));
    }
    if (color_change_count_ != 0) {
        runner_.set_phase(phase_color_changes);
        runner_.add(&World::stage<&World::gather_color_changes>, this, words, change_words_per_part);
    }
    runner_.set_phase(phase_colors);
    runner_.add(&World::stage<&World::update_colors>, this, 1, 1);
}

void World::gather_color_changes(u32 begin, u32 end, u32) {
    for (u32 word = begin; word < end; ++word) {
        ColorRequest* next = color_changes_ + color_change_first_[word];
        for (u64 left = changed_.take_word(word); left != 0; left &= left - 1) {
            const u32 index = word * 64 + static_cast<u32>(std::countr_zero(left));
            const Manifold& manifold = contacts_.manifold(index);
            ColorRequest& request = *next++;
            // The bit may be left from the previous step, and the pair may have been removed or its slot given to a new
            // pair meanwhile.
            if (manifold.body_a == no_index) {
                request.change = ColorChange::none;
                continue;
            }
            request = contacts_.color_request(index, bodies_, solver_index_);
            const bool solved = manifold.slot != no_index;
            // A contact between a sleeping body and a kinematic body is not solved.
            const bool wanted = request.a_is_dynamic || request.b_is_dynamic;
            if (manifold.point_count == 0) {
                request.change = ColorChange::release; // its pair let go of it
            } else if (solved != wanted) {
                request.change = solved ? ColorChange::stop : ColorChange::start;
            } else if (solved) {
                request.change = ColorChange::restart;
            }
        }
    }
}

void World::update_colors(u32, u32, u32) {
    const ColorRequest* const end = color_changes_ + color_change_count_;
    for (const ColorRequest* it = color_changes_; it != end; ++it) {
        if (it->change == ColorChange::stop || it->change == ColorChange::restart) {
            contacts_.stop_solving(it->manifold);
        } else if (it->change == ColorChange::release) {
            contacts_.release_manifold(it->manifold);
        }
    }
    retry_overflow();
    const auto starts = [](const ColorRequest& request) {
        return request.change == ColorChange::start || request.change == ColorChange::restart;
    };

    // Falling through the ground is worse than overlapping: those with a body that does not move get space first, and
    // if it is not enough they take it from the others.
    const auto drop = [this](const ColorRequest& request) {
        changed_.set(request.manifold); // tried again in the next step
        ++stats_.dropped_manifolds;
    };
    u32 evict_end = contacts_.manifold_end();
    for (const ColorRequest* it = color_changes_; it != end; ++it) {
        if (!starts(*it) || it->both_dynamic()) {
            continue;
        }
        bool started = contacts_.start_solving(*it);
        while (!started && evict_dynamic_manifold(evict_end)) {
            started = contacts_.start_solving(*it);
        }
        if (!started) {
            drop(*it);
        }
    }
    for (const ColorRequest* it = color_changes_; it != end; ++it) {
        if (starts(*it) && it->both_dynamic() && !contacts_.start_solving(*it)) {
            drop(*it);
        }
    }
    add_solver_stages();
}

// The overflow set is solved on one core, it must shrink as colors become free. The cursor stays between steps: those
// without a free color do not keep the ones behind from being tried.
void World::retry_overflow() {
    const u32 count = contacts_.color(ContactSet::overflow_color).count;
    for (u32 tried = 0; tried < count && tried < overflow_retries; ++tried) {
        const ContactColor overflow = contacts_.color(ContactSet::overflow_color);
        overflow_cursor_ = overflow_cursor_ < overflow.count ? overflow_cursor_ : 0;
        // The last one in the list takes the place of the one that leaves, the cursor does not advance then.
        if (!contacts_.leave_overflow(
                contacts_.color_request(overflow.manifolds[overflow_cursor_], bodies_, solver_index_))) {
            ++overflow_cursor_;
        }
    }
}

// Takes the highest numbered surface below end with both sides moving out of the solver. False if none is left.
bool World::evict_dynamic_manifold(u32& end) {
    while (end != 0) {
        const u32 index = --end;
        const Manifold& manifold = contacts_.manifold(index);
        if (manifold.body_a == no_index || manifold.slot == no_index || !is_dynamic(manifold.body_a) ||
            !is_dynamic(manifold.body_b)) {
            continue;
        }
        contacts_.stop_solving(index);
        changed_.set(index);
        ++stats_.dropped_manifolds;
        return true;
    }
    return false;
}

// A small color is added to the chain of the previous ones, a large color becomes a stage of its own.
void World::add_run(SolverRun* runs, u32& run_count, u32 color, u32 first_batch, u32 batch_count, bool splittable) {
    const bool small = batch_count <= single_part_batches;
    SolverRun* const chain = run_count != 0 && runs[run_count - 1].single_part ? &runs[run_count - 1] : nullptr;
    const bool chain_is_full =
        chain != nullptr && batch_count > batches_per_part && chain->batch_count + batch_count > max_chained_batches;
    if (small && chain != nullptr && !chain_is_full) {
        chain->batch_count += batch_count;
        chain->end_color = color + 1;
        return;
    }
    const bool single_part = !splittable || (small && !chain_is_full);
    runs[run_count++] = {this,      first_batch,
                         batch_count, color,
                         color + 1, small ? batches_per_small_part : batches_per_part,
                         single_part};
}

void World::add_solver_stages() {
    run_count_ = 0;
    u32 batch_count = 0;
    for (u32 index = 0; index < ContactSet::color_count; ++index) {
        const ContactColor color = contacts_.color(index);
        const u32 count = color.batch_count();
        color_first_batch_[index] = batch_count;
        if (count == 0) {
            continue;
        }
        const bool overflow = index == ContactSet::overflow_color;
        if (overflow) {
            stats_.overflow_manifolds = color.count;
        } else {
            ++stats_.colors;
        }
        // The overflow set cannot be split: its groups touch the same body.
        add_run(runs_, run_count_, index, batch_count, count, !overflow);
        batch_count += count;
    }
    WIMBLE_ASSERT(batch_count <= contacts_.batch_capacity());

    joint_run_count_ = 0;
    for (u32 color = 0; color < JointSet::color_count; ++color) {
        const u32 first = joints_.color_begin(color);
        const u32 count = joints_.color_begin(color + 1) - first;
        if (count != 0) {
            add_run(joint_runs_, joint_run_count_, color, first, count, true);
        }
    }

    static const SolverStages native = SolverStages::make<f32x8>();
    static const SolverStages reference = SolverStages::make<f32x8_ref>();
    const SolverStages& stages = reference_solver_ ? reference : native;
    const u32 body_groups = (awake_count_ + 7) / 8;
    const auto add_bodies = [&](StageFunction function) {
        runner_.add(function, this, body_groups, body_groups_per_part);
    };
    const auto add_run_stages = [&](StageFunction function, SolverRun* runs, u32 run_count) {
        for (u32 i = 0; i < run_count; ++i) {
            SolverRun& run = runs[i];
            runner_.add(function, &run, run.batch_count, run.single_part ? run.batch_count : run.part_batches);
        }
    };
    const auto add_runs = [&](StageFunction function) { add_run_stages(function, runs_, run_count_); };
    const auto add_joints = [&](StageFunction function, Phase next_phase) {
        runner_.set_phase(phase_joints);
        add_run_stages(function, joint_runs_, joint_run_count_);
        runner_.set_phase(next_phase);
    };

    // In every round first the joints, then the contacts: sinking into the ground is more visible than a joint that
    // opens.
    runner_.set_phase(phase_prepare);
    add_bodies(stages.begin_bodies);
    add_joints(stages.prepare_joints, phase_prepare);
    add_runs(stages.prepare);
    runner_.set_phase(phase_solve);
    // Bouncing ones are not counted, because their material can change while solving. Without a bouncing contact the
    // extra stage does not change the result.
    bool bounces = false;
    for (const Material& entry : materials_) {
        bounces = bounces || entry.restitution > 0.0f;
    }
    for (u32 substep = 0; substep < desc_.substeps; ++substep) {
        if (substep != 0) {
            add_bodies(stages.integrate_velocities);
            add_joints(stages.warm_start_joints, phase_solve);
            add_runs(stages.warm_start);
        }
        add_joints(stages.solve_joints, phase_solve);
        add_runs(stages.solve);
        add_bodies(stages.integrate_positions);
        const bool last = substep + 1 == desc_.substeps;
        add_joints(last ? stages.relax_and_store_joints : stages.relax_joints, phase_solve);
        add_runs(last && !bounces ? stages.relax_and_store : stages.relax);
    }
    if (bounces) {
        add_runs(stages.bounce_and_store);
    }
    runner_.set_phase(phase_finish);
    runner_.add(&World::stage<&World::finish_bodies>, this, awake_count_, finish_grain);
    if (settle_steps_ != 0) {
        --settle_steps_;
        runner_.add(&World::stage<&World::settle_bodies>, this, sleeper_count_, settle_grain);
    }
    runner_.add(&World::stage<&World::finish_step>, this, 1, 1);
}

} // namespace wimble::physics
