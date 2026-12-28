#include "wimble/physics/world.h"

namespace wimble::physics {

namespace {

// Bu kadar gruplu renk tek çekirdekte, bütün worker'ları eşitlemekten daha çabuk biter.
constexpr u32 single_part_batches = 12;
constexpr u32 batches_per_part = 4;
constexpr u32 body_groups_per_part = 4;
constexpr u32 finish_grain = 32;

} // namespace

// Çözücünün aşamaları, W başına bir takım.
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

    template <class W>
    static ContactBatch<W>* batches_of(const SolverRun& run) {
        return static_cast<ContactBatch<W>*>(run.world->batches_) + run.first_batch;
    }

    // [begin, end) gruplarını renklerine ayırır. visit(renk, rengin ilk grubu, begin, end), sonuncular renge göre.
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
        // İlk alt adımın hız ilerletmesi burada, warm start'ı hazırlamanın sonunda: gövdeler ve gruplar o sırada
        // zaten önbellektedir ve iki tur eşitleme eksilir. Hazırlama hızları kayıttan okuduğu için sıra bozulmaz.
        stages.begin_bodies = [](void* context, u32 begin, u32 end, u32) {
            const SolverBodies& bodies = static_cast<World*>(context)->solver_;
            physics::begin_bodies<W>(bodies, begin, end);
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
        return stages;
    }
};

// Biten çiftler ve yüzeyi değişenler numara sırasıyla işlenir: renkler zamanlamadan bağımsız kalır.
void World::update_colors(u32, u32, u32) {
    const u32 end = contacts_.end();
    ended_.for_each(end, [this](u32 index) {
        contacts_.remove(index);
        ++stats_.ended_pairs;
    });
    if (stats_.ended_pairs != 0) {
        ended_.clear(end);
    }
    changed_.for_each(end, [this](u32 index) {
        const ContactPair& pair = contacts_.pair(index);
        // Bit önceki adımdan kalmış, çift o arada silinmiş ya da yuvası yeni bir çifte verilmiş olabilir.
        if (pair.shape_a != no_index) {
            const Manifold& manifold = contacts_.manifold(pair.manifold);
            const bool solved = manifold.slot != no_index;
            if (manifold.point_count == 0) {
                if (solved) {
                    contacts_.stop_solving(pair.manifold);
                }
            } else if (!solved &&
                       !contacts_.start_solving(pair.manifold, is_dynamic(pair.body_a), is_dynamic(pair.body_b))) {
                ++stats_.dropped_manifolds;
                return; // bit kalır
            }
        }
        changed_.reset(index);
    });
    add_solver_stages();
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
        const bool single_part = overflow || count <= single_part_batches;
        if (single_part && run_count_ != 0 && runs_[run_count_ - 1].single_part) {
            runs_[run_count_ - 1].batch_count += count;
            runs_[run_count_ - 1].end_color = index + 1;
        } else {
            runs_[run_count_++] = {this, batch_count, count, index, index + 1, single_part};
        }
        batch_count += count;
    }
    WIMBLE_ASSERT(batch_count <= contacts_.batch_capacity());

    static const SolverStages native = SolverStages::make<f32x8>();
    static const SolverStages reference = SolverStages::make<f32x8_ref>();
    const SolverStages& stages = reference_solver_ ? reference : native;
    const u32 body_groups = (awake_count_ + 7) / 8;
    const auto add_bodies = [&](StageFunction function) {
        runner_.add(function, this, body_groups, body_groups_per_part);
    };
    const auto add_runs = [&](StageFunction function) {
        for (u32 i = 0; i < run_count_; ++i) {
            SolverRun& run = runs_[i];
            runner_.add(function, &run, run.batch_count, run.single_part ? run.batch_count : batches_per_part);
        }
    };

    runner_.set_phase(phase_prepare);
    add_bodies(stages.begin_bodies);
    add_runs(stages.prepare);
    runner_.set_phase(phase_solve);
    const bool bounces = contacts_.bouncy_count() != 0;
    for (u32 substep = 0; substep < desc_.substeps; ++substep) {
        if (substep != 0) {
            add_bodies(stages.integrate_velocities);
            add_runs(stages.warm_start);
        }
        add_runs(stages.solve);
        add_bodies(stages.integrate_positions);
        const bool last = substep + 1 == desc_.substeps;
        add_runs(last && !bounces ? stages.relax_and_store : stages.relax);
    }
    if (bounces) {
        add_runs(stages.bounce_and_store);
    }
    runner_.set_phase(phase_finish);
    runner_.add(&World::stage<&World::finish_bodies>, this, awake_count_, finish_grain);
}

} // namespace wimble::physics
