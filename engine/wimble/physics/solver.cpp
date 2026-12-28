#include "wimble/physics/world.h"

#include <bit>

namespace wimble::physics {

namespace {

// Bir grup geçişi yaklaşık 0,085 us, bir eşitleme 0,3 us sürer (hesap, S1'den). Bu kadar gruplu renk tek çekirdekte,
// bütün worker'ları eşitlemekten daha çabuk biter.
constexpr u32 single_part_batches = 8;
constexpr u32 batches_per_part = 4;
// Küçük renkler arka arkaya hep aynı çekirdekte çözülür. Zincir bu boya varınca sıradaki renk herkese açılır, yoksa
// küçük renklerden oluşan bir sahnenin tamamı tek çekirdekte kalırdı.
constexpr u32 max_chained_batches = 16;
constexpr u32 batches_per_small_part = 2;
// Adım başına, boş renk aranan taşmış yüzey.
constexpr u32 overflow_retries = 64;
constexpr u32 change_words_per_part = 4;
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
void World::remove_ended_pairs(u32, u32, u32) {
    const u32 end = contacts_.end();
    ended_.for_each(end, [this](u32 index) {
        contacts_.remove(index);
        ++stats_.ended_pairs;
    });
    if (stats_.ended_pairs != 0) {
        ended_.clear(end);
    }

    // Her kelimenin yeri önceden belli olunca liste paralel doldurulur ve yine numara sırasında kalır.
    const u32 words = AtomicBits::words_for(end);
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
            const ContactPair& pair = contacts_.pair(index);
            ColorRequest& request = *next++;
            // Bit önceki adımdan kalmış, çift o arada silinmiş ya da yuvası yeni bir çifte verilmiş olabilir.
            if (pair.shape_a == no_index) {
                request.change = ColorChange::none;
                continue;
            }
            request = contacts_.color_request(pair.manifold, bodies_);
            request.pair = index;
            const Manifold& manifold = contacts_.manifold(pair.manifold);
            const bool solved = manifold.slot != no_index;
            if (solved != (manifold.point_count != 0)) {
                request.change = solved ? ColorChange::stop : ColorChange::start;
            }
        }
    }
}

void World::update_colors(u32, u32, u32) {
    const ColorRequest* const end = color_changes_ + color_change_count_;
    for (const ColorRequest* it = color_changes_; it != end; ++it) {
        if (it->change == ColorChange::stop) {
            contacts_.stop_solving(it->manifold);
        }
    }
    retry_overflow();

    // Zeminden düşmek iç içe geçmekten kötüdür: önce hareketsiz cisimle olanlar yer alır, yetmezse öbürlerinden alır.
    const auto drop = [this](const ColorRequest& request) {
        changed_.set(request.pair); // sonraki adımda yeniden denenir
        ++stats_.dropped_manifolds;
    };
    u32 evict_end = contacts_.end();
    for (const ColorRequest* it = color_changes_; it != end; ++it) {
        if (it->change != ColorChange::start || it->both_dynamic()) {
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
        if (it->change == ColorChange::start && it->both_dynamic() && !contacts_.start_solving(*it)) {
            drop(*it);
        }
    }
    add_solver_stages();
}

// Taşma kümesi tek çekirdekte çözülür, renk boşaldıkça küçülmeli. İmleç adımlar arasında kalır: boş rengi
// bulunmayanlar arkadakilerin denenmesini engellemez.
void World::retry_overflow() {
    const u32 count = contacts_.color(ContactSet::overflow_color).count;
    for (u32 tried = 0; tried < count && tried < overflow_retries; ++tried) {
        const ContactColor overflow = contacts_.color(ContactSet::overflow_color);
        overflow_cursor_ = overflow_cursor_ < overflow.count ? overflow_cursor_ : 0;
        // Çıkanın yerine listenin sonuncusu gelir, imleç o zaman ilerlemez.
        if (!contacts_.leave_overflow(
                contacts_.color_request(overflow.manifolds[overflow_cursor_], bodies_))) {
            ++overflow_cursor_;
        }
    }
}

// end'in altındaki en büyük numaralı hareketli çiftin yüzeyini çözücüden çıkarır. Kalmadıysa false.
bool World::evict_dynamic_manifold(u32& end) {
    while (end != 0) {
        const u32 index = --end;
        const ContactPair& pair = contacts_.pair(index);
        if (pair.shape_a == no_index || !is_dynamic(pair.body_a) || !is_dynamic(pair.body_b) ||
            contacts_.manifold(pair.manifold).slot == no_index) {
            continue;
        }
        contacts_.stop_solving(pair.manifold);
        changed_.set(index);
        ++stats_.dropped_manifolds;
        return true;
    }
    return false;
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
        const bool small = count <= single_part_batches;
        SolverRun* const chain = run_count_ != 0 && runs_[run_count_ - 1].single_part ? &runs_[run_count_ - 1] : nullptr;
        const bool chain_is_full =
            chain != nullptr && count > batches_per_part && chain->batch_count + count > max_chained_batches;
        if (small && chain != nullptr && !chain_is_full) {
            chain->batch_count += count;
            chain->end_color = index + 1;
        } else {
            // Taşma kümesi parçalanamaz: grupları aynı gövdeye dokunur.
            const bool single_part = overflow || (small && !chain_is_full);
            runs_[run_count_++] = {this,      batch_count,
                                   count,     index,
                                   index + 1, small ? batches_per_small_part : batches_per_part,
                                   single_part};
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
            runner_.add(function, &run, run.batch_count, run.single_part ? run.batch_count : run.part_batches);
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
    runner_.add(&World::stage<&World::update_moving_tree>, this, 1, 1);
}

} // namespace wimble::physics
