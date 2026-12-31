#include "wimble/physics/lanes.h"
#include "wimble/physics/tuning.h"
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
constexpr u32 settle_grain = 128;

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
    StageFunction prepare_joints;
    StageFunction warm_start_joints;
    StageFunction solve_joints;
    StageFunction relax_joints;
    StageFunction relax_and_store_joints;
    // Yoldan sapanların temasları, hepsi tek parça.
    StageFunction add_late;
    StageFunction warm_start_late;
    StageFunction solve_late;
    StageFunction relax_late;
    StageFunction relax_and_store_late;
    StageFunction bounce_and_store_late;

    // Her grup ayrı bir renk sayılır: sonradan bulunanlar, çözülmekte olan grubun boş şeritlerine giremez.
    static ContactColor late_color(const World& world, u32 batch) {
        return {world.late_surfaces_ + batch * 8, world.late_sizes_[batch], true};
    }

    template <class W>
    static ContactBatch<W>* late_batches_of(const World& world) {
        return static_cast<ContactBatch<W>*>(world.late_batches_);
    }

    template <class W>
    static void store_late(World& world) {
        for (u32 i = 0; i < world.late_batch_count_; ++i) {
            store_impulses(world.contacts_, late_color(world, i), late_batches_of<W>(world) + i, 0, 1);
        }
    }

    template <class W>
    static JointBatch<W>* joint_batches_of(const World& world) {
        return static_cast<JointBatch<W>*>(world.joint_batches_);
    }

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
            World& world = *static_cast<World*>(context);
            const SolverBodies& bodies = world.solver_;
            physics::begin_bodies<W>(bodies, begin, end);
            if (world.desc_.has_tiles) {
                world.hold_suspended(begin * 8, end * 8);
            }
            if (world.any_quick_) {
                world.remember_motions(begin * 8, end * 8);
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
        stages.add_late = [](void* context, u32, u32, u32) {
            World& world = *static_cast<World*>(context);
            ContactBatch<W>* const batches = late_batches_of<W>(world);
            const u32 first = world.place_late_contacts();
            const u32 end = world.late_batch_count_;
            for (u32 i = first; i < end; ++i) {
                prepare_contacts(world.contact_sources_, world.contacts_, late_color(world, i), batches + i, 0, 1);
                batches[i].total_impulse = splat<W>(0.0f);
            }
            read_approach_speeds(batches, world.solver_bodies_, first, end);
            solve_contacts(batches, world.solver_bodies_, first, end, true);
        };
        stages.warm_start_late = [](void* context, u32, u32, u32) {
            const World& world = *static_cast<const World*>(context);
            warm_start_contacts<W>(late_batches_of<W>(world), world.solver_bodies_, 0, world.late_batch_count_);
        };
        stages.solve_late = [](void* context, u32, u32, u32) {
            const World& world = *static_cast<const World*>(context);
            solve_contacts(late_batches_of<W>(world), world.solver_bodies_, 0, world.late_batch_count_, true);
        };
        stages.relax_late = [](void* context, u32, u32, u32) {
            const World& world = *static_cast<const World*>(context);
            solve_contacts(late_batches_of<W>(world), world.solver_bodies_, 0, world.late_batch_count_, false);
        };
        stages.relax_and_store_late = [](void* context, u32, u32, u32) {
            World& world = *static_cast<World*>(context);
            solve_contacts(late_batches_of<W>(world), world.solver_bodies_, 0, world.late_batch_count_, false);
            store_late<W>(world);
        };
        stages.bounce_and_store_late = [](void* context, u32, u32, u32) {
            World& world = *static_cast<World*>(context);
            apply_restitution(late_batches_of<W>(world), world.solver_bodies_, 0, world.late_batch_count_);
            store_late<W>(world);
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
    // Uyananların yüzeyleri de renk alacaklara katılır, sayım onlardan sonra.
    if (sleeping_count_ == 0 || !wake_islands()) {
        count_color_changes(0, 1, 0);
    }
}

void World::count_color_changes(u32, u32, u32) {
    // Her kelimenin yeri önceden belli olunca liste paralel doldurulur ve yine numara sırasında kalır.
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
            // Bit önceki adımdan kalmış, çift o arada silinmiş ya da yuvası yeni bir çifte verilmiş olabilir.
            if (manifold.body_a == no_index) {
                request.change = ColorChange::none;
                continue;
            }
            request = contacts_.color_request(index, bodies_, solver_index_);
            const bool solved = manifold.slot != no_index;
            // Uyuyan cisim ile kinematik gövdenin teması çözülmez.
            const bool wanted = request.a_is_dynamic || request.b_is_dynamic;
            if (manifold.point_count == 0) {
                request.change = ColorChange::release; // çifti onu bıraktı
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

    // Zeminden düşmek iç içe geçmekten kötüdür: önce hareketsiz cisimle olanlar yer alır, yetmezse öbürlerinden alır.
    const auto drop = [this](const ColorRequest& request) {
        changed_.set(request.manifold); // sonraki adımda yeniden denenir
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

// Taşma kümesi tek çekirdekte çözülür, renk boşaldıkça küçülmeli. İmleç adımlar arasında kalır: boş rengi
// bulunmayanlar arkadakilerin denenmesini engellemez.
void World::retry_overflow() {
    const u32 count = contacts_.color(ContactSet::overflow_color).count;
    for (u32 tried = 0; tried < count && tried < overflow_retries; ++tried) {
        const ContactColor overflow = contacts_.color(ContactSet::overflow_color);
        overflow_cursor_ = overflow_cursor_ < overflow.count ? overflow_cursor_ : 0;
        // Çıkanın yerine listenin sonuncusu gelir, imleç o zaman ilerlemez.
        if (!contacts_.leave_overflow(
                contacts_.color_request(overflow.manifolds[overflow_cursor_], bodies_, solver_index_))) {
            ++overflow_cursor_;
        }
    }
}

// end'in altındaki en büyük numaralı, iki yanı da hareketli yüzeyi çözücüden çıkarır. Kalmadıysa false.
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

// Küçük renk öncekilerin zincirine eklenir, büyük renk kendi aşaması olur.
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

// --- Yoldan sapanlar ---

void World::remember_motions(u32 begin, u32 end) {
    for (u32 i = begin; i < end; ++i) {
        const SolverBody& body = solver_bodies_[i + 1];
        const f32 radius = i < awake_count_ ? bodies_[awake_bodies_[i]].radius : 0.0f;
        seen_[i] = {body.velocity, body.angular_velocity, radius, 0.0f};
    }
}

// Gövdenin alt adımın ortasındaki kaydı. Uyuyan ve sabit gövde yerinde durur.
BodyRecord World::solved_record(u32 body) const {
    const BodyRecord& from = records()[body];
    const SolverBody& moved = solver_bodies_[solver_index_[body]];
    return {from.position + moved.delta_position, normalize(moved.delta_rotation * from.rotation), moved.velocity,
            moved.angular_velocity};
}

void World::find_deflected(u32 begin, u32 end, u32) {
    const f32x8 limit = splat<f32x8>(tuning::late_deviation / late_seconds());
    for (u32 group = begin; group < end; ++group) {
        const SolverBody* const bodies = solver_bodies_ + 1 + static_cast<usize>(group) * 8;
        SeenMotion* const seen = seen_ + static_cast<usize>(group) * 8;
        f32x8 now[8];
        load_rows(now, [&](u32 lane) { return as_floats(bodies[lane]); });
        f32x8 before[8];
        load_rows(before, [&](u32 lane) { return as_floats(seen[lane]); });
        const Vec3W<f32x8> linear{now[0] - before[0], now[1] - before[1], now[2] - before[2]};
        const Vec3W<f32x8> angular{now[3] - before[3], now[4] - before[4], now[5] - before[5]};
        const f32x8 change = fma(sqrt(dot(angular, angular)), before[6], sqrt(dot(linear, linear)));
        for (u32 left = bits(less(limit, change)); left != 0; left &= left - 1) {
            const u32 lane = static_cast<u32>(std::countr_zero(left));
            deflected_.set(group * 8 + lane);
            seen[lane].velocity = bodies[lane].velocity;
            seen[lane].angular_velocity = bodies[lane].angular_velocity;
        }
    }
}

void World::find_late_contacts(u32 begin, u32 end, u32) {
    const f32 seconds = late_seconds();
    for (u32 word = begin; word < end; ++word) {
        for (u64 left = deflected_.word(word); left != 0; left &= left - 1) {
            const u32 place = word * 64 + static_cast<u32>(std::countr_zero(left));
            const u32 body = awake_bodies_[place];
            const BodyRecord own = solved_record(body);
            contacts_.for_each_of(body, [&](u32 index) {
                ContactPair pair = contacts_.pair(index);
                const bool is_a = pair.body_a == body;
                const u32 other = is_a ? pair.body_b : pair.body_a;
                const u32 other_place = solver_index_[other]; // listedeki yeri + 1
                // İkisi de saptıysa çifte öndeki bakar.
                if (pair.has_mesh() ||
                    (other_place != 0 && other_place <= place && deflected_.test(other_place - 1))) {
                    return;
                }
                const BodyRecord others = solved_record(other);
                const bool is_extra = pair.point_count != 0;
                const Manifold* const solved = is_extra ? &contacts_.manifold(pair.manifold) : nullptr;
                Manifold surface{};
                if (!find_late_contact(pair, solved, surface, is_a ? own : others, is_a ? others : own, seconds,
                                       all_shapes_)) {
                    return;
                }
                const u32 slot = late_found_count_.fetch_add(1, std::memory_order_relaxed);
                if (slot < late_capacity) {
                    late_found_[slot] = {surface, pair, index, is_extra};
                }
            });
        }
    }
}

// Bulunanlara çift sırasıyla yüzey ve grup verir. Dönen, yeni grupların ilki.
u32 World::place_late_contacts() {
    --late_substeps_;
    deflected_.clear(awake_count_);
    const u32 first_batch = late_batch_count_;
    const u32 found = late_found_count_.load(std::memory_order_relaxed);
    late_found_count_.store(0, std::memory_order_relaxed);
    // Listeye sığanların hangileri olduğu zamanlamaya bağlıdır: taşan turda hiçbiri kurulmaz, sonraki adım yakalar.
    if (found == 0 || found > late_capacity) {
        return first_batch;
    }
    u64 order[late_capacity]; // üstte çift, altta listedeki yeri
    for (u32 i = 0; i < found; ++i) {
        const u64 key = (static_cast<u64>(late_found_[i].index) << 32) | i;
        u32 at = i;
        for (; at != 0 && order[at - 1] > key; --at) {
            order[at] = order[at - 1];
        }
        order[at] = key;
    }

    const u32 room = (late_batch_capacity - late_batch_count_) * 8;
    u32 count = found < room ? found : room;
    count = count < contacts_.available_manifolds() ? count : contacts_.available_manifolds();
    const IndexPool::Batch numbers = contacts_.take_manifolds(count);
    for (u32 i = 0; i < count; ++i) {
        const LateContact& late = late_found_[static_cast<u32>(order[i])];
        const u32 number = numbers[i];
        contacts_.manifold(number) = late.surface;
        if (late.is_extra) {
            late_extras_[late_extra_count_++] = number;
        } else {
            ContactPair& pair = contacts_.pair(late.index);
            pair = late.pair;
            pair.manifold = number;
            changed_.set(number); // rengini sonraki adımda alır
        }
        if (i % 8 == 0) {
            late_sizes_[late_batch_count_++] = 0;
        }
        u32& size = late_sizes_[late_batch_count_ - 1];
        late_surfaces_[(late_batch_count_ - 1) * 8 + size] = number;
        ++size;
    }
    stats_.late_manifolds += count;
    return first_batch;
}

// Yüzeyin late_batches_ içindeki şeridi, orada değilse no_index.
u32 World::late_place(u32 manifold) const {
    for (u32 batch = 0; batch < late_batch_count_; ++batch) {
        for (u32 lane = 0; lane < late_sizes_[batch]; ++lane) {
            if (late_surfaces_[batch * 8 + lane] == manifold) {
                return batch * 8 + lane;
            }
        }
    }
    return no_index;
}

void World::drop_extra_surfaces() {
    for (u32 i = 0; i < late_extra_count_; ++i) {
        contacts_.release_manifold(late_extras_[i]);
    }
    late_extra_count_ = 0;
}

void World::add_solver_stages() {
    run_count_ = 0;
    late_batch_count_ = 0;
    late_substeps_ = desc_.substeps;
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
        // Taşma kümesi parçalanamaz: grupları aynı gövdeye dokunur.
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

    // Her turda önce eklemler, sonra temaslar: zemine girmek, açılan eklemden daha çok göze batar.
    runner_.set_phase(phase_prepare);
    add_bodies(stages.begin_bodies);
    add_joints(stages.prepare_joints, phase_prepare);
    add_runs(stages.prepare);
    runner_.set_phase(phase_solve);
    // Malzemesi çözülürken değişebildiği için sekenler sayılmaz. Seken temas yoksa fazladan aşama sonucu değiştirmez.
    bool bounces = false;
    for (const Material& entry : materials_) {
        bounces = bounces || entry.restitution > 0.0f;
    }
    // Taşma kümesi gibi, renklerden önce çözülürler: son söz zeminin olur.
    const auto add_late = [&](StageFunction function) {
        if (any_quick_) {
            runner_.add(function, this, 1, 1);
        }
    };
    for (u32 substep = 0; substep < desc_.substeps; ++substep) {
        if (substep != 0) {
            add_bodies(stages.integrate_velocities);
            add_joints(stages.warm_start_joints, phase_solve);
            add_late(stages.warm_start_late);
            add_runs(stages.warm_start);
        }
        add_joints(stages.solve_joints, phase_solve);
        if (substep != 0) {
            add_late(stages.solve_late);
        }
        add_runs(stages.solve);
        if (any_quick_) {
            add_bodies(&World::stage<&World::find_deflected>);
            runner_.add(&World::stage<&World::find_late_contacts>, this, AtomicBits::words_for(awake_count_), 1);
        }
        add_late(stages.add_late);
        add_bodies(stages.integrate_positions);
        const bool last = substep + 1 == desc_.substeps;
        add_joints(last ? stages.relax_and_store_joints : stages.relax_joints, phase_solve);
        add_late(last && !bounces ? stages.relax_and_store_late : stages.relax_late);
        add_runs(last && !bounces ? stages.relax_and_store : stages.relax);
    }
    if (bounces) {
        add_late(stages.bounce_and_store_late);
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
