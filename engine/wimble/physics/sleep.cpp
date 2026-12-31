#include "wimble/physics/sleep.h"

#include "wimble/core/assert.h"
#include "wimble/physics/storage.h"
#include "wimble/physics/world.h"

#include <bit>
#include <new>

namespace wimble::physics {

namespace {

constexpr f32 rest_speed = 0.05f;
constexpr u32 rest_steps = 30; // 0,5 s
constexpr f32 debris_rest_speed = 0.3f;
constexpr u32 debris_rest_steps = 6; // 0,1 s
constexpr u32 crowded_bodies = 2000;

constexpr u32 forest_grain = 512;
constexpr u32 pair_grain = 128;
constexpr u32 joint_grain = 64;
constexpr u32 body_grain = 32;
constexpr u32 words_per_part = 4;

u8 count_step(u8 steps, bool rests) {
    const u32 next = rests ? steps + 1u : 0u;
    return static_cast<u8>(next < 255 ? next : 255);
}

} // namespace

// --- Gruplar ---

void IslandForest::init(Arena& arena, u32 capacity) {
    parents_ = require_array<std::atomic<u32>>(arena, capacity);
    for (u32 i = 0; i < capacity; ++i) {
        new (&parents_[i]) std::atomic<u32>(i);
    }
}

void IslandForest::join(u32 a, u32 b) {
    for (;;) {
        a = find_and_shorten(a);
        b = find_and_shorten(b);
        if (a == b) {
            return;
        }
        if (a < b) {
            const u32 kept = a;
            a = b;
            b = kept;
        }
        // Büyük kök küçüğe bağlanır. O arada başkası bağladıysa kökler yeniden aranır.
        u32 expected = a;
        if (parents_[a].compare_exchange_strong(expected, b, std::memory_order_relaxed, std::memory_order_relaxed)) {
            return;
        }
    }
}

u32 IslandForest::find(u32 i) const {
    for (;;) {
        const u32 parent = parents_[i].load(std::memory_order_relaxed);
        if (parent == i) {
            return i;
        }
        i = parent;
    }
}

// Kök olmayan öğe bir daha kök olmaz ve ona yazılan her değer onun atasıdır. Aynı anda kısaltanlardan hangisi son
// yazarsa yazsın zincir köke varır.
u32 IslandForest::find_and_shorten(u32 i) {
    u32 parent = parents_[i].load(std::memory_order_relaxed);
    while (parent != i) {
        const u32 next = parents_[parent].load(std::memory_order_relaxed);
        if (next != parent) {
            parents_[i].store(next, std::memory_order_relaxed);
        }
        i = parent;
        parent = next;
    }
    return i;
}

// --- Adımlar arasındaki istekler ---

void World::wake(BodyId id) {
    WIMBLE_CHECK(is_valid(id), "body %u (generation %u) does not exist", id.index, id.generation);
    rest_timers_[id.index] = {};
    request_wake(id.index);
}

bool World::is_awake(BodyId id) const {
    WIMBLE_CHECK(is_valid(id), "body %u (generation %u) does not exist", id.index, id.generation);
    return solver_index_[id.index] != 0;
}

void World::request_wake(u32 body) {
    if (is_asleep(body)) {
        wake_requests_.set_once(body);
    }
}

// Hız verilmiş kinematik gövde. Değdiğini uyandırır ve uyutmaz, duranı ise zemin gibidir.
bool World::is_driven(u32 body) const {
    const BodyRecord& record = records()[body];
    const Vec3& v = record.velocity;
    const Vec3& w = record.angular_velocity;
    return v.x != 0.0f || v.y != 0.0f || v.z != 0.0f || w.x != 0.0f || w.y != 0.0f || w.z != 0.0f;
}

// --- Uyandırma: adımların arasında istenenler çift aramadan, dokunulanlar temastan sonra ---

// Noktası olan uyanık çift için, bütün worker'lardan.
void World::wake_touched(const ContactPair& pair) {
    const bool a_sleeps = is_asleep(pair.body_a);
    if (a_sleeps == is_asleep(pair.body_b)) {
        return;
    }
    const u32 other = a_sleeps ? pair.body_b : pair.body_a;
    if (is_dynamic(other) || is_driven(other)) {
        wake_requests_.set_once(a_sleeps ? pair.body_a : pair.body_b);
    }
}

// Sığan grupları uyanıklara ekler ve kalan işin aşamalarını kurar. Çarpılan cisim aynı adımın çözücüsüne yetişmeli:
// bir adım sabit davransa çarpanın momentumu kaybolurdu. Uyanan yoksa false.
bool World::wake_islands() {
    first_woken_ = awake_count_;
    wake_requests_.for_each(body_pool_.end(), [this](u32 body) {
        // İstek yalnızca uyuyanda durur, gövdenin türüne bakmak gerekmez.
        if (solver_index_[body] != 0) {
            wake_requests_.reset(body); // grubu az önce uyandı
            return;
        }
        const u32 room = desc_.max_awake - awake_count_;
        if (room == 0) {
            any_held_ = true;
            return;
        }
        const u32 number = island_links_[body].island;
        SleepingIsland& island = sleeping_islands_[number];
        if (island.size > room) {
            any_held_ = true;
            // Yer açılana kadar her adımda yeniden denenir, grup başına tek istek yeter.
            if (island.waiting == no_index) {
                island.waiting = body;
            } else if (island.waiting != body) {
                wake_requests_.reset(body);
            }
            return;
        }
        wake_requests_.reset(body);
        u32 member = body;
        do {
            awake_bodies_[awake_count_++] = member;
            solver_index_[member] = awake_count_;
            member = island_links_[member].next;
        } while (member != body);
        sleeping_count_ -= island.size;
        sleeping_island_pool_.give_back(number);
    });
    if (awake_count_ == first_woken_) {
        return false;
    }
    solver_.awake_count = awake_count_;
    runner_.set_phase(phase_sleep);
    runner_.add(&World::stage<&World::wake_bodies>, this, awake_count_ - first_woken_, body_grain);
    runner_.set_phase(phase_sleep_lists);
    runner_.add(&World::stage<&World::finish_wake>, this, 1, 1);
    return true;
}

void World::wake_bodies(u32 begin, u32 end, u32) {
    for (u32 i = begin; i < end; ++i) {
        const u32 body = awake_bodies_[first_woken_ + i];
        rest_timers_[body] = {};
        bodies_[body].suspended = desc_.has_tiles && !has_ground(body);
        contacts_.for_each_of(body, [this](u32 index) {
            if (!contacts_.is_live(index)) {
                changing_pairs_.set_once(index);
            }
            // Saklanan yüzey renk alır, gövde sabit davranırken çözülmüş olan rengini değiştirir.
            const ContactPair& pair = contacts_.pair(index);
            if (pair.point_count != 0) {
                contacts_.for_each_manifold(pair, [this](u32 manifold) { changed_.set_once(manifold); });
            }
        });
        joints_.for_each_of(bodies_, body, [this](u32 joint, u32) { joints_.set_awake(joint, true); });
        for (u32 number = bodies_[body].first_shape; number != no_index; number = shapes_[number].next) {
            changing_shapes_.set(number);
            // O uyurken yanına konan ama değmeyen sabit cisimle çifti yoktur.
            moved_.set_once(number);
        }
    }
}

void World::finish_wake(u32, u32, u32) {
    move_shapes(sleeping_tree_, moving_tree_);
    if (joints_.count() != 0) {
        joints_.groups_changed();
        joints_.update_groups();
    }
    // Her kelimenin yeri önceden belli olunca liste paralel doldurulur ve numara sırasında kalır.
    const u32 words = AtomicBits::words_for(contacts_.end());
    u32 count = 0;
    for (u32 i = 0; i < words; ++i) {
        color_change_first_[i] = count;
        count += static_cast<u32>(std::popcount(changing_pairs_.word(i)));
    }
    first_woken_pair_ = contacts_.reserve_live(count);
    if (count != 0) {
        runner_.set_phase(phase_sleep);
        runner_.add(&World::stage<&World::list_woken_pairs>, this, words, words_per_part);
    }
    if (search_started_) {
        runner_.set_phase(phase_colors);
        runner_.add(&World::stage<&World::count_color_changes>, this, 1, 1);
    } else {
        runner_.set_phase(phase_sleep_lists);
        runner_.add(&World::stage<&World::start_search>, this, 1, 1);
    }
}

void World::list_woken_pairs(u32 begin, u32 end, u32) {
    for (u32 word = begin; word < end; ++word) {
        u32 place = first_woken_pair_ + color_change_first_[word];
        for (u64 left = changing_pairs_.take_word(word); left != 0; left &= left - 1) {
            contacts_.set_live(place++, word * 64 + static_cast<u32>(std::countr_zero(left)));
        }
    }
}

// changing_shapes_ içindekileri numara sırasıyla.
void World::move_shapes(BoxTree& from, BoxTree& to) {
    const u32 end = shape_pool_.end();
    changing_shapes_.for_each(end, [&](u32 number) {
        from.remove(number);
        to.insert(number);
    });
    changing_shapes_.clear(end);
}

// --- Uyutma, adımın sonunda ---

// Dönen: uyuyacak kadar durdu mu.
bool World::update_rest_timer(u32 body, const BodyRecord& record) {
    if (!is_dynamic(body)) {
        return false;
    }
    // En hızlı noktasının hızı bunu aşamaz.
    const f32 speed = length(record.velocity) + length(record.angular_velocity) * bodies_[body].radius;
    RestTimer& timer = rest_timers_[body];
    timer.strict = count_step(timer.strict, speed < rest_speed);
    timer.loose = count_step(timer.loose, speed < debris_rest_speed);
    return is_rested(body);
}

bool World::is_rested(u32 body) const {
    const RestTimer& timer = rest_timers_[body];
    return timer.strict >= rest_steps ||
           (bodies_[body].debris && awake_count_ > crowded_bodies && timer.loose >= debris_rest_steps);
}

// Duran cisim iki adım daha yazılır, sonra üç kopya da aynıdır ve ona hiç dokunulmaz. O arada uyananı finish_bodies
// yazar.
void World::settle_bodies(u32 begin, u32 end, u32) {
    const BodyRecord* const from = records();
    BodyRecord* const to = records_[(current_ + 1) % 3];
    for (u32 i = begin; i < end; ++i) {
        const u32 body = sleepers_[i];
        if (solver_index_[body] == 0) {
            to[body] = from[body];
        }
    }
}

void World::add_island_stages() {
    runner_.set_phase(phase_sleep);
    runner_.add(&World::stage<&World::begin_islands>, this, awake_count_, forest_grain);
    runner_.add(&World::stage<&World::join_pairs>, this, contacts_.live_count(), pair_grain);
    runner_.add(&World::stage<&World::join_joints>, this, joints_.awake_count(), joint_grain);
    runner_.add(&World::stage<&World::find_restless>, this, awake_count_, body_grain);
    runner_.set_phase(phase_sleep_lists);
    runner_.add(&World::stage<&World::choose_sleepers>, this, 1, 1);
}

void World::begin_islands(u32 begin, u32 end, u32) {
    for (u32 i = begin; i < end; ++i) {
        islands_.reset(i);
    }
}

void World::join_bodies(u32 a, u32 b) {
    const u32 place_a = solver_index_[a];
    const u32 place_b = solver_index_[b];
    // Sabit ve uyuyan cisim grupları birleştirmez.
    if (place_a == 0 || place_b == 0) {
        return;
    }
    const bool a_is_dynamic = is_dynamic(a);
    if (a_is_dynamic && is_dynamic(b)) {
        islands_.join(place_a - 1, place_b - 1);
    } else if (is_driven(a_is_dynamic ? b : a)) {
        restless_.set_once((a_is_dynamic ? place_a : place_b) - 1);
    }
}

void World::join_pairs(u32 begin, u32 end, u32) {
    for (u32 i = begin; i < end; ++i) {
        const ContactPair& pair = contacts_.pair(contacts_.live_pairs()[i]);
        if (pair.point_count != 0) {
            join_bodies(pair.body_a, pair.body_b);
        }
    }
}

void World::join_joints(u32 begin, u32 end, u32) {
    for (u32 i = begin; i < end; ++i) {
        const Joint& joint = joints_.joint(joints_.order()[i]);
        const bool a_sleeps = is_asleep(joint.body_a);
        if (a_sleeps == is_asleep(joint.body_b)) {
            join_bodies(joint.body_a, joint.body_b);
            continue;
        }
        // Bir ucu uyanmak için yer bekliyor. Öbürü şimdi uyusa iki uç ayrı gruplarda kalırdı ve sonra yalnızca biri
        // uyanabilirdi.
        const u32 awake_place = solver_index_[a_sleeps ? joint.body_b : joint.body_a];
        if (awake_place != 0) {
            request_wake(a_sleeps ? joint.body_a : joint.body_b);
            restless_.set_once(awake_place - 1);
        }
    }
}

// Durmayan tek üye bütün grubu uyanık tutar: işareti köke taşır.
void World::find_restless(u32 begin, u32 end, u32) {
    for (u32 place = begin; place < end; ++place) {
        const u32 body = awake_bodies_[place];
        const u32 root = islands_.find(place);
        islands_.set_root(place, root);
        bool restless = restless_.test(place) || !is_dynamic(body) || !is_rested(body);
        // Çifti henüz aranmamış şekil, eksik temasla uyurdu.
        for (u32 number = bodies_[body].first_shape; !restless && number != no_index; number = shapes_[number].next) {
            restless = moved_.test(number) || (waiting_count_ != 0 && waiting_.test(number));
        }
        if (restless) {
            restless_.set_once(root);
        }
    }
}

void World::choose_sleepers(u32, u32, u32) {
    sleeper_count_ = 0;
    for (u32 place = 0; place < awake_count_; ++place) {
        const u32 root = islands_.find(place);
        if (restless_.test(root)) {
            continue;
        }
        const u32 body = awake_bodies_[place];
        sleepers_[sleeper_count_++] = body;
        solver_index_[body] = 0;
        // Kök grubun en küçüğüdür, halkayı hep o başlatır.
        if (root == place) {
            const u32 number = sleeping_island_pool_.take();
            sleeping_islands_[number] = {1, no_index};
            island_links_[body] = {body, body, number};
            continue;
        }
        const u32 first = awake_bodies_[root];
        const u32 second = island_links_[first].next;
        const u32 number = island_links_[first].island;
        ++sleeping_islands_[number].size;
        island_links_[body] = {second, first, number};
        island_links_[second].previous = body;
        island_links_[first].next = body;
    }
    restless_.clear(awake_count_);
    if (sleeper_count_ == 0) {
        update_trees();
        return;
    }

    u32 kept = 0;
    for (u32 place = 0; place < awake_count_; ++place) {
        const u32 body = awake_bodies_[place];
        if (solver_index_[body] != 0) {
            awake_bodies_[kept++] = body;
            solver_index_[body] = kept;
        }
    }
    awake_count_ = kept;
    sleeping_count_ += sleeper_count_;
    settle_steps_ = 2;

    runner_.set_phase(phase_sleep);
    runner_.add(&World::stage<&World::put_to_sleep>, this, sleeper_count_, body_grain);
    runner_.add(&World::stage<&World::drop_sleeping_colors>, this, ContactSet::color_count, 1);
    runner_.set_phase(phase_sleep_lists);
    runner_.add(&World::stage<&World::finish_sleep>, this, 1, 1);
}

void World::put_to_sleep(u32 begin, u32 end, u32) {
    BodyRecord* const to = records_[(current_ + 1) % 3];
    for (u32 i = begin; i < end; ++i) {
        const u32 body = sleepers_[i];
        to[body].velocity = {};
        to[body].angular_velocity = {};
        contacts_.forget_colors(body);
        // Uyanıkken kalmış eski bir istek onu hemen geri uyandırmasın.
        if (wake_requests_.test(body)) {
            wake_requests_.reset(body);
        }
        contacts_.for_each_of(body, [this, body](u32 index) {
            const ContactPair& pair = contacts_.pair(index);
            if (solver_index_[pair.body_a == body ? pair.body_b : pair.body_a] == 0) {
                changing_pairs_.set_once(index);
            }
        });
        joints_.for_each_of(bodies_, body, [this](u32 joint, u32) { joints_.set_awake(joint, false); });
        for (u32 number = bodies_[body].first_shape; number != no_index; number = shapes_[number].next) {
            changing_shapes_.set(number);
        }
    }
}

void World::drop_sleeping_colors(u32 begin, u32 end, u32) {
    for (u32 color = begin; color < end; ++color) {
        contacts_.drop_sleeping(color, bodies_, solver_index_);
    }
}

void World::finish_sleep(u32, u32, u32) {
    contacts_.finish_drop();
    const u32 pair_end = contacts_.end();
    changing_pairs_.for_each(pair_end, [this](u32 index) { contacts_.put_to_sleep(index); });
    changing_pairs_.clear(pair_end);
    move_shapes(moving_tree_, sleeping_tree_);
    joints_.groups_changed();
    update_trees();
}

} // namespace wimble::physics
