#include "ecs/ecs_support.h"
#include "jobs/random.h"
#include "support/job_scope.h"
#include "support/test.h"
#include "wimble/ecs/schedule.h"

#include <cstring>
#include <map>
#include <optional>
#include <type_traits>
#include <vector>

using namespace wimble;
using test::Aligned;
using test::Bytes3;
using test::Id;
using test::Large;
using test::Number;
using test::Tag;

namespace {

// Her entity değişmeyen bir Id taşır, aşağıdakiler rastgele eklenip çıkarılır.
constexpr u32 number_component = 0;
constexpr u32 tag_component = 4;
constexpr u32 component_count = 5;

template <class F>
void with_component(u32 component, const F& function) {
    switch (component) {
    case number_component:
        function.template operator()<Number>();
        break;
    case 1:
        function.template operator()<Bytes3>();
        break;
    case 2:
        function.template operator()<Aligned>();
        break;
    case 3:
        function.template operator()<Large>();
        break;
    default:
        function.template operator()<Tag>();
        break;
    }
}

// Tohum 0 sıfırlanmış değerdir.
template <class T>
T make_value([[maybe_unused]] u64 seed) {
    T value{};
    if constexpr (!std::is_empty_v<T>) {
        std::memset(&value, static_cast<int>(seed & 0xFF), sizeof(T));
        std::memcpy(&value, &seed, sizeof(T) < sizeof(seed) ? sizeof(T) : sizeof(seed));
    }
    return value;
}

enum class OpKind { create, destroy, add, add_zero, remove };

// create: Id ile değere göre Number ve Tag, sonra yeni entity'ye bir ekleme, bazen de silme.
struct Op {
    OpKind kind;
    u64 id;
    u32 component;
    u64 value;

    bool creates_number() const { return value % 3 != 0; }
    bool creates_tag() const { return value % 3 == 2; }
    bool destroys_created() const { return value % 5 == 0; }
};

// ECS'in basit karşılığı: canlı entity başına bileşenlerin tohumları.
class Model {
public:
    using Row = std::optional<u64>[component_count];

    // Hedef ölüyse false.
    bool apply(const Op& op) {
        if (op.kind == OpKind::create) {
            if (!op.destroys_created()) {
                Entry& entry = entries_[op.id];
                if (op.creates_number()) {
                    entry.seeds[number_component] = op.value;
                }
                if (op.creates_tag()) {
                    entry.seeds[tag_component] = op.value;
                }
                entry.seeds[op.component] = op.value;
            }
            return true;
        }
        const auto found = entries_.find(op.id);
        if (found == entries_.end()) {
            return false;
        }
        std::optional<u64>& seed = found->second.seeds[op.component];
        switch (op.kind) {
        case OpKind::destroy:
            entries_.erase(found);
            break;
        case OpKind::add:
            seed = op.value;
            break;
        case OpKind::add_zero:
            seed = u64{0};
            break;
        default:
            seed.reset();
            break;
        }
        return true;
    }

    [[nodiscard]] bool contains(u64 id) const { return entries_.contains(id); }
    [[nodiscard]] usize size() const { return entries_.size(); }

    [[nodiscard]] std::vector<u64> ids() const {
        std::vector<u64> result;
        for (const auto& item : entries_) {
            result.push_back(item.first);
        }
        return result;
    }

    void require_equal(World& world, const std::vector<Entity>& handles) const {
        REQUIRE_EQ(world.entities().alive_count(), entries_.size());
        usize numbers_without_tag = 0;
        for (const auto& [id, entry] : entries_) {
            const Entity entity = handles[id];
            REQUIRE(world.is_alive(entity));
            REQUIRE_EQ(world.get<const Id>(entity).value, id);
            for (u32 component = 0; component < component_count; ++component) {
                const std::optional<u64> seed = entry.seeds[component];
                with_component(component, [&]<class T>() {
                    REQUIRE_EQ(world.has<T>(entity), seed.has_value());
                    if constexpr (!std::is_empty_v<T>) {
                        if (seed.has_value()) {
                            const T expected = make_value<T>(*seed);
                            REQUIRE(std::memcmp(&world.get<const T>(entity), &expected, sizeof(T)) == 0);
                        }
                    }
                });
            }
            if (entry.seeds[number_component].has_value() && !entry.seeds[tag_component].has_value()) {
                ++numbers_without_tag;
            }
        }
        const auto query = world.query<const Number, Without<Tag>>();
        REQUIRE_EQ(query.entity_count(), numbers_without_tag);
    }

private:
    struct Entry {
        Row seeds;
    };
    std::map<u64, Entry> entries_;
};

// Aynı işlemi dünyaya doğrudan ya da komut olarak verir.
template <class Sink>
void issue(Sink& sink, const Op& op, Entity target) {
    if (op.kind == OpKind::create) {
        const auto finish = [&sink, &op](auto created) {
            with_component(op.component, [&]<class T>() { sink.template add<T>(created, make_value<T>(op.value)); });
            if (op.destroys_created()) {
                sink.destroy_entity(created);
            }
        };
        const Id id{op.id};
        if (op.creates_tag()) {
            finish(sink.create_entity(id, make_value<Number>(op.value), Tag{}));
        } else if (op.creates_number()) {
            finish(sink.create_entity(id, make_value<Number>(op.value)));
        } else {
            finish(sink.create_entity(id));
        }
        return;
    }
    if (op.kind == OpKind::destroy) {
        sink.destroy_entity(target);
        return;
    }
    with_component(op.component, [&]<class T>() {
        if (op.kind == OpKind::add) {
            sink.template add<T>(target, make_value<T>(op.value));
        } else if (op.kind == OpKind::add_zero) {
            sink.template add<T>(target);
        } else {
            sink.template remove<T>(target);
        }
    });
}

std::vector<Op> make_ops(test::Random& random, const std::vector<u64>& alive, u64& next_id) {
    const u64 known_ids = next_id;
    const u32 create_chance = alive.size() < 200 ? 35 : 10;
    std::vector<Op> ops;
    for (int i = 0; i < 48; ++i) {
        Op op{OpKind::create, 0, random.below(component_count), random.next() | 1};
        const u32 pick = random.below(100);
        if (known_ids == 0 || pick < create_chance) {
            op.id = next_id++;
        } else {
            // Çoğunlukla canlılardan, bazen eskiden kalan bir tutamaç.
            op.id = !alive.empty() && random.below(10) != 0 ? alive[random.below(static_cast<u32>(alive.size()))]
                                                           : random.next() % known_ids;
            const u32 kind = random.below(100);
            op.kind = kind < 20   ? OpKind::destroy
                      : kind < 55 ? OpKind::add
                      : kind < 65 ? OpKind::add_zero
                                  : OpKind::remove;
        }
        ops.push_back(op);
    }
    return ops;
}

// workers 0 ise işlemler doğrudan yapılır. Dönen değer dünyanın özetidir.
u64 run_random_operations(u32 workers, u32 batches) {
    test::register_components();
    test::JobScope jobs(JobSystemDesc{.worker_count = workers != 0 ? workers : 1u});
    World world;
    // En çok 250 kadar canlı entity ve 32 archetype bu sınıra sığar, havuza dönmeyen chunk'lar sığmaz. Archetype
    // tablosu 64 yuvadır, çakışmalar da denenir.
    world.init({.max_chunks = 128, .max_archetypes = 32});
    const auto ids = world.query<const Id>();
    test::Random random{42};
    Model model;
    std::vector<Entity> handles;
    std::vector<Op> ops;
    u64 next_id = 0;

    Schedule schedule;
    schedule.init(world, *jobs);
    schedule.add_system("random", SystemAccess(), [&](SystemContext& context) {
        const usize third = ops.size() / 3;
        const auto record = [&](Commands& commands, usize begin, usize end) {
            for (usize i = begin; i < end; ++i) {
                issue(commands, ops[i], handles[ops[i].id]);
            }
        };
        record(context.commands(), 0, third);
        context.parallel_for(third, 3, [&](usize begin, usize end, Commands& commands) {
            record(commands, third + begin, third + end);
        });
        record(context.commands(), 2 * third, ops.size());
    });
    schedule.build();

    for (u32 batch = 0; batch < batches; ++batch) {
        ops = make_ops(random, model.ids(), next_id);
        handles.resize(next_id);
        usize dead_targets = 0;
        if (workers == 0) {
            for (const Op& op : ops) {
                // Doğrudan işlem ölü entity'de süreci durdurur, komut atlanır.
                if (op.kind == OpKind::create || model.contains(op.id)) {
                    issue(world, op, handles[op.id]);
                } else {
                    REQUIRE(!world.is_alive(handles[op.id]));
                }
                model.apply(op);
            }
        } else {
            for (const Op& op : ops) {
                dead_targets += model.apply(op) ? 0u : 1u;
            }
            schedule.update();
            REQUIRE_EQ(schedule.skipped_commands(), dead_targets);
        }
        world.for_each(ids, [&handles](Entity entity, const Id& id) { handles[id.value] = entity; });
        model.require_equal(world, handles);
        test::require_consistent(world);
        if (batch % 16 == 0) {
            test::progress();
        }
    }
    REQUIRE_GT(model.size(), 50);

    const u64 result = test::digest(world);
    // Her şey silinince hiçbir chunk kalmaz.
    for (const u64 id : model.ids()) {
        world.destroy_entity(handles[id]);
    }
    test::require_consistent(world);
    REQUIRE_EQ(world.entities().alive_count(), 0);
    return result;
}

} // namespace

TEST_CASE(ecs_random_direct_operations_match_the_model) {
    (void)run_random_operations(0, 3000 / test::slow_divisor);
}

TEST_CASE(ecs_random_commands_match_the_model) {
    constexpr u32 batches = 1500 / test::slow_divisor;
    const u64 expected = run_random_operations(1, batches);
    REQUIRE_EQ(run_random_operations(7, batches), expected);
}
