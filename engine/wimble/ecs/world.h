#pragma once

#include "wimble/core/assert.h"
#include "wimble/core/types.h"
#include "wimble/ecs/archetype.h"
#include "wimble/ecs/component.h"
#include "wimble/ecs/entity.h"
#include "wimble/ecs/entity_table.h"
#include "wimble/ecs/query.h"
#include "wimble/ecs/virtual_array.h"
#include "wimble/memory/arena.h"
#include "wimble/memory/block_pool.h"

#include <atomic>
#include <type_traits>

namespace wimble {

// Üst sınırlar yalnızca adres ayırır; commit, kullanıldıkça ecs bütçesinden yapılır.
struct WorldDesc {
    u32 max_entities = 1u << 24;
    u32 max_chunks = 1u << 16;
    u32 max_archetypes = 4096;
};

struct ComponentValue {
    u32 component;
    const void* data; // null ise sıfır
};

// Dünya dışında duran paylaşılan veri. Nesnenin sahibi çağırandır, World::add_resource döndürür.
template <class T>
struct Resource {
    T* object;
    u32 index;
};

// Yapısal değişiklikler tek thread'den ve sistemler çalışmazken yapılır, yoksa WIMBLE_CHECK. Bileşen adresleri bir
// sonraki yapısal değişikliğe kadar geçerlidir. Bellek yetmezse WIMBLE_CHECK.
class World {
public:
    static constexpr u32 max_resources = 64;

    World() = default;
    ~World() { destroy(); }
    World(const World&) = delete;
    World& operator=(const World&) = delete;

    void init(const WorldDesc& desc = {});
    void destroy();

    // --- Yapısal değişiklik ---

    template <class... Ts>
    Entity create_entity(const Ts&... components) {
        static_assert(detail::are_distinct<Ts...>, "a component is given twice");
        const ComponentValue values[sizeof...(Ts) + 1] = {{component_index<Ts>(), &components}..., {0, nullptr}};
        return create(values, static_cast<u32>(sizeof...(Ts)));
    }
    void destroy_entity(Entity entity);

    // Bileşen zaten varsa yalnızca değeri değişir.
    template <class T>
    void add(Entity entity, const T& value) {
        add_component(entity, component_index<T>(), &value);
    }
    // Sıfırlanmış olarak.
    template <class T>
    void add(Entity entity) {
        add_component(entity, component_index<T>(), nullptr);
    }
    // Bileşen yoksa etkisizdir.
    template <class T>
    void remove(Entity entity) {
        remove_component(entity, component_index<T>());
    }

    // --- Okuma ---

    [[nodiscard]] bool is_alive(Entity entity) const { return entities_.find(entity) != nullptr; }

    template <class T>
    [[nodiscard]] bool has(Entity entity) const {
        return archetype_of(entity).mask.test(component_index<T>());
    }

    // Sistemlerin içinde SystemContext::get kullanılır.
    template <class T>
    [[nodiscard]] T& get(Entity entity) {
        WIMBLE_ASSERT(!running_, "systems reach components through SystemContext::get");
        return component<T>(entity);
    }

    // --- Sorgu ---

    // Aynı bileşen kümesini isteyen sorgular tek kaydı paylaşır.
    template <class... Terms>
    [[nodiscard]] Query<Terms...> query() {
        ComponentMask required;
        ComponentMask excluded;
        (detail::Term<Terms>::add_to(required, excluded), ...);
        return Query<Terms...>(find_or_create_query(required, excluded), id_);
    }

    // Sistemlerin dışında dolaşma. function(const ChunkView&, Ts*...), sırayla sorgunun With ve Without dışındaki
    // terimleri. Dolaşırken yapısal değişiklik WIMBLE_CHECK. Yalnızca okuyan işler aynı anda dolaşabilir.
    template <class... Terms, class F>
    void for_each_chunk(const Query<Terms...>& query, const F& function) {
        WIMBLE_ASSERT(!running_, "systems iterate through SystemContext");
        check_query(query);
        iterating_.fetch_add(1, std::memory_order_relaxed);
        detail::visit_chunks(typename Query<Terms...>::Data{}, *query.state_, 0, detail::all_chunks, function);
        iterating_.fetch_sub(1, std::memory_order_relaxed);
    }
    // function(Entity, Ts&...)
    template <class... Terms, class F>
    void for_each(const Query<Terms...>& query, const F& function) {
        WIMBLE_ASSERT(!running_, "systems iterate through SystemContext");
        check_query(query);
        iterating_.fetch_add(1, std::memory_order_relaxed);
        detail::visit_rows(typename Query<Terms...>::Data{}, *query.state_, 0, detail::all_chunks, function);
        iterating_.fetch_sub(1, std::memory_order_relaxed);
    }

    // --- Kaynaklar ---

    // name ve object dünya yaşadıkça geçerli kalmalı. Aynı nesne başka adla da gelse aynı kaynaktır: ilk kaydın
    // indeksi döner ve ilk ad kalır. Yoksa onu yazan iki sistem çakışmıyor görünürdü.
    template <class T>
    [[nodiscard]] Resource<T> add_resource(const char* name, T& object) {
        return {&object, find_or_add_resource(name, &object)};
    }
    [[nodiscard]] const char* resource_name(u32 index) const { return resource_names_[index]; }

    // --- İnceleme ---

    [[nodiscard]] const VirtualArray<Archetype*>& archetypes() const { return archetypes_; }
    [[nodiscard]] const EntityTable& entities() const { return entities_; }

private:
    friend class Schedule;
    friend class SystemContext;

    struct RowPosition {
        u32 chunk;
        u32 row;
    };

    Entity create(const ComponentValue* values, u32 count);
    void add_component(Entity entity, u32 component, const void* value);
    void remove_component(Entity entity, u32 component);
    [[nodiscard]] const QueryState* find_or_create_query(const ComponentMask& required, const ComponentMask& excluded);
    [[nodiscard]] u32 find_or_add_resource(const char* name, const void* object);

    void check_unlocked(const char* action) const;
    template <class... Terms>
    void check_query(const Query<Terms...>& query) const {
        WIMBLE_ASSERT(query.world_ == id_, "query belongs to another world");
    }
    [[nodiscard]] Archetype& find_or_create_archetype(const ComponentMask& mask);
    [[nodiscard]] RowPosition append_row(Archetype& archetype, Entity entity);
    void remove_row(Archetype& archetype, RowPosition position);
    void move_entity(Entity entity, Archetype& target, const ComponentValue* added);

    [[nodiscard]] const EntityRecord& record_of(Entity entity) const {
        const EntityRecord* const record = entities_.find(entity);
        WIMBLE_CHECK(record != nullptr, "entity %u (generation %u) is not alive", entity.index, entity.generation);
        return *record;
    }
    [[nodiscard]] Archetype& archetype_of(Entity entity) const { return *archetypes_[record_of(entity).archetype]; }

    template <class T>
    [[nodiscard]] T& component(Entity entity) const {
        using Value = std::remove_const_t<T>;
        static_assert(!std::is_empty_v<Value>, "tags have no data");
        const u32 index = component_index<Value>();
        const EntityRecord& record = record_of(entity);
        const Archetype& archetype = *archetypes_[record.archetype];
        WIMBLE_CHECK(archetype.mask.test(index), "entity %u has no component '%s'", entity.index,
                     component_info(index).name);
        return reinterpret_cast<T*>(archetype.chunks[record.chunk] + archetype.offsets[index])[record.row];
    }

    Arena storage_; // archetype'lar, sorgular ve aşağıdaki tablo
    BlockPool chunk_pool_;
    EntityTable entities_;
    VirtualArray<Archetype*> archetypes_;
    u32* archetype_table_ = nullptr; // maskeden archetype'a, açık adresleme
    u32 table_mask_ = 0;
    u32 max_archetypes_ = 0;
    u32 max_chunks_ = 0;
    QueryState* queries_ = nullptr;

    const char* resource_names_[max_resources] = {};
    const void* resource_objects_[max_resources] = {};
    u32 resource_count_ = 0;

    u64 id_ = 0; // her init'te yeni, süreçte tek; kurulu değilken 0
    std::atomic<u32> iterating_{0}; // süren dolaşmalar, birden çok işten gelebilir
    bool running_ = false; // Schedule::update sistemleri çalıştırırken
};

} // namespace wimble
