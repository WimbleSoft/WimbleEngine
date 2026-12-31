#pragma once

#include "wimble/core/types.h"
#include "wimble/ecs/archetype.h"
#include "wimble/ecs/component.h"
#include "wimble/ecs/entity.h"
#include "wimble/ecs/virtual_array.h"

#include <type_traits>

namespace wimble {

// Query terms. A plain type is a component that is written, a const type one that is read. With and Without only look
// at presence.
template <class... Ts>
struct With {};
template <class... Ts>
struct Without {};

// The chunk being iterated. The component arrays are given separately.
struct ChunkView {
    usize index; // its position in the query
    usize first; // the item index of its first row in the query
    usize count;
    const Entity* entities;
};

struct QueryState {
    ComponentMask required;
    ComponentMask excluded;
    QueryState* next = nullptr;
    VirtualArray<Archetype*> archetypes; // in creation order

    [[nodiscard]] bool matches(const ComponentMask& mask) const {
        return mask.contains(required) && !mask.intersects(excluded);
    }
};

namespace detail {

inline constexpr usize all_chunks = ~usize{0};

template <class... Ts>
struct TypeList {};

template <class... Lists>
struct Concat {
    using Type = TypeList<>;
};
template <class... As>
struct Concat<TypeList<As...>> {
    using Type = TypeList<As...>;
};
template <class... As, class... Bs, class... Rest>
struct Concat<TypeList<As...>, TypeList<Bs...>, Rest...> {
    using Type = typename Concat<TypeList<As..., Bs...>, Rest...>::Type;
};

template <class T>
struct Term {
    using Data = TypeList<T>;
    static void add_to(ComponentMask& required, ComponentMask&) {
        required.add(component_index<std::remove_const_t<T>>());
    }
};
template <class... Ts>
struct Term<With<Ts...>> {
    using Data = TypeList<>;
    static void add_to([[maybe_unused]] ComponentMask& required, ComponentMask&) {
        (required.add(component_index<Ts>()), ...);
    }
};
template <class... Ts>
struct Term<Without<Ts...>> {
    using Data = TypeList<>;
    static void add_to(ComponentMask&, [[maybe_unused]] ComponentMask& excluded) {
        (excluded.add(component_index<Ts>()), ...);
    }
};

template <class List>
inline constexpr bool are_distinct_types = false;
template <class... Ts>
inline constexpr bool are_distinct_types<TypeList<Ts...>> = are_distinct<std::remove_const_t<Ts>...>;

template <class List>
inline constexpr bool has_tag = false;
template <class... Ts>
inline constexpr bool has_tag<TypeList<Ts...>> = (std::is_empty_v<Ts> || ...);

// The chunks [begin, end) of the query. function(const ChunkView&, Ts*...).
template <class... Ts, class F>
void visit_chunks(TypeList<Ts...>, const QueryState& state, usize begin, usize end, const F& function) {
    usize index = 0;
    usize first = 0;
    for (const Archetype* const archetype : state.archetypes) {
        if (index >= end) {
            break;
        }
        const usize chunk_count = archetype->chunks.size();
        const usize from = begin > index ? begin - index : 0;
        const usize to = end - index < chunk_count ? end - index : chunk_count;
        for (usize i = from; i < to; ++i) {
            [[maybe_unused]] u8* const data = archetype->chunks[i];
            const ChunkView chunk{index + i, first + i * archetype->capacity, archetype->rows_in_chunk(i),
                                  archetype->entities(i)};
            function(chunk,
                     reinterpret_cast<Ts*>(data + archetype->offsets[component_index<std::remove_const_t<Ts>>()])...);
        }
        index += chunk_count;
        first += archetype->entity_count;
    }
}

// The rows of the same chunks. function(Entity, Ts&...).
template <class... Ts, class F>
void visit_rows(TypeList<Ts...> data, const QueryState& state, usize begin, usize end, const F& function) {
    visit_chunks(data, state, begin, end, [&function](const ChunkView& chunk, Ts*... arrays) {
        // Local copies: the compiler assumes that writing a component can change the chunk and would read them again on
        // every row.
        const usize count = chunk.count;
        const Entity* const entities = chunk.entities;
        for (usize row = 0; row < count; ++row) {
            function(entities[row], arrays[row]...);
        }
    });
}

} // namespace detail

// Returned by World::query, copyable, valid as long as the world lives. Its data is accessed through World or
// SystemContext, in a checked build both catch a query of another world. The counts change with structural changes and
// are constant while systems run. chunk_count() and entity_count() cannot check the world, do not call them on a query
// whose world was destroyed.
template <class... Terms>
class Query {
public:
    using Data = typename detail::Concat<typename detail::Term<Terms>::Data...>::Type;
    static_assert(detail::are_distinct_types<Data>, "a component appears twice in the query");
    static_assert(!detail::has_tag<Data>, "tags have no data, use With");

    Query() = default;

    [[nodiscard]] usize chunk_count() const {
        usize total = 0;
        for (const Archetype* const archetype : state_->archetypes) {
            total += archetype->chunks.size();
        }
        return total;
    }
    [[nodiscard]] usize entity_count() const {
        usize total = 0;
        for (const Archetype* const archetype : state_->archetypes) {
            total += archetype->entity_count;
        }
        return total;
    }

private:
    friend class World;
    friend class SystemContext;

    Query(const QueryState* state, u64 world) : state_(state), world_(world) {}

    const QueryState* state_ = nullptr;
    u64 world_ = 0; // World::id_, 0 is no world
};

} // namespace wimble
