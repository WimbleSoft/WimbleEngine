#pragma once

#include "wimble/core/assert.h"
#include "wimble/core/types.h"

#include <type_traits>

namespace wimble {

inline constexpr u32 max_components = 256;

struct ComponentInfo {
    const char* name;
    u64 id; // hash of the name, does not change between runs
    u32 size; // 0 for a tag
};

namespace detail {

inline constexpr u32 unregistered_component = 0xFFFFFFFF;

template <class T>
inline u32 component_slot = unregistered_component;

[[nodiscard]] u32 register_component(u32 current, const char* name, usize size);

template <class... Ts>
inline constexpr bool are_distinct = true;
template <class T, class... Rest>
inline constexpr bool are_distinct<T, Rest...> = !(std::is_same_v<T, Rest> || ...) && are_distinct<Rest...>;

} // namespace detail

// Called from one thread, before the type's first use; not called from static initializers. name must live as long as
// the process. Calling again with the same type and name returns the same dense index. Empty types are tags and carry
// no data. Components are copied as bytes: if the world will be compared bit for bit, the type must have no padding
// bytes.
template <class T>
u32 register_component(const char* name) {
    static_assert(std::is_object_v<T> && std::is_same_v<T, std::remove_cv_t<T>>);
    static_assert(std::is_trivially_copyable_v<T>, "components are moved as bytes and never destroyed");
    static_assert(alignof(T) <= 64, "component arrays are aligned to 64 bytes");
    detail::component_slot<T> =
        detail::register_component(detail::component_slot<T>, name, std::is_empty_v<T> ? 0 : sizeof(T));
    return detail::component_slot<T>;
}

template <class T>
[[nodiscard]] u32 component_index() {
    WIMBLE_ASSERT(detail::component_slot<T> != detail::unregistered_component, "component type is not registered");
    return detail::component_slot<T>;
}

[[nodiscard]] const ComponentInfo& component_info(u32 component);

// A set of dense indices.
class ComponentMask {
public:
    void add(u32 component) {
        check_registered(component);
        words_[component / 64] |= u64{1} << (component % 64);
    }
    void remove(u32 component) {
        check_registered(component);
        words_[component / 64] &= ~(u64{1} << (component % 64));
    }
    [[nodiscard]] bool test(u32 component) const {
        check_registered(component);
        return ((words_[component / 64] >> (component % 64)) & 1) != 0;
    }
    [[nodiscard]] bool contains(const ComponentMask& other) const {
        for (u32 i = 0; i < word_count; ++i) {
            if ((other.words_[i] & ~words_[i]) != 0) {
                return false;
            }
        }
        return true;
    }
    [[nodiscard]] bool intersects(const ComponentMask& other) const {
        for (u32 i = 0; i < word_count; ++i) {
            if ((other.words_[i] & words_[i]) != 0) {
                return true;
            }
        }
        return false;
    }
    [[nodiscard]] u64 hash() const {
        u64 value = 0;
        for (const u64 word : words_) {
            value = (value ^ word) * 0x9E3779B97F4A7C15;
            value ^= value >> 32;
        }
        return value;
    }

    // Not default: MSVC 14.52 with /arch:AVX2 can read an unaligned address with vmovaps when comparing with an empty
    // mask.
    [[nodiscard]] bool operator==(const ComponentMask& other) const {
        for (u32 i = 0; i < word_count; ++i) {
            if (words_[i] != other.words_[i]) {
                return false;
            }
        }
        return true;
    }

private:
    static constexpr u32 word_count = max_components / 64;

    static void check_registered(u32 component) {
        WIMBLE_CHECK(component < max_components, "component type is not registered");
    }

    u64 words_[word_count] = {};
};

} // namespace wimble
