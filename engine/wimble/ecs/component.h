#pragma once

#include "wimble/core/assert.h"
#include "wimble/core/types.h"

#include <type_traits>

namespace wimble {

inline constexpr u32 max_components = 256;

struct ComponentInfo {
    const char* name;
    u64 id; // adın özeti, çalıştırmalar arasında değişmez
    u32 size; // etikette 0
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

// Tek thread'den, tip ilk kullanılmadan önce çağrılır; statik başlatıcılardan çağrılmaz. name süreç boyunca
// yaşamalı. Aynı tip ve adla yeniden çağrı aynı sıkı indeksi döndürür. Boş tipler etikettir, veri taşımaz.
// Bileşenler bayt olarak kopyalanır: dünya bit bit karşılaştırılacaksa tipte dolgu baytı olmamalı.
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

// Sıkı indekslerin kümesi.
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

    // default değil: MSVC 14.52, /arch:AVX2 ile boş maskeyle karşılaştırmada hizasız adresi vmovaps ile okuyabilir.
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
