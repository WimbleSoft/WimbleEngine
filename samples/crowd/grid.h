#pragma once

#include "crowd/components.h"
#include "wimble/core/types.h"
#include "wimble/memory/arena.h"

namespace wimble::crowd {

// Konumların hücre sırasına dizilmiş kopyası, hücre içinde ajan numarası sırasıyla.
//
// Kurulum iki geçişli, kararlı bir sayma sıralamasıdır. Ajanlar önce komşu z satırlarından oluşan şeritlere ayrılır,
// sonra her şerit kendi içinde hücrelere dizilir. Bir işin yazdığı yere başka iş yazmaz, bu yüzden atomik gerekmez
// ve sonuç worker sayısına bağlı değildir. Sıra: clear, her parça için count, place, her parça için scatter,
// her şerit için sort_band. Parça içindeki çağrılar ajan numarası sırasıyla yapılır, parçalar da o sırayla numaralanır.
class Grid {
public:
    static constexpr f32 cell_size = 2.0f;
    static constexpr u32 max_parts = 64;

    // Kapalı aralıklar.
    struct CellRect {
        u32 first_x;
        u32 last_x;
        u32 first_z;
        u32 last_z;
    };
    struct PositionRange {
        const Position* first;
        const Position* last;

        [[nodiscard]] const Position* begin() const { return first; }
        [[nodiscard]] const Position* end() const { return last; }
    };

    // Bütün bellek burada bir kez ayrılır, yetmezse WIMBLE_CHECK.
    void init(Arena& storage, u32 agent_count, f32 side, u32 part_count);

    void clear();
    void count(usize part, const Position* positions, usize position_count);
    void place();
    void scatter(usize part, const Position* positions, usize position_count);
    void sort_band(usize band);
    [[nodiscard]] u32 band_count() const { return band_count_; }

    // Konumun hücresi ve alanın içinde kalan komşuları.
    [[nodiscard]] CellRect around(const Position& position) const {
        const u32 x = coordinate(position.x, cells_);
        const u32 z = coordinate(position.z, cells_);
        const u32 last = cells_ - 1;
        return {x != 0 ? x - 1 : 0, x != last ? x + 1 : last, z != 0 ? z - 1 : 0, z != last ? z + 1 : last};
    }
    // Bir z satırında yan yana hücrelerin konumları bellekte de bitişiktir.
    [[nodiscard]] PositionRange row(u32 z, u32 first_x, u32 last_x) const {
        const u32* const starts = cell_starts_ + usize{z} * cells_;
        return {sorted_ + starts[first_x], sorted_ + starts[last_x + 1]};
    }

private:
    static constexpr u32 max_bands = 64;

    // Parçanın şeritlerdeki ajan sayıları, place'ten sonra yazacağı yerler.
    struct alignas(64) Part {
        u32 bands[max_bands];
    };

    // Alanın üst kenarındaki konum son hücreye aittir.
    [[nodiscard]] static u32 coordinate(f32 position, u32 cells) {
        const u32 cell = static_cast<u32>(position / cell_size);
        return cell < cells ? cell : cells - 1;
    }

    Part* parts_ = nullptr;
    Position* banded_ = nullptr; // yalnızca şeritlere ayrılmış
    Position* sorted_ = nullptr;
    u32* cell_starts_ = nullptr; // hücre başına sorted_ içindeki yer, sonda bir fazlası
    u32 band_starts_[max_bands + 1] = {};
    u32 cells_ = 0; // eksen başına
    u32 band_shift_ = 0; // şerit başına satır sayısının ikilik logaritması
    u32 band_count_ = 0;
    u32 part_count_ = 0;
};

} // namespace wimble::crowd
