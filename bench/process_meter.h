#pragma once

#include <cstdint>

// Motordan bağımsızdır: aynı dosya Godot eklentisine de derlenir, iki taraf aynı kodla ölçülür.
namespace process_meter {

// QPC, nanosaniye.
[[nodiscard]] std::uint64_t now_ns();

// Aşağıdakiler başarısızlıkta 0 döner.

// Sürecin bütün thread'lerinin toplam çevrimi, QueryProcessCycleTime.
[[nodiscard]] std::uint64_t process_cycles();
[[nodiscard]] std::uint64_t private_bytes();
// Çağıran thread'i 200 ms meşgul eder: 20 ms'lik 10 pencerenin en yükseği.
[[nodiscard]] std::uint64_t measure_cycles_per_second();

} // namespace process_meter
