#pragma once

#include "wimble/core/types.h"

namespace wimble {

enum class MemoryTag : u8 { jobs, ecs, commands, frame, gpu, physics, physics_geometry, samples, tests, count };

struct MemoryUsage {
    usize limit;
    usize current;
    usize peak;
};

// Başlangıçta, etikette commit edilmiş bellek yokken çağrılır. En yüksek değeri de sıfırlar.
// Çağrılmazsa budget.cpp'deki varsayılan sınırlar geçerlidir.
void set_memory_budget(MemoryTag tag, usize limit);
[[nodiscard]] MemoryUsage memory_usage(MemoryTag tag);

// platform::vm_reserve ile ayrılmış aralığın içinde commit eder ve etikete yazar.
// Sınır aşılacaksa ya da işletim sistemi reddederse hiçbir şey değişmez, false döner.
// Adres ve boyut sayfa katı olmalı, aralıkta önceden commit edilmiş sayfa bulunmamalı.
[[nodiscard]] bool memory_commit(MemoryTag tag, void* address, usize bytes);
void memory_decommit(MemoryTag tag, void* address, usize bytes);
// Ayrılmış aralığı bırakır. reserved_bytes, vm_reserve'e verilen boyuttur.
// Commit edilmiş kısım aralığın ilk committed_bytes baytı olmalı.
void memory_release(MemoryTag tag, void* base, usize reserved_bytes, usize committed_bytes);

// Başarısızlığı null ile bildirmeyen sistemler için: ok değilse etiket, istenen ve sınırla WIMBLE_CHECK.
void check_memory(bool ok, MemoryTag tag, usize requested);

} // namespace wimble
