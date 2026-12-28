#pragma once

#include "wimble/core/types.h"
#include "wimble/math/vec.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/hull.h"

namespace wimble::physics {

// Noktaları saran dışbükey gövde. Hiçbir nokta bir yüzün dışında kalmaz, köşeler noktalardan seçilir. Boyun on binde
// birinden (en çok 0,5 mm) az çıkıntı yapan nokta köşe olmaz, o kadar bükük yüz düz sayılır.
//
// Sonlu olmayan sayı, düz ya da çok ince bulut, 32'den çok köşe ve dolu arena null döner, arena eski yerine sarılır.
// Aynı girdi hep bit bit aynı gövdeyi verir.
[[nodiscard]] const Hull* cook_hull(Arena& arena, const Vec3* points, u32 count);

} // namespace wimble::physics
