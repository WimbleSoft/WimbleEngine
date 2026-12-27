#pragma once

#include "wimble/gpu/types.h"
#include "wimble/gpu/vulkan/vulkan_common.h"

namespace wimble::gpu::vulkan {

// Numaralar DX12 arka ucununkilerle aynı kartı gösterir. Kartı, sınırlarını ve kuyruk ailesini context'e yazar.
// Kart yoksa ya da eksiği varsa nedenini loglar.
[[nodiscard]] bool select_adapter(Context& context, u32 wanted, Arena& scratch, AdapterInfo& info);

// Seçilen karttan aygıtı, kuyruğu ve aygıt fonksiyonlarını kurar.
[[nodiscard]] bool create_device(Context& context);

} // namespace wimble::gpu::vulkan
