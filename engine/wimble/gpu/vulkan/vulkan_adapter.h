#pragma once

#include "wimble/gpu/types.h"
#include "wimble/gpu/vulkan/vulkan_common.h"

namespace wimble::gpu::vulkan {

// The numbers point to the same card as those of the DX12 backend. Writes the card, its limits and queue family to the
// context. If there is no card or it lacks something, logs the reason.
[[nodiscard]] bool select_adapter(Context& context, u32 wanted, Arena& scratch, AdapterInfo& info);

// Creates the device, the queue and the device functions from the selected card.
[[nodiscard]] bool create_device(Context& context);

} // namespace wimble::gpu::vulkan
