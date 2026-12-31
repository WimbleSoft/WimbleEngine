#pragma once

#include "wimble/gpu/device.h"

namespace wimble::gpu {

// The device lives inside storage. If it cannot be created, logs and returns null.
[[nodiscard]] Device* create_vulkan_device(const DeviceDesc& desc, Arena& storage);

} // namespace wimble::gpu
