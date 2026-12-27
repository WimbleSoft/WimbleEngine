#pragma once

#include "wimble/gpu/device.h"

namespace wimble::gpu {

// Aygıt storage'ın içinde durur. Kurulamazsa log yazar ve null döner.
[[nodiscard]] Device* create_vulkan_device(const DeviceDesc& desc, Arena& storage);

} // namespace wimble::gpu
