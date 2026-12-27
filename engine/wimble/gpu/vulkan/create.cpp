#include "wimble/gpu/vulkan/create.h"

#include "wimble/core/log.h"

namespace wimble::gpu {

Device* create_vulkan_device(const DeviceDesc&, Arena&) {
    log_error("vulkan: this backend is not implemented yet");
    return nullptr;
}

} // namespace wimble::gpu
