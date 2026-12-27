#include "wimble/gpu/vulkan/create.h"

#include "wimble/core/log.h"
#include "wimble/gpu/vulkan/vulkan_device.h"

#include <new>

namespace wimble::gpu {

Device* create_vulkan_device(const DeviceDesc& desc, Arena& storage) {
    void* const memory = storage.alloc(sizeof(vulkan::VulkanDevice), alignof(vulkan::VulkanDevice));
    if (memory == nullptr) {
        log_error("vulkan: out of memory");
        return nullptr;
    }
    auto* const device = new (memory) vulkan::VulkanDevice();
    if (!device->init(desc, storage)) {
        device->shutdown();
        return nullptr;
    }
    return device;
}

} // namespace wimble::gpu
