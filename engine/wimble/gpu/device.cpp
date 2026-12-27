#include "wimble/gpu/device.h"

#include "wimble/core/assert.h"
#include "wimble/core/log.h"
#include "wimble/gpu/dx12/create.h"
#include "wimble/gpu/vulkan/create.h"

namespace wimble::gpu {

bool DeviceOwner::init(const DeviceDesc& desc) {
    WIMBLE_ASSERT(device_ == nullptr, "device is already created");
    if (!storage_.init({.tag = MemoryTag::gpu, .reserve_bytes = 16 * mib})) {
        log_error("gpu: cannot reserve memory");
        return false;
    }
    switch (desc.api) {
    case Api::dx12:
        device_ = create_dx12_device(desc, storage_);
        break;
    case Api::vulkan:
        device_ = create_vulkan_device(desc, storage_);
        break;
    }
    if (device_ == nullptr) {
        storage_.destroy();
        return false;
    }
    return true;
}

void DeviceOwner::destroy() {
    if (device_ != nullptr) {
        device_->shutdown();
        device_ = nullptr;
        storage_.destroy();
    }
}

} // namespace wimble::gpu
