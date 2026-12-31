#include "wimble/gpu/vulkan/vulkan_adapter.h"

#include <cstring>

#include <dxgi1_6.h>

#pragma comment(lib, "dxgi.lib")
#pragma comment(lib, "user32.lib")

namespace wimble::gpu::vulkan {

namespace {

// The chain points into itself, so it is not copied.
struct Features {
    VkPhysicalDeviceVulkan13Features v13{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_3_FEATURES};
    VkPhysicalDeviceVulkan12Features v12{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES};
    VkPhysicalDeviceFeatures2 base{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_FEATURES_2};

    Features() {
        base.pNext = &v12;
        v12.pNext = &v13;
    }
    Features(const Features&) = delete;
    Features& operator=(const Features&) = delete;
};

// Both the check and the creation use this list: every feature requested has been checked.
template <class Visit>
void visit_required_features(Features& features, const Visit& visit) {
    visit("shaderStorageBufferArrayDynamicIndexing", features.base.features.shaderStorageBufferArrayDynamicIndexing);
    visit("shaderSampledImageArrayDynamicIndexing", features.base.features.shaderSampledImageArrayDynamicIndexing);
    visit("timelineSemaphore", features.v12.timelineSemaphore);
    visit("runtimeDescriptorArray", features.v12.runtimeDescriptorArray);
    visit("descriptorBindingPartiallyBound", features.v12.descriptorBindingPartiallyBound);
    visit("descriptorBindingUpdateUnusedWhilePending", features.v12.descriptorBindingUpdateUnusedWhilePending);
    visit("descriptorBindingStorageBufferUpdateAfterBind",
          features.v12.descriptorBindingStorageBufferUpdateAfterBind);
    visit("descriptorBindingSampledImageUpdateAfterBind", features.v12.descriptorBindingSampledImageUpdateAfterBind);
    visit("shaderStorageBufferArrayNonUniformIndexing", features.v12.shaderStorageBufferArrayNonUniformIndexing);
    visit("shaderSampledImageArrayNonUniformIndexing", features.v12.shaderSampledImageArrayNonUniformIndexing);
    visit("dynamicRendering", features.v13.dynamicRendering);
    visit("synchronization2", features.v13.synchronization2);
}

// The same order and the same filter as the DX12 backend, otherwise --adapter would point to different cards in the two
// APIs.
bool find_dxgi_adapter(u32 wanted, DXGI_ADAPTER_DESC1& desc) {
    IDXGIFactory6* factory = nullptr;
    const HRESULT result = CreateDXGIFactory2(0, IID_PPV_ARGS(&factory));
    if (FAILED(result)) {
        log_error("vulkan: CreateDXGIFactory2 failed, 0x%08lX", static_cast<unsigned long>(result));
        return false;
    }
    u32 hardware_count = 0;
    bool found = false;
    IDXGIAdapter1* adapter = nullptr;
    for (UINT i = 0; !found && SUCCEEDED(factory->EnumAdapterByGpuPreference(
                                   i, DXGI_GPU_PREFERENCE_HIGH_PERFORMANCE, IID_PPV_ARGS(&adapter)));
         ++i) {
        if (SUCCEEDED(adapter->GetDesc1(&desc)) && (desc.Flags & DXGI_ADAPTER_FLAG_SOFTWARE) == 0) {
            found = hardware_count == wanted;
            ++hardware_count;
        }
        adapter->Release();
    }
    factory->Release();
    if (!found) {
        log_error("vulkan: adapter %u does not exist, %u found", wanted, hardware_count);
    }
    return found;
}

// Cuts it short if it does not fit, the end is always zero.
template <usize capacity>
void copy_text(char (&dest)[capacity], const char* source) {
    const usize length = std::strlen(source);
    const usize copied = length < capacity ? length : capacity - 1;
    std::memcpy(dest, source, copied);
    dest[copied] = '\0';
}

bool find_queue_family(Context& context, VkPhysicalDevice device, const char* name, Arena& scratch) {
    u32 count = 0;
    context.vk.vkGetPhysicalDeviceQueueFamilyProperties(device, &count, nullptr);
    VkQueueFamilyProperties* const families = scratch.alloc_array<VkQueueFamilyProperties>(count);
    if (families == nullptr) {
        log_error("vulkan: out of memory for the queue families");
        return false;
    }
    context.vk.vkGetPhysicalDeviceQueueFamilyProperties(device, &count, families);
    for (u32 i = 0; i < count; ++i) {
        // A graphics queue supports copying too, it is not asked separately.
        if ((families[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) != 0 && families[i].timestampValidBits != 0) {
            context.queue_family = i;
            context.timestamp_valid_bits = families[i].timestampValidBits;
            return true;
        }
    }
    log_error("vulkan: %s lacks a graphics queue with timestamps", name);
    return false;
}

bool meets_requirements(const Functions& vk, VkPhysicalDevice device, const VkPhysicalDeviceProperties& properties,
                        const List<VkExtensionProperties>& extensions) {
    const char* const name = properties.deviceName;
    if (properties.apiVersion < VK_API_VERSION_1_3) {
        // Newer feature structs cannot be asked of this driver.
        log_error("vulkan: %s lacks Vulkan 1.3, it has %u.%u", name, VK_API_VERSION_MAJOR(properties.apiVersion),
                  VK_API_VERSION_MINOR(properties.apiVersion));
        return false;
    }
    bool ok = true;
    if (!has_extension(extensions, VK_KHR_SWAPCHAIN_EXTENSION_NAME)) {
        log_error("vulkan: %s lacks %s", name, VK_KHR_SWAPCHAIN_EXTENSION_NAME);
        ok = false;
    }
    Features features;
    vk.vkGetPhysicalDeviceFeatures2(device, &features.base);
    visit_required_features(features, [name, &ok](const char* feature, VkBool32 supported) {
        if (supported == VK_FALSE) {
            log_error("vulkan: %s lacks %s", name, feature);
            ok = false;
        }
    });
    return ok;
}

} // namespace

bool select_adapter(Context& context, u32 wanted, Arena& scratch, AdapterInfo& info) {
    const Functions& vk = context.vk;
    DXGI_ADAPTER_DESC1 desc{};
    List<VkPhysicalDevice> devices;
    if (!find_dxgi_adapter(wanted, desc) ||
        !enumerate(scratch, "vkEnumeratePhysicalDevices", devices, [&](u32* count, VkPhysicalDevice* items) {
            return vk.vkEnumeratePhysicalDevices(context.instance, count, items);
        })) {
        return false;
    }
    static_assert(sizeof(desc.AdapterLuid) == VK_LUID_SIZE);

    bool matched = false;
    for (const VkPhysicalDevice device : devices) {
        VkPhysicalDeviceDriverProperties driver{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_DRIVER_PROPERTIES};
        VkPhysicalDeviceIDProperties id{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ID_PROPERTIES};
        id.pNext = &driver;
        VkPhysicalDeviceProperties2 properties{VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2};
        properties.pNext = &id;
        vk.vkGetPhysicalDeviceProperties2(device, &properties);
        if (id.deviceLUIDValid == VK_FALSE || std::memcmp(id.deviceLUID, &desc.AdapterLuid, VK_LUID_SIZE) != 0) {
            continue;
        }
        matched = true;

        // The same card can be listed twice. One with something missing is skipped and the other is tried.
        List<VkExtensionProperties> extensions;
        if (!enumerate(scratch, "vkEnumerateDeviceExtensionProperties", extensions,
                       [&](u32* count, VkExtensionProperties* items) {
                           return vk.vkEnumerateDeviceExtensionProperties(device, nullptr, count, items);
                       }) ||
            !meets_requirements(vk, device, properties.properties, extensions) ||
            !find_queue_family(context, device, properties.properties.deviceName, scratch)) {
            continue;
        }

        context.physical_device = device;
        context.limits = properties.properties.limits;
        vk.vkGetPhysicalDeviceMemoryProperties(device, &context.memory);
        copy_text(info.name, properties.properties.deviceName);
        if (driver.driverInfo[0] != '\0') {
            copy_text(info.driver, driver.driverInfo);
        } else {
            wsprintfA(info.driver, "0x%08X", properties.properties.driverVersion);
        }
        info.video_memory_bytes = desc.DedicatedVideoMemory;
        info.ray_tracing = has_extension(extensions, VK_KHR_ACCELERATION_STRUCTURE_EXTENSION_NAME) &&
                           has_extension(extensions, VK_KHR_RAY_TRACING_PIPELINE_EXTENSION_NAME);
        info.mesh_shaders = has_extension(extensions, VK_EXT_MESH_SHADER_EXTENSION_NAME);
        return true;
    }
    if (matched) {
        log_error("vulkan: adapter %u cannot be used", wanted);
    } else {
        log_error("vulkan: adapter %u has no Vulkan driver", wanted);
    }
    return false;
}

bool create_device(Context& context) {
    Features features;
    visit_required_features(features, [](const char*, VkBool32& enabled) { enabled = VK_TRUE; });

    const float priority = 1.0f;
    VkDeviceQueueCreateInfo queue{VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
    queue.queueFamilyIndex = context.queue_family;
    queue.queueCount = 1;
    queue.pQueuePriorities = &priority;

    const char* const extensions[] = {VK_KHR_SWAPCHAIN_EXTENSION_NAME};
    VkDeviceCreateInfo info{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO};
    info.pNext = &features.base;
    info.queueCreateInfoCount = 1;
    info.pQueueCreateInfos = &queue;
    info.enabledExtensionCount = 1;
    info.ppEnabledExtensionNames = extensions;
    if (!succeeded(context.vk.vkCreateDevice(context.physical_device, &info, nullptr, &context.device),
                   "vkCreateDevice")) {
        context.device = VK_NULL_HANDLE;
        return false;
    }
    if (!load_device_functions(context)) {
        // The function that would release it can be missing too.
        context.device = VK_NULL_HANDLE;
        return false;
    }
    context.vk.vkGetDeviceQueue(context.device, context.queue_family, 0, &context.queue);
    return true;
}

} // namespace wimble::gpu::vulkan
