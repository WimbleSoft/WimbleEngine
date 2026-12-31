#include "wimble/gpu/vulkan/vulkan_common.h"

#include <cstring>

namespace wimble::gpu::vulkan {

namespace {

bool is_found(bool found, const char* name) {
    if (!found) {
        log_error("vulkan: function %s is missing", name);
    }
    return found;
}

} // namespace

const char* result_name(VkResult result) {
    switch (result) {
    case VK_SUCCESS:
        return "success";
    case VK_ERROR_OUT_OF_HOST_MEMORY:
        return "out of host memory";
    case VK_ERROR_OUT_OF_DEVICE_MEMORY:
        return "out of device memory";
    case VK_ERROR_INITIALIZATION_FAILED:
        return "initialization failed";
    case VK_ERROR_DEVICE_LOST:
        return "device lost: hung, invalid commands, adapter removed or driver updated";
    case VK_ERROR_MEMORY_MAP_FAILED:
        return "memory map failed";
    case VK_ERROR_LAYER_NOT_PRESENT:
        return "layer not present";
    case VK_ERROR_EXTENSION_NOT_PRESENT:
        return "extension not present";
    case VK_ERROR_FEATURE_NOT_PRESENT:
        return "feature not present";
    case VK_ERROR_INCOMPATIBLE_DRIVER:
        return "incompatible driver";
    case VK_ERROR_TOO_MANY_OBJECTS:
        return "too many objects";
    case VK_ERROR_FORMAT_NOT_SUPPORTED:
        return "format not supported";
    case VK_ERROR_SURFACE_LOST_KHR:
        return "surface lost";
    case VK_ERROR_NATIVE_WINDOW_IN_USE_KHR:
        return "window is in use by another swapchain";
    case VK_ERROR_OUT_OF_DATE_KHR:
        return "swapchain out of date";
    default:
        return "unexpected result";
    }
}

// While the functions of one level are loaded the others are skipped.
#define WIMBLE_VULKAN_SKIP(name)

HMODULE load_library(Functions& vk) {
    // Only the system folder: a dll placed next to the program must not be loaded.
    const HMODULE library = LoadLibraryExW(L"vulkan-1.dll", nullptr, LOAD_LIBRARY_SEARCH_SYSTEM32);
    if (library == nullptr) {
        log_error("vulkan: vulkan-1.dll cannot be loaded, error %lu. Is a Vulkan driver installed?", GetLastError());
        return nullptr;
    }
    vk.vkGetInstanceProcAddr =
        reinterpret_cast<PFN_vkGetInstanceProcAddr>(GetProcAddress(library, "vkGetInstanceProcAddr"));
    bool ok = is_found(vk.vkGetInstanceProcAddr != nullptr, "vkGetInstanceProcAddr");
    if (ok) {
#define WIMBLE_VULKAN_LOAD(name)                                                          \
    vk.name = reinterpret_cast<PFN_##name>(vk.vkGetInstanceProcAddr(nullptr, #name));     \
    ok = is_found(vk.name != nullptr, #name) && ok;
        WIMBLE_VULKAN_FUNCTIONS(WIMBLE_VULKAN_LOAD, WIMBLE_VULKAN_SKIP, WIMBLE_VULKAN_SKIP, WIMBLE_VULKAN_SKIP)
#undef WIMBLE_VULKAN_LOAD
    }
    if (!ok) {
        FreeLibrary(library);
        return nullptr;
    }
    return library;
}

bool load_instance_functions(Context& context, bool debug) {
    Functions& vk = context.vk;
    bool ok = true;
#define WIMBLE_VULKAN_LOAD(name)                                                                  \
    vk.name = reinterpret_cast<PFN_##name>(vk.vkGetInstanceProcAddr(context.instance, #name));    \
    ok = is_found(vk.name != nullptr, #name) && ok;
    WIMBLE_VULKAN_FUNCTIONS(WIMBLE_VULKAN_SKIP, WIMBLE_VULKAN_LOAD, WIMBLE_VULKAN_SKIP, WIMBLE_VULKAN_SKIP)
    if (debug) {
        WIMBLE_VULKAN_FUNCTIONS(WIMBLE_VULKAN_SKIP, WIMBLE_VULKAN_SKIP, WIMBLE_VULKAN_LOAD, WIMBLE_VULKAN_SKIP)
    }
#undef WIMBLE_VULKAN_LOAD
    return ok;
}

bool load_device_functions(Context& context) {
    Functions& vk = context.vk;
    bool ok = true;
    // An address taken from the device skips the loader's extra step.
#define WIMBLE_VULKAN_LOAD(name)                                                              \
    vk.name = reinterpret_cast<PFN_##name>(vk.vkGetDeviceProcAddr(context.device, #name));    \
    ok = is_found(vk.name != nullptr, #name) && ok;
    WIMBLE_VULKAN_FUNCTIONS(WIMBLE_VULKAN_SKIP, WIMBLE_VULKAN_SKIP, WIMBLE_VULKAN_SKIP, WIMBLE_VULKAN_LOAD)
#undef WIMBLE_VULKAN_LOAD
    return ok;
}

#undef WIMBLE_VULKAN_SKIP

bool has_extension(const List<VkExtensionProperties>& extensions, const char* name) {
    for (const VkExtensionProperties& extension : extensions) {
        if (std::strcmp(extension.extensionName, name) == 0) {
            return true;
        }
    }
    return false;
}

} // namespace wimble::gpu::vulkan
