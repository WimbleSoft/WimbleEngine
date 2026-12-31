#pragma once

// The internal header of this folder, not included from outside.

#include "wimble/core/log.h"
#include "wimble/core/types.h"
#include "wimble/memory/arena.h"

#if !defined(WIN32_LEAN_AND_MEAN)
#define WIN32_LEAN_AND_MEAN
#endif
#if !defined(NOMINMAX)
#define NOMINMAX
#endif
#include <windows.h>

#define VK_NO_PROTOTYPES
#define VK_USE_PLATFORM_WIN32_KHR
#include <vulkan/vulkan.h>

namespace wimble::gpu::vulkan {

// All functions that are used. The DEBUG group is at instance level and is loaded only when validation is on.
#define WIMBLE_VULKAN_FUNCTIONS(GLOBAL, INSTANCE, DEBUG, DEVICE) \
    GLOBAL(vkCreateInstance)                                     \
    GLOBAL(vkEnumerateInstanceExtensionProperties)               \
    GLOBAL(vkEnumerateInstanceLayerProperties)                   \
    GLOBAL(vkEnumerateInstanceVersion)                           \
    INSTANCE(vkDestroyInstance)                                  \
    INSTANCE(vkEnumeratePhysicalDevices)                         \
    INSTANCE(vkEnumerateDeviceExtensionProperties)               \
    INSTANCE(vkGetPhysicalDeviceFeatures2)                       \
    INSTANCE(vkGetPhysicalDeviceMemoryProperties)                \
    INSTANCE(vkGetPhysicalDeviceProperties2)                     \
    INSTANCE(vkGetPhysicalDeviceQueueFamilyProperties)           \
    INSTANCE(vkCreateDevice)                                     \
    INSTANCE(vkGetDeviceProcAddr)                                \
    INSTANCE(vkCreateWin32SurfaceKHR)                            \
    INSTANCE(vkDestroySurfaceKHR)                                \
    INSTANCE(vkGetPhysicalDeviceSurfaceCapabilitiesKHR)          \
    INSTANCE(vkGetPhysicalDeviceSurfaceFormatsKHR)               \
    INSTANCE(vkGetPhysicalDeviceSurfacePresentModesKHR)          \
    INSTANCE(vkGetPhysicalDeviceSurfaceSupportKHR)               \
    DEBUG(vkCreateDebugUtilsMessengerEXT)                        \
    DEBUG(vkDestroyDebugUtilsMessengerEXT)                       \
    DEBUG(vkSetDebugUtilsObjectNameEXT)                          \
    DEVICE(vkDestroyDevice)                                      \
    DEVICE(vkDeviceWaitIdle)                                     \
    DEVICE(vkGetDeviceQueue)                                     \
    DEVICE(vkQueueSubmit2)                                       \
    DEVICE(vkQueueWaitIdle)                                      \
    DEVICE(vkQueuePresentKHR)                                    \
    DEVICE(vkCreateSwapchainKHR)                                 \
    DEVICE(vkDestroySwapchainKHR)                                \
    DEVICE(vkGetSwapchainImagesKHR)                              \
    DEVICE(vkAcquireNextImageKHR)                                \
    DEVICE(vkAllocateMemory)                                     \
    DEVICE(vkFreeMemory)                                         \
    DEVICE(vkMapMemory)                                          \
    DEVICE(vkInvalidateMappedMemoryRanges)                       \
    DEVICE(vkCreateBuffer)                                       \
    DEVICE(vkDestroyBuffer)                                      \
    DEVICE(vkGetBufferMemoryRequirements)                        \
    DEVICE(vkBindBufferMemory)                                   \
    DEVICE(vkCreateImage)                                        \
    DEVICE(vkDestroyImage)                                       \
    DEVICE(vkGetImageMemoryRequirements)                         \
    DEVICE(vkBindImageMemory)                                    \
    DEVICE(vkCreateImageView)                                    \
    DEVICE(vkDestroyImageView)                                   \
    DEVICE(vkCreateSampler)                                      \
    DEVICE(vkDestroySampler)                                     \
    DEVICE(vkCreateDescriptorSetLayout)                          \
    DEVICE(vkDestroyDescriptorSetLayout)                         \
    DEVICE(vkCreateDescriptorPool)                               \
    DEVICE(vkDestroyDescriptorPool)                              \
    DEVICE(vkAllocateDescriptorSets)                             \
    DEVICE(vkUpdateDescriptorSets)                               \
    DEVICE(vkCreatePipelineLayout)                               \
    DEVICE(vkDestroyPipelineLayout)                              \
    DEVICE(vkCreateShaderModule)                                 \
    DEVICE(vkDestroyShaderModule)                                \
    DEVICE(vkCreateGraphicsPipelines)                            \
    DEVICE(vkDestroyPipeline)                                    \
    DEVICE(vkCreateSemaphore)                                    \
    DEVICE(vkDestroySemaphore)                                   \
    DEVICE(vkWaitSemaphores)                                     \
    DEVICE(vkCreateQueryPool)                                    \
    DEVICE(vkDestroyQueryPool)                                   \
    DEVICE(vkGetQueryPoolResults)                                \
    DEVICE(vkCreateCommandPool)                                  \
    DEVICE(vkDestroyCommandPool)                                 \
    DEVICE(vkResetCommandPool)                                   \
    DEVICE(vkAllocateCommandBuffers)                             \
    DEVICE(vkBeginCommandBuffer)                                 \
    DEVICE(vkEndCommandBuffer)                                   \
    DEVICE(vkCmdBeginRendering)                                  \
    DEVICE(vkCmdBindDescriptorSets)                              \
    DEVICE(vkCmdBindIndexBuffer)                                 \
    DEVICE(vkCmdBindPipeline)                                    \
    DEVICE(vkCmdCopyBuffer)                                      \
    DEVICE(vkCmdCopyImage)                                       \
    DEVICE(vkCmdCopyImageToBuffer)                               \
    DEVICE(vkCmdDraw)                                            \
    DEVICE(vkCmdDrawIndexed)                                     \
    DEVICE(vkCmdEndRendering)                                    \
    DEVICE(vkCmdPipelineBarrier2)                                \
    DEVICE(vkCmdPushConstants)                                   \
    DEVICE(vkCmdResetQueryPool)                                  \
    DEVICE(vkCmdSetScissor)                                      \
    DEVICE(vkCmdSetViewport)                                     \
    DEVICE(vkCmdWriteTimestamp2)

struct Functions {
    PFN_vkGetInstanceProcAddr vkGetInstanceProcAddr = nullptr;
#define WIMBLE_VULKAN_MEMBER(name) PFN_##name name = nullptr;
    WIMBLE_VULKAN_FUNCTIONS(WIMBLE_VULKAN_MEMBER, WIMBLE_VULKAN_MEMBER, WIMBLE_VULKAN_MEMBER, WIMBLE_VULKAN_MEMBER)
#undef WIMBLE_VULKAN_MEMBER
};

// The setup result shared by all files in the folder. Owned by VulkanDevice.
struct Context {
    Functions vk;
    VkInstance instance = VK_NULL_HANDLE;
    VkPhysicalDevice physical_device = VK_NULL_HANDLE;
    VkPhysicalDeviceLimits limits{};
    VkPhysicalDeviceMemoryProperties memory{};
    u32 queue_family = 0;
    u32 timestamp_valid_bits = 0;
    VkDevice device = VK_NULL_HANDLE;
    VkQueue queue = VK_NULL_HANDLE;
};

[[nodiscard]] const char* result_name(VkResult result);

// Positive values such as VK_INCOMPLETE are not errors.
[[nodiscard]] inline bool succeeded(VkResult result, const char* operation) {
    if (result < VK_SUCCESS) {
        log_error("vulkan: %s failed, %s (%d)", operation, result_name(result), static_cast<int>(result));
        return false;
    }
    return true;
}

// All of them log on failure.
[[nodiscard]] HMODULE load_library(Functions& vk);
[[nodiscard]] bool load_instance_functions(Context& context, bool debug);
[[nodiscard]] bool load_device_functions(Context& context);

template <class T>
struct List {
    T* items = nullptr;
    u32 count = 0;

    [[nodiscard]] const T* begin() const { return items; }
    [[nodiscard]] const T* end() const { return items + count; }
};

// call(count, items) is Vulkan's query that gives first the count and then the items.
template <class T, class Call>
[[nodiscard]] bool enumerate(Arena& scratch, const char* operation, List<T>& list, const Call& call) {
    if (!succeeded(call(&list.count, static_cast<T*>(nullptr)), operation)) {
        return false;
    }
    list.items = scratch.alloc_array<T>(list.count);
    if (list.items == nullptr) {
        log_error("vulkan: out of memory for %s", operation);
        return false;
    }
    return succeeded(call(&list.count, list.items), operation);
}

[[nodiscard]] bool has_extension(const List<VkExtensionProperties>& extensions, const char* name);

} // namespace wimble::gpu::vulkan
