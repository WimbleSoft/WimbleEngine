#include "wimble/gpu/vulkan/vulkan_swapchain.h"

namespace wimble::gpu::vulkan {

bool Swapchain::init(const Context& context, HWND window, u32 width, u32 height, bool vsync) {
    context_ = &context;
    width_ = width;
    height_ = height;

    VkWin32SurfaceCreateInfoKHR info{VK_STRUCTURE_TYPE_WIN32_SURFACE_CREATE_INFO_KHR};
    info.hinstance = GetModuleHandleW(nullptr);
    info.hwnd = window;
    if (!succeeded(context.vk.vkCreateWin32SurfaceKHR(context.instance, &info, nullptr, &surface_),
                   "vkCreateWin32SurfaceKHR")) {
        surface_ = VK_NULL_HANDLE;
        return false;
    }
    VkBool32 supported = VK_FALSE;
    if (!succeeded(context.vk.vkGetPhysicalDeviceSurfaceSupportKHR(context.physical_device, context.queue_family,
                                                                   surface_, &supported),
                   "vkGetPhysicalDeviceSurfaceSupportKHR")) {
        return false;
    }
    if (supported == VK_FALSE) {
        log_error("vulkan: the graphics queue cannot present to this window");
        return false;
    }
    if (!select_format() || !select_present_mode(vsync)) {
        return false;
    }
    for (VkSemaphore& semaphore : acquire_semaphores_) {
        if (!succeeded(create_semaphore(semaphore), "vkCreateSemaphore")) {
            return false;
        }
    }
    return succeeded(build(), "creating the swapchain");
}

bool Swapchain::select_format() {
    const auto query = context_->vk.vkGetPhysicalDeviceSurfaceFormatsKHR;
    constexpr const char* operation = "vkGetPhysicalDeviceSurfaceFormatsKHR";
    constexpr u32 capacity = 64;
    VkSurfaceFormatKHR formats[capacity];
    u32 count = 0;
    if (!succeeded(query(context_->physical_device, surface_, &count, nullptr), operation)) {
        return false;
    }
    count = count < capacity ? count : capacity;
    if (!succeeded(query(context_->physical_device, surface_, &count, formats), operation)) {
        return false;
    }
    // The scene is already encoded in the sRGB intermediate target, the bytes are copied as they are. So the channel
    // order must be the same, while it does not matter whether the image counts as sRGB.
    constexpr VkFormat wanted_formats[] = {VK_FORMAT_R8G8B8A8_UNORM, VK_FORMAT_R8G8B8A8_SRGB};
    for (const VkFormat wanted : wanted_formats) {
        for (u32 i = 0; i < count; ++i) {
            if (formats[i].format == wanted && formats[i].colorSpace == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR) {
                format_ = formats[i];
                return true;
            }
        }
    }
    log_error("vulkan: the window supports no RGBA8 format");
    return false;
}

bool Swapchain::select_present_mode(bool vsync) {
    // Every driver has FIFO.
    present_mode_ = VK_PRESENT_MODE_FIFO_KHR;
    if (vsync) {
        return true;
    }
    const auto query = context_->vk.vkGetPhysicalDeviceSurfacePresentModesKHR;
    constexpr const char* operation = "vkGetPhysicalDeviceSurfacePresentModesKHR";
    constexpr u32 capacity = 16;
    VkPresentModeKHR modes[capacity];
    u32 count = 0;
    if (!succeeded(query(context_->physical_device, surface_, &count, nullptr), operation)) {
        return false;
    }
    count = count < capacity ? count : capacity;
    if (!succeeded(query(context_->physical_device, surface_, &count, modes), operation)) {
        return false;
    }
    for (u32 i = 0; i < count; ++i) {
        if (modes[i] == VK_PRESENT_MODE_IMMEDIATE_KHR) {
            present_mode_ = VK_PRESENT_MODE_IMMEDIATE_KHR;
            return true;
        }
        if (modes[i] == VK_PRESENT_MODE_MAILBOX_KHR) {
            present_mode_ = VK_PRESENT_MODE_MAILBOX_KHR;
        }
    }
    return true;
}

VkResult Swapchain::create_semaphore(VkSemaphore& semaphore) const {
    const VkSemaphoreCreateInfo info{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
    return context_->vk.vkCreateSemaphore(context_->device, &info, nullptr, &semaphore);
}

VkResult Swapchain::build() {
    const Functions& vk = context_->vk;
    stale_ = true;
    VkSurfaceCapabilitiesKHR capabilities{};
    VkResult result =
        vk.vkGetPhysicalDeviceSurfaceCapabilitiesKHR(context_->physical_device, surface_, &capabilities);
    if (result < VK_SUCCESS) {
        return result;
    }
    // On Windows the images must have exactly the window's size, the size of a minimized window is zero.
    const VkExtent2D extent = capabilities.currentExtent;
    if (extent.width == 0 || extent.height == 0 || extent.width != width_ || extent.height != height_) {
        return VK_SUCCESS;
    }

    // The semaphores the screen waits on cannot be tracked with the frame's semaphore, the queue has to drain.
    result = vk.vkQueueWaitIdle(context_->queue);
    if (result < VK_SUCCESS) {
        return result;
    }

    u32 image_count = capabilities.minImageCount > wanted_images ? capabilities.minImageCount : wanted_images;
    if (capabilities.maxImageCount != 0 && image_count > capabilities.maxImageCount) {
        image_count = capabilities.maxImageCount;
    }
    const VkSwapchainKHR old = swapchain_;
    VkSwapchainCreateInfoKHR info{VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR};
    info.surface = surface_;
    info.minImageCount = image_count;
    info.imageFormat = format_.format;
    info.imageColorSpace = format_.colorSpace;
    info.imageExtent = extent;
    info.imageArrayLayers = 1;
    info.imageUsage = VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    info.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
    info.preTransform = capabilities.currentTransform;
    info.compositeAlpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
    info.presentMode = present_mode_;
    info.clipped = VK_TRUE;
    info.oldSwapchain = old;
    VkSwapchainKHR created = VK_NULL_HANDLE;
    result = vk.vkCreateSwapchainKHR(context_->device, &info, nullptr, &created);
    if (result < VK_SUCCESS) {
        return result;
    }
    destroy_images();
    swapchain_ = created;

    u32 count = 0;
    result = vk.vkGetSwapchainImagesKHR(context_->device, swapchain_, &count, nullptr);
    if (result < VK_SUCCESS) {
        return result;
    }
    if (count > max_images) {
        log_error("vulkan: the swapchain has %u images, at most %u are supported", count, max_images);
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    result = vk.vkGetSwapchainImagesKHR(context_->device, swapchain_, &count, images_);
    for (u32 i = 0; result >= VK_SUCCESS && i < count; ++i) {
        result = create_semaphore(submit_semaphores_[i]);
    }
    stale_ = result < VK_SUCCESS;
    return result;
}

void Swapchain::destroy_images() {
    const Functions& vk = context_->vk;
    // The swapchain first: the screen semaphores are being waited on in work that belongs to it.
    vk.vkDestroySwapchainKHR(context_->device, swapchain_, nullptr);
    swapchain_ = VK_NULL_HANDLE;
    for (VkSemaphore& semaphore : submit_semaphores_) {
        vk.vkDestroySemaphore(context_->device, semaphore, nullptr);
        semaphore = VK_NULL_HANDLE;
    }
}

void Swapchain::destroy() {
    if (!exists()) {
        return;
    }
    destroy_images();
    for (VkSemaphore& semaphore : acquire_semaphores_) {
        context_->vk.vkDestroySemaphore(context_->device, semaphore, nullptr);
        semaphore = VK_NULL_HANDLE;
    }
    context_->vk.vkDestroySurfaceKHR(context_->instance, surface_, nullptr);
    surface_ = VK_NULL_HANDLE;
}

VkResult Swapchain::resize(u32 width, u32 height) {
    width_ = width;
    height_ = height;
    return build();
}

VkResult Swapchain::acquire(u32 slot) {
    if (stale_) {
        return VK_SUCCESS;
    }
    const VkResult result = context_->vk.vkAcquireNextImageKHR(context_->device, swapchain_, UINT64_MAX,
                                                               acquire_semaphores_[slot], VK_NULL_HANDLE,
                                                               &image_index_);
    if (result == VK_ERROR_OUT_OF_DATE_KHR) {
        stale_ = true;
        return VK_SUCCESS;
    }
    // An image that no longer matches has still been acquired and its semaphore is signaled. This frame is shown, the
    // next one recreates.
    stale_ = result == VK_SUBOPTIMAL_KHR;
    has_image_ = result >= VK_SUCCESS;
    return result;
}

VkResult Swapchain::present() {
    const VkSemaphore semaphore = submit_semaphore();
    VkPresentInfoKHR info{VK_STRUCTURE_TYPE_PRESENT_INFO_KHR};
    info.waitSemaphoreCount = 1;
    info.pWaitSemaphores = &semaphore;
    info.swapchainCount = 1;
    info.pSwapchains = &swapchain_;
    info.pImageIndices = &image_index_;
    const VkResult result = context_->vk.vkQueuePresentKHR(context_->queue, &info);
    has_image_ = false;
    if (result == VK_ERROR_OUT_OF_DATE_KHR || result == VK_SUBOPTIMAL_KHR) {
        stale_ = true;
    }
    return result;
}

} // namespace wimble::gpu::vulkan
