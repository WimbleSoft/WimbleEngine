#pragma once

#include "wimble/core/types.h"
#include "wimble/gpu/types.h"
#include "wimble/gpu/vulkan/vulkan_common.h"

namespace wimble::gpu::vulkan {

// Those returning VkResult report only real errors. An outdated swapchain is not an error: that frame is not presented
// and refresh creates a new one.
class Swapchain {
public:
    // Logs on failure.
    [[nodiscard]] bool init(const Context& context, HWND window, u32 width, u32 height, bool vsync);
    // Called while the queue is empty.
    void destroy();

    // The new size of the window.
    [[nodiscard]] VkResult resize(u32 width, u32 height);
    // Recreates the swapchain if it is outdated and waits for the queue to do so. Called when a frame is opened.
    [[nodiscard]] VkResult refresh() { return stale_ ? build() : VK_SUCCESS; }

    // The slot's previous frame must have finished on the GPU. has_image says whether an image was acquired.
    [[nodiscard]] VkResult acquire(u32 slot);
    // If an image was acquired, presents it after waiting on submit_semaphore. Unlike the others it also reports being
    // outdated: if it returns VK_ERROR_OUT_OF_DATE_KHR the frame was not shown.
    [[nodiscard]] VkResult present();

    [[nodiscard]] bool exists() const { return surface_ != VK_NULL_HANDLE; }
    [[nodiscard]] bool has_size(u32 width, u32 height) const { return width == width_ && height == height_; }
    [[nodiscard]] bool has_image() const { return has_image_; }
    [[nodiscard]] VkImage image() const { return images_[image_index_]; }
    [[nodiscard]] VkSemaphore acquire_semaphore(u32 slot) const { return acquire_semaphores_[slot]; }
    [[nodiscard]] VkSemaphore submit_semaphore() const { return submit_semaphores_[image_index_]; }

private:
    // So a third can stay on the screen while two frames are in flight. The driver may give more.
    static constexpr u32 wanted_images = 3;
    static constexpr u32 max_images = 8;

    [[nodiscard]] bool select_format();
    [[nodiscard]] bool select_present_mode(bool vsync);
    [[nodiscard]] VkResult create_semaphore(VkSemaphore& semaphore) const;
    // If the window does not have the reported size or is minimized, does not create it and stays outdated.
    [[nodiscard]] VkResult build();
    void destroy_images();

    const Context* context_ = nullptr;
    VkSurfaceKHR surface_ = VK_NULL_HANDLE;
    VkSurfaceFormatKHR format_{};
    VkPresentModeKHR present_mode_ = VK_PRESENT_MODE_FIFO_KHR;
    u32 width_ = 0;
    u32 height_ = 0;

    VkSwapchainKHR swapchain_ = VK_NULL_HANDLE;
    VkImage images_[max_images] = {};
    // Per image: the screen can still be waiting after the frame finishes on the GPU. It ends when the same image is
    // acquired again.
    VkSemaphore submit_semaphores_[max_images] = {};
    VkSemaphore acquire_semaphores_[frames_in_flight] = {};
    u32 image_index_ = 0;
    bool has_image_ = false;
    bool stale_ = true;
};

} // namespace wimble::gpu::vulkan
