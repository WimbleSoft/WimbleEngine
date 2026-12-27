#pragma once

#include "wimble/core/types.h"
#include "wimble/gpu/types.h"
#include "wimble/gpu/vulkan/vulkan_common.h"

namespace wimble::gpu::vulkan {

// VkResult dönenler yalnızca gerçek hatayı bildirir. Swapchain'in eskimesi hata değildir: o kare ekrana verilmez ve
// refresh yenisini kurar.
class Swapchain {
public:
    // Başarısızlıkta log yazar.
    [[nodiscard]] bool init(const Context& context, HWND window, u32 width, u32 height, bool vsync);
    // Kuyruk boşken çağrılır.
    void destroy();

    // Pencerenin yeni boyutu.
    [[nodiscard]] VkResult resize(u32 width, u32 height);
    // Swapchain eskimişse yeniden kurar, bunun için kuyruğu bekler. Kare açılırken çağrılır.
    [[nodiscard]] VkResult refresh() { return stale_ ? build() : VK_SUCCESS; }

    // slot'un önceki karesi GPU'da bitmiş olmalı. Görüntü alındı mı, has_image söyler.
    [[nodiscard]] VkResult acquire(u32 slot);
    // Görüntü alınmışsa, submit_semaphore'u bekleyerek ekrana verir. Diğerlerinden farklı olarak eskimeyi de bildirir:
    // VK_ERROR_OUT_OF_DATE_KHR dönerse kare gösterilmemiştir.
    [[nodiscard]] VkResult present();

    [[nodiscard]] bool exists() const { return surface_ != VK_NULL_HANDLE; }
    [[nodiscard]] bool has_size(u32 width, u32 height) const { return width == width_ && height == height_; }
    [[nodiscard]] bool has_image() const { return has_image_; }
    [[nodiscard]] VkImage image() const { return images_[image_index_]; }
    [[nodiscard]] VkSemaphore acquire_semaphore(u32 slot) const { return acquire_semaphores_[slot]; }
    [[nodiscard]] VkSemaphore submit_semaphore() const { return submit_semaphores_[image_index_]; }

private:
    // İki kare uçuştayken üçüncüsü ekranda durabilsin. Sürücü daha çoğunu verebilir.
    static constexpr u32 wanted_images = 3;
    static constexpr u32 max_images = 8;

    [[nodiscard]] bool select_format();
    [[nodiscard]] bool select_present_mode(bool vsync);
    [[nodiscard]] VkResult create_semaphore(VkSemaphore& semaphore) const;
    // Pencere bildirilen boyda değilse ya da küçültülmüşse kurmaz ve eskimiş kalır.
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
    // Görüntü başına: ekran, kare GPU'da bittikten sonra da bekliyor olabilir. Aynı görüntü yeniden alınınca biter.
    VkSemaphore submit_semaphores_[max_images] = {};
    VkSemaphore acquire_semaphores_[frames_in_flight] = {};
    u32 image_index_ = 0;
    bool has_image_ = false;
    bool stale_ = true;
};

} // namespace wimble::gpu::vulkan
