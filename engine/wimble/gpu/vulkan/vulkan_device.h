#pragma once

#include "wimble/gpu/device_base.h"
#include "wimble/gpu/vulkan/vulkan_command_list.h"
#include "wimble/gpu/vulkan/vulkan_common.h"
#include "wimble/gpu/vulkan/vulkan_swapchain.h"

namespace wimble::gpu::vulkan {

// The stages that see the push constant and all bindings.
inline constexpr VkShaderStageFlags shader_stages = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;

class VulkanDevice final : public DeviceBase {
public:
    // shutdown is called even if it is left half done.
    [[nodiscard]] bool init(const DeviceDesc& desc, Arena& storage);

    [[nodiscard]] BufferHandle create_buffer(const BufferDesc& desc) override;
    [[nodiscard]] TextureHandle create_texture(const TextureDesc& desc) override;
    [[nodiscard]] PipelineHandle create_pipeline(const PipelineDesc& desc) override;
    void begin_frame() override;
    [[nodiscard]] CommandList& begin_commands() override;
    void end_frame() override;
    void wait_idle() override;
    void resize_window(u32 width, u32 height) override;
    void shutdown() override;

    // --- For the command list ---

    [[nodiscard]] VkBuffer buffer(BufferHandle handle) const { return buffers_[index_of(handle)].buffer; }
    [[nodiscard]] VkImage image(TextureHandle handle) const { return textures_[index_of(handle)].image; }
    [[nodiscard]] VkImageView view(TextureHandle handle) const { return textures_[index_of(handle)].view; }
    [[nodiscard]] VkPipeline pipeline(PipelineHandle handle) const { return pipelines_[index_of(handle)]; }
    [[nodiscard]] VkPipelineLayout pipeline_layout() const { return pipeline_layout_; }
    [[nodiscard]] VkQueryPool query_pool() const { return query_pool_; }
    [[nodiscard]] const Swapchain& swapchain() const { return swapchain_; }
    void bind_descriptors(VkCommandBuffer commands) const;
    // Can wait for the screen. False if the window gives no image at that moment.
    [[nodiscard]] bool acquire_window_image();

private:
    enum class Memory : u8 { gpu, upload, readback };

    // Each resource has its own memory.
    struct Buffer {
        VkBuffer buffer = VK_NULL_HANDLE;
        VkDeviceMemory memory = VK_NULL_HANDLE;
        bool needs_invalidate = false; // before the CPU reads
    };
    struct Texture {
        VkImage image = VK_NULL_HANDLE;
        VkDeviceMemory memory = VK_NULL_HANDLE;
        VkImageView view = VK_NULL_HANDLE;
    };

    static VKAPI_ATTR VkBool32 VKAPI_CALL on_message(VkDebugUtilsMessageSeverityFlagBitsEXT severity,
                                                     VkDebugUtilsMessageTypeFlagsEXT types,
                                                     const VkDebugUtilsMessengerCallbackDataEXT* data, void* context);

    // Looks for the layer in a checked build and logs if it is missing. sync_validation is whether the layer accepts
    // that setting.
    [[nodiscard]] bool find_validation_layer(Arena& scratch, bool& sync_validation) const;
    [[nodiscard]] bool create_instance(Arena& scratch);
    [[nodiscard]] bool create_frame_objects();
    [[nodiscard]] bool create_descriptors();
    [[nodiscard]] bool create_upload_buffers(usize bytes);

    // Logs on failure. coherent says that the memory synchronizes with the CPU by itself.
    [[nodiscard]] bool allocate(Memory kind, const VkMemoryRequirements& needs, VkDeviceMemory& memory,
                                bool& coherent) const;
    // Creates, maps and registers the resource. Logs on failure, nothing is left behind.
    [[nodiscard]] BufferHandle add_buffer_resource(Memory kind, u64 bytes, const char* name);
    [[nodiscard]] bool create_buffer_resource(Buffer& created, Memory kind, u64 bytes, void*& mapped) const;
    [[nodiscard]] bool create_texture_resource(Texture& created, const TextureDesc& desc) const;
    [[nodiscard]] VkShaderModule create_shader_module(const ShaderBytes& code);
    void release(Buffer& released);
    void release(Texture& released) const;
    void release_resource(const RetiredResource& retired);

    void wait_for_frame(u64 finished) const;
    void finish_frame(u64 finished);
    void read_timings(u64 finished);
    void invalidate_readback_buffers() const;

    Arena* storage_ = nullptr;
    HMODULE library_ = nullptr;
    Context context_;
    VkDebugUtilsMessengerEXT messenger_ = VK_NULL_HANDLE;

    VkSemaphore frame_semaphore_ = VK_NULL_HANDLE; // timeline, its value is the last frame finished on the GPU
    VkCommandPool command_pools_[frames_in_flight] = {};
    // The first is the scene's, the second is that of the copy to the window.
    VkCommandBuffer command_buffers_[frames_in_flight][2] = {};
    VulkanCommandList list_;
    bool list_used_ = false; // in the open frame

    VkQueryPool query_pool_ = VK_NULL_HANDLE;
    u32 written_queries_[frames_in_flight] = {}; // not read yet

    VkSampler sampler_ = VK_NULL_HANDLE;
    VkDescriptorSetLayout set_layout_ = VK_NULL_HANDLE;
    VkDescriptorPool descriptor_pool_ = VK_NULL_HANDLE;
    VkDescriptorSet descriptor_set_ = VK_NULL_HANDLE;
    VkPipelineLayout pipeline_layout_ = VK_NULL_HANDLE;

    Swapchain swapchain_;

    // By the index of the handle, the fields of an empty place are null.
    Buffer* buffers_ = nullptr;
    Texture* textures_ = nullptr;
    VkPipeline* pipelines_ = nullptr;
    u32 noncoherent_buffers_ = 0;
};

} // namespace wimble::gpu::vulkan
