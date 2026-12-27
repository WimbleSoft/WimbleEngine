#pragma once

#include "wimble/gpu/device.h"
#include "wimble/gpu/vulkan/vulkan_common.h"

namespace wimble::gpu::vulkan {

class VulkanDevice;

class VulkanCommandList final : public CommandList {
public:
    void init(VulkanDevice& device, const Functions& vk);

    // Karenin ilk zaman damgası begin'de, sonuncusu end'de alınır. İki buffer da sıfırlanmış olmalı.
    // Pencereye dokunan komutlar window_commands'a yazılır: yalnızca onlar ekranı bekler ve ölçüme girmezler.
    void begin(VkCommandBuffer commands, VkCommandBuffer window_commands);
    void end();
    [[nodiscard]] VkCommandBuffer get() const { return commands_; }
    // Yalnızca copy_to_window görüntü aldıysa kaydedilmiştir.
    [[nodiscard]] VkCommandBuffer get_window() const { return window_commands_; }

    void copy_buffer(BufferHandle dest, u64 dest_offset, BufferHandle source, u64 source_offset, u64 bytes) override;
    void copy_texture_to_buffer(BufferHandle dest, TextureHandle source) override;
    void copy_to_window(TextureHandle source) override;
    void transition(BufferHandle buffer, BufferUse before, BufferUse after) override;
    void transition(TextureHandle texture, TextureUse before, TextureUse after) override;
    void begin_render_pass(const RenderPassDesc& pass) override;
    void end_render_pass() override;
    void set_viewport(const Viewport& viewport) override;
    void set_scissor(const Scissor& scissor) override;
    void set_pipeline(PipelineHandle pipeline) override;
    void set_push_constants(const void* data, u32 bytes) override;
    void set_index_buffer(BufferHandle buffer, u64 offset) override;
    void draw(u32 vertex_count, u32 instance_count) override;
    void draw_indexed(u32 index_count, u32 instance_count) override;
    [[nodiscard]] u32 begin_zone(const char* name) override;
    void end_zone(u32 zone) override;

private:
    // Render pass'in dışında ve copy_to_window'dan önce.
    [[nodiscard]] bool can_record() const { return !in_render_pass_ && !copied_to_window_; }
    void begin_buffer(VkCommandBuffer commands) const;
    void end_buffer(VkCommandBuffer commands) const;
    void write_timestamp(u32 query);
    void barrier(VkCommandBuffer commands, const VkImageMemoryBarrier2& image) const;

    VulkanDevice* device_ = nullptr;
    const Functions* vk_ = nullptr;
    // Açık karenin.
    VkCommandBuffer commands_ = VK_NULL_HANDLE;
    VkCommandBuffer window_commands_ = VK_NULL_HANDLE;
    bool copied_to_window_ = false;
    bool in_render_pass_ = false;
};

} // namespace wimble::gpu::vulkan
