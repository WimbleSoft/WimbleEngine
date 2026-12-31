#include "wimble/gpu/vulkan/vulkan_command_list.h"

#include "wimble/core/assert.h"
#include "wimble/gpu/vulkan/vulkan_device.h"

namespace wimble::gpu::vulkan {

namespace {

struct BufferScope {
    VkPipelineStageFlags2 stage;
    VkAccessFlags2 access;
};

struct TextureScope {
    VkPipelineStageFlags2 stage;
    VkAccessFlags2 access;
    VkImageLayout layout;
};

BufferScope scope_of(BufferUse use) {
    switch (use) {
    case BufferUse::copy_source:
        return {VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT};
    case BufferUse::copy_dest:
        return {VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT};
    case BufferUse::shader_read:
        return {VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
                VK_ACCESS_2_SHADER_STORAGE_READ_BIT};
    case BufferUse::index_read:
        return {VK_PIPELINE_STAGE_2_INDEX_INPUT_BIT, VK_ACCESS_2_INDEX_READ_BIT};
    case BufferUse::host_read:
        break;
    }
    return {VK_PIPELINE_STAGE_2_HOST_BIT, VK_ACCESS_2_HOST_READ_BIT};
}

TextureScope scope_of(TextureUse use) {
    switch (use) {
    case TextureUse::color_target:
        return {VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT,
                VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT | VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT,
                VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
    case TextureUse::depth_target:
        return {VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT,
                VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT | VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT,
                VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL};
    case TextureUse::shader_read:
        return {VK_PIPELINE_STAGE_2_VERTEX_SHADER_BIT | VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT,
                VK_ACCESS_2_SHADER_SAMPLED_READ_BIT, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL};
    case TextureUse::copy_source:
        return {VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_READ_BIT, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL};
    case TextureUse::undefined:
        break;
    }
    // Even though the contents are discarded, the previous frame may still be using the image, and how it uses it is
    // unknown. In DX12 the submission order of the lists takes care of this, in Vulkan the transition itself must wait.
    return {VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_MEMORY_WRITE_BIT, VK_IMAGE_LAYOUT_UNDEFINED};
}

VkImageMemoryBarrier2 image_barrier(VkImage image, VkImageAspectFlags aspect, const TextureScope& before,
                                    const TextureScope& after) {
    VkImageMemoryBarrier2 barrier{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
    barrier.srcStageMask = before.stage;
    barrier.srcAccessMask = before.access;
    barrier.dstStageMask = after.stage;
    barrier.dstAccessMask = after.access;
    barrier.oldLayout = before.layout;
    barrier.newLayout = after.layout;
    barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    barrier.image = image;
    barrier.subresourceRange = {aspect, 0, 1, 0, 1};
    return barrier;
}

VkAttachmentLoadOp to_vulkan(LoadOp load) {
    switch (load) {
    case LoadOp::load:
        return VK_ATTACHMENT_LOAD_OP_LOAD;
    case LoadOp::clear:
        return VK_ATTACHMENT_LOAD_OP_CLEAR;
    case LoadOp::discard:
        break;
    }
    return VK_ATTACHMENT_LOAD_OP_DONT_CARE;
}

VkRenderingAttachmentInfo attachment(const RenderTarget& target, VkImageView view, VkImageLayout layout) {
    VkRenderingAttachmentInfo info{VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO};
    info.imageView = view;
    info.imageLayout = layout;
    info.loadOp = to_vulkan(target.load);
    info.storeOp = target.store == StoreOp::store ? VK_ATTACHMENT_STORE_OP_STORE : VK_ATTACHMENT_STORE_OP_DONT_CARE;
    return info;
}

constexpr VkImageSubresourceLayers color_layer{VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};

} // namespace

void VulkanCommandList::init(VulkanDevice& device, const Functions& vk) {
    device_ = &device;
    vk_ = &vk;
}

void VulkanCommandList::begin_buffer(VkCommandBuffer commands) const {
    VkCommandBufferBeginInfo info{VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
    info.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    const VkResult result = vk_->vkBeginCommandBuffer(commands, &info);
    WIMBLE_CHECK(result >= VK_SUCCESS, "vkBeginCommandBuffer failed, %s", result_name(result));
}

void VulkanCommandList::end_buffer(VkCommandBuffer commands) const {
    const VkResult result = vk_->vkEndCommandBuffer(commands);
    WIMBLE_CHECK(result >= VK_SUCCESS, "vkEndCommandBuffer failed, %s", result_name(result));
}

void VulkanCommandList::begin(VkCommandBuffer commands, VkCommandBuffer window_commands) {
    commands_ = commands;
    window_commands_ = window_commands;
    copied_to_window_ = false;
    begin_buffer(commands_);
    vk_->vkCmdResetQueryPool(commands_, device_->query_pool(), device_->slot() * max_queries, max_queries);
    write_timestamp(0);
    device_->bind_descriptors(commands_);
}

void VulkanCommandList::end() {
    WIMBLE_ASSERT(!in_render_pass_, "a render pass was not ended");
    write_timestamp(1);
    end_buffer(commands_);
}

void VulkanCommandList::write_timestamp(u32 query) {
    // Written when all previous commands finish, DX12's timestamp is the same.
    vk_->vkCmdWriteTimestamp2(commands_, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, device_->query_pool(),
                              device_->slot() * max_queries + query);
}

void VulkanCommandList::copy_buffer(BufferHandle dest, u64 dest_offset, BufferHandle source, u64 source_offset,
                                    u64 bytes) {
    WIMBLE_ASSERT(can_record());
    WIMBLE_ASSERT(dest_offset + bytes <= device_->buffer_info(dest).bytes);
    WIMBLE_ASSERT(source_offset + bytes <= device_->buffer_info(source).bytes);
    const VkBufferCopy region{source_offset, dest_offset, bytes};
    vk_->vkCmdCopyBuffer(commands_, device_->buffer(source), device_->buffer(dest), 1, &region);
}

void VulkanCommandList::copy_texture_to_buffer(BufferHandle dest, TextureHandle source) {
    WIMBLE_ASSERT(can_record());
    const TextureInfo& texture = device_->texture_info(source);
    const ReadbackLayout layout = readback_layout(texture.width, texture.height);
    WIMBLE_ASSERT(layout.bytes <= device_->buffer_info(dest).bytes, "readback buffer is too small");
    WIMBLE_ASSERT(texture.format != Format::d32, "depth targets cannot be copied");

    VkBufferImageCopy region{};
    region.bufferRowLength = layout.row_bytes / 4; // pixels
    region.imageSubresource = color_layer;
    region.imageExtent = {texture.width, texture.height, 1};
    vk_->vkCmdCopyImageToBuffer(commands_, device_->image(source), VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                                device_->buffer(dest), 1, &region);
}

void VulkanCommandList::copy_to_window(TextureHandle source) {
    const Swapchain& swapchain = device_->swapchain();
    WIMBLE_ASSERT(swapchain.exists(), "the device has no window");
    WIMBLE_ASSERT(can_record());
    const TextureInfo& texture = device_->texture_info(source);
    WIMBLE_CHECK(swapchain.has_size(texture.width, texture.height), "the image is %ux%u, not the size of the window",
                 texture.width, texture.height);
    copied_to_window_ = true;
    if (!device_->acquire_window_image()) {
        return;
    }

    // The copy stage is the stage at which the acquire semaphore is waited on, this is how the transition is chained
    // after it.
    constexpr TextureScope acquired{VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_NONE, VK_IMAGE_LAYOUT_UNDEFINED};
    constexpr TextureScope copy_dest{VK_PIPELINE_STAGE_2_COPY_BIT, VK_ACCESS_2_TRANSFER_WRITE_BIT,
                                     VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL};
    // A semaphore orders the screen's read.
    constexpr TextureScope present{VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, VK_ACCESS_2_NONE,
                                   VK_IMAGE_LAYOUT_PRESENT_SRC_KHR};
    const VkImage window_image = swapchain.image();
    begin_buffer(window_commands_);
    // The transition that brings source to copy_source is in the first buffer. It comes earlier in submission order, so
    // it covers this copy too.
    barrier(window_commands_, image_barrier(window_image, VK_IMAGE_ASPECT_COLOR_BIT, acquired, copy_dest));
    VkImageCopy region{};
    region.srcSubresource = color_layer;
    region.dstSubresource = color_layer;
    region.extent = {texture.width, texture.height, 1};
    vk_->vkCmdCopyImage(window_commands_, device_->image(source), VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, window_image,
                        VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &region);
    barrier(window_commands_, image_barrier(window_image, VK_IMAGE_ASPECT_COLOR_BIT, copy_dest, present));
    end_buffer(window_commands_);
}

void VulkanCommandList::barrier(VkCommandBuffer commands, const VkImageMemoryBarrier2& image) const {
    VkDependencyInfo info{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
    info.imageMemoryBarrierCount = 1;
    info.pImageMemoryBarriers = &image;
    vk_->vkCmdPipelineBarrier2(commands, &info);
}

void VulkanCommandList::transition(BufferHandle buffer, BufferUse before, BufferUse after) {
    WIMBLE_ASSERT(can_record());
    const BufferScope from = scope_of(before);
    const BufferScope to = scope_of(after);
    VkBufferMemoryBarrier2 buffer_barrier{VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
    buffer_barrier.srcStageMask = from.stage;
    buffer_barrier.srcAccessMask = from.access;
    buffer_barrier.dstStageMask = to.stage;
    buffer_barrier.dstAccessMask = to.access;
    buffer_barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    buffer_barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    buffer_barrier.buffer = device_->buffer(buffer);
    buffer_barrier.size = VK_WHOLE_SIZE;
    VkDependencyInfo info{VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
    info.bufferMemoryBarrierCount = 1;
    info.pBufferMemoryBarriers = &buffer_barrier;
    vk_->vkCmdPipelineBarrier2(commands_, &info);
}

void VulkanCommandList::transition(TextureHandle texture, TextureUse before, TextureUse after) {
    WIMBLE_ASSERT(can_record());
    WIMBLE_ASSERT(after != TextureUse::undefined);
    const bool is_depth = device_->texture_info(texture).format == Format::d32;
    const VkImageAspectFlags aspect = is_depth ? VK_IMAGE_ASPECT_DEPTH_BIT : VK_IMAGE_ASPECT_COLOR_BIT;
    barrier(commands_, image_barrier(device_->image(texture), aspect, scope_of(before), scope_of(after)));
}

void VulkanCommandList::begin_render_pass(const RenderPassDesc& pass) {
    WIMBLE_ASSERT(can_record(), "render passes cannot be nested or follow copy_to_window");
    const TextureInfo& color = device_->texture_info(pass.color.texture);
    WIMBLE_ASSERT(color.format != Format::d32);
    VkRenderingAttachmentInfo color_attachment =
        attachment(pass.color, device_->view(pass.color.texture), VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL);
    color_attachment.clearValue.color.float32[0] = color.clear_color.r;
    color_attachment.clearValue.color.float32[1] = color.clear_color.g;
    color_attachment.clearValue.color.float32[2] = color.clear_color.b;
    color_attachment.clearValue.color.float32[3] = color.clear_color.a;

    VkRenderingInfo info{VK_STRUCTURE_TYPE_RENDERING_INFO};
    info.renderArea.extent = {color.width, color.height};
    info.layerCount = 1;
    info.colorAttachmentCount = 1;
    info.pColorAttachments = &color_attachment;

    VkRenderingAttachmentInfo depth_attachment{};
    if (pass.depth.texture.valid()) {
        const TextureInfo& depth = device_->texture_info(pass.depth.texture);
        WIMBLE_ASSERT(depth.format == Format::d32);
        WIMBLE_ASSERT(depth.width == color.width && depth.height == color.height, "render targets differ in size");
        depth_attachment = attachment(pass.depth, device_->view(pass.depth.texture),
                                      VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL);
        depth_attachment.clearValue.depthStencil = {0.0f, 0};
        info.pDepthAttachment = &depth_attachment;
    }
    vk_->vkCmdBeginRendering(commands_, &info);
    in_render_pass_ = true;
    set_viewport({0.0f, 0.0f, static_cast<f32>(color.width), static_cast<f32>(color.height)});
    set_scissor({0, 0, color.width, color.height});
}

void VulkanCommandList::end_render_pass() {
    WIMBLE_ASSERT(in_render_pass_, "no render pass is open");
    vk_->vkCmdEndRendering(commands_);
    in_render_pass_ = false;
}

void VulkanCommandList::set_viewport(const Viewport& viewport) {
    // Negative height: in Vulkan's clip space +Y is down, in DX12's it is up.
    const VkViewport value{viewport.x, viewport.y + viewport.height, viewport.width, -viewport.height, 0.0f, 1.0f};
    vk_->vkCmdSetViewport(commands_, 0, 1, &value);
}

void VulkanCommandList::set_scissor(const Scissor& scissor) {
    const VkRect2D value{{static_cast<i32>(scissor.x), static_cast<i32>(scissor.y)}, {scissor.width, scissor.height}};
    vk_->vkCmdSetScissor(commands_, 0, 1, &value);
}

void VulkanCommandList::set_pipeline(PipelineHandle pipeline) {
    vk_->vkCmdBindPipeline(commands_, VK_PIPELINE_BIND_POINT_GRAPHICS, device_->pipeline(pipeline));
}

void VulkanCommandList::set_push_constants(const void* data, u32 bytes) {
    WIMBLE_ASSERT(bytes != 0 && bytes % 4 == 0 && bytes <= max_push_bytes);
    vk_->vkCmdPushConstants(commands_, device_->pipeline_layout(), shader_stages, 0, bytes, data);
}

void VulkanCommandList::set_index_buffer(BufferHandle buffer, u64 offset) {
    WIMBLE_ASSERT(offset % 4 == 0 && offset < device_->buffer_info(buffer).bytes);
    vk_->vkCmdBindIndexBuffer(commands_, device_->buffer(buffer), offset, VK_INDEX_TYPE_UINT32);
}

void VulkanCommandList::draw(u32 vertex_count, u32 instance_count) {
    WIMBLE_ASSERT(in_render_pass_);
    vk_->vkCmdDraw(commands_, vertex_count, instance_count, 0, 0);
}

void VulkanCommandList::draw_indexed(u32 index_count, u32 instance_count) {
    WIMBLE_ASSERT(in_render_pass_);
    vk_->vkCmdDrawIndexed(commands_, index_count, instance_count, 0, 0, 0);
}

u32 VulkanCommandList::begin_zone(const char* name) {
    WIMBLE_ASSERT(can_record());
    const u32 zone = device_->open_zone(name);
    write_timestamp(zone_begin_query(zone));
    return zone;
}

void VulkanCommandList::end_zone(u32 zone) {
    WIMBLE_ASSERT(can_record());
    device_->close_zone(zone);
    write_timestamp(zone_end_query(zone));
}

} // namespace wimble::gpu::vulkan
