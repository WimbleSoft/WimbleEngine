#include "wimble/gpu/vulkan/vulkan_device.h"

#include "wimble/core/assert.h"
#include "wimble/core/log.h"
#include "wimble/gpu/vulkan/vulkan_adapter.h"

#include <cstring>
#include <new>

namespace wimble::gpu::vulkan {

namespace {

constexpr const char* validation_layer = "VK_LAYER_KHRONOS_validation";

// Exactly as in bindless.hlsli.
enum Binding : u32 { binding_buffers, binding_textures, binding_samplers, binding_count };

template <class T>
T* allocate_slots(Arena& storage, u32 count) {
    T* const slots = storage.alloc_array<T>(count);
    for (u32 i = 0; slots != nullptr && i < count; ++i) {
        new (slots + i) T{};
    }
    return slots;
}

template <class T>
void set_name(const Context& context, VkObjectType type, T object, const char* name) {
    if (context.vk.vkSetDebugUtilsObjectNameEXT == nullptr) {
        return;
    }
    VkDebugUtilsObjectNameInfoEXT info{VK_STRUCTURE_TYPE_DEBUG_UTILS_OBJECT_NAME_INFO_EXT};
    info.objectType = type;
    info.objectHandle = reinterpret_cast<u64>(object);
    info.pObjectName = name;
    context.vk.vkSetDebugUtilsObjectNameEXT(context.device, &info);
}

VkFormat to_vulkan(Format format) {
    switch (format) {
    case Format::rgba8_srgb:
        return VK_FORMAT_R8G8B8A8_SRGB;
    case Format::d32:
        return VK_FORMAT_D32_SFLOAT;
    case Format::none:
        break;
    }
    return VK_FORMAT_UNDEFINED;
}

// Vulkan sorts the types from fast to slow, the first match is taken. VK_MAX_MEMORY_TYPES if there is none.
u32 find_memory_type(const VkPhysicalDeviceMemoryProperties& memory, u32 allowed, VkMemoryPropertyFlags wanted) {
    for (u32 i = 0; i < memory.memoryTypeCount; ++i) {
        if ((allowed & (1u << i)) != 0 && (memory.memoryTypes[i].propertyFlags & wanted) == wanted) {
            return i;
        }
    }
    return VK_MAX_MEMORY_TYPES;
}

void require(VkResult result, const char* operation) {
    WIMBLE_CHECK(result >= VK_SUCCESS, "vulkan: %s failed, %s (%d)", operation, result_name(result),
                 static_cast<int>(result));
}

} // namespace

// --- Setup ---

bool VulkanDevice::init(const DeviceDesc& desc, Arena& storage) {
    storage_ = &storage;
    buffers_ = allocate_slots<Buffer>(storage, max_buffers);
    textures_ = allocate_slots<Texture>(storage, max_textures);
    pipelines_ = allocate_slots<VkPipeline>(storage, max_pipelines);
    if (buffers_ == nullptr || textures_ == nullptr || pipelines_ == nullptr) {
        log_error("vulkan: out of memory for the resource tables");
        return false;
    }
    if (!init_tables(storage)) {
        return false;
    }

    const ArenaMark scratch = storage.mark();
    if (!create_instance(storage) || !select_adapter(context_, desc.adapter, storage, info_) ||
        !create_device(context_)) {
        return false;
    }
    storage.rewind(scratch);

    if (!create_frame_objects() || !create_descriptors() || !create_upload_buffers(desc.upload_bytes)) {
        return false;
    }
    list_.init(*this, context_.vk);
    return desc.window == nullptr || swapchain_.init(context_, static_cast<HWND>(desc.window), desc.window_width,
                                                     desc.window_height, desc.vsync);
}

bool VulkanDevice::find_validation_layer([[maybe_unused]] Arena& scratch,
                                         [[maybe_unused]] bool& sync_validation) const {
#if defined(WIMBLE_ASSERTS)
    // The loader loads the layer from the path given with backslashes.
    char path[] = WIMBLE_VULKAN_LAYER_PATH;
    for (char& c : path) {
        c = c == '/' ? '\\' : c;
    }
    SetEnvironmentVariableA("VK_ADD_LAYER_PATH", path);

    const Functions& vk = context_.vk;
    List<VkLayerProperties> layers;
    if (!enumerate(scratch, "vkEnumerateInstanceLayerProperties", layers, [&vk](u32* count, VkLayerProperties* items) {
            return vk.vkEnumerateInstanceLayerProperties(count, items);
        })) {
        return false;
    }
    for (const VkLayerProperties& layer : layers) {
        if (std::strcmp(layer.layerName, validation_layer) != 0) {
            continue;
        }
        List<VkExtensionProperties> extensions;
        sync_validation = enumerate(scratch, "vkEnumerateInstanceExtensionProperties", extensions,
                                    [&vk](u32* count, VkExtensionProperties* items) {
                                        return vk.vkEnumerateInstanceExtensionProperties(validation_layer, count,
                                                                                         items);
                                    }) &&
                          has_extension(extensions, VK_EXT_LAYER_SETTINGS_EXTENSION_NAME);
        if (!sync_validation) {
            log_error("vulkan: the validation layer lacks %s, synchronization is not validated",
                      VK_EXT_LAYER_SETTINGS_EXTENSION_NAME);
        }
        return true;
    }
    log_error("vulkan: %s is not installed in %s, commands are not validated", validation_layer, path);
#endif
    return false;
}

bool VulkanDevice::create_instance(Arena& scratch) {
    Functions& vk = context_.vk;
    library_ = load_library(vk);
    if (library_ == nullptr) {
        return false;
    }
    u32 version = 0;
    if (!succeeded(vk.vkEnumerateInstanceVersion(&version), "vkEnumerateInstanceVersion")) {
        return false;
    }
    if (version < VK_API_VERSION_1_3) {
        log_error("vulkan: the loader supports only %u.%u, 1.3 is needed", VK_API_VERSION_MAJOR(version),
                  VK_API_VERSION_MINOR(version));
        return false;
    }
    bool sync_validation = false;
    validation_enabled_ = find_validation_layer(scratch, sync_validation);

    VkApplicationInfo application{VK_STRUCTURE_TYPE_APPLICATION_INFO};
    application.pEngineName = "Wimble";
    application.apiVersion = VK_API_VERSION_1_3;

    VkDebugUtilsMessengerCreateInfoEXT messenger{VK_STRUCTURE_TYPE_DEBUG_UTILS_MESSENGER_CREATE_INFO_EXT};
    messenger.messageSeverity =
        VK_DEBUG_UTILS_MESSAGE_SEVERITY_WARNING_BIT_EXT | VK_DEBUG_UTILS_MESSAGE_SEVERITY_ERROR_BIT_EXT;
    messenger.messageType = VK_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT |
                            VK_DEBUG_UTILS_MESSAGE_TYPE_VALIDATION_BIT_EXT |
                            VK_DEBUG_UTILS_MESSAGE_TYPE_PERFORMANCE_BIT_EXT;
    messenger.pfnUserCallback = on_message;
    messenger.pUserData = this;

    const VkBool32 enabled = VK_TRUE;
    VkLayerSettingEXT setting{};
    setting.pLayerName = validation_layer;
    setting.pSettingName = "validate_sync";
    setting.type = VK_LAYER_SETTING_TYPE_BOOL32_EXT;
    setting.valueCount = 1;
    setting.pValues = &enabled;
    VkLayerSettingsCreateInfoEXT settings{VK_STRUCTURE_TYPE_LAYER_SETTINGS_CREATE_INFO_EXT};
    settings.settingCount = 1;
    settings.pSettings = &setting;

    const char* extensions[4] = {VK_KHR_SURFACE_EXTENSION_NAME, VK_KHR_WIN32_SURFACE_EXTENSION_NAME};
    VkInstanceCreateInfo instance{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
    instance.pApplicationInfo = &application;
    instance.enabledExtensionCount = 2;
    instance.ppEnabledExtensionNames = extensions;
    if (validation_enabled_) {
        instance.enabledLayerCount = 1;
        instance.ppEnabledLayerNames = &validation_layer;
        extensions[instance.enabledExtensionCount++] = VK_EXT_DEBUG_UTILS_EXTENSION_NAME;
        // Messages during the instance's own creation and destruction come to the copy in the chain.
        instance.pNext = &messenger;
    }
    if (sync_validation) {
        extensions[instance.enabledExtensionCount++] = VK_EXT_LAYER_SETTINGS_EXTENSION_NAME;
        messenger.pNext = &settings;
    }
    if (!succeeded(vk.vkCreateInstance(&instance, nullptr, &context_.instance), "vkCreateInstance")) {
        context_.instance = VK_NULL_HANDLE;
        return false;
    }
    if (!load_instance_functions(context_, validation_enabled_)) {
        // The function that would release it can be missing too.
        context_.instance = VK_NULL_HANDLE;
        return false;
    }
    if (validation_enabled_) {
        messenger.pNext = nullptr;
        if (!succeeded(vk.vkCreateDebugUtilsMessengerEXT(context_.instance, &messenger, nullptr, &messenger_),
                       "vkCreateDebugUtilsMessengerEXT")) {
            messenger_ = VK_NULL_HANDLE;
            return false;
        }
    }
    return true;
}

VKAPI_ATTR VkBool32 VKAPI_CALL VulkanDevice::on_message(VkDebugUtilsMessageSeverityFlagBitsEXT,
                                                        VkDebugUtilsMessageTypeFlagsEXT types,
                                                        const VkDebugUtilsMessengerCallbackDataEXT* data,
                                                        void* context) {
    // Only those of the general type come from the loader and describe layers of other programs, they are not our
    // errors.
    constexpr VkDebugUtilsMessageTypeFlagsEXT general = VK_DEBUG_UTILS_MESSAGE_TYPE_GENERAL_BIT_EXT;
    const char* const text = data->pMessage != nullptr ? data->pMessage : "(no text)";
    if (types == general) {
        log_error("vulkan loader: %s", text);
    } else {
        static_cast<VulkanDevice*>(context)->report_validation_message(text);
    }
    return VK_FALSE;
}

bool VulkanDevice::create_frame_objects() {
    const Functions& vk = context_.vk;
    VkSemaphoreTypeCreateInfo timeline{VK_STRUCTURE_TYPE_SEMAPHORE_TYPE_CREATE_INFO};
    timeline.semaphoreType = VK_SEMAPHORE_TYPE_TIMELINE;
    VkSemaphoreCreateInfo semaphore{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
    semaphore.pNext = &timeline;
    if (!succeeded(vk.vkCreateSemaphore(context_.device, &semaphore, nullptr, &frame_semaphore_),
                   "vkCreateSemaphore")) {
        return false;
    }

    VkQueryPoolCreateInfo queries{VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
    queries.queryType = VK_QUERY_TYPE_TIMESTAMP;
    queries.queryCount = max_queries * frames_in_flight;
    if (!succeeded(vk.vkCreateQueryPool(context_.device, &queries, nullptr, &query_pool_), "vkCreateQueryPool")) {
        return false;
    }

    VkCommandPoolCreateInfo pool{VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
    pool.flags = VK_COMMAND_POOL_CREATE_TRANSIENT_BIT;
    pool.queueFamilyIndex = context_.queue_family;
    for (u32 i = 0; i < frames_in_flight; ++i) {
        if (!succeeded(vk.vkCreateCommandPool(context_.device, &pool, nullptr, &command_pools_[i]),
                       "vkCreateCommandPool")) {
            return false;
        }
        VkCommandBufferAllocateInfo commands{VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
        commands.commandPool = command_pools_[i];
        commands.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        commands.commandBufferCount = 2;
        if (!succeeded(vk.vkAllocateCommandBuffers(context_.device, &commands, command_buffers_[i]),
                       "vkAllocateCommandBuffers")) {
            return false;
        }
    }
    return true;
}

bool VulkanDevice::create_descriptors() {
    const Functions& vk = context_.vk;
    constexpr u32 sampler_count = static_cast<u32>(Sampler::count);
    static_assert(sampler_count == 1, "every sampler needs its own object");

    VkSamplerCreateInfo sampler{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
    sampler.magFilter = VK_FILTER_LINEAR;
    sampler.minFilter = VK_FILTER_LINEAR;
    sampler.mipmapMode = VK_SAMPLER_MIPMAP_MODE_LINEAR;
    sampler.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sampler.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sampler.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sampler.maxLod = VK_LOD_CLAMP_NONE;
    if (!succeeded(vk.vkCreateSampler(context_.device, &sampler, nullptr, &sampler_), "vkCreateSampler")) {
        return false;
    }

    const VkDescriptorSetLayoutBinding bindings[binding_count] = {
        {binding_buffers, VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, max_buffers, shader_stages, nullptr},
        {binding_textures, VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE, max_textures, shader_stages, nullptr},
        {binding_samplers, VK_DESCRIPTOR_TYPE_SAMPLER, sampler_count, shader_stages, nullptr},
    };
    // Places the list does not use can be written after it is recorded and while the GPU runs.
    constexpr VkDescriptorBindingFlags updated_anytime = VK_DESCRIPTOR_BINDING_UPDATE_AFTER_BIND_BIT |
                                                         VK_DESCRIPTOR_BINDING_UPDATE_UNUSED_WHILE_PENDING_BIT |
                                                         VK_DESCRIPTOR_BINDING_PARTIALLY_BOUND_BIT;
    const VkDescriptorBindingFlags flags[binding_count] = {updated_anytime, updated_anytime, 0};
    VkDescriptorSetLayoutBindingFlagsCreateInfo flags_info{
        VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_BINDING_FLAGS_CREATE_INFO};
    flags_info.bindingCount = binding_count;
    flags_info.pBindingFlags = flags;
    VkDescriptorSetLayoutCreateInfo set_layout{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
    set_layout.pNext = &flags_info;
    set_layout.flags = VK_DESCRIPTOR_SET_LAYOUT_CREATE_UPDATE_AFTER_BIND_POOL_BIT;
    set_layout.bindingCount = binding_count;
    set_layout.pBindings = bindings;
    if (!succeeded(vk.vkCreateDescriptorSetLayout(context_.device, &set_layout, nullptr, &set_layout_),
                   "vkCreateDescriptorSetLayout")) {
        return false;
    }

    const VkPushConstantRange push{shader_stages, 0, max_push_bytes};
    VkPipelineLayoutCreateInfo layout{VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
    layout.setLayoutCount = 1;
    layout.pSetLayouts = &set_layout_;
    layout.pushConstantRangeCount = 1;
    layout.pPushConstantRanges = &push;
    if (!succeeded(vk.vkCreatePipelineLayout(context_.device, &layout, nullptr, &pipeline_layout_),
                   "vkCreatePipelineLayout")) {
        return false;
    }

    const VkDescriptorPoolSize sizes[binding_count] = {
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, max_buffers},
        {VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE, max_textures},
        {VK_DESCRIPTOR_TYPE_SAMPLER, sampler_count},
    };
    VkDescriptorPoolCreateInfo pool{VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
    pool.flags = VK_DESCRIPTOR_POOL_CREATE_UPDATE_AFTER_BIND_BIT;
    pool.maxSets = 1;
    pool.poolSizeCount = binding_count;
    pool.pPoolSizes = sizes;
    if (!succeeded(vk.vkCreateDescriptorPool(context_.device, &pool, nullptr, &descriptor_pool_),
                   "vkCreateDescriptorPool")) {
        return false;
    }
    VkDescriptorSetAllocateInfo set{VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
    set.descriptorPool = descriptor_pool_;
    set.descriptorSetCount = 1;
    set.pSetLayouts = &set_layout_;
    if (!succeeded(vk.vkAllocateDescriptorSets(context_.device, &set, &descriptor_set_),
                   "vkAllocateDescriptorSets")) {
        return false;
    }

    VkDescriptorImageInfo sampler_info{};
    sampler_info.sampler = sampler_;
    VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
    write.dstSet = descriptor_set_;
    write.dstBinding = binding_samplers;
    write.dstArrayElement = static_cast<u32>(Sampler::linear_clamp);
    write.descriptorCount = 1;
    write.descriptorType = VK_DESCRIPTOR_TYPE_SAMPLER;
    write.pImageInfo = &sampler_info;
    vk.vkUpdateDescriptorSets(context_.device, 1, &write, 0, nullptr);
    return true;
}

bool VulkanDevice::create_upload_buffers(usize bytes) {
    const usize capacity = align_up(bytes, 64 * kib);
    UploadBuffer uploads[frames_in_flight];
    for (UploadBuffer& upload : uploads) {
        upload.buffer = add_buffer_resource(Memory::upload, capacity, "upload");
        if (!upload.buffer.valid()) {
            return false;
        }
        upload.data = static_cast<u8*>(buffer_info(upload.buffer).mapped);
    }
    upload_.init(uploads, capacity);
    return true;
}

// --- Resources ---

bool VulkanDevice::allocate(Memory kind, const VkMemoryRequirements& needs, VkDeviceMemory& memory,
                            bool& coherent) const {
    constexpr VkMemoryPropertyFlags local = VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT;
    constexpr VkMemoryPropertyFlags visible = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT;
    constexpr VkMemoryPropertyFlags shared = VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    constexpr VkMemoryPropertyFlags cached = VK_MEMORY_PROPERTY_HOST_CACHED_BIT;
    // In order of preference, in the order of Memory. Reading from uncached memory is very slow.
    constexpr VkMemoryPropertyFlags choices[][3] = {
        {local, local, local},
        {visible | shared, visible | shared, visible | shared},
        {visible | cached | shared, visible | cached, visible | shared},
    };
    u32 type = VK_MAX_MEMORY_TYPES;
    for (const VkMemoryPropertyFlags wanted : choices[static_cast<u32>(kind)]) {
        type = find_memory_type(context_.memory, needs.memoryTypeBits, wanted);
        if (type != VK_MAX_MEMORY_TYPES) {
            break;
        }
    }
    if (type == VK_MAX_MEMORY_TYPES) {
        log_error("vulkan: no suitable memory type");
        return false;
    }
    coherent = (context_.memory.memoryTypes[type].propertyFlags & shared) != 0;
    VkMemoryAllocateInfo allocation{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
    allocation.allocationSize = needs.size;
    allocation.memoryTypeIndex = type;
    return succeeded(context_.vk.vkAllocateMemory(context_.device, &allocation, nullptr, &memory),
                     "vkAllocateMemory");
}

bool VulkanDevice::create_buffer_resource(Buffer& created, Memory kind, u64 bytes, void*& mapped) const {
    const Functions& vk = context_.vk;
    constexpr VkBufferUsageFlags shader_visible_usage =
        VK_BUFFER_USAGE_TRANSFER_SRC_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT | VK_BUFFER_USAGE_STORAGE_BUFFER_BIT |
        VK_BUFFER_USAGE_INDEX_BUFFER_BIT;
    constexpr VkBufferUsageFlags readback_usage = VK_BUFFER_USAGE_TRANSFER_DST_BIT;
    VkBufferCreateInfo desc{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
    desc.size = bytes;
    desc.usage = kind == Memory::readback ? readback_usage : shader_visible_usage;
    desc.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    if (!succeeded(vk.vkCreateBuffer(context_.device, &desc, nullptr, &created.buffer), "vkCreateBuffer")) {
        return false;
    }
    VkMemoryRequirements needs{};
    vk.vkGetBufferMemoryRequirements(context_.device, created.buffer, &needs);
    bool coherent = false;
    if (!allocate(kind, needs, created.memory, coherent) ||
        !succeeded(vk.vkBindBufferMemory(context_.device, created.buffer, created.memory, 0), "vkBindBufferMemory")) {
        return false;
    }
    if (kind == Memory::gpu) {
        return true;
    }
    created.needs_invalidate = !coherent;
    return succeeded(vk.vkMapMemory(context_.device, created.memory, 0, VK_WHOLE_SIZE, 0, &mapped), "vkMapMemory");
}

BufferHandle VulkanDevice::add_buffer_resource(Memory kind, u64 bytes, const char* name) {
    Buffer created;
    void* mapped = nullptr;
    const bool ok = create_buffer_resource(created, kind, bytes, mapped);
    if (created.needs_invalidate) {
        ++noncoherent_buffers_; // release decrements it
    }
    if (!ok) {
        log_error("vulkan: buffer '%s', %llu bytes", name, bytes);
        release(created);
        return {};
    }
    const bool shader_visible = kind != Memory::readback;
    const BufferHandle handle = add_buffer({.bytes = bytes, .mapped = mapped, .shader_visible = shader_visible});
    if (!handle.valid()) {
        release(created);
        return handle;
    }
    set_name(context_, VK_OBJECT_TYPE_BUFFER, created.buffer, name);
    if (shader_visible) {
        const u64 largest = context_.limits.maxStorageBufferRange;
        const VkDescriptorBufferInfo range{created.buffer, 0, bytes < largest ? bytes : largest};
        VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
        write.dstSet = descriptor_set_;
        write.dstBinding = binding_buffers;
        write.dstArrayElement = handle.index;
        write.descriptorCount = 1;
        write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        write.pBufferInfo = &range;
        context_.vk.vkUpdateDescriptorSets(context_.device, 1, &write, 0, nullptr);
    }
    buffers_[handle.index] = created;
    return handle;
}

BufferHandle VulkanDevice::create_buffer(const BufferDesc& desc) {
    WIMBLE_ASSERT(desc.bytes != 0);
    return add_buffer_resource(desc.memory == BufferMemory::readback ? Memory::readback : Memory::gpu,
                               align_up(desc.bytes, 4), desc.name);
}

bool VulkanDevice::create_texture_resource(Texture& created, const TextureDesc& desc) const {
    const Functions& vk = context_.vk;
    constexpr VkImageUsageFlags color_usage =
        VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
    constexpr VkImageUsageFlags depth_usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
    const bool is_depth = desc.format == Format::d32;
    VkImageCreateInfo image_desc{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
    image_desc.imageType = VK_IMAGE_TYPE_2D;
    image_desc.format = to_vulkan(desc.format);
    image_desc.extent = {desc.width, desc.height, 1};
    image_desc.mipLevels = 1;
    image_desc.arrayLayers = 1;
    image_desc.samples = VK_SAMPLE_COUNT_1_BIT;
    image_desc.tiling = VK_IMAGE_TILING_OPTIMAL;
    image_desc.usage = is_depth ? depth_usage : color_usage;
    image_desc.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    image_desc.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    if (!succeeded(vk.vkCreateImage(context_.device, &image_desc, nullptr, &created.image), "vkCreateImage")) {
        return false;
    }
    VkMemoryRequirements needs{};
    vk.vkGetImageMemoryRequirements(context_.device, created.image, &needs);
    bool coherent = false;
    if (!allocate(Memory::gpu, needs, created.memory, coherent) ||
        !succeeded(vk.vkBindImageMemory(context_.device, created.image, created.memory, 0), "vkBindImageMemory")) {
        return false;
    }
    VkImageViewCreateInfo view_desc{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
    view_desc.image = created.image;
    view_desc.viewType = VK_IMAGE_VIEW_TYPE_2D;
    view_desc.format = image_desc.format;
    view_desc.subresourceRange.aspectMask = is_depth ? VK_IMAGE_ASPECT_DEPTH_BIT : VK_IMAGE_ASPECT_COLOR_BIT;
    view_desc.subresourceRange.levelCount = 1;
    view_desc.subresourceRange.layerCount = 1;
    return succeeded(vk.vkCreateImageView(context_.device, &view_desc, nullptr, &created.view), "vkCreateImageView");
}

TextureHandle VulkanDevice::create_texture(const TextureDesc& desc) {
    WIMBLE_ASSERT(desc.width != 0 && desc.height != 0 && desc.format != Format::none);
    Texture created;
    if (!create_texture_resource(created, desc)) {
        log_error("vulkan: texture '%s', %ux%u", desc.name, desc.width, desc.height);
        release(created);
        return {};
    }
    const TextureHandle handle = add_texture({desc.width, desc.height, desc.format, desc.clear_color});
    if (!handle.valid()) {
        release(created);
        return handle;
    }
    set_name(context_, VK_OBJECT_TYPE_IMAGE, created.image, desc.name);
    if (desc.format != Format::d32) {
        VkDescriptorImageInfo image_info{};
        image_info.imageView = created.view;
        image_info.imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
        VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
        write.dstSet = descriptor_set_;
        write.dstBinding = binding_textures;
        write.dstArrayElement = handle.index;
        write.descriptorCount = 1;
        write.descriptorType = VK_DESCRIPTOR_TYPE_SAMPLED_IMAGE;
        write.pImageInfo = &image_info;
        context_.vk.vkUpdateDescriptorSets(context_.device, 1, &write, 0, nullptr);
    }
    textures_[handle.index] = created;
    return handle;
}

VkShaderModule VulkanDevice::create_shader_module(const ShaderBytes& code) {
    WIMBLE_ASSERT(code.bytes != 0 && code.bytes % 4 == 0, "SPIR-V is made of 32 bit words");
    // The alignment of embedded bytes is not guaranteed, while Vulkan wants 4 bytes.
    const ArenaMark mark = storage_->mark();
    u32* const words = storage_->alloc_array<u32>(code.bytes / 4);
    if (words == nullptr) {
        log_error("vulkan: out of memory for a shader, %zu bytes", code.bytes);
        return VK_NULL_HANDLE;
    }
    std::memcpy(words, code.data, code.bytes);
    VkShaderModuleCreateInfo desc{VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
    desc.codeSize = code.bytes;
    desc.pCode = words;
    VkShaderModule shader = VK_NULL_HANDLE;
    const bool ok = succeeded(context_.vk.vkCreateShaderModule(context_.device, &desc, nullptr, &shader),
                              "vkCreateShaderModule");
    storage_->rewind(mark);
    return ok ? shader : VK_NULL_HANDLE;
}

PipelineHandle VulkanDevice::create_pipeline(const PipelineDesc& desc) {
    WIMBLE_ASSERT(desc.color_format == Format::rgba8_srgb);
    WIMBLE_ASSERT(desc.depth_format == Format::none || desc.depth_format == Format::d32);
    WIMBLE_ASSERT(!desc.depth_test || desc.depth_format == Format::d32, "a depth test needs a depth format");
    const Functions& vk = context_.vk;

    VkPipelineShaderStageCreateInfo stages[2] = {};
    stages[0].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[0].stage = VK_SHADER_STAGE_VERTEX_BIT;
    stages[0].module = create_shader_module(desc.vertex.spirv);
    stages[0].pName = "main";
    stages[1].sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stages[1].stage = VK_SHADER_STAGE_FRAGMENT_BIT;
    stages[1].module = create_shader_module(desc.pixel.spirv);
    stages[1].pName = "main";

    const VkPipelineVertexInputStateCreateInfo vertex_input{
        VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
    VkPipelineInputAssemblyStateCreateInfo assembly{VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
    assembly.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
    VkPipelineViewportStateCreateInfo viewport{VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
    viewport.viewportCount = 1;
    viewport.scissorCount = 1;
    VkPipelineRasterizationStateCreateInfo raster{VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
    raster.polygonMode = VK_POLYGON_MODE_FILL;
    raster.cullMode = desc.cull_back ? VK_CULL_MODE_BACK_BIT : VK_CULL_MODE_NONE;
    // The winding is measured on the screen after the viewport with negative height is applied.
    raster.frontFace = VK_FRONT_FACE_COUNTER_CLOCKWISE;
    raster.lineWidth = 1.0f;
    VkPipelineMultisampleStateCreateInfo multisample{VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
    multisample.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
    VkPipelineDepthStencilStateCreateInfo depth{VK_STRUCTURE_TYPE_PIPELINE_DEPTH_STENCIL_STATE_CREATE_INFO};
    depth.depthTestEnable = desc.depth_test ? VK_TRUE : VK_FALSE;
    depth.depthWriteEnable = depth.depthTestEnable;
    depth.depthCompareOp = VK_COMPARE_OP_GREATER;
    VkPipelineColorBlendAttachmentState blend_target{};
    blend_target.colorWriteMask = VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT |
                                  VK_COLOR_COMPONENT_A_BIT;
    VkPipelineColorBlendStateCreateInfo blend{VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
    blend.attachmentCount = 1;
    blend.pAttachments = &blend_target;
    constexpr VkDynamicState dynamic_states[] = {VK_DYNAMIC_STATE_VIEWPORT, VK_DYNAMIC_STATE_SCISSOR};
    VkPipelineDynamicStateCreateInfo dynamic{VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
    dynamic.dynamicStateCount = 2;
    dynamic.pDynamicStates = dynamic_states;

    const VkFormat color_format = to_vulkan(desc.color_format);
    VkPipelineRenderingCreateInfo rendering{VK_STRUCTURE_TYPE_PIPELINE_RENDERING_CREATE_INFO};
    rendering.colorAttachmentCount = 1;
    rendering.pColorAttachmentFormats = &color_format;
    rendering.depthAttachmentFormat = to_vulkan(desc.depth_format);

    VkGraphicsPipelineCreateInfo state{VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
    state.pNext = &rendering;
    state.stageCount = 2;
    state.pStages = stages;
    state.pVertexInputState = &vertex_input;
    state.pInputAssemblyState = &assembly;
    state.pViewportState = &viewport;
    state.pRasterizationState = &raster;
    state.pMultisampleState = &multisample;
    state.pDepthStencilState = &depth;
    state.pColorBlendState = &blend;
    state.pDynamicState = &dynamic;
    state.layout = pipeline_layout_;

    VkPipeline created = VK_NULL_HANDLE;
    const bool ok = stages[0].module != VK_NULL_HANDLE && stages[1].module != VK_NULL_HANDLE &&
                    succeeded(vk.vkCreateGraphicsPipelines(context_.device, VK_NULL_HANDLE, 1, &state, nullptr,
                                                           &created),
                              "vkCreateGraphicsPipelines");
    for (const VkPipelineShaderStageCreateInfo& stage : stages) {
        vk.vkDestroyShaderModule(context_.device, stage.module, nullptr);
    }
    if (!ok) {
        log_error("vulkan: pipeline '%s'", desc.name);
        return {};
    }
    set_name(context_, VK_OBJECT_TYPE_PIPELINE, created, desc.name);
    const PipelineHandle handle = add_pipeline();
    if (!handle.valid()) {
        vk.vkDestroyPipeline(context_.device, created, nullptr);
        return handle;
    }
    pipelines_[handle.index] = created;
    return handle;
}

void VulkanDevice::release(Buffer& released) {
    if (released.needs_invalidate) {
        --noncoherent_buffers_;
    }
    context_.vk.vkDestroyBuffer(context_.device, released.buffer, nullptr);
    // Also removes the mapping.
    context_.vk.vkFreeMemory(context_.device, released.memory, nullptr);
    released = {};
}

void VulkanDevice::release(Texture& released) const {
    context_.vk.vkDestroyImageView(context_.device, released.view, nullptr);
    context_.vk.vkDestroyImage(context_.device, released.image, nullptr);
    context_.vk.vkFreeMemory(context_.device, released.memory, nullptr);
    released = {};
}

void VulkanDevice::release_resource(const RetiredResource& retired) {
    switch (retired.kind) {
    case ResourceKind::buffer:
        release(buffers_[retired.index]);
        break;
    case ResourceKind::texture:
        release(textures_[retired.index]);
        break;
    case ResourceKind::pipeline:
        context_.vk.vkDestroyPipeline(context_.device, pipelines_[retired.index], nullptr);
        pipelines_[retired.index] = VK_NULL_HANDLE;
        break;
    }
}

void VulkanDevice::bind_descriptors(VkCommandBuffer commands) const {
    context_.vk.vkCmdBindDescriptorSets(commands, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline_layout_, 0, 1,
                                        &descriptor_set_, 0, nullptr);
}

// --- Frame ---

void VulkanDevice::begin_frame() {
    const u64 finished = open_frame();
    if (finished != 0) {
        timed_wait([this, finished] { wait_for_frame(finished); });
        finish_frame(finished);
    }
    if (swapchain_.exists()) {
        timed_wait([this] { require(swapchain_.refresh(), "recreating the swapchain"); });
    }
    start_recording();
    list_used_ = false;
}

CommandList& VulkanDevice::begin_commands() {
    WIMBLE_CHECK(frame_is_open() && !list_used_, "one command list per open frame");
    require(context_.vk.vkResetCommandPool(context_.device, command_pools_[slot()], 0), "vkResetCommandPool");
    list_.begin(command_buffers_[slot()][0], command_buffers_[slot()][1]);
    list_used_ = true;
    mark_commands_recorded();
    return list_;
}

bool VulkanDevice::acquire_window_image() {
    timed_wait([this] { require(swapchain_.acquire(slot()), "vkAcquireNextImageKHR"); });
    return swapchain_.has_image();
}

void VulkanDevice::end_frame() {
    close_frame();

    // The first is the scene, the second the copy to the window. They are separate because a semaphore can hold back
    // all commands of a submission: only the copy waits for the screen.
    VkSubmitInfo2 submits[2] = {};
    VkCommandBufferSubmitInfo commands[2] = {};
    for (u32 i = 0; i < 2; ++i) {
        commands[i].sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_SUBMIT_INFO;
        submits[i].sType = VK_STRUCTURE_TYPE_SUBMIT_INFO_2;
        submits[i].pCommandBufferInfos = &commands[i];
    }

    written_queries_[slot()] = 0;
    if (list_used_) {
        list_.end();
        written_queries_[slot()] = query_count();
        commands[0].commandBuffer = list_.get();
        submits[0].commandBufferInfoCount = 1;
    }

    VkSemaphoreSubmitInfo wait{VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO};
    VkSemaphoreSubmitInfo signals[2] = {};
    signals[0].sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
    signals[0].semaphore = frame_semaphore_;
    signals[0].value = frame();
    signals[0].stageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
    const bool has_image = swapchain_.has_image();
    if (has_image) {
        commands[1].commandBuffer = list_.get_window();
        submits[1].commandBufferInfoCount = 1;
        wait.semaphore = swapchain_.acquire_semaphore(slot());
        wait.stageMask = VK_PIPELINE_STAGE_2_COPY_BIT;
        submits[1].waitSemaphoreInfoCount = 1;
        submits[1].pWaitSemaphoreInfos = &wait;
        signals[1].sType = VK_STRUCTURE_TYPE_SEMAPHORE_SUBMIT_INFO;
        signals[1].semaphore = swapchain_.submit_semaphore();
        signals[1].stageMask = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
    }
    // The last submission signals the frame's semaphore. The signal also waits for everything earlier in the queue,
    // that is the first one too.
    const u32 submit_count = has_image ? 2u : 1u;
    VkSubmitInfo2& last = submits[submit_count - 1];
    last.signalSemaphoreInfoCount = submit_count;
    last.pSignalSemaphoreInfos = signals;
    require(context_.vk.vkQueueSubmit2(context_.queue, submit_count, submits, VK_NULL_HANDLE), "vkQueueSubmit2");
    if (has_image) {
        // As in DX12, the whole present call counts as waiting.
        VkResult result = VK_SUCCESS;
        timed_wait([this, &result] { result = swapchain_.present(); });
        if (result != VK_ERROR_OUT_OF_DATE_KHR) {
            require(result, "vkQueuePresentKHR");
            mark_presented();
        }
    }
}

void VulkanDevice::wait_for_frame(u64 finished) const {
    VkSemaphoreWaitInfo wait{VK_STRUCTURE_TYPE_SEMAPHORE_WAIT_INFO};
    wait.semaphoreCount = 1;
    wait.pSemaphores = &frame_semaphore_;
    wait.pValues = &finished;
    require(context_.vk.vkWaitSemaphores(context_.device, &wait, UINT64_MAX), "vkWaitSemaphores");
}

void VulkanDevice::finish_frame(u64 finished) {
    read_timings(finished);
    invalidate_readback_buffers();
    RetiredResource retired{};
    while (next_retired(finished, retired)) {
        release_resource(retired);
    }
}

void VulkanDevice::read_timings(u64 finished) {
    const u32 index = static_cast<u32>(finished % frames_in_flight);
    const u32 count = written_queries_[index];
    u64 ticks[max_queries] = {};
    if (count != 0) {
        written_queries_[index] = 0;
        require(context_.vk.vkGetQueryPoolResults(context_.device, query_pool_, index * max_queries, count,
                                                  count * sizeof(u64), ticks, sizeof(u64), VK_QUERY_RESULT_64_BIT),
                "vkGetQueryPoolResults");
        // The counter restarts from zero when its valid bits are full. The difference from the start of the frame comes
        // out right even with an overflow.
        const u32 bits = context_.timestamp_valid_bits;
        const u64 mask = bits >= 64 ? UINT64_MAX : (u64{1} << bits) - 1;
        const u64 start = ticks[0];
        for (u32 i = 0; i < count; ++i) {
            const u64 elapsed = (ticks[i] - start) & mask;
            // A difference larger than half is a timestamp that falls a little before the start.
            ticks[i] = elapsed > mask / 2 ? 0 : elapsed;
        }
    }
    store_timings(finished, ticks, static_cast<f64>(context_.limits.timestampPeriod));
}

void VulkanDevice::invalidate_readback_buffers() const {
    if (noncoherent_buffers_ == 0) {
        return;
    }
    for (u32 i = 0; i < max_buffers; ++i) {
        if (buffers_[i].needs_invalidate) {
            // It is the whole memory, so no rounding to nonCoherentAtomSize is needed.
            VkMappedMemoryRange range{VK_STRUCTURE_TYPE_MAPPED_MEMORY_RANGE};
            range.memory = buffers_[i].memory;
            range.size = VK_WHOLE_SIZE;
            require(context_.vk.vkInvalidateMappedMemoryRanges(context_.device, 1, &range),
                    "vkInvalidateMappedMemoryRanges");
        }
    }
}

void VulkanDevice::wait_idle() {
    WIMBLE_ASSERT(!frame_is_open(), "wait_idle is called between frames");
    const u64 last = frame();
    wait_for_frame(last);
    if (last > 1) {
        finish_frame(last - 1);
    }
    finish_frame(last);
}

void VulkanDevice::resize_window(u32 width, u32 height) {
    WIMBLE_ASSERT(swapchain_.exists(), "the device has no window");
    WIMBLE_ASSERT(width != 0 && height != 0);
    wait_idle();
    require(swapchain_.resize(width, height), "resizing the swapchain");
}

void VulkanDevice::shutdown() {
    WIMBLE_ASSERT(!frame_is_open(), "the device is destroyed between frames");
    const Functions& vk = context_.vk;
    if (context_.device != VK_NULL_HANDLE) {
        // Also waits for the presented ones, the frame's semaphore does not cover them.
        require(vk.vkDeviceWaitIdle(context_.device), "vkDeviceWaitIdle");
        swapchain_.destroy();
        for (u32 i = 0; i < max_pipelines; ++i) {
            vk.vkDestroyPipeline(context_.device, pipelines_[i], nullptr);
        }
        for (u32 i = 0; i < max_textures; ++i) {
            release(textures_[i]);
        }
        for (u32 i = 0; i < max_buffers; ++i) {
            release(buffers_[i]);
        }
        vk.vkDestroyPipelineLayout(context_.device, pipeline_layout_, nullptr);
        vk.vkDestroyDescriptorPool(context_.device, descriptor_pool_, nullptr);
        vk.vkDestroyDescriptorSetLayout(context_.device, set_layout_, nullptr);
        vk.vkDestroySampler(context_.device, sampler_, nullptr);
        vk.vkDestroyQueryPool(context_.device, query_pool_, nullptr);
        for (const VkCommandPool pool : command_pools_) {
            vk.vkDestroyCommandPool(context_.device, pool, nullptr);
        }
        vk.vkDestroySemaphore(context_.device, frame_semaphore_, nullptr);
        vk.vkDestroyDevice(context_.device, nullptr);
    }
    if (context_.instance != VK_NULL_HANDLE) {
        if (messenger_ != VK_NULL_HANDLE) {
            vk.vkDestroyDebugUtilsMessengerEXT(context_.instance, messenger_, nullptr);
        }
        vk.vkDestroyInstance(context_.instance, nullptr);
    }
    if (library_ != nullptr) {
        FreeLibrary(library_);
    }
    // The memory belongs to the arena, delete is not called.
    this->~VulkanDevice();
}

} // namespace wimble::gpu::vulkan
