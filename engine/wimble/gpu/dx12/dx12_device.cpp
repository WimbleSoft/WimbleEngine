#include "wimble/gpu/dx12/dx12_device.h"

#include "wimble/core/assert.h"
#include "wimble/core/log.h"
#include "wimble/gpu/dx12/create.h"

#include <cstring>
#include <new>

#pragma comment(lib, "d3d12.lib")
#pragma comment(lib, "dxgi.lib")
#pragma comment(lib, "user32.lib")

namespace wimble::gpu::dx12 {

namespace {

constexpr UINT unbounded = 0xFFFFFFFFu;

void set_name(ID3D12Object* object, const char* name) {
    wchar_t wide[128];
    if (MultiByteToWideChar(CP_UTF8, 0, name, -1, wide, 128) != 0) {
        object->SetName(wide);
    }
}

const char* removed_reason_name(HRESULT reason) {
    switch (reason) {
    case S_OK:
        return "device is not removed";
    case DXGI_ERROR_DEVICE_HUNG:
        return "hung, invalid commands";
    case DXGI_ERROR_DEVICE_REMOVED:
        return "adapter removed or driver updated";
    case DXGI_ERROR_DEVICE_RESET:
        return "reset by another device";
    case DXGI_ERROR_DRIVER_INTERNAL_ERROR:
        return "driver internal error";
    case DXGI_ERROR_INVALID_CALL:
        return "invalid call";
    default:
        return "unknown reason";
    }
}

template <class T>
bool query_feature(ID3D12Device* device, D3D12_FEATURE feature, T& data) {
    return SUCCEEDED(device->CheckFeatureSupport(feature, &data, sizeof(data)));
}

template <class T>
T** allocate_slots(Arena& storage, u32 count) {
    T** const slots = storage.alloc_array<T*>(count);
    if (slots != nullptr) {
        std::memset(slots, 0, count * sizeof(T*));
    }
    return slots;
}

template <class T>
void release_slots(T** slots, u32 count) {
    for (u32 i = 0; slots != nullptr && i < count; ++i) {
        if (slots[i] != nullptr) {
            slots[i]->Release();
            slots[i] = nullptr;
        }
    }
}

} // namespace

DXGI_FORMAT to_dxgi(Format format) {
    switch (format) {
    case Format::rgba8_srgb:
        return DXGI_FORMAT_R8G8B8A8_UNORM_SRGB;
    case Format::d32:
        return DXGI_FORMAT_D32_FLOAT;
    case Format::none:
        break;
    }
    return DXGI_FORMAT_UNKNOWN;
}

D3D12_CLEAR_VALUE clear_value(const TextureInfo& texture) {
    D3D12_CLEAR_VALUE value{};
    value.Format = to_dxgi(texture.format);
    if (texture.format == Format::d32) {
        value.DepthStencil.Depth = 0.0f;
    } else {
        value.Color[0] = texture.clear_color.r;
        value.Color[1] = texture.clear_color.g;
        value.Color[2] = texture.clear_color.b;
        value.Color[3] = texture.clear_color.a;
    }
    return value;
}

// --- Setup ---

bool Dx12Device::init(const DeviceDesc& desc, Arena& storage) {
    buffers_ = allocate_slots<ID3D12Resource>(storage, max_buffers);
    textures_ = allocate_slots<ID3D12Resource>(storage, max_textures);
    pipelines_ = allocate_slots<ID3D12PipelineState>(storage, max_pipelines);
    if (buffers_ == nullptr || textures_ == nullptr || pipelines_ == nullptr) {
        log_error("dx12: out of memory for the resource tables");
        return false;
    }
    enable_debug_layer();
    if (!init_tables(storage) ||
        !succeeded(CreateDXGIFactory2(0, IID_PPV_ARGS(factory_.put())), "CreateDXGIFactory2") ||
        !select_adapter(desc.adapter)) {
        return false;
    }
    read_adapter_info();
    if (!create_device()) {
        return false;
    }
    connect_debug_messages();
    if (!create_queue() ||
        !create_descriptor_heap(resource_heap_, D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV, resource_descriptor_count,
                                true) ||
        !create_descriptor_heap(sampler_heap_, D3D12_DESCRIPTOR_HEAP_TYPE_SAMPLER, static_cast<u32>(Sampler::count),
                                true) ||
        !create_descriptor_heap(color_heap_, D3D12_DESCRIPTOR_HEAP_TYPE_RTV, max_textures, false) ||
        !create_descriptor_heap(depth_heap_, D3D12_DESCRIPTOR_HEAP_TYPE_DSV, max_textures, false) ||
        !create_root_signature() || !create_queries() || !create_upload_buffers(desc.upload_bytes)) {
        return false;
    }
    create_samplers();
    return desc.window == nullptr ||
           swapchain_.init(factory_.get(), queue_.get(), static_cast<HWND>(desc.window), desc.window_width,
                           desc.window_height, desc.vsync);
}

void Dx12Device::enable_debug_layer() {
#if defined(WIMBLE_ASSERTS)
    ComPtr<ID3D12Debug> debug;
    if (SUCCEEDED(D3D12GetDebugInterface(IID_PPV_ARGS(debug.put())))) {
        debug->EnableDebugLayer();
        validation_enabled_ = true;
    } else {
        log_error("dx12: the debug layer is not installed, commands are not validated");
    }
#endif
}

bool Dx12Device::select_adapter(u32 wanted) {
    u32 hardware_count = 0;
    for (UINT i = 0;; ++i) {
        // High performance order: discrete cards come first.
        const HRESULT result = factory_->EnumAdapterByGpuPreference(i, DXGI_GPU_PREFERENCE_HIGH_PERFORMANCE,
                                                                    IID_PPV_ARGS(adapter_.put()));
        if (FAILED(result)) {
            log_error("dx12: adapter %u does not exist, %u found", wanted, hardware_count);
            return false;
        }
        DXGI_ADAPTER_DESC1 desc{};
        if (FAILED(adapter_->GetDesc1(&desc)) || (desc.Flags & DXGI_ADAPTER_FLAG_SOFTWARE) != 0) {
            continue;
        }
        if (hardware_count == wanted) {
            return true;
        }
        ++hardware_count;
    }
}

void Dx12Device::read_adapter_info() {
    DXGI_ADAPTER_DESC1 desc{};
    if (SUCCEEDED(adapter_->GetDesc1(&desc))) {
        // If it does not fit the name is cut short, but its end is always zero because info_ starts zeroed.
        WideCharToMultiByte(CP_UTF8, 0, desc.Description, -1, info_.name, static_cast<int>(sizeof(info_.name) - 1),
                            nullptr, nullptr);
        info_.video_memory_bytes = desc.DedicatedVideoMemory;
    }
    LARGE_INTEGER driver{};
    if (SUCCEEDED(adapter_->CheckInterfaceSupport(__uuidof(IDXGIDevice), &driver))) {
        const DWORD high = static_cast<DWORD>(driver.HighPart);
        wsprintfA(info_.driver, "%u.%u.%u.%u", static_cast<UINT>(HIWORD(high)), static_cast<UINT>(LOWORD(high)),
                  static_cast<UINT>(HIWORD(driver.LowPart)), static_cast<UINT>(LOWORD(driver.LowPart)));
    }
}

bool Dx12Device::create_device() {
    ComPtr<ID3D12Device> device;
    if (!succeeded(D3D12CreateDevice(adapter_.get(), D3D_FEATURE_LEVEL_12_0, IID_PPV_ARGS(device.put())),
                   "D3D12CreateDevice with feature level 12_0")) {
        return false;
    }

    D3D12_FEATURE_DATA_D3D12_OPTIONS options{};
    D3D12_FEATURE_DATA_D3D12_OPTIONS5 options5{};
    D3D12_FEATURE_DATA_D3D12_OPTIONS7 options7{};
    D3D12_FEATURE_DATA_D3D12_OPTIONS12 options12{};
    D3D12_FEATURE_DATA_SHADER_MODEL shader_model{D3D_SHADER_MODEL_6_6};
    // An old runtime returns an error for an option it does not know, which also means no support.
    const bool has_binding = query_feature(device.get(), D3D12_FEATURE_D3D12_OPTIONS, options) &&
                             options.ResourceBindingTier >= D3D12_RESOURCE_BINDING_TIER_3;
    const bool has_shader_model = query_feature(device.get(), D3D12_FEATURE_SHADER_MODEL, shader_model) &&
                                  shader_model.HighestShaderModel >= D3D_SHADER_MODEL_6_6;
    const bool has_barriers = query_feature(device.get(), D3D12_FEATURE_D3D12_OPTIONS12, options12) &&
                              options12.EnhancedBarriersSupported != FALSE;
    if (!has_binding) {
        log_error("dx12: %s lacks resource binding tier 3", info_.name);
    }
    if (!has_shader_model) {
        log_error("dx12: %s lacks shader model 6.6", info_.name);
    }
    if (!has_barriers) {
        log_error("dx12: %s lacks enhanced barriers", info_.name);
    }
    if (!has_binding || !has_shader_model || !has_barriers) {
        return false;
    }
    info_.ray_tracing = query_feature(device.get(), D3D12_FEATURE_D3D12_OPTIONS5, options5) &&
                        options5.RaytracingTier != D3D12_RAYTRACING_TIER_NOT_SUPPORTED;
    info_.mesh_shaders = query_feature(device.get(), D3D12_FEATURE_D3D12_OPTIONS7, options7) &&
                         options7.MeshShaderTier != D3D12_MESH_SHADER_TIER_NOT_SUPPORTED;
    return succeeded(device->QueryInterface(IID_PPV_ARGS(device_.put())), "ID3D12Device10");
}

void Dx12Device::connect_debug_messages() {
    if (!validation_enabled_) {
        return;
    }
    if (SUCCEEDED(device_->QueryInterface(IID_PPV_ARGS(callback_queue_.put())))) {
        const HRESULT result = callback_queue_->RegisterMessageCallback(on_message, D3D12_MESSAGE_CALLBACK_FLAG_NONE,
                                                                        this, &callback_cookie_);
        if (SUCCEEDED(result)) {
            return;
        }
        callback_queue_.reset();
    }
    if (FAILED(device_->QueryInterface(IID_PPV_ARGS(stored_queue_.put())))) {
        log_error("dx12: debug messages cannot be read");
        validation_enabled_ = false;
    }
}

void __stdcall Dx12Device::on_message(D3D12_MESSAGE_CATEGORY, D3D12_MESSAGE_SEVERITY severity, D3D12_MESSAGE_ID,
                                      LPCSTR description, void* context) {
    if (severity <= D3D12_MESSAGE_SEVERITY_WARNING) {
        static_cast<Dx12Device*>(context)->report_validation_message(description);
    }
}

void Dx12Device::read_stored_messages() {
    if (!stored_queue_) {
        return;
    }
    const UINT64 count = stored_queue_->GetNumStoredMessages();
    for (UINT64 i = 0; i < count; ++i) {
        alignas(D3D12_MESSAGE) unsigned char memory[4096];
        SIZE_T bytes = sizeof(memory);
        auto* const message = reinterpret_cast<D3D12_MESSAGE*>(memory);
        if (FAILED(stored_queue_->GetMessage(i, message, &bytes))) {
            report_validation_message("(message is too long to read)");
        } else if (message->Severity <= D3D12_MESSAGE_SEVERITY_WARNING) {
            report_validation_message(message->pDescription);
        }
    }
    stored_queue_->ClearStoredMessages();
}

bool Dx12Device::create_queue() {
    D3D12_COMMAND_QUEUE_DESC desc{};
    desc.Type = D3D12_COMMAND_LIST_TYPE_DIRECT;
    if (!succeeded(device_->CreateCommandQueue(&desc, IID_PPV_ARGS(queue_.put())), "CreateCommandQueue") ||
        !succeeded(device_->CreateFence(0, D3D12_FENCE_FLAG_NONE, IID_PPV_ARGS(fence_.put())), "CreateFence")) {
        return false;
    }
    fence_event_ = CreateEventW(nullptr, FALSE, FALSE, nullptr);
    if (fence_event_ == nullptr) {
        log_error("dx12: CreateEventW error %lu", GetLastError());
        return false;
    }
    for (ComPtr<ID3D12CommandAllocator>& allocator : allocators_) {
        if (!succeeded(device_->CreateCommandAllocator(D3D12_COMMAND_LIST_TYPE_DIRECT, IID_PPV_ARGS(allocator.put())),
                       "CreateCommandAllocator")) {
            return false;
        }
    }
    return list_.init(*this, device_.get());
}

bool Dx12Device::create_descriptor_heap(DescriptorHeap& heap, D3D12_DESCRIPTOR_HEAP_TYPE type, u32 count,
                                        bool shader_visible) {
    D3D12_DESCRIPTOR_HEAP_DESC desc{};
    desc.Type = type;
    desc.NumDescriptors = count;
    desc.Flags = shader_visible ? D3D12_DESCRIPTOR_HEAP_FLAG_SHADER_VISIBLE : D3D12_DESCRIPTOR_HEAP_FLAG_NONE;
    heap.stride = device_->GetDescriptorHandleIncrementSize(type);
    return succeeded(device_->CreateDescriptorHeap(&desc, IID_PPV_ARGS(heap.heap.put())), "CreateDescriptorHeap");
}

bool Dx12Device::create_root_signature() {
    // The arrays in the shader are unbounded, so the ranges must be too. In version 1.0 descriptors count as volatile:
    // other places can be written after the list is recorded.
    D3D12_DESCRIPTOR_RANGE buffers{D3D12_DESCRIPTOR_RANGE_TYPE_SRV, unbounded, 0, 1, 0};
    D3D12_DESCRIPTOR_RANGE textures{D3D12_DESCRIPTOR_RANGE_TYPE_SRV, unbounded, 0, 2, 0};
    D3D12_DESCRIPTOR_RANGE samplers{D3D12_DESCRIPTOR_RANGE_TYPE_SAMPLER, unbounded, 0, 0, 0};

    D3D12_ROOT_PARAMETER parameters[root_parameter_count] = {};
    parameters[root_push].ParameterType = D3D12_ROOT_PARAMETER_TYPE_32BIT_CONSTANTS;
    parameters[root_push].Constants.Num32BitValues = max_push_bytes / 4;
    parameters[root_buffers].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE;
    parameters[root_buffers].DescriptorTable = {1, &buffers};
    parameters[root_textures].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE;
    parameters[root_textures].DescriptorTable = {1, &textures};
    parameters[root_samplers].ParameterType = D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE;
    parameters[root_samplers].DescriptorTable = {1, &samplers};

    D3D12_ROOT_SIGNATURE_DESC desc{};
    desc.NumParameters = root_parameter_count;
    desc.pParameters = parameters;
    ComPtr<ID3DBlob> blob;
    ComPtr<ID3DBlob> errors;
    const HRESULT result =
        D3D12SerializeRootSignature(&desc, D3D_ROOT_SIGNATURE_VERSION_1, blob.put(), errors.put());
    if (FAILED(result) && errors) {
        log_error("dx12: %s", static_cast<const char*>(errors->GetBufferPointer()));
    }
    return succeeded(result, "D3D12SerializeRootSignature") &&
           succeeded(device_->CreateRootSignature(0, blob->GetBufferPointer(), blob->GetBufferSize(),
                                                  IID_PPV_ARGS(root_signature_.put())),
                     "CreateRootSignature");
}

void Dx12Device::create_samplers() {
    D3D12_SAMPLER_DESC desc{};
    desc.Filter = D3D12_FILTER_MIN_MAG_MIP_LINEAR;
    desc.AddressU = D3D12_TEXTURE_ADDRESS_MODE_CLAMP;
    desc.AddressV = D3D12_TEXTURE_ADDRESS_MODE_CLAMP;
    desc.AddressW = D3D12_TEXTURE_ADDRESS_MODE_CLAMP;
    desc.MaxAnisotropy = 1;
    desc.ComparisonFunc = D3D12_COMPARISON_FUNC_NEVER;
    desc.MaxLOD = D3D12_FLOAT32_MAX;
    device_->CreateSampler(&desc, sampler_heap_.cpu(static_cast<u32>(Sampler::linear_clamp)));
}

bool Dx12Device::create_queries() {
    constexpr u32 count = max_queries * frames_in_flight;
    D3D12_QUERY_HEAP_DESC desc{};
    desc.Type = D3D12_QUERY_HEAP_TYPE_TIMESTAMP;
    desc.Count = count;
    UINT64 frequency = 0;
    if (!succeeded(queue_->GetTimestampFrequency(&frequency), "GetTimestampFrequency") ||
        !succeeded(device_->CreateQueryHeap(&desc, IID_PPV_ARGS(query_heap_.put())), "CreateQueryHeap")) {
        return false;
    }
    ns_per_tick_ = 1e9 / static_cast<f64>(frequency);
    create_buffer_resource(query_results_, D3D12_HEAP_TYPE_READBACK, count * sizeof(u64), "timestamps");
    void* mapped = nullptr;
    if (!query_results_ || !succeeded(query_results_->Map(0, nullptr, &mapped), "Map")) {
        return false;
    }
    query_ticks_ = static_cast<const u64*>(mapped);
    return true;
}

bool Dx12Device::create_upload_buffers(usize bytes) {
    const usize capacity = align_up(bytes, 64 * kib);
    UploadBuffer uploads[frames_in_flight];
    for (UploadBuffer& upload : uploads) {
        ComPtr<ID3D12Resource> buffer;
        create_buffer_resource(buffer, D3D12_HEAP_TYPE_UPLOAD, capacity, "upload");
        void* mapped = nullptr;
        // An empty read range: the CPU does not read this memory.
        const D3D12_RANGE no_read{0, 0};
        if (!buffer || !succeeded(buffer->Map(0, &no_read, &mapped), "Map")) {
            return false;
        }
        upload.buffer = register_buffer(buffer, {.bytes = capacity, .mapped = mapped});
        upload.data = static_cast<u8*>(mapped);
        if (!upload.buffer.valid()) {
            return false;
        }
    }
    upload_.init(uploads, capacity);
    return true;
}

// --- Resources ---

void Dx12Device::create_buffer_resource(ComPtr<ID3D12Resource>& buffer, D3D12_HEAP_TYPE heap, u64 bytes,
                                        const char* name) {
    D3D12_HEAP_PROPERTIES properties{};
    properties.Type = heap;
    D3D12_RESOURCE_DESC1 desc{};
    desc.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER;
    desc.Width = bytes;
    desc.Height = 1;
    desc.DepthOrArraySize = 1;
    desc.MipLevels = 1;
    desc.SampleDesc.Count = 1;
    desc.Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR;
    if (succeeded(device_->CreateCommittedResource3(&properties, D3D12_HEAP_FLAG_NONE, &desc,
                                                    D3D12_BARRIER_LAYOUT_UNDEFINED, nullptr, nullptr, 0, nullptr,
                                                    IID_PPV_ARGS(buffer.put())),
                  "CreateCommittedResource3 for a buffer")) {
        set_name(buffer.get(), name);
    } else {
        log_error("dx12: buffer '%s', %llu bytes", name, bytes);
    }
}

BufferHandle Dx12Device::register_buffer(ComPtr<ID3D12Resource>& buffer, const BufferInfo& added) {
    const BufferHandle handle = add_buffer(added);
    if (!handle.valid()) {
        return handle;
    }
    if (added.shader_visible) {
        D3D12_SHADER_RESOURCE_VIEW_DESC view{};
        view.Format = DXGI_FORMAT_R32_TYPELESS;
        view.ViewDimension = D3D12_SRV_DIMENSION_BUFFER;
        view.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
        view.Buffer.NumElements = static_cast<UINT>(added.bytes / 4);
        view.Buffer.Flags = D3D12_BUFFER_SRV_FLAG_RAW;
        device_->CreateShaderResourceView(buffer.get(), &view, resource_heap_.cpu(handle.index));
    }
    buffers_[handle.index] = buffer.release();
    return handle;
}

BufferHandle Dx12Device::create_buffer(const BufferDesc& desc) {
    WIMBLE_ASSERT(desc.bytes != 0);
    const bool readback = desc.memory == BufferMemory::readback;
    const u64 bytes = align_up(desc.bytes, 4);
    ComPtr<ID3D12Resource> buffer;
    create_buffer_resource(buffer, readback ? D3D12_HEAP_TYPE_READBACK : D3D12_HEAP_TYPE_DEFAULT, bytes, desc.name);
    void* mapped = nullptr;
    if (!buffer || (readback && !succeeded(buffer->Map(0, nullptr, &mapped), "Map"))) {
        return {};
    }
    return register_buffer(buffer, {.bytes = bytes, .mapped = mapped, .shader_visible = !readback});
}

TextureHandle Dx12Device::create_texture(const TextureDesc& desc) {
    WIMBLE_ASSERT(desc.width != 0 && desc.height != 0 && desc.format != Format::none);
    const TextureInfo added{desc.width, desc.height, desc.format, desc.clear_color};
    const bool is_depth = desc.format == Format::d32;

    D3D12_HEAP_PROPERTIES properties{};
    properties.Type = D3D12_HEAP_TYPE_DEFAULT;
    D3D12_RESOURCE_DESC1 resource_desc{};
    resource_desc.Dimension = D3D12_RESOURCE_DIMENSION_TEXTURE2D;
    resource_desc.Width = desc.width;
    resource_desc.Height = desc.height;
    resource_desc.DepthOrArraySize = 1;
    resource_desc.MipLevels = 1;
    resource_desc.Format = to_dxgi(desc.format);
    resource_desc.SampleDesc.Count = 1;
    resource_desc.Layout = D3D12_TEXTURE_LAYOUT_UNKNOWN;
    resource_desc.Flags = is_depth
                              ? D3D12_RESOURCE_FLAG_ALLOW_DEPTH_STENCIL | D3D12_RESOURCE_FLAG_DENY_SHADER_RESOURCE
                              : D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET;
    const D3D12_CLEAR_VALUE clear = clear_value(added);
    ComPtr<ID3D12Resource> texture;
    if (!succeeded(device_->CreateCommittedResource3(&properties, D3D12_HEAP_FLAG_NONE, &resource_desc,
                                                     D3D12_BARRIER_LAYOUT_UNDEFINED, &clear, nullptr, 0, nullptr,
                                                     IID_PPV_ARGS(texture.put())),
                   "CreateCommittedResource3 for a texture")) {
        log_error("dx12: texture '%s', %ux%u", desc.name, desc.width, desc.height);
        return {};
    }
    set_name(texture.get(), desc.name);

    const TextureHandle handle = add_texture(added);
    if (!handle.valid()) {
        return handle;
    }
    if (is_depth) {
        device_->CreateDepthStencilView(texture.get(), nullptr, depth_heap_.cpu(handle.index));
    } else {
        device_->CreateRenderTargetView(texture.get(), nullptr, color_heap_.cpu(handle.index));
        device_->CreateShaderResourceView(texture.get(), nullptr, resource_heap_.cpu(max_buffers + handle.index));
    }
    textures_[handle.index] = texture.release();
    return handle;
}

PipelineHandle Dx12Device::create_pipeline(const PipelineDesc& desc) {
    WIMBLE_ASSERT(desc.color_format == Format::rgba8_srgb);
    WIMBLE_ASSERT(desc.depth_format == Format::none || desc.depth_format == Format::d32);
    WIMBLE_ASSERT(!desc.depth_test || desc.depth_format == Format::d32, "a depth test needs a depth format");

    D3D12_GRAPHICS_PIPELINE_STATE_DESC state{};
    state.pRootSignature = root_signature_.get();
    state.VS = {desc.vertex.dxil.data, desc.vertex.dxil.bytes};
    state.PS = {desc.pixel.dxil.data, desc.pixel.dxil.bytes};
    for (D3D12_RENDER_TARGET_BLEND_DESC& blend : state.BlendState.RenderTarget) {
        blend.SrcBlend = D3D12_BLEND_ONE;
        blend.DestBlend = D3D12_BLEND_ZERO;
        blend.BlendOp = D3D12_BLEND_OP_ADD;
        blend.SrcBlendAlpha = D3D12_BLEND_ONE;
        blend.DestBlendAlpha = D3D12_BLEND_ZERO;
        blend.BlendOpAlpha = D3D12_BLEND_OP_ADD;
        blend.LogicOp = D3D12_LOGIC_OP_NOOP;
        blend.RenderTargetWriteMask = D3D12_COLOR_WRITE_ENABLE_ALL;
    }
    state.SampleMask = 0xFFFFFFFFu;
    state.RasterizerState.FillMode = D3D12_FILL_MODE_SOLID;
    state.RasterizerState.CullMode = desc.cull_back ? D3D12_CULL_MODE_BACK : D3D12_CULL_MODE_NONE;
    state.RasterizerState.FrontCounterClockwise = TRUE;
    state.RasterizerState.DepthClipEnable = TRUE;
    state.DepthStencilState.DepthEnable = desc.depth_test ? TRUE : FALSE;
    state.DepthStencilState.DepthWriteMask = desc.depth_test ? D3D12_DEPTH_WRITE_MASK_ALL : D3D12_DEPTH_WRITE_MASK_ZERO;
    state.DepthStencilState.DepthFunc = D3D12_COMPARISON_FUNC_GREATER;
    state.PrimitiveTopologyType = D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE;
    state.NumRenderTargets = 1;
    state.RTVFormats[0] = to_dxgi(desc.color_format);
    state.DSVFormat = to_dxgi(desc.depth_format);
    state.SampleDesc.Count = 1;
    ComPtr<ID3D12PipelineState> pipeline;
    if (!succeeded(device_->CreateGraphicsPipelineState(&state, IID_PPV_ARGS(pipeline.put())),
                   "CreateGraphicsPipelineState")) {
        log_error("dx12: pipeline '%s'", desc.name);
        return {};
    }
    set_name(pipeline.get(), desc.name);
    const PipelineHandle handle = add_pipeline();
    if (handle.valid()) {
        pipelines_[handle.index] = pipeline.release();
    }
    return handle;
}

void Dx12Device::release_resource(const RetiredResource& retired) {
    switch (retired.kind) {
    case ResourceKind::buffer:
        buffers_[retired.index]->Release();
        buffers_[retired.index] = nullptr;
        break;
    case ResourceKind::texture:
        textures_[retired.index]->Release();
        textures_[retired.index] = nullptr;
        break;
    case ResourceKind::pipeline:
        pipelines_[retired.index]->Release();
        pipelines_[retired.index] = nullptr;
        break;
    }
}

D3D12_CPU_DESCRIPTOR_HANDLE Dx12Device::target_view(TextureHandle texture) const {
    const bool is_depth = texture_info(texture).format == Format::d32;
    return (is_depth ? depth_heap_ : color_heap_).cpu(texture.index);
}

void Dx12Device::bind_root(ID3D12GraphicsCommandList* list) const {
    ID3D12DescriptorHeap* const heaps[] = {resource_heap_.heap.get(), sampler_heap_.heap.get()};
    list->SetDescriptorHeaps(2, heaps);
    list->SetGraphicsRootSignature(root_signature_.get());
    list->SetGraphicsRootDescriptorTable(root_buffers, resource_heap_.gpu(0));
    list->SetGraphicsRootDescriptorTable(root_textures, resource_heap_.gpu(max_buffers));
    list->SetGraphicsRootDescriptorTable(root_samplers, sampler_heap_.gpu(0));
}

// --- Frame ---

void Dx12Device::begin_frame() {
    const u64 finished = open_frame();
    if (finished != 0) {
        timed_wait([this, finished] { wait_for_frame(finished); });
        finish_frame(finished);
    }
    start_recording();
    list_used_ = false;
}

CommandList& Dx12Device::begin_commands() {
    WIMBLE_CHECK(frame_is_open() && !list_used_, "one command list per open frame");
    ID3D12CommandAllocator* const allocator = allocators_[slot()].get();
    require(allocator->Reset(), "ID3D12CommandAllocator::Reset");
    list_.begin(allocator);
    list_used_ = true;
    mark_commands_recorded();
    return list_;
}

void Dx12Device::end_frame() {
    close_frame();
    if (list_used_) {
        list_.end();
        ID3D12CommandList* const lists[] = {list_.get()};
        queue_->ExecuteCommandLists(1, lists);
        if (list_.copied_to_window()) {
            // The CPU cost of Present itself cannot be separated from its waiting, both together count as waiting.
            timed_wait([this] { require(swapchain_.present(), "IDXGISwapChain::Present"); });
            mark_presented();
        }
    }
    // After Present: when the fence finishes the back buffer is free too, the size can be changed then.
    require(queue_->Signal(fence_.get(), frame()), "ID3D12CommandQueue::Signal");
    read_stored_messages();
}

void Dx12Device::wait_for_frame(u64 finished) {
    if (fence_->GetCompletedValue() < finished) {
        require(fence_->SetEventOnCompletion(finished, fence_event_), "ID3D12Fence::SetEventOnCompletion");
        WaitForSingleObject(fence_event_, INFINITE);
    }
    // When the device is lost the fence jumps to its largest value and the waiters wake.
    if (fence_->GetCompletedValue() == UINT64_MAX) {
        require(DXGI_ERROR_DEVICE_REMOVED, "waiting for the gpu");
    }
}

void Dx12Device::finish_frame(u64 finished) {
    store_timings(finished, query_ticks_ + (finished % frames_in_flight) * max_queries, ns_per_tick_);
    RetiredResource retired{};
    while (next_retired(finished, retired)) {
        release_resource(retired);
    }
}

void Dx12Device::wait_idle() {
    WIMBLE_ASSERT(!frame_is_open(), "wait_idle is called between frames");
    const u64 last = frame();
    wait_for_frame(last);
    if (last > 1) {
        finish_frame(last - 1);
    }
    finish_frame(last);
    read_stored_messages();
}

void Dx12Device::resize_window(u32 width, u32 height) {
    WIMBLE_ASSERT(swapchain_.exists(), "the device has no window");
    WIMBLE_ASSERT(width != 0 && height != 0);
    wait_idle();
    require(swapchain_.resize(width, height), "IDXGISwapChain::ResizeBuffers");
}

void Dx12Device::require(HRESULT result, const char* operation) const {
    if (FAILED(result)) {
        const HRESULT reason = device_->GetDeviceRemovedReason();
        WIMBLE_CHECK(SUCCEEDED(result), "dx12: %s failed, 0x%08lX. Device removed reason: 0x%08lX, %s", operation,
                     static_cast<unsigned long>(result), static_cast<unsigned long>(reason),
                     removed_reason_name(reason));
    }
}

void Dx12Device::shutdown() {
    if (fence_event_ != nullptr) {
        wait_idle();
        CloseHandle(fence_event_);
    }
    swapchain_.destroy();
    release_slots(pipelines_, max_pipelines);
    release_slots(textures_, max_textures);
    release_slots(buffers_, max_buffers);
    if (callback_queue_) {
        // Another program's layer can keep the device alive, the callback must not touch this object.
        callback_queue_->UnregisterMessageCallback(callback_cookie_);
    }
    // The memory belongs to the arena, delete is not called.
    this->~Dx12Device();
}

} // namespace wimble::gpu::dx12

namespace wimble::gpu {

Device* create_dx12_device(const DeviceDesc& desc, Arena& storage) {
    void* const memory = storage.alloc(sizeof(dx12::Dx12Device), alignof(dx12::Dx12Device));
    if (memory == nullptr) {
        log_error("dx12: out of memory");
        return nullptr;
    }
    auto* const device = new (memory) dx12::Dx12Device();
    if (!device->init(desc, storage)) {
        device->shutdown();
        return nullptr;
    }
    return device;
}

} // namespace wimble::gpu
