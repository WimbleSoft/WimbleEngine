# Stage 2 contract

Window, shared graphics interface, DX12 and Vulkan backends. At the end, the crowd of stage 1 is drawn on screen with both APIs.

The code rules, build and memory sections in [stage-1.md](stage-1.md) apply here too. Where something is stated separately below, this file applies. The API is designed by the job that writes it, following the behaviors here. If there is an item it cannot follow, it writes this in its result and does not skip it silently. Tried flags and pitfalls: [build-notes.md](build-notes.md).

Out of scope: render graph, texture loading, sub-allocating GPU memory, multithreaded command recording, compute, ray tracing, mesh shaders, culling, LOD, shadows, HDR, keyboard and mouse (except Esc), OpenGL, SDL3.

## Folders

```
engine/wimble/window/    window, Win32
engine/wimble/image/     PNG writing
engine/wimble/gpu/       shared interface and the code both backends share
engine/wimble/gpu/dx12/
engine/wimble/gpu/vulkan/
shaders/                 HLSL
samples/viewer/          scenes
apps/viewer/             wimble_viewer.exe, only main and arguments
tests/gpu/, tests/window/, tests/image/
```

- Dependency direction: core, memory, jobs, ecs; core, memory, window, image, gpu; samples at the top. gpu does not know ecs and jobs, and they do not know gpu.
- Windows headers only in `core/platform_windows.cpp`, `window/*_windows.cpp`, `gpu/dx12/*.cpp` and `gpu/vulkan/*.cpp`, and in the internal headers of those folders. DX12 and Vulkan headers do not leave their own folders.
- COM objects are released by hand or with a small wrapper inside `gpu/dx12`. No WRL and no ready-made library.

## Shaders

- A single HLSL source, two outputs: DXIL and SPIR-V. File name `<name>.vs.hlsl` or `<name>.ps.hlsl`, entry point `main`, shared code `.hlsli`.
- CMake compiles every file with dxc during the build and writes it as a header: `shaders/<name>.vs.dxil.h`, `shaders/<name>.vs.spv.h`. No file is read at run time. When a `.hlsli` changes, all shaders are recompiled. SPIR-V is checked with `spirv-val`. A shader warning is an error.
- Resources are reached only by index (bindless). Binding declarations are in a single shared `.hlsli` file, in the tried form from the build notes.
- No vertex input: vertices are read from a `ByteAddressBuffer` with `SV_VertexID`.
- A matrix is not read with `Load<floatNxM>` and not put in a push constant with a matrix type. It is read row by row as `float4` and multiplied with `dot`. This way the row/column layout stays the same in both compilers.

## Graphics interface

- **Selection:** The API is selected at run time (`dx12`, `vulkan`). A call adds at most one indirect call. Backend details do not leak into the interface; it must be possible to add a console backend to the same interface later.
- **With and without a window:** The device can also be created without a window; tests and image capture work that way.
- **Resources:** Buffer, texture, pipeline. A handle carries a 32-bit index and generation, and lives in fixed-capacity tables. A stale handle is caught with an assert in the checked build. The index in the shader is asked from the handle.
- **Deletion:** A resource is deleted when the last frame that could use it finishes on the GPU. The caller does not wait.
- **Frame:** At most two frames in flight at the same time. `begin_frame` waits until the frame two before has finished on the GPU. This wait is measured separately and does not count as CPU work.
- **Upload memory:** A fixed, persistently mapped region per frame. Allocation returns a pointer and a position in the buffer. Several workers can write to the returned memory at the same time. If the region fills up, `WIMBLE_CHECK`.
- **Commands:** Through an explicit command list object. In this stage there is one list per frame, but the interface does not assume there is only one.
  - Buffer copy, copying a texture to readable memory, transitions, drawing (indexed, instanced), viewport and scissor.
  - Push constant at most 128 bytes.
- **Transitions:** The caller explicitly gives the previous and next use. Enhanced Barriers in DX12, synchronization2 in Vulkan. The old `ResourceBarrier` is not used.
- **Render pass:** Color and depth targets, for each one load, clear, store or discard. Dynamic rendering in Vulkan.
- **Pipeline:** Vertex and pixel shader, target formats, depth test, back-face culling. Triangle list.
- **Coordinates:** The world is right-handed, +Y up. Reversed depth (near 1, infinity 0), D32. +Y up in clip space, in Vulkan the viewport height is given as negative. The same scene faces the same direction and the same faces are culled in both APIs.
- **Color:** The scene is drawn to an sRGB intermediate target and transferred from there to the screen. The image is captured from the intermediate target, so the results with and without a window are the same.
- **Time:** At least 16 named GPU regions per frame. The result is read when that frame has finished; there is no waiting to read it.
- **Information:** Card name, driver, video memory, ray tracing and mesh shader support are read. They are not used.
- **Errors:** Setup failure is false and a log. Device loss is a `WIMBLE_CHECK` that writes the reason.
- **Validation layers:** In the checked build the DX12 debug layer and Vulkan `VK_LAYER_KHRONOS_validation` are turned on. Warnings and errors are counted and logged, and the count can be read. If the layer is not installed a log is written; in a test this is a failure, it is not passed over silently.
- **Memory:** The engine's own data comes from the budget with a new `gpu` tag. Memory allocated by the driver and the API is outside the rules.

**DX12:** Feature level 12_0, resource binding tier 3, shader model 6.6, Enhanced Barriers. If something is missing the device is not created, and what is missing is written. Flip model swapchain.

**Vulkan:** 1.3 and descriptor indexing. `vulkan-1.dll` is loaded at run time, functions are obtained by hand, `vulkan-1.lib` is not linked. The SDK is needed only for the build and for the validation layer.

## Window

- Open, close, process events, report size changes and Esc, set the title. DPI awareness is turned on at process start, the size is in physical pixels.
- When minimized nothing is drawn, and the process does not waste CPU.
- Window messages are processed only on the thread that opened the window.

## Viewer

`wimble_viewer --api dx12|vulkan --scene triangle|crowd`, optional: `--agents N` (10000), `--threads T` (all), `--width`, `--height` (1920x1080), `--adapter N` (the fastest), `--vsync 0|1` (1), `--frames N`, `--headless`, `--capture <png>`, `--stats <json>`. An unknown or missing argument exits with code 2.

- When `--frames` is given, exactly one simulation step runs per frame and the camera is computed from the frame number: the same command always gives the same image. When it is not given, the simulation advances in real time in steps of 1/60 second, at most four steps per frame.
- `--capture` is the image of the last frame.
- **triangle:** A triangle with three colors. The smallest trial of the interface.
- **crowd:** `crowd::Simulation`. The transform per agent is written from the ECS directly to upload memory by the workers in parallel, then copied to the GPU's own memory. A single instanced draw. An agent is a low-triangle human shape with a recognizable front (about 1.8 m), colored by its number. Ground, directional light, ambient light, fading into fog in the distance. The camera slowly turns around the area and the crowd fills the frame.
- In the window title, once per second: API, number of agents, frame time, CPU and GPU time.
- **Statistics, JSON:** `api`, `adapter`, `driver`, `width`, `height`, `scene`, `agents`, `threads`, `preset`, `validation_messages` and per-frame nanosecond arrays: `frame_ns` (end to end), `simulate_ns`, `upload_ns`, `record_ns` (recording and submitting), `wait_ns` (waiting for the GPU and the screen), `gpu_ns`, and also GPU times per region. The first 60 frames are not written. No summary is calculated.

## ARM

- The `arm64` preset builds the engine, the samples, the tests and the programs. They cannot be run, because the machine is x64.
- x86-specific code is collected in `core/config.h`. The NEON counterpart of the hand-vectorized loops in the benchmark program is not there either, but in a single header in the benchmark folder.

## Worker placement

The rule of stage 1 has changed: if the number of workers does not exceed the number of physical cores in one L3 group, all of them are put in a single group, the one with the largest L3. In a tie, the first group. If it does exceed it, the old rule applies. Reason: when 8 workers were split over two groups the crowd slowed by 28% ([unreal-comparison.md](unreal-comparison.md)).

## Targets

Ryzen 9 9950X3D, RTX 4080 SUPER, `release`, 2560x1440, vsync off, 300 frames.

| Measurement | Target |
|---|---|
| 100,000 agents, one frame including simulation | below 16.6 ms in both APIs |
| CPU work of drawing (`upload_ns` + `record_ns`), 8 threads | below 1 ms |
| Heap allocations per frame after warm-up (our code) | 0 |
| Validation layer messages | 0 |
| DX12 and Vulkan image of the same frame | channel difference at most 2 in at least 99.9% of the pixels |

The same scene must also be drawn correctly on the AMD graphics unit in the processor; there is no speed target.
