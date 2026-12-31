# Stage 2 results

27 December 2026. Contract: [stage-2.md](stage-2.md). Branch: `claude/stage-2`.

The crowd of stage 1 is drawn on screen with DX12 and Vulkan. To try it (Esc closes it):

```powershell
C:\Projects\WimbleEngine\build\release\wimble_viewer.exe --api vulkan --scene crowd --agents 100000
```

## Targets

Ryzen 9 9950X3D, RTX 4080 SUPER, `release`, 2560x1440, windowed, vsync off, 300 frames, median. Other programs were open on the machine.

| Measurement | Target | DX12 | Vulkan |
|---|---|---|---|
| 100,000 agents, one frame including simulation, 8 threads | below 16.6 ms | 1.44 ms | 1.26 ms |
| Slowest frame of the same measurement | | 2.56 ms | 2.41 ms |
| CPU work of drawing, 8 threads | below 1 ms | 0.29 ms | 0.23 ms |
| Heap allocations per frame (our code) | 0 | 0 | 0 |
| Validation layer messages | 0 | 0 | 0 |
| Pixels with a channel difference above 2 between the images of the two APIs | at most 0.1% | 0.0020% | |

Additional measurements:

| | DX12 | Vulkan |
|---|---|---|
| 1,000,000 agents, 32 threads, one frame | 10.4 ms (slowest 34 ms) | 11.0 ms (slowest 12.6 ms) |
| 100,000 agents, the AMD graphics unit in the processor | 23.9 ms | 24.0 ms |

- At 100,000 agents 8.4 million triangles are drawn in every frame. There is no culling and no LOD, they are in stage 3.
- In the previous measurement of 1,000,000 agents one Vulkan frame took 63.5 ms. The reason was not investigated.
- With vsync on, GPU times vary in both APIs (drawing 0.8-1.9 ms). The likely reason is that the idle card lowers its clock. Speed should be measured with vsync off.
- `gpu_ns` does not include the copy to the window in either API.
- The remaining pixel difference is expected on surfaces that overlap at the same depth: which one comes to the front can vary by API. The differing pixels were not examined one by one.

## What was tried

- The `debug`, `release`, `asan`, `stress` tests pass. The viewer running with both APIs and its bad argument are also tested.
- The triangle and the crowd are drawn on both cards with both APIs.
- Real window: repeated resizing, maximizing, minimizing (CPU usage zero), F10, Esc and closing. No validation messages.

- ARM64: the engine, the tests, the benchmark program and the viewer built the first time without warnings with the `arm64` preset. Because the machine is x64, none of them was run.

Not tried: running the ARM64 programs and their speed, the Alt+Space menu with the real key, moving between two screens with different DPI, device loss.

## Worker placement

Gathering 8 workers in a single L3 group reduced the 100,000-agent step from 1.46 ms to 1.13 ms in back-to-back measurements. The group with 3D V-Cache (96 MB) is not faster than the other in this scene: 1.02 ms against 0.88 ms, in the second run 1.13 ms against 1.06 ms. For now the rule chooses the one with the largest L3. It should be measured again in the scene of stage 3.

## Spending

| Job | Credit (estimated) |
|---|---|
| Foundation: shader compilation, window, PNG, ARM preparation | $2.43 |
| Shared interface and DX12 | $4.54 |
| Vulkan | $4.14 |
| Crowd scene | $2.64 |
| Four reviews | $5.41 |
| Fixes | $3.10 |
| **Total** | **$22.26** |

The estimate was $40-85. The weekly plan limit went from 36% to 37% in the same period. All of the code was written by CLI jobs. Every job built the first time without warnings in all four builds.

The reviews found no crash, race or memory bug. The most important findings: in Vulkan, scene drawing was waiting for the screen unnecessarily, and Alt and F10 froze the window. Both were fixed.
