# Game engine

A production-level 3D game engine written from scratch. This file is the summary of the planning conversation of 27 December 2026.

## Status

- 27 December 2026: Fatih chose C++, stage 1 is done. What was achieved, what was spent and the known limits: `docs/stage-1-results.md`. The contract the code follows: `docs/stage-1.md`.
- Stage 2 was finished on 27 December, its code is on the `main` branch. The result, the measurements and what was not tried: `docs/stage-2-results.md`. Contract: `docs/stage-2.md`. Do not move on to a new stage before Fatih says "start".
- The next work is the physics engine (Fatih, 28 December). Design: `docs/superpowers/specs/2026-12-28-physics-engine-design.md`, constants and formats: `docs/physics-details.md`, research: `docs/physics-research.md`. Fatih approved the design and part 1 on 28 December, part 2 needs separate approval. Plan: `docs/superpowers/plans/2026-12-28-physics-core.md`.
- Ask Fatih before downloading a program or library.
- Installed: Visual Studio 2026 C++ (MSVC 14.52), Windows SDK 10.0.26100, Git. CMake 4.3 and Ninja are inside Visual Studio, not on PATH. Vulkan SDK 1.4.370.0 is under `C:\VulkanSDK`. MSVC's ARM64 compiler is installed only in Visual Studio Build Tools, `build.ps1 -Preset arm64` finds it by itself.
- `.tools/` (not in git): Godot 4.8, its export template and godot-cpp, used only by `bench/godot/run.ps1`. Box3D (804557e, Fatih allowed it on 28 December) is only a yardstick for speed, it does not go into the engine. In `shared/benchmarks.c` the number of pyramids was reduced from 14x14 to 6x6.
- PhysX 5 is in `C:\Projects\PhysX` (Fatih allowed it on 1 January 2027), also only a yardstick. `bench/rivals` runs PhysX and Box3D on our physics scenes, result: `docs/physics-comparison.md`.
- Unreal Engine 5.9 is installed in `D:\Epic Games\UE_5.9`. `bench/unreal/run.ps1` measures the same crowd and light loop with it, result: `docs/unreal-comparison.md`.
- Build and test: `tools/build.ps1 -Preset release -Test`. The other presets are `debug`, `asan`, `stress`, `arm64` (build only).

## Fatih's decisions

- The engine will be written from scratch, Claude will write the code.
- The core language is C++.
- The most important goal is efficiency: using the CPU, RAM and GPU more efficiently than engines such as Unity and Unreal.
- 3D. Graphics APIs: DirectX, Vulkan, OpenGL.
- Platforms: PC, PlayStation, Xbox. Linux is possible too.
- It will be good enough to ship a real game.
- The scope is only the engine. Game content is separate work.
- Purpose (27 December): an open world where real events happen and a piece of information can pass between all objects in the game. Interaction is mostly between AI and AI, and between AI and the player. Sound comes from real physics. Vehicles, water, people, animals and gravity move with realistic physics. A more refined engine that fits this purpose, without the excess in Unreal.
- The focus is engine systems, not game mechanics: lighting and rendering that work better than Lumen and Nanite, physics more efficient than Chaos and PhysX (27 December).
- The physics engine is built first, "optimum efficiency is needed" (28 December).
- Every part of the physics gets a better version, the whole engine is built to use many cores, and the graphics card is used where it helps. The result must be more efficient than Unreal, PhysX and CryEngine, "otherwise the effort has no point". Stage 1 may be changed for this. Order: processor first, then debris on the graphics card (1 January 2027). Design: `docs/superpowers/specs/2027-01-01-physics-efficiency-design.md`, approved by Fatih the same day. Plan: `docs/superpowers/plans/2027-01-01-physics-efficiency.md`.
- In physics every body that affects the game is on the CPU, those that are only visual are on the graphics card. The target is 2,000 moving bodies at the same time and 1,000 near NPCs that walk with a full capsule and gravity. A distant NPC only follows the ground height (28 December).
- Systems communicate with each other. A few cores are dedicated to these systems one by one, the rest carry the backbone together (27 December).
- The picture that bothers Fatih in Unreal: constant blur and the thin halo around characters (27 December).
- Only a game engine. No features are added for uses outside games, such as film or archviz (27 December).
- The target is at least 60 fps in large-scale games (27 December).
- It will be ready for the next console generation and for ARM processors (27 December).
- Game data lives in the ECS in 16 KB blocks. On top of it there will be an actor layer for single objects such as the player, a boss or a door (27 December).
- The repository is https://github.com/WimbleSoft/WimbleEngine (31 December). It is public, so nothing private or under a confidentiality agreement goes in. License: educational and academic use only, `LICENSE.md`. Do not add third-party code whose license conflicts with it. The old local Gitea copy is the `gitea` remote.
- Code, builds, tests and runs are done on Fatih's Windows machine. Do not use a cloud session.
- The monthly 200 $ API credit that comes with the Ultra subscription will be used in this project.
- Everything in the repository is in English: file names, documents, comments, messages and commit messages (31 December).

## Suggestions waiting for approval

Claude suggested these, Fatih has not approved them yet. They are taken as the default, and were written to Fatih on 27 December.

1. **Graphics order: Vulkan and DX12 first.** Fatih asked for OpenGL, Claude does not recommend it: it adds nothing to efficiency and brings a maintenance burden. Do not drop it from the scope without his approval, leave it for last.
2. **Measure of success:** the same scene, the same graphics card, equal image quality, fewer milliseconds. In lighting the rival is Lumen.
3. **Ready-made libraries:** SDL3 for window and input, FMOD or Wwise for sound, DXC for compiling shaders. If Fatih wants these written from scratch too, the time estimates grow. Jolt was suggested for physics, Fatih asked to focus on our own engine (27 December). Then Jolt and Box3D are yardsticks and not ready-made parts, and stage 3 gets longer.

## Architecture principles (suggestion)

- **CPU:** The simulation is spread over all cores from the start, there is no single game thread.
- **Core layout:** A large system such as physics runs on its own group of cores that share the same cache. When its work is done those cores help the backbone. Sound and loading from disk, which must not be late, always stay separate. A fully separated layout is measured too, the faster one stays.
- **Communication:** A system writes its result once to shared memory (for example the place and strength of a collision), and sound, AI and rendering read the same record without copying it.
- **Data:** ECS, struct-of-arrays, cache-friendly access. The block size is measured again in the scene of stage 3 with 4 and 7 cores. If the ECS loses more than 1% of the frame compared with a flat array, the decision is reopened.
- **Actor layer:** An actor does not hold its own data, it is a thin interface to an entity in the ECS, so there is no second copy to synchronize. Objects in large numbers, such as bullets, crowds and traffic, are written directly as ECS systems. The cost per actor is measured once it is written. The cost of one actor per object in Unreal: `docs/unreal-comparison.md`.
- **RAM:** Every system has a fixed budget. No heap memory is allocated within a frame, arenas and pools are used. The world is loaded piece by piece.
- **GPU:** Render graph, bindless resources, PSOs created in advance, shaders compiled from HLSL during the build.
- **Lighting:** Radiance cache and hardware ray tracing, few rays, gathering at low resolution. To measure quality, also a slow but correct reference path tracer.
- **Platform:** Each graphics API is a separate backend behind a common interface. It must be possible to add console backends later.
- **Console SDKs:** Their contents are under a confidentiality agreement. They must not be put in this repository or shared with Claude without checking the terms. Warn Fatih if he shares them.

## Next generation (suggestion)

Hardware information and sources are in the "Reference numbers" section. The PS6 figures are leaks, update them when they are confirmed.

- **60 fps:** All systems fit in 16.6 ms. Frames produced by frame generation do not count. The resolution changes with the GPU load. The simulation step is separate from drawing, distant entities are updated less often.
- **CPU:** The target is 7 cores for the game. It must also run on 4 cores for a handheld device. Crowd tests are also measured limited to 4 and 7 cores.
- **Memory bandwidth:** GPU power grows faster than bandwidth. Render passes also get a budget for the bytes they read and write.
- **GPU:** Ray tracing and AI upscaling/denoising are in the interface from the start, but a path that works without either stays. The GPU generates its own work (indirect drawing, later work graphs).
- **ARM:** x86-specific code is gathered in a single header, SIMD is SSE/AVX and NEON behind a thin layer. ARM's memory ordering is looser, the job system does not count as ready before it is tested on a real ARM processor.

## Measurement

- Make no efficiency claim without measuring. Measure first, change, measure again.
- The frame budget is 16.6 ms for 60 fps and 33.3 ms for 30 fps. The engine records the time of each system itself.
- There are tests that verify that 0 bytes of heap are allocated per frame.
- Critical functions have benchmarks, the results are compared between versions.
- The engine can write a frame to a PNG and the GPU times to a text file. Claude checks the image and the measurement from there.
- Stopping rule (suggestion): if five rounds in a row gain less than 5% in total, count that part as finished.

## Stages

| Stage | Content | Time estimate | API equivalent |
|---|---|---|---|
| 1 (done) | Memory, job system, ECS, comparison with Godot | Estimate same day, actual 5 hours 45 minutes | Estimate 5-18 $, actual 24 $ of credit and tokens worth 260 $ from the plan limit |
| 2 (done) | Window, graphics interface, first image with Vulkan and DX12 | Estimate a few evenings, actual about 2 hours | Estimate 40-85 $, actual 22 $ of credit and 1% of the weekly plan limit |
| 3 | Open world demo: actor layer, world loading, crowd, animation, physics, lighting | 1-2 months | 50-175 $ |
| 4 | Production level: editor, asset pipeline, different graphics cards, optimization | At least a year | 200-1,050 $ |
| 5 | PlayStation and Xbox | Depends on approval by Sony and Microsoft | No estimate |

- The first comparison with Lumen is 3-6 weeks after the start.
- **Physics, the first piece of stage 3 (28-31 December):** Part 1 is done and on `main`. Since 2 January it passes all four scenes, the drum too, and is 3.2 to 9.2 times faster than the fastest rival that passes the same scene (14 threads; PhysX, Box3D, Chaos 5.9; no rival passes the drum): `docs/physics-comparison.md`. What was tried and which goals are open: `docs/physics-efficiency-results.md`. Part 2 (vehicle, NPC walking, water) is waiting for approval.
- The times assume 4-5 evenings a week and 3 test rounds per evening.
- Stage 3 and later are estimates. When a stage is done, update the table with the actual time and token use.
- In stage 1 having the code written cost 1.3 times the upper limit of the estimate. Planning, review and verification came to about 11 times that at API prices and were taken from the plan limit. In stage 2, with a different division of work, it stayed below the estimate. The figures of the next stages are calculated when each stage starts.

## Credit and tokens

- An interactive session spends from the Ultra limit, the API credit does not apply there.
- `claude -p` spends from the credit when it runs with the API key of the Console organization the credit belongs to. Give it long and clearly described work: a module with its tests, speeding up a benchmark, a code scan at night.
- **Division of work (Fatih's request, 27 December):** The interactive session only manages: a short contract, the job description, building, testing, measuring, checking the result. Code, tests, bug fixes and reviews are given to CLI jobs. No review agent is opened in the interactive session, and a fix is not tried here first and then given to the CLI to write.
- Put an upper limit on every `claude -p` run with `--max-budget-usd`.
- Jobs run at medium effort. It was enough: nine of twelve jobs in stage 1 and five of five code jobs in stage 2 compiled and passed the tests the first time. Fatih's decision: if the code turns out weak, max effort and UltraCode. An independent review tells whether it is weak.
- Fatih allowed CLI jobs to open subagents, max effort and UltraCode (27 December). `"ultracode": true` in the job file. Spending limits: 10 $ per job, 200 $ in 31 days (Fatih raised it from 180 on 31 December). The 26 review agents in stage 1 came to about 200 $ at API prices, so such a review does not fit in the credit. Open few agents and keep their scope narrow.
- **Thinking is done in the CLI too (Fatih's request, 31 December):** Finding causes and designing solutions are also given to jobs. Give the job the measurement table and a step by step trace, and ask which constants to try. Jobs cannot compile, so the target and the acceptance limit must be written down.
- Do not have Fatih type `claude -p` jobs. Drop a job file into the `.claude-runner\inbox` folder, the runner that starts in the background when Windows is logged on processes it. Format: `tools/claude-runner/README.md`. Claude does not start the runner, because jobs started from the desktop app are not charged to the credit.
- The API key for the runner is stored on Fatih's computer with Windows encryption, only Fatih enters the key. It is not written to the repository, to this file or to the chat. Claude does not open the key file.
- Unused credit is deleted at the end of every billing period.
- Unused plugins should stay off, their definitions are read again at every step.

## Way of working

- Speak Turkish with Fatih. Write everything that goes into the repository in English.
- Before starting a new stage, explain briefly what you will do and get his approval.
- When a decision changes, update this file.

## Reference numbers

Looked up in December 2026, most were read from an automatic summary. Open the source before basing a decision on one.

- **Lumen:** A budget of 4 ms for 60 fps and 8 ms for 30 fps at 1080p on console. Including reflections and fog. [Epic](https://dev.epicgames.com/documentation/en-us/unreal-engine/lumen-performance-guide-for-unreal-engine)
- **Lumen's light mode:** Came with UE 5.8, up to 2 times faster than the High setting according to Epic. This mode must be a rival in the comparison too. [VGC](https://videogameschronicle.com/news/epic-introduces-major-unreal-engine-5-update-that-runs-twice-as-fast-on-nintendo-switch-2)
- **id Tech 8 (read from the presentation):** Total of indirect lighting in a dense scene: PS5 1440p 2.05 ms, Series X 1440p 1.9 ms, Series S 900p 2.11 ms, 4K with an RTX 4080 1.7 ms. 1.4-1.8 ms on console with async. Ray traced reflections are off on console. [Presentation](https://advances.realtimerendering.com/s2025/content/SOUSA_SIGGRAPH_2025_Final.pdf)
- **Default resolution of Unreal 5.9 (computed from the installed source):** On a 2560x1440 screen the frame is drawn at about 1551x873, that is 37% of the pixels, then upscaled with TSR. `Rendering.AutoScreenPercentage` in `BaseEngine.ini`. The likely cause of the blur Fatih sees.
- **Chaos and PhysX 3 (UE 5.0):** PhysX is ahead with 4.76 to 3.17 ms in the drum and 8.18 to 5.30 ms in ragdolls. In the terrain test Chaos is ahead, about 5.3 to 10.82 ms. [Epic](https://www.unrealengine.com/en-US/tech-blog/chaos-scene-queries-and-rigid-body-engine-in-ue5)
- **Jolt (read from the document):** On par with PhysX 4.1 in a simple scene, PhysX is ahead on a single core. 27% slower when the jobs are spread over different core groups. It does not get faster after about 16 cores. [Document](https://jrouwe.nl/jolt/JoltPhysicsMulticoreScaling.pdf)
- **Box3D:** Released in June 2026, MIT licensed, C17, still alpha. It replaced Chaos in a game made with Unreal. No times against Chaos were published. [Announcement](https://box2d.org/posts/2026/06/announcing-box3d/)
- **Physics, CPU and graphics card:** The CPU is faster with few bodies, the graphics card with thousands of awake bodies. Numbers, games and sources: `docs/physics-research.md`.
- **AMD GI-1.0:** 2.4 ms in a single scene, Lumen 2.6 ms in the same scene. [Paper](https://arxiv.org/abs/2310.19855)
- **ReSTIR GI:** 12-166 times less error in similar time, but 9-18 ms on an RTX 3090. Expensive for a console. [Paper](https://doi.org/10.1111/cgf.14378)
- **Unreal Engine 5:** Game simulation relies on a single core, this is planned to change in UE6. [News](https://www.notebookcheck.net/The-future-of-game-development-Unreal-Engine-6-is-set-to-impress.1010918.0.html)
- **GTA 6:** 1440p and 30 fps on PS5, mid-20s in long fights with explosions ([forum report](https://www.neogaf.com/threads/digital-foundry-grand-theft-auto-6-digital-foundry-tech-review-the-game-of-the-generation.1703495/)). 720p on Series S and often below 30 ([VGC](https://www.videogameschronicle.com/news/gta-6-xbox-series-s-performance-analysis-admires-the-effort-but-says-significant-frame-drops-are-a-problem/)).
- **PS6 (leak, not announced by Sony):** 7 Zen 6c cores for the game, 52 RDNA 5 units, 34-40 TFLOPS, 640 GB/s, 30 or 40 GB of memory. Handheld model: 4 cores for the game, 16 units. The release is said to be between 2027 and 2029. [Wccftech](https://wccftech.com/roundup/playstation-6-everything-we-know-release-date-specs-price-games/)
- **Techniques announced by Sony and AMD:** Radiance Cores (ray tracing), Neural Arrays (AI), Universal Compression (memory traffic). [Engadget](https://www.engadget.com/gaming/playstation/sony-and-amd-tease-the-gpu-tech-theyre-building-for-the-next-playstation-172500942.html)
- **60 fps rule:** No report was found that it is mandatory for PS6. According to a leak from a single studio, in the low power mode Sony wants the resolution lowered to keep 60 instead of lowering the frame rate. [TheGamePost](https://thegamepost.com/new-playstation-6-handheld-leak-claims-sony-ps5-low-power-mode-60-fps-games-launch/)
- **New Xbox (Project Helix):** It will run Xbox and PC games. [Microsoft](https://developer.microsoft.com/en-us/games/articles/2026/03/gdc-2026-building-for-the-future-with-xbox/)
- **Switch 2 (ARM):** 6 cores at about 1 GHz and 9 GB of memory for the game. [Notebookcheck](https://www.notebookcheck.net/Digital-Foundry-confirms-Nintendo-Switch-2-specs-with-CPU-GPU-and-surprising-memory-allocation-details.1015981.0.html)
