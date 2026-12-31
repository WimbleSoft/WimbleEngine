# Unreal Engine comparison

27 December 2026, Unreal Engine 5.9 (installed version), Ryzen 9 9950X3D. The crowd from [godot-comparison.md](godot-comparison.md) and the light loop from [stage-1-results.md](stage-1-results.md), inside Unreal. No picture, animation, physics or AI: these numbers do not show the speed of a game made with Unreal.

## Result

- **The counterpart in Unreal is Mass.** It is also an ECS with archetypes. Its default block is 128 KB, ours is 16 KB.
- **In the light loop they cannot be told apart on a single thread.** At 100,000 objects `wimble` takes 12.9 microseconds (runs 12.5-17.0), Mass 15.8 (12.6-16.7). They are 14% and 17% behind their own plain arrays. With a 16 KB block Mass rises to 19.0 microseconds, its cost per block is higher than ours.
- **In the crowd the single-thread difference is within the noise, on many threads `wimble` is ahead.** At 100,000 agents the better of Mass's two settings takes 13% longer on 8 threads (5-14% across runs), 36% on 16, 24% on 32. At 10,000 agents it takes twice as long on 16 and 32 threads, but the difference is 0.1 milliseconds.
- **Most of the difference in the crowd does not come from Mass.** At 10,000 and 100,000 agents the plain array inside Unreal also falls behind. The likely reason is the cost of Unreal's job distributor; it was not measured separately. The exception is 100,000 agents on 8 threads: there the plain array is equal to `wimble` and the difference is Mass's.
- **The real difference is with actors.** The usual way is one actor and `Tick` per object: 67 milliseconds at 100,000 agents, 33 with batched ticks on. The same work takes 7.6 in `wimble` on a single thread, 0.74 on 32 threads. A frame at 60 fps is 16.7 milliseconds.

## Crowd

Step time, milliseconds. Median of the runs.

| Agents | Threads | `wimble` (ECS) | Mass, default | Mass, tuned | Plain array in Unreal | Actor | Actor, batched tick |
|---|---|---|---|---|---|---|---|
| 1,000 | 1 | 0.059 | 0.065 |  | 0.064 | 0.48 | 0.28 |
| 1,000 | 8 | 0.017 | 0.061 | 0.029 | 0.026 |  |  |
| 1,000 | 16 | 0.028 | 0.062 | 0.038 | 0.031 |  |  |
| 1,000 | 32 | 0.030 | 0.064 | 0.051 | 0.044 |  |  |
| 10,000 | 1 | 0.781 | 0.612 |  | 0.772 | 4.11 | 2.55 |
| 10,000 | 8 | 0.095 | 0.157 | 0.116 | 0.113 |  |  |
| 10,000 | 16 | 0.086 | 0.230 | 0.187 | 0.174 |  |  |
| 10,000 | 32 | 0.097 | 0.232 | 0.194 | 0.191 |  |  |
| 100,000 | 1 | 7.625 | 9.396 |  | 7.834 | 66.66 | 32.99 |
| 100,000 | 8 | 0.867 | 0.985 | 0.979 | 0.880 |  |  |
| 100,000 | 16 | 0.707 | 0.995 | 0.959 | 0.866 |  |  |
| 100,000 | 32 | 0.740 | 0.997 | 0.914 | 0.850 |  |  |

- **Mass, tuned:** 16 KB block and balanced `ParallelFor`. Not measured separately on a single thread.
- **Batched tick:** `tick.AllowBatchedTicks=1`. Off by default.
- The actor version has only a single thread, because actor tick runs on the game thread by default.

The steps above run back to back. When the steps start 1/60 second apart, that is, when the workers wake again in every frame, 32 threads:

| Agents | `wimble` | Mass, default | Mass, tuned |
|---|---|---|---|
| 10,000 | 0.198 | 0.358 | 0.335 |
| 100,000 | 0.952 | 1.253 | 1.126 |

Memory per agent, 100,000 agents, single thread, bytes: `wimble` 129, plain array in Unreal 103, Mass 177, actor 1,984. Mass's figure also includes the position copy the benchmark program keeps for the grid (at least 8 bytes).

## Light loop

`position += velocity * dt`, microseconds. Median of the runs. Ratios are against the plain array in the same program.

| Objects | Threads | `wimble` | Mass, 128 KB | Mass, 128 KB balanced | Mass, 16 KB | `wimble` / plain array | Mass 128 KB / plain array |
|---|---|---|---|---|---|---|---|
| 100,000 | 1 | 12.9 | 15.8 |  | 19.0 | 1.14 | 1.17 |
| 100,000 | 8 | 3.6 | 8.5 | 8.7 | 11.4 | 1.02 | 1.11 |
| 100,000 | 16 | 10.3 | 14.1 | 14.3 | 27.9 | 0.99 | 1.24 |
| 100,000 | 32 | 10.8 | 14.7 | 14.0 | 23.3 | 1.00 | 1.24 |
| 1,000,000 | 1 | 164.2 | 142.8 |  | 253.9 | 1.48 | 1.22 |
| 1,000,000 | 8 | 27.6 | 31.2 | 35.7 | 107.6 | 1.10 | 1.16 |
| 1,000,000 | 16 | 73.5 | 107.9 | 102.5 | 195.2 | 1.05 | 1.08 |
| 1,000,000 | 32 | 82.5 | 117.9 | 128.5 | 184.5 | 1.00 | 1.12 |

- One actor per object, 100,000 objects, single thread: 41.8 milliseconds, 11.7 with batched tick.
- On many threads at 100,000 objects `wimble` is 1.3-2.4 times faster. On 8 threads most of the difference is also present in Unreal's plain array. On 16 and 32 threads most of it comes from Mass's iteration.
- The single-thread result at 1,000,000 objects is not reliable: the ratio of `wimble` to the plain array moved between 1.00 and 1.55 in measurements on the same day.
- On many threads the plain array is split into blocks: the size of one block in Unreal, the same as the blocks of the ECS loop in `wimble`.

## How it was measured

- The Unreal side is a `Shipping` build, `-nullrhi`. Mass is called directly with a query, there is no processor system or command buffer. On many threads `wimble` iterates with `parallel_for_each_chunk` from inside a system.
- The crowd calculation on the Unreal side is the same C++ file as in the Godot comparison. The state of every version at step 60 was compared with that of `wimble`: no agent deviates.
- Crowd: 60 warm-up steps, 300 measured steps. Light loop: 10 warm-up, 300 samples. The versions run in turn, and the order is reversed in every run.
- The crowd with 8 threads has seven runs, the others five. The light loop and the single-thread rows of 100,000 agents were measured separately after the defects in the script were fixed.
- On 1 and 8 threads both sides are in the first L3 group, one thread per physical core. On 16 they are in two groups, again one per core. On 32 Unreal uses 30 workers and the game thread by its own choice. On 8 and 16 threads the mask of the Unreal workers was read from outside and verified.
- The measurement and the document went through separate reviews. Places that were unfair to either side were found, fixed and measured again.

## Limits

- Other programs were also running on the machine. The same row mostly varies by up to 1.6 times from run to run, and by up to 2.3 times in the worst case. Differences below 20% are not to be trusted on their own.
- The single-thread times of 100,000 agents are high for this reason: the best run of `wimble` is 6.2 milliseconds, that of Mass 6.3.
- In the installed version of Unreal the engine itself was built without link-time optimization, `wimble` is built with it. The effect was not measured.
- Threaded actor tick (`bRunOnAnyThread`) and Mass's ready-made crowd plugins were not tried.

## Work that follows for our engine

When started with 8 workers and no mask, `wimble` splits its workers 4+4 over the two L3 groups. With this placement the crowd took 1.107 milliseconds at 100,000 agents (five runs), and 0.867 in a single group (seven runs). The two measurements were made at different times. Whether the placement (`engine/wimble/jobs/worker_placement.cpp`) should first fill a single group as long as it fits will be looked at in stage 2.

## Running

```powershell
.\tools\build.ps1 -Preset release
.\bench\unreal\run.ps1
```

It looks for Unreal 5.9 in the `D:\Epic Games\UE_5.9` folder, use `-Engine` for another place. The build takes about 3 minutes, five runs about 25 minutes. For a part of it: `-SkipBuild -Rounds 3 -Only 'crowd-*-10000-*'`, only those rows are renewed. The outputs are under `build\unreal\`, the summary is `results.json`.
