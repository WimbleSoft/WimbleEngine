# Stage 1 results

27 December 2026. Contract: [stage-1.md](stage-1.md). Rules of the comparison: [godot-comparison.md](godot-comparison.md). Measured code: `50e193c`.

## Summary

- **Obtained:** Memory module, job system, ECS, a crowd scene running on top of them, 224 tests, a benchmark program and the Godot comparison. About 15,700 lines of code, 4,400 of them the engine itself. All of the code was written by `claude -p` jobs.
- **Spent:** About $24 of credit. 5 hours 45 minutes passed from the start to this report, 86 minutes of it the CLI's running time.
- **Targets:** Three of the four targets were met. The ECS iteration target was missed by a small margin.
- **Against Godot:** The same crowd, on a single thread, is 25-32 times faster than Godot's usual way (one node per agent, GDScript). It runs at the same speed as hand-written plain C++ arrays inside Godot on a single thread, and 1.2-2 times faster when both sides run with their fastest thread count.

## Spending

| Job | What it did | Time | Estimated $ | Result |
|---|---|---:|---:|---|
| `deneme-1` | Tried the queue | 0.3 min | 0.02 | Worked |
| `a1-01-temel` | Build skeleton, platform layer, memory module | 14.4 min | 3.17 | Built the first time, 45 of 46 tests passed |
| `a1-01b-duzeltme` | Adapted the remaining test to the real behavior of Windows | 0.6 min | 0.24 | Passed |
| `a1-02-jobs` | Job system, TaskGraph | 15.8 min | 4.12 | Built the first time, all tests passed |
| `a1-03-ecs` | ECS, commands, system scheduler | 19.0 min | 4.87 | Built the first time, all tests passed |
| `a1-04-kalabalik` | Crowd scene and its measurement | 9.7 min | 2.80 | Built the first time, byte for byte the same as a separately written reference |
| `a1-05-godot` | Four Godot versions, comparison script | 10.7 min | 2.96 | One line was missing, did not build |
| `a1-05b-duzeltme` | The missing line | 0.1 min | 0.05 | All versions ran |
| `a1-06-temel-testler` | Review fixes for memory and the test program | 5.4 min | 1.71 | Built, one test failed when the whole suite ran in a single process |
| `a1-06b-duzeltme` | Fixed that test | 0.3 min | 0.16 | Passed |
| `a1-07-job-system` | Review fixes for the job system | 3.9 min | 1.57 | Built the first time, all tests passed |
| `a1-08-ecs-kalabalik` | Review fixes for the ECS and the crowd | 5.8 min | 2.39 | Built the first time, all tests passed |
| `a1-09-job-testleri` | Two missing tests | 0.3 min | 0.11 | Passed |
| **Total** | | **86 min** | **24.16** | |

- The dollars are the CLI's own estimate. Multiplying the token counts by the list price gives the same amount: 669 thousand output, 1.9 million cache writes, 6.8 million cache reads. The amount actually charged is visible in Console; in the trial job it was slightly above the estimate.
- **The part not charged to credit:** The contract, job descriptions, building, testing, measuring and review were done in the interactive session, from the plan limit. It took about 4.6 million output tokens, which would have been about $260 at API prices. $200 of that belongs to the review agents. The expensive part was not having the code written, but planning and checking it.
- The solutions and tests of the fixes from `a1-06` to `a1-09` were first found and tried under the plan limit, and the CLI wrote them to the repository following the description. The first version of the engine (`a1-01` to `a1-05`, $18) was written by looking only at the contract.
- All jobs ran at medium effort, max effort was not needed.

## Targets

Ryzen 9 9950X3D, Windows 11, MSVC 14.52, `release`. Other programs were also running on the machine during the measurement.

| Target | Wanted | Measured | Result |
|---|---|---|---|
| Arena allocation | below 5 ns | 0.8 ns (`malloc` and `free` 24-43 ns) | Met |
| Submitting and running an empty job, 1 worker | below 50 ns | 23 ns | Met |
| Scaling, 16 workers | at least 80% | 99% | Met |
| ECS iteration, 100,000 entities | at most 10% behind a plain array | 11-21% over five runs, median 18% | Missed |

**Why the ECS missed it:** 680 rows fit in a 16 KB chunk, and the processor starts reading the arrays from scratch in every chunk. The difference is about 2 microseconds at 100,000 entities. A 32 KB chunk was 6-10% behind, a 64 KB chunk 5-9%. A large chunk wastes memory in archetypes with few entities, so the size was not changed.

**The difference shrinks on many cores.** When the same loop is distributed to 8, 16 and 32 workers, the ECS is at most 2% behind a plain array split into blocks of the same size at 100,000 entities. At 1,000,000 entities it is 10% behind with 8 workers, 5% behind with 16, and equal with 32 (median of five runs). In a loop this light, the time is determined by distribution cost and memory. In the first measurement the block list had been prepared in advance and the ECS query path was skipped; these numbers are from the corrected measurement. The Unreal counterpart: [unreal-comparison.md](unreal-comparison.md).

The crowd sample with 16, 32 and 64 KB chunks, step time in milliseconds, median of five runs:

| Agents | Threads | 16 KB | 32 KB | 64 KB |
|---:|---:|---:|---:|---:|
| 10,000 | 1 | 0.575 | 0.574 | 0.568 |
| 10,000 | 8 | 0.120 | 0.120 | 0.135 |
| 10,000 | 16 | 0.081 | 0.088 | 0.114 |
| 10,000 | 32 | 0.078 | 0.091 | 0.140 |
| 100,000 | 1 | 6.240 | 6.181 | 6.107 |
| 100,000 | 8 | 1.068 | 1.082 | 1.098 |
| 100,000 | 16 | 0.667 | 0.667 | 0.677 |
| 100,000 | 32 | 0.632 | 0.637 | 0.636 |

A large chunk gains at most 2% on a single thread, while at 10,000 agents with 32 threads 32 KB slows it by 17% and 64 KB by 79%. Because the block size is given as a number of chunks, it grew together with the chunk and was not tuned separately: the likely reason is that fewer blocks do not divide well among the cores. 16 KB stays.

Measurements without a target:

- An empty job takes 268 ns with 8 workers, 399 ns with 32 workers.
- `parallel_for` with an empty body, 25-36 ns per block. `std::for_each(par)` takes 16 ns in the same loop, so it is cheaper.
- Efficiency with 32 workers is 50-55%, because there are 16 physical cores.

## Godot comparison

Agents walk to their targets and avoid their neighbors. There is no picture. There are five versions:

- `wimble`: our ECS.
- `nodes_gd`: one node per agent, GDScript. Godot's usual way.
- `nodes_cpp`: the same, in C++.
- `manager_gd`: a single GDScript manager and packed arrays.
- `servers_cpp`: C++, plain arrays and Godot's thread pool. Close to the best that can be reached inside Godot.

Times are the median of 300 steps after 60 warm-up steps, in milliseconds. Every combination was measured in at least three runs, and the table has the median of the calmest run. Because other programs were also running on the machine, differences of up to 1.8 times were seen between runs.

The states of the versions at step 60 were compared: no agent deviated more than 1 mm from its place in `wimble`, and the target counters are the same. So they all do the same work.

**Single thread.** In parentheses, how many times slower than `wimble`.

| Agents | `wimble` | `servers_cpp` | `nodes_cpp` | `manager_gd` | `nodes_gd` |
|---:|---:|---:|---:|---:|---:|
| 1,000 | 0.060 | 0.060 (1.0x) | 0.104 (1.7x) | 1.226 (20x) | 1.491 (25x) |
| 10,000 | 0.588 | 0.580 (1.0x) | 1.197 (2.0x) | 12.0 (20x) | 15.2 (26x) |
| 50,000 | 2.918 | 3.110 (1.1x) | 6.545 (2.2x) | 60.0 (21x) | 88.3 (30x) |
| 100,000 | 6.296 | 6.270 (1.0x) | 20.4 (3.2x) | 121.6 (19x) | 202.3 (32x) |

At 100,000 agents `nodes_gd` could not finish 360 steps within the 60 second limit (239-293); its ratio was calculated over the same steps.

**Many threads.** Of the Godot versions only `servers_cpp` distributes the work to the cores.

| Agents | Threads | `wimble` | `servers_cpp` | Ratio |
|---:|---:|---:|---:|---:|
| 1,000 | 8 | 0.017 | 0.033 | 1.9x |
| 1,000 | 16 | 0.028 | 0.046 | 1.6x |
| 1,000 | 32 | 0.030 | 0.073 | 2.4x |
| 10,000 | 8 | 0.093 | 0.159 | 1.7x |
| 10,000 | 16 | 0.082 | 0.216 | 2.6x |
| 10,000 | 32 | 0.080 | 0.312 | 3.9x |
| 50,000 | 8 | 0.457 | 0.673 | 1.5x |
| 50,000 | 16 | 0.343 | 0.559 | 1.6x |
| 50,000 | 32 | 0.327 | 0.535 | 1.6x |
| 100,000 | 8 | 0.862 | 1.037 | 1.2x |
| 100,000 | 16 | 0.690 | 0.774 | 1.1x |
| 100,000 | 32 | 0.631 | 0.764 | 1.2x |

**Every version at its fastest.** How many times slower than the fastest form of `wimble`. The last three columns are versions that run on a single thread.

| Agents | Fastest `wimble` | Fastest `servers_cpp` | `nodes_cpp` | `manager_gd` | `nodes_gd` |
|---:|---:|---:|---:|---:|---:|
| 1,000 | 0.017 (8 threads) | 1.9x (8 threads) | 6.0x | 71x | 87x |
| 10,000 | 0.080 (32 threads) | 2.0x (8 threads) | 15x | 150x | 190x |
| 50,000 | 0.327 (32 threads) | 1.6x (32 threads) | 20x | 184x | 270x |
| 100,000 | 0.631 (32 threads) | 1.2x (32 threads) | 32x | 193x | 335x |

**Memory.** The empty program takes 1.7 MB in `wimble` (12.6 MB with 32 workers), 51-53 MB in Godot. At 100,000 agents, per agent: `wimble` 129 bytes, `nodes_gd` 1,690, `nodes_cpp` 1,490, the two versions that use arrays 91-99.

What it means:

- The source of the gain is the data layout and the job system. Because `servers_cpp` also uses the same plain arrays, there is no difference on a single thread.
- The difference with `servers_cpp` closes as the number of agents grows: as the work grows, the share of the distribution cost shrinks.
- At 1,000 agents 8 threads are faster than 16 and 32. Distributing such small work to the second core group gains nothing.
- As the thread count grows the step gets shorter but the total CPU work grows: at 100,000 agents 6.3 ms with 1 thread, 18 ms with 32 threads.
- Drawing, animation and physics were not measured. No comparison was made with Unity and Unreal.

## Review

26 agents ran, separate from the jobs that wrote the code. A second agent tried to refute every finding, and none was refuted completely. All of the important ones were fixed; those left on purpose are in the "Known limits" section below.

| What was reviewed | Findings | Result |
|---|---:|---|
| The contract, before the code was written | 56 | 13 were of the kind that would stop the work, the contract was corrected |
| Memory module | 36 | No bug in the engine. Four defects in the test program, gaps in the tests |
| Job system | 26 | One real bug, one missing rule, two speed defects, gaps in the tests |
| ECS and crowd | 23 | One important memory defect, seven small defects, a twofold speed gain, gaps in the tests |

The three most important:

- **Lost wake-up (job system):** About once in 200,000 rounds, a worker went to sleep while a job was waiting in the queue. Most of the time only a delay, but a deadlock if someone was waiting for that job. After the fix it was not seen in 10.9 million rounds or in 21.8 million orderings tried in the model.
- **Command memory (ECS):** It grew with the number of workers. A program creating 150,000 entities in every update ran without trouble with 1 worker, while with 32 workers it stopped around the 25th update in most attempts.
- **Neighbor loop (crowd):** A branch the processor could not predict slowed the step by up to two times. The same fix also went into Godot's C++ versions.

**How reliable the tests are:** The engine was deliberately broken to see whether the tests noticed. In memory 19 of 19 broken versions were caught, in the job system 23 of 24, in the ECS and crowd 102 of 118. Of the remaining 17, one cannot be observed in practice, and 16 do not change the behavior or are out of scope.

## Known limits

- Built and run only on Windows, MSVC and x86-64. Clang, Linux and ARM were not tried.
- A parallel query is slow with entities spread over thousands of archetypes. With 100,000 entities in 4,000 archetypes it takes 5.6 ms with grain 1 and 1 worker; serial iteration takes 0.06 ms.
- A job can wait only for jobs it submitted itself, otherwise it may deadlock. The checked build catches only the case where this happens on the same stack.
- If the commands of a single update exceed the `commands` budget (default 256 MB), the process stops.
- There is no rule that chooses the worker count and the block size by the size of the work. At 1,000 agents the steering system is split into 6 blocks, and the extra workers wait idle.

## Running

```powershell
.\tools\build.ps1 -Preset release -Test
.\tools\build.ps1 -Preset release -Bench
.\bench\godot\run.ps1
```

- The test suite passes in all four of the `debug`, `release`, `asan` and `stress` builds. 224 tests in `asan`; 204 in `release`, because the assert tests are not compiled there.
- `run.ps1` builds everything itself, and all combinations take about 6 minutes. For a part of it: `-SkipBuild -Variants wimble,servers_cpp -Agents 10000`. The report is written to `build\godot\report.md`.
- Godot, the export template and godot-cpp are under `.tools\` and do not go into git.
