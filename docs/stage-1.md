# Stage 1 contract

Memory, job system, ECS and a crowd scene on top of them. The scene is compared with Godot.

This file is the common ground of jobs that run without knowing about each other. The API is designed by the job that writes it, following the behaviors here. If there is an item it cannot follow, it writes this in its result and does not skip it silently.

There are two files next to it: [build-notes.md](build-notes.md) (flags and pitfalls tried on this machine), [godot-comparison.md](godot-comparison.md).

Out of scope: window, graphics, input, assets, network, editor, job priority, fibers, ECS change tracking, more than 64 logical cores.

## Folders

```
CMakeLists.txt, CMakePresets.json
engine/wimble/core/      types, assert, log, platform layer
engine/wimble/memory/
engine/wimble/jobs/
engine/wimble/ecs/
samples/crowd/           crowd simulation shared by the tests and the benchmark
tests/                   wimble_tests.exe
tests/support/           test framework, heap counter
bench/                   wimble_bench.exe
bench/godot/             Godot project and comparison script
tools/build.ps1
docs/
```

- The include root is `engine/`: `#include "wimble/memory/arena.h"`. Source files are next to the headers. Everything is in the `wimble` namespace.
- Dependency direction: core, memory, jobs, ecs, samples. A lower one does not know a higher one.
- `CMakeLists.txt`, `CMakePresets.json` and `.gitignore` belong to the first job. Sources are collected automatically with `CONFIGURE_DEPENDS`, later jobs do not change these files.

## Code rules

- C++20. Compiler-specific code only in `core/platform_windows.cpp` and `core/config.h`. PlayStation uses Clang, Xbox uses MSVC; the code must be portable to both.
- No exceptions, RTTI, STL containers, `std::function` or heap allocation (`new`, `malloc`) in engine code. Placement into allocated memory (placement new) is allowed. `samples/crowd` also counts as engine code.
- Headers allowed in engine code: `<atomic>`, `<bit>`, `<cmath>`, `<concepts>`, `<cstddef>`, `<cstdint>`, `<cstring>`, `<limits>`, `<new>`, `<type_traits>`, `<utility>`. `<cstdio>` and `<cstdarg>` only in .cpp files under `core/`.
- Test and benchmark code may use the STL. In the measured region the STL is present only as the comparison baseline itself.
- No ready-made library. The test and benchmark framework is also small and written by us.
- `WIMBLE_ASSERT` runs only in checked builds, `WIMBLE_CHECK` in every build. Both write the message to stderr, call `fflush(nullptr)` and close the process with `TerminateProcess` and code 3. `abort()` is not used.
- Macros: `WIMBLE_ASSERTS` (`debug`, `asan`, `stress`) and `WIMBLE_STRESS` (`stress`). They are checked with `#if defined(...)`. `NDEBUG` is not looked at, because `stress` is also built with `NDEBUG`.
- A function address is not used as an identity and is not compared: `release` merges functions with the same machine code.
- Code is named in English. Comments are in English and short, and explain only the reason that cannot be understood from the code.
- PowerShell scripts work with 5.1 and contain only ASCII.

## Build

| Preset | Purpose |
|---|---|
| `debug` | No optimization, asserts on |
| `release` | `/O2 /Ob2`, LTCG, `/arch:AVX2`, asserts off, has debug information |
| `asan` | AddressSanitizer, asserts on |
| `stress` | `/O2`, asserts on, race points on |

- A warning is an error: `/W4 /WX /permissive-`. Only `C4324` is turned off.
- `/fp:precise`. No `/fp:fast` and no `/fp:contract`, the simulation must be repeatable.
- `tools/build.ps1 -Preset <name> [-Test] [-Bench] [-Clean]`: finds Visual Studio, loads the environment, configures, builds, and runs the tests or the benchmark if asked. If there is an error it exits with a nonzero code. `-Clean` deletes the `build/<preset>` folder and continues with a normal build.

## Platform layer

`core/platform.h` is the interface, `core/platform_windows.cpp` the only implementation. Windows headers do not enter any other file.

- Virtual memory: reserve, commit, decommit, release. Commit calls are counted.
- Thread: create with a stack size and name, join, bind to a logical core mask. Binding returns the previous mask.
- Waiting and waking: the `WaitOnAddress` family. With and without a timeout.
- Clock: QPC, conversion to nanoseconds.
- Processor topology: physical and logical cores, L3 groups. All of them are intersected with the process's core mask (`GetProcessAffinityMask`), and a group left empty is dropped. `std::thread::hardware_concurrency` is not used, it ignores the mask.
- Process information: private memory, `QueryProcessCycleTime`.
- `cpu_relax()` in `core/config.h`.

## Memory

- All of the engine's memory comes from the virtual memory layer.
- **Budget:** Every system has a tag and a fixed upper limit given at startup. Committed bytes are charged to the tag, and the current and highest values can be read. A request that exceeds the limit is not committed.
- **Failure:** Virtual memory, arena and block pool return null or false and are `[[nodiscard]]`. Frame memory, ECS world operations and commands use `WIMBLE_CHECK`; the message states the tag, the requested amount and the limit.
- **Arena:** Reserves a large address range and commits as needed. Taking a mark and rewinding, reset. Reset keeps the commit. Alignment between 1 and 4096. Rewinding is used only in an arena with a single owner, and no `wait`, `submit` or `parallel_for` may come in between.
- **Frame memory:** An arena per worker, two frames in rotation. Memory taken in frame N is valid until the end of frame N+1. It is reset only at the frame change and offers no rewinding: `wait` also runs other jobs on the same worker, and rewinding would erase their memory. Each arena commits an adjustable fixed size at startup (default 256 KB), and grows in steps of 64 KB if it is exceeded. The memory module does not know the job system, the caller gives the slot number.
- **Block pool:** Fixed-size blocks, taken and returned from multiple threads. The free list links are not inside the blocks but in a separate `atomic<uint32_t>` array. The list head is a single 64-bit atomic: a 32-bit index and a 32-bit tag that increases at every change.
- **asan:** Only the committed range is poisoned. The poison is removed just before the commit is given back or the range is released, because it remains even after `VirtualFree`.
- **debug:** Returned memory is filled with a recognizable pattern.

**Heap counter** (`tests/support/heap_counter.h` and `.cpp`): compiled into both the test and benchmark programs. This file is exempt from the ban on `malloc` and compiler-specific code. `new(size_t)`, `new(size_t, align_val_t)` and their `delete`s are replaced, the other forms are routed to these. `malloc` is counted only when `_DEBUG` is present and ASan is not, with `_CrtSetAllocHook`. The two counters are not added together, they are reported separately. The zero allocation test first makes an allocation on purpose and verifies that the counter increases.

## Job system

- The number of workers is adjustable, the default is the number of logical cores the process can use. An explicitly requested number may exceed this. The calling thread is worker 0.
- `submit`, `wait`, `parallel_for` and TaskGraph are called only from the system's workers. The default of the thread-local worker number is an invalid value. A call from a thread that is not a worker stops with `WIMBLE_CHECK`.
- **Job:** 64 bytes: function, counter, 48-byte payload. The payload is `trivially_copyable`, `trivially_destructible` and aligned to at most 16 bytes, checked with `static_assert`.
- **Queue:** A fixed-capacity Chase-Lev queue per worker, jobs are stored by value. The basis for the memory orders: Lê et al., 2013, "Correct and Efficient Work-Stealing for Weak Memory Models". `top` and `bottom` are `std::int64_t` (the `size_t` in the paper overflows on an empty queue). Capacity is a power of two, full means `bottom - top >= capacity`. Slots are copied with relaxed atomic words. Stealing returns three results: job, empty, race lost.
- **Full queue:** The job runs immediately on the submitting thread. Therefore the submitter cannot hold a lock the job needs, and the job cannot wait for something the submitter will do later.
- **parallel_for(count, grain, function):** Spreads the range by splitting it in two. It publishes the halves in bulk: the counter increases once, a single fence, then at most as many wake-ups as the number of published jobs. Grain 0 counts as 1, with count 0 it returns immediately.
- **Counter:** Usually on the waiter's stack, in its own cache line. The job that brings the counter to zero cannot touch the counter's memory after the decrement. The decrement is acq_rel, seeing zero is acquire.
- **Who can wait for what:** A job waits only for the jobs it submitted itself and those they submitted. `wait` runs other jobs on the same stack; if one of them waits for a job suspended below, neither finishes. Other dependencies are built with TaskGraph. In the checked build, waiting for a job suspended on the same stack stops with an assert.
- **TaskGraph:** Nodes and dependencies are built once, and it runs again and again without allocating memory. The root list is extracted at setup. All dependency counters are set before the first node is submitted. There is a single completion counter; each node decrements it after going over its successors, and does not touch the graph's memory afterwards. Ready nodes that do not fit in the queue are not run by recursion but are listed through a link field inside the nodes and run in a loop. If the same graph is run twice at the same time, `WIMBLE_CHECK`. An empty graph returns immediately.
- **Sleeping:** A worker that finds no job spins for a short time measured by the clock (adjustable, default 20 us), then sleeps. If nobody is sleeping, `submit` makes no system call.
  - Submitter: publishes the job, `atomic_thread_fence(seq_cst)`, reads the sleeper information, and if somebody is sleeping changes the wake value and wakes one.
  - Sleeper: reads the wake value, writes itself down as sleeping, `atomic_thread_fence(seq_cst)`, checks again all queues, the counter it is waiting for and the shutdown flag, then sleeps with the value it read. If a race is lost during the check, the check is done again from the start.
  - Handover: a worker woken by a submitter owes that wake-up to a job. If it returns without looking for a job, or takes a job and other jobs remain in the queues, it wakes a sleeping worker and hands the debt over to it. If it searches and finds all queues empty the debt ends, because somebody else has taken that job. A lost race does not count as empty: a worker does not sleep while it has a debt, it searches again.
  - Sleeps have no timeout. A lost wake-up is not hidden by a timeout, it shows up as a deadlock in the test.
- **wait(counter):** First looks for a job, spins briefly, then may sleep. The job that brings the counter to zero always wakes whoever sleeps on that counter, but does not wake idle workers (with 31 sleepers on a shared address, `WakeByAddressAll` costs the caller 110 us). Waiters sleep on an address separate from the idle ones, or on an address per worker. Who to wake cannot be read from the counter after the decrement: the information is in the value the decrement returns or in the system's own memory.
- **Topology:** If the number of workers does not exceed the number of physical cores in one L3 group, all of them are put in the group with the largest L3 (changed in stage 2). If it does exceed it, the groups are filled one after another, the largest L3 first: one worker per physical core in all of them, then the second threads (changed on 1 January 2027, they were dealt out in turn before: work that waits for all workers many times was up to 3 times slower over two groups). If the number of workers in the group does not exceed its number of physical cores, the mask contains a single logical core from each physical core; if it does, the mask is the whole group. Binding can be turned off. Stealing is tried from the same group first.
- **Bound jobs:** `submit_bound(group, ...)` gives a job only to the workers of one L3 group, `run_on_group` calls a function once per worker of a group. Each group has a small queue with a lock next to the workers' own queues, and its workers look there first. The sleep protocol is the same, only sleepers of that group are woken. Without binding to cores there is a single group. `run_on_group` raises the thread priority of the workers for the call (added on 2 January 2027): they wait for each other, so another program that stops one stops all. Such a call must stay short, a few milliseconds per frame. `urgent_group_calls` turns it off.
- **Shutdown:** Called by worker 0. It drains the queues, sets the flag and wakes everyone; workers exit when their own queues are empty, and worker 0 waits for them and runs the remaining jobs. The old core mask of worker 0 is restored.
- **Counters:** Per worker: run, stolen, run inline, sleeps, wake-up calls made. Relaxed atomics, increased only by their owner with load and store, in a separate cache line.
- **Race points:** In the `stress` build, a macro that puts random short waits between atomic steps; empty in the others. MSVC has no ThreadSanitizer, this and code review are used instead.

## ECS

- **Entity:** 32-bit index, 32-bit generation. Generation 0 is invalid. A slot whose generation reaches the largest value is not reused. Both the handle of a deleted entity and a handle that was never given out are invalid.
- **Component:** `trivially_copyable`, aligned to at most 64 bytes. Explicit registration, process-wide. The permanent identity is the 64-bit hash of the name text given at registration; a collision is a `WIMBLE_CHECK`. The dense index in the masks is separate and given in the order of the registration calls. Registering again with the same type and name returns the same index. No registration is done from static initializers. Empty types are tags and take no space in the chunk. At least 256 types.
- **Chunk:** 16 KB, a separate array per component aligned to 64 bytes. The entity array is the first array inside the chunk. Metadata (such as the number of filled rows) is not in the chunk but in dense arrays in the archetype, otherwise the 16 KB aligned headers would pile up in the same L1 set. Capacity is the largest `n` for which the sum of `align64(n * size)` over all arrays does not exceed 16384. If `n` is zero, a `WIMBLE_CHECK` that writes the component names.
- The entity table grows on virtual memory and does not move.
- **Query:** Components read and written, `With` and `Without`. Iteration by chunk and by entity, both with a parallel version. The archetype list is updated only when an archetype is created and does not change during iteration. A query is used only in the world it was taken from and until that world is destroyed; an assert catches this in the checked build.
- **Structural change:** Creating and deleting entities, adding and removing components. Done directly while no system is running. While systems are running, a direct structural change and creating a new query are a `WIMBLE_CHECK`; commands are recorded at that time.
- **Commands:** Applied once, in order, on the calling thread after all systems in the update have finished. Systems in the same update do not see the result.
  - Order key: the system's registration order, the parallel call number within the system, the first item index of the block, the order within the block. The worker that runs it does not affect the order.
  - Creating during recording does not return a real `Entity`. It returns a `PendingEntity`, which can only be the target of later commands in the same stream. It cannot be written into component data.
  - A command given to a dead entity is skipped and counted. Adding an existing component changes its value, removing one that is absent has no effect, the last writer wins.
  - Command arenas keep their size between updates. If the `commands` tag has exceeded half of its limit, they shrink to their starting size at the end of the update, otherwise the total would grow with the number of workers. If the need of a single update exceeds the limit, the process stops. The limit is shared by all Schedules in the process.
- **Systems:** Every system declares the components and resources it reads and writes. A resource is shared data that is not a component (such as the crowd grid) and enters the conflict calculation by the same rule. If the same object is registered again, the index of the first registration is returned. Those that do not conflict run at the same time, those that conflict keep the registration order. Running goes through TaskGraph.
  - The system body takes as a parameter a context that carries its identity and declared access, and every parallel block takes its own command writer as a parameter. Neither is kept thread-local, because a waiting thread runs another system's job. Commands cannot be recorded inside a `parallel_for` opened from inside a block, an assert catches this.
  - Undeclared access is caught in the checked build.
  - Two times are recorded per system: wall time from start to finish (it may include other jobs run while waiting) and the total time of the system's own jobs. Time is measured per job, not per chunk.
- **Repeatability:** The same input brings the world to bit for bit the same state, no matter how many workers there are. So that it stays the same across compilers too, the Clang presets are built with `-ffp-contract=off`.

## Crowd scene

`N` agents, `R` = 2 m, `dt` = 1/60 s. Side `L = sqrt(2 * N)`, the area is `[0, L]` in the XZ plane. Stored values are float32.

Every step:

1. The grid is built from the positions at the start of the step. Cells per axis `c = max(1, ceil(L / R))`, cell `min(int(position / R), c - 1)`. The grid keeps a copy of the positions arranged in cell order. Within a cell, agent number order.
2. `d = normalize(goal - pos) * pref_speed`. The normalize of a zero vector is zero.
3. `push = 0`. In the 3x3 cells, for every `j != i`, `r = |pos_i - pos_j|`, and if `0 < r < R` then `push += (pos_i - pos_j) / r * (1 - r / R)`. Order: z row -1, 0, +1; inside it x -1, 0, +1; inside it agent number.
4. `v += (d + push * 4 - v) * min(1, 8 * dt)`. If `|v| > 2.5` it is shortened to 2.5 m/s.
5. `pos += v * dt`, clamped to the range `[0, L]`.
6. If the new position is closer than 1 m to the target, the target counter `g` increases by one and a new target is produced. At most once per step.
7. A 3x4 matrix is written. For `f = v / |v|` the rows are `(fz, 0, fx, x)`, `(0, 1, 0, 0)`, `(-fx, 0, fz, z)`. If `|v| < 1e-6` the previous rotation is kept; at the start it is the identity matrix.

Random number, `i` agent number (from 0), `k` channel, all operations unsigned 32-bit:

```
h = i * 0x9E3779B1 + k * 0x85EBCA77
h ^= h >> 16;  h *= 0x21F0AAAD
h ^= h >> 15;  h *= 0x735A2D97
h ^= h >> 15
u = (h >> 8) * 2^-24
```

Channel 0 is the starting x, 1 the starting z, 2 `pref_speed = 1 + 0.8 * u`, `3 + 2g` and `4 + 2g` the x and z of target number `g` (the first target is `g = 0`). The point is `u * L`. The starting velocity is zero.

Check: `h(1,0) = 0x229DE055`, `h(7,1) = 0x8B877B07`, `h(999,2) = 0x8717D615`, `h(99999,3) = 0x0CCAB32F`, `h(99999,40) = 0x83F25B25`.

- The agent number is a component. The state hash is computed from the bits of position, velocity, target and target counter, field by field, in agent number order.
- Arrays that grow with the number of agents (grid, sorted positions) are not taken from frame memory, they are allocated once at setup.
- Building the grid must be parallel too. At 100,000 agents a single-threaded build takes about half of the step on 32 workers.

## Tests

- Every module has tests. When the behavior breaks, the test must break too. No test that always passes is written.
- `wimble_tests [--filter name] [--list] [--repeat n]`.
- **Watchdog:** If the progress counter increased by the tests does not change for 30 seconds, it writes the state and closes the process with code 3.
- **Cases expected to close the process:** The program restarts itself with `--child <name>` and checks the exit code and the stderr message. Tests that rely on `WIMBLE_ASSERT` are compiled only when `WIMBLE_ASSERTS` is present.
- At least these:
  - **Memory:** alignment, rewinding, exceeding the budget, frame lifetime, pool with many threads, poisoned address check in asan.
  - **Jobs:** nested `parallel_for`, count 0 and grain 0, full queue, taking from a queue that was never used, a single worker, a counter on the stack, a call from a thread that is not a worker, shutting down without waiting. A sleeping waiter waking after the idle ones have gone to sleep. Submitting a single job to a sleeping worker, many times. Create and shut down: 20,000 cycles with 2 workers, 500 with 32 workers (one tenth in `debug` and `asan`).
  - **TaskGraph:** order, the same graph running at least 10,000 times back to back with every node running exactly once, a chain of 10,000 nodes with a full queue.
  - **ECS:** stale handle, chunk boundary, archetype with only tags, archetype where a single entity fits in a chunk, data preserved when adding and removing, the query seeing a new archetype, undeclared access, the order of systems that write and read the same resource. Commands giving the same world with 1, 2, 7 and 32 workers. Comparing random operations with a simple reference model.
  - **Crowd:** the same state hash with 1, 2, 7 and 32 workers for N = 1,000, 5,000 and 10,000 (at 5,000 the side falls exactly on a cell boundary). 0 heap allocations and 0 commits in 300 frames after a 60-frame warm-up. Bit for bit the same result as a simple, single-threaded reference implementation without an ECS, also at 100,000 agents. The state hash of 1,000 agents after 60 steps is `0x5277AE02A8B90280` in every compiler.

## Measurement

- `wimble_bench [--filter name] [--json file]`. Warm-up, repetitions, median, minimum and p99.
- The preset, machine, compiler, number of workers, process mask, worker masks and commit are written to the screen and the JSON. If the preset is not `release` a warning is printed. The commit is read at run time from the `WIMBLE_COMMIT` environment variable, which `build.ps1 -Bench` fills in.
- The comparison baseline is measured too: `malloc` for the arena, `std::thread` and `std::for_each(par)` for the job system.
- **Empty job:** With jobs that have a counter, fewer than the queue capacity in one round. The number run inline must be 0. Bulk submission and one by one submit-and-wait are on separate rows. With 8 and 32 workers, the cost of submitting while the others sleep and the wake-up calls per job are also written.
- **Scaling:** `T1 / (n * Tn)`, 2, 4, 8, 16 and 32 workers. In the same process, with the same binding rule, with a SIMD loop that does not touch memory and is limited by compute throughput.
- **ECS iteration:** `pos += vel * dt`, components `{float x, z}`, 1 worker. The baseline is one contiguous array per component aligned to 64 bytes: the same structs, the same kernel function. 10,000, 100,000 and 1,000,000 entities.
- **Crowd:** 1,000, 10,000, 50,000 and 100,000 agents; 1, 8, 16 and 32 workers. 60 warm-up steps, 61-360 are measured. System times are also written.
- Targets. If one is missed it is written with its reason, the measurement is not bent to fit the target:
  - Arena allocation below 5 ns.
  - Submitting and running an empty job, below 50 ns with 1 worker.
  - Scaling at least 80% with 16 workers.
  - ECS iteration, at 100,000 entities with the minimum time of the repetitions, at most 10% behind the baseline.

## Division of work

- The code is written by `claude -p` jobs. These jobs cannot run a build, so before finishing they reread what they wrote with a compiler's eye.
- Building, testing, measuring and review are done in the interactive session. Bugs found are sent back as a new job.
- The cost and result of every job are collected in `docs/stage-1-results.md`.
