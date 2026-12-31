# Godot comparison

The same crowd scene as in [stage-1.md](stage-1.md) runs in Godot 4.8 without a picture. The build, export and run flow was tried from start to finish on this machine on 27 December 2026 with a small project. Below, Godot information that does not say "tried" is from its source code and documentation.

## Versions

| Version | What it shows |
|---|---|
| `nodes_gd` | One Node3D per agent, GDScript. The usual way. |
| `nodes_cpp` | One Node3D per agent, C++ (GDExtension). Separates the language difference. |
| `manager_gd` | A single GDScript manager and packed arrays. |
| `servers_cpp` | C++, plain arrays and Godot's WorkerThreadPool. Close to the best that can be reached inside Godot. |
| `wimble` | ECS. |

- `nodes_*`: A manager node, with a lower `process_physics_priority` than the agents, copies all positions into a packed array at the start of the step and builds the grid. Each agent does steps 2-7 in its own `_physics_process` and reads its neighbors only from this copy. Reading a neighbor's current position is a wrong simulation.
- Step 7 is written to the node's `transform` in the `nodes_*` versions, and to a plain array of 12 floats per agent in the others.
- GDScript is fully statically typed. Hot loops use packed arrays through typed local variables. Intermediate calculations may be 64-bit, stored values are float32. In the random number generator, `& 0xFFFFFFFF` after every addition and multiplication.
- `servers_cpp`: `add_native_group_task`, `high_priority = true`, one item is a block of 256 agents. The default low priority uses only 30% of the pool. With 1 thread, a plain loop without the pool. The time of the serial part is also written. No RenderingServer calls.
- `servers_cpp` and `wimble` are measured on 1, 8, 16 and 32 threads.

## Measurement

- Agent counts: 1,000, 10,000, 50,000, 100,000.
- 60 warm-up steps, 61-360 are measured. The limit is 60 seconds starting from step 1. If 360 is not reached, the result is written as "partial, 61-N", with the median of `wimble` over the same steps next to it. If there are fewer than 30 measured steps, the combination is skipped and this is written in the report.
- Godot `--headless --fixed-fps 60`, `physics_ticks_per_second = 60`. Without `--fixed-fps` the steps are spread over real time and are measured with a cold cache.
- Step time: the QPC difference between a start node with the lowest `process_physics_priority` and an end node with the highest priority. `process_priority` does not order physics calls. The project counts its own steps and exits after the last one.
- QPC, `QueryProcessCycleTime` and private memory come from the same small C++ file, compiled into `wimble_bench` and the GDExtension. The GDScript versions use it too.
- CPU time: the `QueryProcessCycleTime` difference over the measured steps, divided by the cycle rate and the number of steps. The cycle rate is found once per run, as the highest of 200 windows of 1 ms on a busy thread.
- Private memory is read just before the agents are created and after the last measured step. In the report the base and the difference per agent are separate columns.
- Both programs are started with the same core mask and the same thread count (`threading/worker_pool/max_threads` in Godot). Before each run the total CPU load over 1 second is measured and written with the result.

## Output format

All versions write the same two files, and a single script produces the summaries.

**Result, JSON:**

| Field | Meaning |
|---|---|
| `variant` | `wimble`, `nodes_gd`, `nodes_cpp`, `manager_gd`, `servers_cpp` |
| `agents`, `threads` | Requested number of agents and threads |
| `warmup_steps` | 60 |
| `steps_done` | Number of completed steps. If below 360, it hit the time limit. |
| `step_ns` | Time of each step starting from step 61, in order, nanoseconds |
| `serial_ns` | Only `servers_cpp`: the part of the same steps that runs on a single thread |
| `cpu_cycles` | `QueryProcessCycleTime` difference over the measured steps |
| `cycles_per_second` | Cycle rate measured on a busy thread |
| `private_base_bytes`, `private_end_bytes` | Private memory just before the agents and after the last measured step |
| `process_mask` | Core mask of the process, text in the form `"0xFFFF"` |
| `release_build` | Whether it is a release build |

The median, p99 and minimum are not calculated in the programs, the raw `step_ns` is written.

**State, binary:** After step 60, outside the measured region. 20-byte records in agent order, little-endian: `f32 x, f32 z, f32 goal_x, f32 goal_z, u32 goal_count`.

**Core mask:** `0xFFFF` on 1 and 8 threads (first L3 group), `0xFFFFFFFF` on 16 and 32 threads. Single-threaded versions are compared with `wimble` on 1 thread and with its fastest form.

## Validity

The state file of every version is compared with that of `wimble`. The time comparison is valid only under these two conditions:

- At most 1% of the agents deviate by more than 1 mm in x or z.
- Every agent's target counter is the same, and its target point is the same within 1 mm.

In correct versions at most 0.1% of agents deviated; in the mildest error tried, at least 5%. The average speed, the average nearest neighbor distance and the total target count are written only as information.

## The Godot side

The tools are under `.tools/` (does not go into git): `godot-4.8/Godot_v4.8-stable_win64_console.exe`, `godot-4.8-templates/windows_release_x86_64.exe`, `godot-cpp/` (10.0.1-stable). Thanks to the `._sc_` file the editor writes its settings to its own folder.

- The release template does not accept `--path`, `--script`, `--scene` and `--main-pack`. The project is exported: `<editor> --headless --path <project> --export-release <preset> <exe>`, then `<exe> --headless --fixed-fps 60 -- --variant=.. --agents=.. --threads=.. --out=<absolute path>`. The output folder is created beforehand.
- **The first import crashes (tried):** When there is no `.godot` folder, `--import` or `--export-release` finishes its work, then fails with 0xC0000005 while closing. The second `--import` exits with 0. The script runs `--import` once without looking at the exit code and once expecting 0, then exports and expects 0 from that too. Each step takes 4-8 seconds.
- `export_presets.cfg` is written by the script, and `custom_template/release` points to the path of the template. The template is not installed in AppData. The content tried:
  ```ini
  [preset.0]

  name="bench"
  platform="Windows Desktop"
  runnable=true
  export_filter="all_resources"
  include_filter=""
  exclude_filter=""
  export_path=""

  [preset.0.options]

  custom_template/release="C:/.../windows_release_x86_64.exe"
  debug/export_console_wrapper=0
  binary_format/embed_pck=false
  binary_format/architecture="x86_64"
  codesign/enable=false
  application/modify_resources=false
  ```
  The output is three files: `.exe`, `.pck` and the extension's DLL.
- The script takes `-GodotEditor`, `-GodotTemplate` and `-GodotCppDir`, and downloads nothing. For every Godot process `APPDATA` and `LOCALAPPDATA` are set to a folder under `build/`.
- The Windows version of Godot is a GUI program, and PowerShell 5.1 does not wait when calling it with `&`. It is started with `Start-Process -PassThru`, waited for with a timeout, and its exit code is checked. A missing `--out` file is an error.
- `project.godot`: `debug/file_logging/enable_file_logging.pc=false`.
- In the exported program `get_tree().quit(7)` arrives as exit code 7, `OS.has_feature("template_release")` is true, `OS.is_debug_build()` is false (tried). The last two are checked in the report.
- The `_physics_process` override in a C++ class is called in every step without calling `set_physics_process`. Two nodes with priority -1000 and 1000 run before and after all agents (tried with 10,000 agents).
- `add_native_group_task`, 256 blocks: 1.2 ms with `high_priority`, 3.3 ms with low priority (tried).
- **Thread count (tried):** An `override.cfg` placed next to the exported `.exe` changes the size of the pool, with no need to export again. Its content is the lines `[threading]` and `worker_pool/max_threads=8`. The same work took 11.6 ms on 1 thread, 5.8 on 2, 3.0 on 4, 1.6 on 8 and 0.6 ms on 32. The waiting main thread does not run work: a pool of `N` threads means the same number of runners as `N` workers of `wimble`.
- The single entry without a build tag in the `.gdextension` file: `windows.x86_64 = <template_release dll>` (tried). If only `windows.release.x86_64` is written, the editor cannot find the extension.
- `bench/godot/extension` is a separate CMake project, the `CMakeLists.txt` in the root does not know it. `GODOT_CPP_DIR` is required, `GODOTCPP_API_VERSION=4.8`, `GODOTCPP_TARGET=template_release`, `/O2 /arch:AVX2 /fp:precise`. godot-cpp is exempt from the ban on ready-made libraries and from `/WX`, and its headers are added as SYSTEM.
- The setup tried: `set(GODOTCPP_API_VERSION "4.8" CACHE STRING "" FORCE)`, in the same form `GODOTCPP_TARGET`, `GODOTCPP_SYSTEM_HEADERS ON` and `GODOTCPP_BUILD_PROFILE` (file path), then `add_subdirectory("${GODOT_CPP_DIR}" godot-cpp EXCLUDE_FROM_ALL)` and `target_link_libraries(<target> PRIVATE godot::cpp)`. Our own file builds without warnings this way with `/W4 /WX`. godot-cpp's CMake files need Python, which is present on this machine.
- The build profile (`{"enabled_classes": ["Node3D", "RefCounted", "WorkerThreadPool", ...]}`) compiles only the needed classes: 70 files, 10 seconds with 20 parallel jobs. `OS` must always be in the list, godot-cpp itself needs it. The header of every class used is included explicitly (such as `godot_cpp/classes/ref_counted.hpp`).
