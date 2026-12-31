# Physics core, part 1: implementation plan

> **For those writing the code:** Each task is a CLI job sent through the `.claude-runner` queue. The jobs have no shell: they write the test and the code together, and building and testing run in the managing session. The boxes (`- [ ]`) show progress.

**Goal:** A physics core that runs 2,000 moving bodies on the processor, with a repeatable result and faster than Chaos.

**Architecture:** Soft constraint solver with substeps, persistent color groups, 8-wide SIMD. A step proceeds stage by stage inside a single job per core. The world is in 64-bit positions, calculation in relative 32 bits.

**Tools:** C++20, MSVC 14.52, AVX2 and NEON, the existing job system, arena and ECS. No ready-made library.

**Design:** `docs/superpowers/specs/2026-12-28-physics-engine-design.md` (T), `docs/physics-details.md` (A). The plan does not repeat them, every job reads all three. In a conflict the order is: A, plan, T.

## General constraints

- The code rules in `docs/stage-1.md`: no exceptions, RTTI, STL containers or heap; `/W4 /WX`; `/fp:precise`; comments short, names and comments in English.
- `CMakeLists.txt` does not change except in the first job. Sources are collected automatically.
- `physics/` does not know the ECS. `<immintrin.h>` and `<arm_neon.h>` only inside `core/simd.h`.
- No `rcp`, `rsqrt` or the C library's `sin` and `cos`. No floating-point summation across workers.
- The same input gives the same `state_hash()` value with 1, 2, 7 and 32 workers. Every new feature is added to this test.
- 0 heap, 0 commit in 300 steps after warm-up.
- A single test does not exceed 2 seconds in `debug`; long ones are shortened with `test::slow_divisor`, the numeric threshold is not loosened.
- No code is copied from Box3D.

## Baseline measured on the computer

Box3D (804557e, AVX2, MSVC), 28 December 2026, the 32 MB group of the 9950X3D. The computer was also doing other work at the time (load about 23%).

| Scene | 1 thread | 4 threads | 7 threads |
|---|---|---|---|
| Same as S1: 36 pyramids, 1,980 boxes, 100 steps, median of 20 runs | 0.91 ms | 0.33 ms | 0.27 ms |
| `rain`, average 2,376 ragdoll parts | 3.30 ms (3 runs) | 1.17 ms (3 runs) | 0.72 ms (10 runs) |

The gate of step 2 is 0.40 ms, the value we want to reach is 0.27 ms.

## Inputs to watch for

Cases that the design implies but that are easy to skip. The test for each is in the task that owns it.

1. Two bodies created exactly on top of each other: the result stays finite, no NaN appears (Task 3).
2. Adding a body when the upper limit is full: an invalid `BodyId` is returned, the world keeps running (Task 2).
3. Contacts and joints of a body deleted between steps: the next step passes cleanly, the neighbors wake (Task 3, 5, 6).
4. Zero or NaN size, mass, rotation: `create_body` stops with `WIMBLE_CHECK` (Task 2).
5. A body above a tile that is not loaded: it does not fall, stays suspended, continues when the tile arrives (Task 7).

## Files

| Path | Contents |
|---|---|
| `engine/wimble/core/simd.h` | `f32x8`, `f32x8_ref` |
| `engine/wimble/math/` | `vec.h`, `quat.h`, `mat3.h`, `pose.h`, `trig.h` |
| `engine/wimble/physics/types.h` | ids, descriptions, limits |
| `engine/wimble/physics/world.h/.cpp` | `World`: setup, body, joint, order of the step |
| `engine/wimble/physics/hull.h/.cpp` | runtime format of the convex hull, box |
| `engine/wimble/physics/collide_*.h/.cpp` | contact computation per pair |
| `engine/wimble/physics/tree.h/.cpp` | search tree |
| `engine/wimble/physics/contacts.h/.cpp` | pair and manifold pool, colors |
| `engine/wimble/physics/stages.h/.cpp` | stage distributor |
| `engine/wimble/physics/solver_*.h/.cpp` | preparation, contact and joint kernels |
| `engine/wimble/physics/sleep.*`, `tiles.*`, `query.*`, `events.*` | the subject in the name |
| `engine/wimble/physics/cook/` | hull, triangle tree, tile generation |
| `engine/wimble/physics_ecs/` | bridge |
| `samples/physics/` | S1-S6 scene builders, shared by the tests, the measurement and the viewer |
| `tests/math/`, `tests/physics/`, `bench/physics_bench.cpp` | tests and measurement |

---

## Status (31 December 2026)

The ten tasks of part 1 are done, the result is `docs/physics-comparison.md`. Added later: material table (requested by Fatih), contact in advance and contact that stiffens with depth, a third independent review (6 findings, all fixed).

Still open: in the S2 drum the maximum penetration is 60 mm (limit 30). Looking again, between substeps, at the pairs of a deflected body was tried: it went down to 37 mm but the drum slowed by 35% and the rubble by 50%. `late_deviation` 15, 20 and 40 mm did not pass the limit either (65, 38, 48 mm). The code is on the `claude/tambur-denemesi` branch, not merged. The real solution requires searching contacts more than once per step.

Part 2 waits for Fatih's separate approval.

### Task 1: SIMD and math (design step 1)

**Files:** `CMakeLists.txt` (`/arch:AVX2` for all x64 presets), `memory/budget.h/.cpp` (`MemoryTag::physics` 64 MiB, `physics_geometry` 128 MiB), `core/simd.h`, `math/*`, `tests/core/simd_tests.cpp`, `tests/math/math_tests.cpp`.

**Produces:**

```cpp
struct f32x8;      // __m256 in AVX2, two float32x4_t in ARM64
struct f32x8_ref;  // float[8], same operations; builds on every platform
// For both: load, load_aligned, store, splat, + - * /, neg, abs, min, max, sqrt,
// fma(a,b,c)=a*b+c, fnma(a,b,c)=c-a*b, less, less_equal, equal, mask_and, mask_or, mask_not,
// select(mask,a,b), any(mask), bits(mask)->u32, transpose8x8(f32x8(&)[8]) instead of gather/scatter.
void check_cpu_features();                    // WIMBLE_CHECK if AVX2 and FMA are missing
struct Vec3 { f32 x, y, z; };  struct DVec3 { f64 x, y, z; };
struct Quat { f32 x, y, z, w; };  struct Mat3 { Vec3 cx, cy, cz; };
struct Pose { f64 position[3]; f32 rotation[4]; };
struct SinCos { f32 sin, cos; };  SinCos sin_cos(f32 radians);  f32 atan2_approx(f32 y, f32 x);
template <class W> struct Vec3W { W x, y, z; };   // solver kernels are templates over W
```

- [x] `simd_ref_matches_native`: 100,000 random inputs (including zero, negative zero, infinity, NaN, denormal), the same bits by `memcmp` in every operation. For NaN results only being NaN is required. `min` and `max`, the AVX rule: if the comparison is false, the second input.
- [x] `simd_transpose_round_trip`; `fma` has a single rounding (its scalar counterpart is `std::fma`).
- [x] `sin_cos_accuracy`: error at most 1e-6 within [-2π, 2π]. `atan2_approx`: at most 1e-5 radians.
- [x] `quat_integrate_stays_unit`: length 1 ± 1e-5 after 10,000 rotations. `mat3_from_quat` orthonormal, 1e-6.
- [x] All presets build, existing tests and crowd hashes pass unchanged.

### Task 2: Bodies, boxes, pair search, contact (first half of step 2)

**Files:** `physics/types.h`, `world.*`, `hull.*`, `collide_hull.*`, `tree.*`, `contacts.*`, `tests/physics/{world,hull_collide,tree,contact}_tests.cpp`.

**Uses:** Task 1. **Produces:**

```cpp
namespace wimble::physics {
struct BodyId { u32 index = 0; u32 generation = 0; };      // generation 0 is invalid
enum class BodyType : u8 { fixed, kinematic, dynamic };
enum class ShapeType : u8 { sphere, capsule, hull };
struct Material { f32 friction = 0.6f; f32 restitution = 0.0f; u8 id = 0; };
struct ShapeDesc { ShapeType type; Vec3 offset; Quat rotation; f32 radius; f32 half_height;
                   const Hull* hull; f32 density = 1000.0f; Material material; };
struct BodyDesc { BodyType type; DVec3 position; Quat rotation; Vec3 velocity; Vec3 angular_velocity;
                  const ShapeDesc* shapes; u32 shape_count; u64 user = 0; bool debris = false; };
struct WorldDesc { u32 max_bodies = 32768, max_awake = 4096, max_shapes = 65536, max_pairs = 65536,
                   max_manifolds = 98304, max_joints = 8192; u32 substeps = 4;
                   f32 gravity = 9.81f; bool allow_sleep = true; };
struct BodyState { DVec3 position; Quat rotation; Vec3 velocity; Vec3 angular_velocity; };
class World {
    void init(const WorldDesc&);  void destroy();
    BodyId create_body(const BodyDesc&);  void destroy_body(BodyId);
    bool is_valid(BodyId) const;  BodyState state(BodyId) const;
    void set_velocity(BodyId, Vec3 linear, Vec3 angular);
    void step(JobSystem&);                    // dt = 1/60
    u64 state_hash() const;                   // position, rotation, velocity bits, in body number order
    const StepStats& stats() const;           // stage times, pairs, manifolds, colors, dropped, single-core time
};
Hull make_box(Vec3 half_extents);
}
```

In this task `step` only does velocity integration, pair search, contact and position integration; the stages still run with `parallel_for`.

- [x] `box_box_faces`: two boxes on top of each other, overlapping by 1 mm: 4 points, normal ±Y, depth 1 mm ± 0.01 mm.
- [x] `box_box_edges`: two crossed boxes: 1 point, edge normal. `box_box_separated`: 0 points at a 21 mm gap, points exist at a 19 mm gap.
- [x] `sat_matches_brute_force`: over 10,000 random box pairs, separation is the same within 1e-4 m as the slow version that tries all axes.
- [x] `tree_matches_brute_force`: 2,000 boxes, 100 steps of random motion, the pair set is the same as brute force.
- [x] `capacity_full_returns_invalid`, `bad_shape_checks` (child: zero half extent, NaN position, zero quaternion), `stale_id_is_invalid`.
- [x] `free_fall`: 2 seconds, at most 1 mm from the substepped formula. `far_from_origin`: the same fall at 100 km.

### Task 3: Solver, colors, stage distributor, S1 (second half of step 2)

**Files:** `stages.*`, `solver_prepare.cpp`, `solver_contact.h/.cpp`, `solver.cpp`, `contacts.*` (colors), `world.cpp`, `samples/physics/scenes.h/.cpp`, `bench/physics_bench.cpp`, `tests/physics/{stages,solver,stack,determinism}_tests.cpp`.

**Produces:**

```cpp
class StageRunner {  // a single job per core; the "Distribution" item in A
    void begin(u32 worker_count);
    u32 add(StageFunction function, void* context, u32 item_count, u32 items_per_part);
    void run(JobSystem&);
};
namespace samples::physics { void build_pyramids(World&, u32 pyramids, u32 base); }   // S1: 36, 10
template <class W> void solve_contacts(ContactBatch<W>*, SolverBody*, u32 begin, u32 end, bool use_bias);
```

- [x] `stages_run_each_part_once`: 10,000 random stage lists, including empty stages, 1, 2, 7, 32 workers. Also in `stress`.
- [x] `stage_overhead` measurement: 170 empty stages, 7 workers, below 50 µs (a measurement, not a test).
- [x] `friction_slope`: friction 0.5; less than 1 cm in 10 s at 25.5 degrees, 3.22 m ± 2% in 2 s at 35 degrees.
- [x] `box_stack_10` and `pyramid_55`: 30 s, the top at most 1 cm horizontally. `rest_gap`: -2 mm to +0.5 mm.
- [x] `heavy_on_light`: 1,500 kg on four 10 kg pieces, less than 2 cm penetration, settles in 2 s.
- [x] `momentum`: 200 bodies, 10 s, drift less than one in 10 thousand. `spinning_rod`: energy grows by at most 1%. `restitution`: from 1 m, with restitution 0.5, 22-27 cm (because the approach speed is taken from the start of the step, the hand calculation is 22.6 cm).
- [x] `exact_overlap_is_finite`, `destroy_in_stack_is_clean`.
- [x] `colors_are_disjoint`: in every step, no moving body appears twice in a color.
- [x] `wide_matches_ref`: S1, 120 steps, `f32x8` and `f32x8_ref` give the same hash. `same_hash_any_workers`: S1, 600 steps, 1, 2, 7, 32.
- [x] `physics_step` measurement: S1, 1, 4, 7, 8, 16 workers, the protocol in A, core mask and stage times in the JSON.
- [x] **Gate:** S1, 7 workers, average 0.40 ms or less. If it is exceeded, Task 4 is not started and the slowest stage is fixed. Measured: 0.17 ms (1 worker 0.86, 4 workers 0.26). In the same hour Box3D 0.32, 1.0 and 0.44 ms.

### Task 4: Physics scene in the viewer (step 3)

**Files:** `samples/viewer/physics_scene.*`, `scene.h`, `apps/viewer/main.cpp`, `shaders/box.*`, `tests/gpu/physics_scene_tests.cpp`.

`Scene::advance(u32 steps, f32 alpha)`: `alpha` is the position between the last two steps, [0, 1). `Scene::max_steps()`: crowd 4, physics 2. `World::previous_state(BodyId)` is added (`k-1` from the three copies).

- [x] `--scene physics`: S1, then a 500 kg box coming from the side at 60 m/s knocks the pyramids down. The title shows step time, moving bodies, contact count.
- [x] `interpolation_is_between_steps`, same image measure in both APIs, 0 `new` per frame. The `--capture` PNG is checked by eye.

### Task 5: Sphere, capsule, joint, ragdoll (step 4)

**Files:** `collide_round.*`, `solver_joint.h/.cpp`, `world.*`, `samples/physics/ragdoll.*`, their tests.

```cpp
struct JointId { u32 index = 0, generation = 0; };
struct SphericalDesc { BodyId a, b; Vec3 anchor_a, anchor_b; Quat frame_a, frame_b; f32 cone, twist, friction_torque; };
struct HingeDesc { BodyId a, b; Vec3 anchor_a, anchor_b; Quat frame_a, frame_b; f32 lower, upper, friction_torque; };
JointId World::create_joint(const SphericalDesc&);  JointId World::create_joint(const HingeDesc&);
void World::destroy_joint(JointId);
void samples::physics::spawn_ragdoll(World&, DVec3 position, Quat rotation, Vec3 velocity, BodyId (&out)[12]);
```

Two bodies connected by a joint do not collide. Solving is in groups of 8 per color and type.

- [x] `pendulum`: 2.01 s ± 1%, gap at most 2 mm. `joint_limits`: the cone and hinge limits are not exceeded by more than 3 degrees.
- [x] In all shape pairs (sphere, capsule, hull) depth and normal are within 1 mm of brute-force sampling.
- [x] `ragdoll_drop`: from 5 m, joint gap at most 4.2 cm at the moment of impact (speed x substep), 5 mm at rest. `destroy_jointed_body` also deletes the joint.
- [x] S3 (flat ground) enters the measurement and the sameness test. The time per part is compared with Box3D `rain`. Measured: 0.12 us per part with 7 workers (Box3D `rain` 0.30, the scenes are not the same).

### Task 6: Sleep and waking (step 5)

**Files:** `sleep.*`, `contacts.*`, `tree.*`, their tests. `void World::wake(BodyId)`, `bool World::is_awake(BodyId) const`, `u32 World::awake_count() const`.

- [x] `stack_sleeps`: sleeps within 5 s, the bits are the same 600 steps later. `island_sleeps_together`.
- [x] What wakes: touching, setting velocity, deleting the support. While a kinematic body moves, what is on top of it does not sleep.
- [x] `wake_when_full`: if 4,096 are in use the group behaves as static, and wakes when room opens. `debris_rule`: loose threshold when 2,000 is exceeded.
- [x] `sleeping_is_free`: solver time difference below 5% between 0 and 20,000 sleeping (measurement).
- [x] **Gate:** S5 without static shapes, 7 workers, 0.06 ms. Measured: 0.005 ms. 1,980 boxes waking in the same step 0.17 ms.

### Task 7: Tiles, terrain, rubble hulls, triangle meshes (first half of step 6)

**Files:** `cook/{hull,mesh,tile}_cook.*`, `tiles.*`, `collide_mesh.*`, `collide_hull.*` (general hull), their tests.

```cpp
// Memory comes from the caller's arena. Null if it is not enough or the input is bad.
const Hull* cook_hull(Arena&, const Vec3* points, u32 count);              // at most 32 vertices
const TriangleMesh* cook_mesh(Arena&, const Vec3* vertices, u32 vertex_count, const u32* indices, u32 triangle_count);
const Tile* cook_tile(Arena&, const TileDesc&);                            // 259 x 259 heights, static pieces
bool World::set_tile(i32 x, i32 z, const Tile* tile);                      // null: remove; applied at the start of the next step
f32 World::terrain_height(f64 x, f64 z) const;
```

- [x] `hull_cook_contains_points`: 1,000 random point sets, every point inside (1 mm), Euler number 2, mass and inertia within 1% of sampling.
- [x] `flat_mesh_slide`: frictionless, 10 m/s, vertical speed at most 0.05 m/s, speed loss at most 1%; also when crossing a tile boundary.
- [x] `tile_edges_match`, `missing_tile_suspends_body`, `tile_swap_keeps_far_bodies`, `terrain_hole`.
- [x] `world_size_is_free`: step difference below 5% between 1,000 and 1,000,000 static pieces (measurement).
- [x] S3 on terrain, S4 and all of S5 enter the measurement. **Gate:** S5 0.06 ms. Measured, 7 workers: S5 0.011 ms, S3 on terrain 0.26 ms, S4 on terrain 0.41 ms.

### Task 8: Fast bodies and queries (second half of step 6)

**Files:** `sweep.*`, `query.*`, `world.cpp`, their tests.

```cpp
struct Ray { DVec3 origin; Vec3 direction; f32 max_distance; u32 mask; };
struct Hit { BodyId body; DVec3 position; Vec3 normal; f32 distance; u8 material; bool hit; };
void World::raycast(const Ray*, Hit*, u32 count) const;
void World::sweep(const SweepQuery*, Hit*, u32 count) const;       // sphere, capsule, hull
u32 World::overlap(const OverlapQuery&, BodyId* out, u32 capacity) const;   // returns: total found
```

- [x] `no_tunneling`: 10-200 m/s, 10,000 shots, box wall, triangle wall and terrain, zero passes.
- [x] `below_terrain_is_lifted`. In a ragdoll only the pelvis, chest and head are swept.
- [x] `queries_match_brute_force`: 10,000 random rays and sweeps, distance within 1 mm. The same result from 32 threads at the same time.
- [x] Time per ray measurement. Measured, single core: ray 0.39-0.60 us, sweep 1.5 us.

### Task 9: Records, requests, ECS bridge (step 7)

**Files:** `events.*`, `requests.*`, `physics_ecs/bridge.*`, `samples/viewer/physics_scene.*`, their tests.

```cpp
struct ImpactEvent;  struct FrictionEvent;                         // 64 bytes, the fields in A
struct StepEvents { DVec3 origin; const ImpactEvent* impacts; u32 impact_count; const FrictionEvent* frictions;
                    u32 friction_count; u32 dropped_impacts; u32 dropped_frictions; };
const StepEvents& World::events() const;
class RequestWriter { void force(BodyId, Vec3); void impulse_at(BodyId, Vec3 impulse, DVec3 point);
                      void set_velocity(BodyId, Vec3, Vec3); void wake(BodyId); void move(BodyId, DVec3, Quat); };
RequestWriter World::requests(u32 stream, u64 key);                 // the chunk key in the ECS commands
class physics_ecs::Bridge { void init(ecs::World&, World&); void before_step(JobSystem&); void after_step(JobSystem&); };
```

- [x] `impact_values`: a 10 kg sphere hits the ground at 5 m/s: impulse 50 N·s ± 2%, approach speed 5 m/s ± 2%, place within 1 cm.
- [x] `event_overflow_keeps_strongest`, `events_same_any_workers`, `requests_same_any_workers`, `request_overflow_checks` (child).
- [x] `bridge_pose_is_exact`, `dead_entity_removes_body`, `body_desc_creates_in_row_order`.
- [x] In the viewer, colliding boxes flash. Measured, 7 workers: the bridge 0.004 ms with 2,000 moving and 20,000 sleeping, records 0.03-0.05 ms in a dense scene.

### Task 10: Chaos comparison (step 8)

**Files:** `samples/physics/scene_file.*`, `bench/unreal/Source/*`, `bench/unreal/run.ps1`, `bench/physics_judge/`, the S2 scene, `docs/physics-comparison.md` (the manager writes the result).

A shared binary scene file, an output that writes the positions of every step, and a referee program that reads both. The settings, limits and decision rule are in the "Chaos" section of A.

- [x] `scene_file_round_trip`. `judge_finds_known_errors`: catches three recordings that deliberately penetrate 20 mm, drift 5 cm and have a joint open by 4 cm.
- [x] All settings of both engines are measured in S1-S4, the table is written and shown to Fatih. Part 2 starts with Fatih's approval.

### After every task (managing session)

- [ ] `tools/build.ps1 -Preset release -Test`, then `debug`, `asan`, `stress`, `arm64` (build only).
- [ ] If there is an error, a fix job together with its output. Once it passes, measurement and commit.
- [ ] After Task 3, 6 and 9 a new CLI job does an independent review and suggests broken versions that the tests should catch.
