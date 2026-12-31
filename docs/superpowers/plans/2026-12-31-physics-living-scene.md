# Physics, part 2 (living scene): implementation plan

> **Status: draft, 31 December 2026. Waiting for Fatih's approval.** Each task is a CLI job sent through the `.claude-runner` queue. Building, testing and measuring happen in the managing session.

**Goal:** On hilly terrain, 1,000 near NPCs, 30 vehicles and, with an explosion, 2,000 moving bodies, at the same time and within the time limits.

**Sources:** `docs/superpowers/specs/2026-12-28-physics-engine-design.md` (T), `docs/physics-details.md` (A). The plan does not repeat constants. In a conflict the order is: A, plan, T.

## What Fatih will decide

1. **Should part 2 start with this scope?** Recommendation: yes. Water, realistic vehicles, muscled humans and destruction stay out, as in the design.
2. **Should we wait for 28 January to start?** About $0.3 is left under the 31-day $200 limit, and on 27-28 January about $168 frees up. Recommendation: yes. If Console shows that the new period's credit has arrived, you can raise the limit and start earlier.
3. **If the drum experiment does not get down to 30 mm, or increases the time by much more than 10%, should the gap stay as a known limit?** Recommendation: yes. 99% of the contacts are within the limit, and there is no drum in the target scene.

## Cost (estimate)

From the job records of part 1: large writing jobs were mostly $5-9, fixes $0.2-7.5, reviews $1.5-4.1. Part 1 cost $146 in total; the estimate in the design was $40-60.

| Task | Writing | Depends on |
|---|---|---|
| 11. Long body and rolling resistance | $3-6 | - |
| 12. NPC walking, static world | $7-9 | - |
| 13. NPCs and bodies | $6-9 | 12 |
| 14. Switching to ragdoll and getting up | $4-7 | 13 |
| 15. Near and far NPCs, crowd on the hills | $5-8 | 13 |
| 16. Test vehicle | $4-7 | 11, 13 |
| 17. Target scene and explosion | $4-7 | 14, 15, 16 |
| 18. Living scene in the viewer | $4-7 | 17 |
| 19. Speeding up, 0-5 rounds | $0-25 | 17 |
| 20. Dedicated core experiment | $3-6 | 17, and 19 if it exists |
| 21. Drum: experiment, code if it passes | $0.3-10 | 11 |
| Fix rounds | $10-30 | |
| Two reviews (after 13 and 17) | $6-10 | |
| **Total** | **about $55-140** | |

The $25-45 estimate in the design is no longer valid. The `maxBudgetUsd` value of the jobs is at most 10.

## General constraints

- The general constraints in the part 1 plan apply unchanged: no heap, `physics/` does not know the ECS, no floating-point summation across workers.
- Every new piece of state goes into `state_hash()`. Every new feature gives the same hash with 1, 2, 7 and 32 workers, and does 0 heap and 0 commit in 300 steps after warm-up.
- The hash of S1-S5, which do not use the new feature, stays bit for bit the same except for the box change of Task 11, and their times grow by at most 2%.
- New memory fits in the 64 MB of the `physics` tag.
- The acceptance measurement is made with 7 workers and 60 steps per second. The back-to-back measurement is also written down.

## Inputs to watch for

1. A body spawned on top of or inside an NPC: the result stays finite, the NPC is not launched faster than 50 m/s (Task 13).
2. An NPC or vehicle on a tile that is not loaded: it waits in place and continues when the tile arrives (Task 12, 16).
3. An NPC does not get up into an occupied place, it stays a ragdoll until space opens (Task 14).
4. The ray starts inside the vehicle's own body. `Ray` has no exclusion, so the vehicle must skip its own body internally (Task 16).
5. If the explosion gives a light body a very large velocity, the solver holds it at 400 m/s, the search box does not, and the pair count swells. The scene's impulse is chosen accordingly (Task 17).

---

### Task 11: Long spinning body and rolling resistance

**Purpose:** Close two small gaps in the core. Box growth currently looks only at linear velocity: the tip of a 2 m rod spinning at 20 rad/s moves 33 cm per step, while the margin is at most 10 cm.

**Files:** `world.cpp` (`grow_box`, `step_ahead`, `stays_inside`), `types.h`, `material.h`, `solver_contact.*`, `solver_prepare.cpp`, `contact_tests.cpp`, `solver_tests.cpp`, `material_tests.cpp`.

**Produces:** `Material::rolling_resistance` (`f32`, default 0).

- The rotation's share is added to the box, but the box does not exceed the sphere that covers every pose of the body. A centered sphere therefore never grows.
- The resistance is a torque against rotation in sphere and capsule contacts, limited to `coefficient * radius * normal impulse`. Of the two materials, the larger value applies.
- Because `Manifold` is full at 192 bytes, the impulse of the resistance is not stored between steps. A group with no lane that has resistance skips this calculation.

**Tests:**
- [ ] `spinning_rod_finds_its_pair_in_time`: 2 m rod, 20 rad/s, a box next to it. The pair is created before they touch, penetration at most 1 cm.
- [ ] `rolling_ball_stops`: coefficient 0.05, 2 m/s. It slows at 0.35 m/s² and stops at 5.7 m (both ±5%).
- [ ] `rolling_resistance_holds_on_slope`: the same ball stays still at 2 degrees and goes down at 0.14 m/s² at 4 degrees (±10%).
- [ ] `zero_rolling_resistance_changes_nothing`: with coefficient 0 the hash is the same as before the field was added.
- [ ] Measurement: S1-S4 slow down by at most 2%.

### Task 12: NPC walking, static world (design step 9)

**Purpose:** 1,000 capsules walking together on terrain, on steps and along walls.

**Files:** `physics/walkers.h/.cpp` (new), `world.*`, `stages.h`, `samples/physics/town.h/.cpp` (new), `bench/physics_bench.cpp`, `tests/physics/walker_tests.cpp` (new).

**Produces:**

```cpp
struct WalkerId { u32 index = 0, generation = 0; };
struct WalkerDesc { DVec3 position; Vec3 velocity; u64 user = 0; };   // position is the sole of the feet
struct WalkerState { DVec3 position; Vec3 velocity; Vec3 ground_normal; bool on_ground; };
u32 WorldDesc::max_walkers = 0;                                       // at most 1,024
WalkerId World::create_walker(const WalkerDesc&);                     // invalid if there is no room
void World::destroy_walker(WalkerId);
bool World::is_valid(WalkerId) const;
WalkerState World::state(WalkerId) const;  WalkerState World::previous_state(WalkerId) const;
void World::set_wanted_velocity(WalkerId, Vec3);                      // between steps; for different NPCs at the same time
u64 StepStats::walkers_ns;
const Tile* samples::physics::cook_town(Arena&);                      // wall, stairs, ramp, slope
void samples::physics::build_town(World&, u32 walkers);
```

- The stages run after the tree is refreshed and before the pair search.
- Ground rays are not cast with `World::raycast`, they are computed against the list collected in the sweep. The budget is about 2 us per NPC with 7 workers; a single world ray was measured at 0.39-0.60 us.
- `StageRunner::max_phases` is 16 today and 15 phases are used: the limit is raised.

**Tests:**
- [ ] `walker_slopes_and_steps`: climbs 40 degrees and 30 cm; does not climb 50 degrees and 40 cm, slides at 50 degrees.
- [ ] `walker_stops_at_wall`: at 1.5 and 5 m/s, in a corner too, enters by at most 2 cm.
- [ ] `walker_free_fall`: 2 seconds, at most 1 cm from the formula. `walker_stays_on_ground_downhill`: never leaves the ground going down 20 degrees.
- [ ] `walker_crosses_tile_edge`, `walker_waits_for_missing_tile`, `walker_capacity_and_stale_id`.
- [ ] `walkers_same_hash_any_workers`: 1,000 NPCs, 600 steps.
- [ ] **Gate:** 1,000 NPCs in the town, 7 workers, average 0.29 ms. If it is exceeded, the measure in the design is tried first: the sweep result is used for several steps, and those outside the nearest 300 are computed 30 times per second.

### Task 13: NPCs and bodies (rest of step 9, pushing from step 10)

**Purpose:** The NPC pushes objects, vehicles and rubble throw the NPC, moving ground carries it.

**Files:** `walkers.*`, `world.*`, `body.h`, `contacts.*`, `query.cpp`, `walker_tests.cpp`.

**Produces:** `BodyId World::body_of(WalkerId) const`. This body is always in the moving tree, and queries find it. It enters the solver only while there is an awake body next to it, and it does not wake a sleeping one.

**Tests:**
- [ ] `walker_pushes_with_300_newtons`: with friction 0.6 a 40 kg box slides, a 60 kg box stays in place and does not wake if asleep.
- [ ] `car_hits_walker`: a 1,500 kg box hits at 10 m/s, slows by 3-7%, and the NPC is thrown in the direction it was going.
- [ ] `walker_rides_platform`: at most 2 cm of drift in 10 seconds on an elevator and a rotating bridge.
- [ ] `walkers_separate`: two NPCs spawned on top of each other separate by at most 2 cm per step, the result is finite.
- [ ] `walker_does_not_keep_bodies_awake`, `ray_hits_walker`, `body_inside_walker_is_finite`.
- [ ] Sameness test together with 200 boxes. Measurement: the scene of Task 12, with 200 awake boxes, NPC time 0.29 ms.
- [ ] Then the **1st review** (Task 11-13) and broken version suggestions.

### Task 14: Switching to ragdoll and getting up (step 10)

**Purpose:** An NPC that takes a hard hit turns into a body, and walks again once it has come to rest.

**Files:** `walkers.*`, `events.h`, `samples/physics/ragdoll.*`, `samples/physics/ragdoll_pool.h/.cpp` (new), their tests.

**Produces:**

```cpp
enum class WalkerChange : u8 { staggered, fell, landed, rose };
struct WalkerEvent { WalkerId walker; u64 user; WalkerChange change; Vec3 velocity; };
// To StepEvents: const WalkerEvent* walkers; u32 walker_count;
class RagdollPool { void init(World&); void update(); u32 active_count() const; };   // between steps, from a single thread
```

The hit accumulation and the limit of 25 per step are in the engine. The pool that builds the body, keeps the limit of 100 ragdolls and gets them up is in the sample, because the human body is game data.

**Tests:**
- [ ] `hit_walker_becomes_ragdoll`: in at most 4 steps after a 10 m/s vehicle hit, with the NPC's velocity preserved within ±5%.
- [ ] `weak_hit_only_staggers`: does not fall at a velocity difference of 2 m/s. `hard_landing_falls`: falls above 7 m/s.
- [ ] `ragdoll_limits`: 60 hits in the same step are converted as 25, 25 and 10. When 100 are in use, the place of the farthest one at rest is used; if none is at rest, the NPC tumbles as a single capsule.
- [ ] `ragdoll_rises`: one that has been at rest for 1 second and is at least 2 seconds old gets up. `blocked_ragdoll_stays_down`.
- [ ] Sameness test. Measurement: in the step with 25 conversions, the single-core work totals at most 0.20 ms, including the pool's time.

### Task 15: Near and far NPCs, 100,000 people on the hills (step 10)

**Purpose:** The crowd walks on the hills, and only those that need it get full physics.

**Files:** `samples/living/crowd.h/.cpp` (new), `physics_ecs/bridge.*`, `bench/`, their tests. `samples/crowd` and its hash do not change, only its `Grid` is used.

**Produces:**

```cpp
struct WalkerRef { u32 index = 0, generation = 0; };      // physics_ecs; generation 0: far
struct DangerZone { DVec3 center; f32 radius; };          // vehicle or explosion
class LivingCrowd { void init(JobSystem&, World& physics); void spawn(u32 agents);
                    void before_step(DVec3 player, const DangerZone*, u32 count); void after_step();
                    u32 near_count() const; };
```

The bridge writes the `Pose` of a near NPC, the crowd writes that of a far one: its height comes from `terrain_height`.

**Tests:**
- [ ] `near_set_is_bounded`: in a sparse crowd and in one with one person per two square meters, at most 1,000 near, at most 70 m.
- [ ] `near_set_does_not_flicker`: an NPC standing at the boundary does not stop being near before 1 second.
- [ ] `danger_zone_makes_near`: the 6 m around a vehicle 500 m away from the player becomes near, at most 300 places.
- [ ] `near_far_switch_is_smooth`: at the switch the horizontal jump is 0, the vertical one at most 5 cm.
- [ ] Sameness test with 100,000 people.
- [ ] **Gate:** sweep, walking and selection together 0.29 ms. The time of the far crowd is written separately, with 4 and 7 workers.

### Task 16: Test vehicle (step 11)

**Purpose:** A car that drives over rubble and hits people.

**Files:** `physics/vehicle.h/.cpp` (new), `world.*`, `samples/physics/car.h/.cpp` (new), `tests/physics/vehicle_tests.cpp` (new).

**Produces:**

```cpp
struct VehicleId { u32 index = 0, generation = 0; };
struct WheelDesc { Vec3 anchor; f32 radius; bool steers; bool drives; };
struct VehicleDesc { BodyId body; WheelDesc wheels[4]; };     // spring, damping and forces are the constants in A
struct VehicleControls { f32 drive; f32 brake; f32 steer; };  // -1..1, 0..1, radians
u32 WorldDesc::max_vehicles = 0;
VehicleId World::create_vehicle(const VehicleDesc&);  void World::destroy_vehicle(VehicleId);
void World::set_controls(VehicleId, const VehicleControls&);
```

The wheel rays skip the vehicle's own body and NPC bodies. The wheel's rolling resistance is constant (0.015) and is added to the ray force; it does not use the contact torque of Task 11. A vehicle whose body is deleted is deleted too.

**Tests:**
- [ ] `car_rests_on_springs`: the spring compresses 11.0 cm ± 5%, settles in 3 seconds. `parked_car_sleeps`.
- [ ] `car_accelerates_and_brakes`: accelerates at 4.0 m/s² ± 5%, stops from 20 m/s in 25 m (±10%).
- [ ] `car_coasts`: slows by 1.5 m/s in 10 seconds with no drive (±10%).
- [ ] `car_holds_on_slope`: with the brake on, slides at most 1 cm in 10 seconds at 20 degrees.
- [ ] `car_over_rubble`: drives over 20 stones at 5 m/s, does not roll over, no stone exceeds 10 m/s.
- [ ] `car_waits_for_missing_tile`, sameness test. Measurement: 30 vehicles, 7 workers, at most 0.05 ms (a limit set from an estimate).

### Task 17: Target scene and explosion (step 12)

**Purpose:** All of S6, with the time limits in the design.

**Files:** `samples/living/scene.h/.cpp` (new), `bench/physics_bench.cpp`, their tests.

**Produces:**

```cpp
class LivingScene { void init(JobSystem&); void step(); World& physics(); u64 state_hash() const; };
void explode(World&, DVec3 center, f32 radius, f32 impulse);   // with the existing request queue
```

The layout, phases and measurement protocol are in the "Scenes and measurement" section of A. The explosion does not go into the engine, it is a function of the sample.

**Tests:**
- [ ] `living_scene_counts`: after the explosion 2,000 ± 50 moving bodies, 50 NPCs are ragdolls within two steps, dropped pairs and surfaces 0.
- [ ] `living_scene_same_hash_any_workers`: 960 steps. `living_scene_settles`: at step 960 at least 90% of the rubble is asleep.
- [ ] No body is below the terrain, all velocities are finite, 0 heap.
- [ ] **Gate, 7 workers:** average of the explosion phase 0.58 ms, slowest 1% 1.15 ms, worst step 2.3 ms, NPCs 0.29 ms. Bytes touched and the results with 1, 4, 8 and 16 workers are also written down.
- [ ] Then the **2nd review** (Task 14-17).

### Task 18: Living scene in the viewer

**Purpose:** The picture asked for at the end of the design, with the physics time on screen.

**Files:** `samples/viewer/living_scene.h/.cpp` (new), `apps/viewer/main.cpp`, `shaders/`, `tests/gpu/`.

**Produces:** `--scene living`. Terrain, rubble bodies, capsules, vehicles and the crowd are drawn. The title shows the physics and NPC time and the number of moving bodies and near NPCs.

**Tests:**
- [ ] The drawn height of the terrain matches `terrain_height` within 1 mm. In the drawing the NPC's foot is at most 5 cm away from the ground.
- [ ] Same image measure in both APIs, 0 `new` per frame.
- [ ] PNGs of the calm, explosion and settling moments are checked by eye.

### Task 19: Speeding up (conditional)

**Purpose:** Close the gate of Task 17 that was exceeded. Skipped if the gates were passed.

Each round gives one part to one job: the slowest phase, the measurement table, the constants to try and the acceptance limit are written in it. At most five rounds. Then the order in the design is applied: far ragdolls go down to fewer parts, then the console limit is reduced to 1,500 bodies.

- [ ] In every round all tests pass, S1-S5 slow down by at most 2%, and the gain is measured again with the same command.

### Task 20: Dedicated core experiment (step 13)

**Purpose:** Compare the "everyone first" layout with the "physics on its own four cores" layout over the whole frame.

**Files:** `jobs/job_system.*`, `jobs/worker_placement.*`, `samples/living/split_runner.h/.cpp` (new), `bench/`, `tests/jobs/`.

**Produces:** `u64 JobSystemDesc::core_mask = 0` (0: today's placement).

The two systems meet at the frame boundary: the bridge reads and writes, NPC requests are given, records are consumed, the next step starts. While the step runs, the main system only reads `Pose` in the ECS and does not touch `World`. The price is one frame of extra latency, and it is written in the result.

**Tests:**
- [ ] `core_mask_is_respected`, `two_job_systems_do_not_overlap`.
- [ ] `split_layout_same_hash`: the physics hash is the same in both layouts.
- [ ] Measurement: 100,000 people, S6 and drawing together; 7 and 8 cores; the frame's average, slowest 1% and worst. The layout that shortens the whole frame stays; if the difference is below 3%, today's layout stays.

### Task 21: Deep penetration in the drum (conditional)

**Purpose:** Bring the maximum penetration in S2 from 60 mm to below 30 mm.

**21a, experiment ($0.3-1, temporary branch):** S2 runs with a step of 1/120 second and 2 substeps. The solver's substep stays the same, contacts are searched twice as often. 1/240 with 1 substep is also measured. This shows, before the real code is written, where the penetration will land and roughly the upper bound of the time.

- [ ] **Gate:** maximum penetration 30 mm or less at 1/120. If not, 21b is not written and the answer to question 3 is applied.

**21a done (31 December, in a temporary copy, 7 cores, back to back, a single measurement run):**

| Searches x substeps per frame | S2 ms | S2 99% / maximum mm | S1 ms | S3 ms | S4 ms |
|---|---|---|---|---|---|
| 1 x 4 (current) | 1.15 | 9.0 / 60 | 0.17 | 0.27 | 0.47 |
| 2 x 2 | 1.52 | 7.7 / 40 | 0.22 | 0.37 | 0.62 |
| **2 x 4** | 1.57 | 4.6 / 27 | 0.42 | 0.53 | 0.78 |
| 4 x 1 | 2.12 | 7.4 / 60 | 0.36 | 0.52 | 0.92 |
| 4 x 2 | 2.28 | 4.3 / 26 | 0.51 | 0.76 | 1.08 |

2 x 4 passes the limit in all four scenes. The margin is narrow: with 2 x 3, 5, 6, 7 and 8 the S2 maximum is 32, 35, 27, 24 and 28 mm. Increasing only the substeps is not enough (1 x 8: 44-67 mm). The gate was passed. The 10% time limit of 21b cannot be reached this way (36%); making it cheaper depends on repeating the search only for fast bodies. It should be a setting turned on per scene, off by default.

**21b, code ($5-9):** In the middle of the substeps, the contact, color and prepare phases run once more with the current pose. The pair search is not repeated.

**Files:** `world.*`, `contacts.*`, `solver.cpp`, `solver_prepare.cpp`, `events.cpp`. **Produces:** `u32 WorldDesc::contact_passes = 1` (1 or 2).

- [ ] `deflected_body_does_not_sink_into_its_neighbor`: a 10 m/s sphere is deflected into the box next to it, penetration at most 15 mm.
- [ ] The impulse in the collision record is the sum of the two passes. With `contact_passes` 1 the hash does not change. The sameness test also passes with 2.
- [ ] Measurement: S2 passes the referee (99% 10 mm, maximum 30 mm) and slows down by at most 10%. S1, S3 and S4 are also measured with 2, but the default stays 1.

### After every task (managing session)

- [ ] `tools/build.ps1 -Preset release -Test`, then `debug`, `asan`, `stress`, `arm64` (build only).
- [ ] If there is an error, a fix job with its output. Once it passes: measurement, writing the real cost into this table, and commit.
- [ ] Changed constants are written to `docs/physics-details.md` with the reason.

## Accepted risks

1. **The margin in the body time is narrow.** From the S3 and S4 measurements at 60 steps per second, 1,200 ragdoll parts and 770 pieces of rubble come to about 0.51 ms (estimate); the limit is 0.58 ms. Vehicles, NPC bodies and the bridge may not fit in the remaining margin.
2. **The NPC time has never been measured.** There is about 2 us per NPC, and it may be exceeded in a crowded town. That is why the gate is in the first NPC task.
3. **Worst step.** Waking, building 25 ragdolls and new colors can fall in the same step, and part of this work is on a single core.
4. **The drum may not be solved.** The previous two jobs gave no result, and there is also a calculation saying that one search in the middle of the step will not be enough.
5. **The cost may overrun again.** Part 1 cost 2.4-3.7 times its estimate, and the upper bound here is not certain either.
