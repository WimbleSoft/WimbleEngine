# Physics Efficiency Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A physics step that reaches the goals in the spec: S1 0.12, S2 0.90 (passing), S3 0.18, S4 0.28 ms on 7 cores with 14 threads.

**Architecture:** First a yardstick with five starts, then changes to the solver that keep every bit, then the ones that change results. The job system learns core groups and a physics world is bound to one of them. Contact search and the drum come last, because their gain depends on the earlier steps.

**Tech Stack:** C++20, AVX2, MSVC 14.52, CMake and Ninja through `tools/build.ps1`, Python for measuring.

**Spec:** `docs/superpowers/specs/2027-01-01-physics-efficiency-design.md`, sections 0-5. Fatih approved it on 1 January 2027. Section 6 gets its own design.

## Global Constraints

- C++20, no exceptions, RTTI, standard containers or heap in engine code. `/W4 /WX`.
- All five presets build (`debug`, `release`, `asan`, `stress`, `arm64`), all tests pass after every task.
- Results are bit for bit the same for every worker count and for `f32x8` and `f32x8_ref`.
- No code from Box3D, PhysX or Unreal. Nothing new is downloaded.
- A change whose purpose is speed is not kept if it gains less than 1% in every scene or slows a scene down by more than 1%. Measured against the step before it, the two programs taking turns, at least 10 turns, mask `0x3FFF`, 7 and 14 threads.
- A dropped change is not committed; its numbers go into `docs/physics-efficiency-results.md`.
- Everything in the repository is in English. Commits stay local until Fatih says to send them.

## Review Focus

1. A processor with one core group, or `pin_workers = false`: physics runs on all workers as today. (Task 6, `bound_jobs_without_pinning`)
2. Fewer workers than core groups, or a group without a worker: the world falls back to a group that has workers. (Task 7, `world_falls_back_to_a_group_with_workers`)
3. `step` called from a worker outside the physics group: it finishes and gives the same bits. (Task 7, `step_from_another_group`)
4. A long unbound job occupying a physics worker when the step starts: the others take its parts and the step finishes. (Task 7, `step_finishes_with_a_busy_worker`)
5. A body added, removed or woken between steps, with the warm start per body: no impulse of another body is applied. (Task 5, `reused_body_slot_starts_without_impulse`)

---

### Task 1: Loops without calls

**Files:** Modify `engine/wimble/core/config.h`, `engine/wimble/physics/solver_contact.cpp`, `solver_joint.cpp`; create `docs/physics-efficiency-results.md`, `bench/rivals/compare.py`.

**Interfaces:** Produces the macro `WIMBLE_FLATTEN` (`[[msvc::flatten]]` on MSVC, `[[gnu::flatten]]` elsewhere), and `compare.py <old.exe> <new.exe> [--turns 10] [--threads 7,14] [--scenes S1,S2,S3,S4]`, which prints median ms of both and the change per scene.

- [ ] Write `compare.py` on top of `sweep.run`. Run it with the same program twice: every difference stays below 1%, otherwise raise the turns.
- [ ] Record `World::state_hash` of the four scenes before the change.
- [ ] Put `WIMBLE_FLATTEN` on `solve_batches`, `warm_start_contacts`, `prepare_joints`, `warm_start_joints`, `solve_joints`. Try it on `apply_restitution`, `prepare_contacts` and the three functions of `solver_body.cpp` too, and keep each only by the 1% rule.
- [ ] The hashes are equal; `tools/build.ps1 -Preset <each> -Test` passes; `compare.py` shows about S1 25%, S3 17%, S4 13%, S2 4%.
- [ ] Commit.

### Task 2: Five starts

**Files:** Modify the scene writer (`samples/physics/scene_file.*` and its caller), `bench/rivals/sweep.py`, `bench/unreal/run_physics.ps1`; test `tests/physics/scene_file_tests.cpp`.

**Interfaces:** Produces `make_scene(name, variation)`, `variation` 0-4, files `S1.scene` (variation 0) and `S1-1.scene` to `S1-4.scene`, and `sweep.py --starts 5`.

- [ ] Tests: `variation_zero_is_the_old_file` (bytes equal), `variations_move_dynamic_bodies_at_most_a_tenth_of_a_millimeter` (every axis `<= 0.0001`, static and kinematic bodies unmoved), `ragdoll_parts_move_together` (one offset per ragdoll), `variation_is_repeatable`.
- [ ] Implement with `samples/crowd/random.h` and a fixed seed per variation.
- [ ] `sweep.py --starts 5` prints the worst value of each judge measure and passes only if all five pass. Record our values for 4 and 8 substeps.
- [ ] Commit.

### Task 3: One pose per substep

**Files:** Modify `solver_contact.cpp`, `solver_body.cpp`, `solver_body.h`.

- [ ] `find_drift` computes the same rotation for every contact of a body. Store what it needs once per body in `integrate_positions`, in a form that gives the same bits; if no such form is faster, drop the task.
- [ ] Hashes equal, tests, `compare.py`, keep or drop, commit.

### Task 4: Even division of stages

**Files:** Modify `solver.cpp` (`batches_per_part`, `body_groups_per_part`, `single_part_batches`), `stages.cpp`; test `tests/physics/stages_tests.cpp`.

- [ ] Test `parts_differ_by_at_most_one_item`: for 1-64 workers and 1-200 items the shares of two workers differ by at most one group of eight.
- [ ] Implement by letting a stage be divided by worker count instead of a fixed part size. Hashes equal, `compare.py`, keep or drop, commit.

### Task 5: Warm start per body, joint gap, two substeps

**Files:** Modify `solver_contact.*`, `solver_joint.*`, `solver_body.*`, `solver.cpp`, `tuning.h`; tests `solver_tests.cpp`, `joint_tests.cpp`.

- [ ] Joint gap first: try joint stiffness, damping and a second joint pass in the last substep. Goal: at most 24 mm in all five starts for at most 3% of S3. If not reached, write the numbers down; later changes then need S3 to pass all five.
- [ ] Warm start: each body keeps the sum of the impulses that act on it, and a substep begins with one addition. Tests `warm_start_per_body_matches_per_contact` (one substep, velocities within 1e-5 relative) and `reused_body_slot_starts_without_impulse`.
- [ ] All five starts of the scenes that pass today still pass, `compare.py`, keep or drop, commit.
- [ ] Two substeps: log the friction anchors of one S1 pyramid, find what drifts, try one fix. S1 passes five starts with 2 substeps, or the finding is written down. The default stays 4.

### Task 6: A job system that knows core groups

**Files:** Modify `engine/wimble/jobs/job_system.*`, `worker_placement.*`, `docs/stage-1.md`; tests `tests/jobs/job_system_tests.cpp`.

**Interfaces:** Produces
- `u32 JobSystem::group_count() const`, `u32 JobSystem::worker_group(u32 worker) const`, `u64 JobSystem::group_workers(u32 group) const` (bits), `u64 JobSystem::group_l3_bytes(u32 group) const`.
- `template <class F> void submit_bound(u32 group, JobCounter* counter, const F& function)`: run only by workers of `group`. Callable from any worker. `WIMBLE_CHECK` if the group has no worker.

- [ ] Rewrite the placement tests: on 8+8 cores, 9 workers give 8+1, 16 give 8+8, 20 give 12+8 (one per physical core first, group by group, then the second threads).
- [ ] Tests: `bound_jobs_run_only_in_their_group`, `bound_jobs_wake_a_sleeping_group`, `bound_jobs_without_pinning` (one group, all workers), `shutdown_finishes_bound_jobs`. All of them in `stress` too.
- [ ] Implement with one queue per group next to the workers' own queues; the sleep protocol stays as it is, the waker only considers sleepers of the group.
- [ ] `wimble_bench` shows no job benchmark more than 1% slower. Commit.

### Task 7: A world in one group

**Files:** Modify `stages.*`, `world.*`, `types.h`, `engine/wimble/core/platform*` if the caller's wait needs it; tests `stages_tests.cpp`, `determinism_tests.cpp`; bench `samples/crowd` runner.

**Interfaces:** Produces `u32 WorldDesc::core_group = any_core_group` (`any_core_group = 0xFFFFFFFF`, the group with the largest L3 that has workers), `void StageRunner::run(JobSystem&, u32 group)`.

- [ ] Tests from Review Focus 2-4, and `every_group_gives_the_same_bits`.
- [ ] Record when each worker arrives at the first stage at 60 steps per second. If waking causes the extra 0.14 ms, wake the group in a chain at the start; otherwise write down what does.
- [ ] Measure: whole computer against one group (never slower), 4 cores against 7 (at most 1.75 times), and physics with 100,000 crowd agents in the other group (at most 10% longer). Commit.

### Task 8: Contact search

**Files:** Modify `collide_hull.cpp`, `hull.*`, `contacts.*`, `events.cpp`, `collide_mesh.cpp`, `tuning.h`; tests next to each.

- [ ] One commit per row of the table in spec section 3, in its order. For the edge skip, count first how many edge pairs it would remove in S2 and S4; test `skipped_edge_pairs_never_hold_the_axis` with 100,000 random hull pairs against the full search.
- [ ] Each: tests, five starts, `compare.py`, keep or drop.

### Task 9: The drum

**Files:** Modify `types.h`, `world.*`, `solver.cpp`, `contacts.*`; tests `contact_tests.cpp`, `determinism_tests.cpp`.

**Interfaces:** Produces `u32 WorldDesc::contact_passes = 1` (1 or 2, otherwise `WIMBLE_CHECK`).

- [ ] The full second search first, five starts. Then only for bodies whose velocity changed by more than they can travel within the margin, and their neighbors.
- [ ] S2 passes all five; S1, S3, S4 at most 2% slower with 2. Then the default becomes 2, otherwise it stays 1. Commit.

### Task 10: The comparison again

**Files:** Modify `bench/unreal/run_physics.ps1`, `docs/physics-comparison.md`, `docs/physics-efficiency-results.md`, `CLAUDE.md`.

- [ ] Chaos: 14 threads, each of the 5.9 speed switches alone, then the useful ones together.
- [ ] All engines, five starts, 7 and 14 threads, back to back and at 60 steps per second. Rewrite the comparison, compare with the goals, report to Fatih.
