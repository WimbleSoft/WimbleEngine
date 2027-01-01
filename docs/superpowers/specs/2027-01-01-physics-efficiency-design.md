# Physics efficiency: processor first, then debris on the graphics card

Design, 1 January 2027. Builds on `2026-12-28-physics-engine-design.md` (part 1, merged). Approved by Fatih on 1 January 2027.

## Intent

Fatih, 1 January: try a better version of every part of the physics engine; the engine as a whole must be built to use many cores; use the graphics card where it helps; the result must be more efficient than Unreal, PhysX and CryEngine, otherwise the effort has no point. He allowed changes to stage 1 (memory, jobs, ECS) where this needs them, and chose the order: processor first, then debris on the graphics card.

"More efficient" means here: on the same cores and the same scene, a shorter step at a quality that passes the same judge. It is claimed only for what was measured.

## Where we stand

7 physical cores of one core group, steps back to back, mean ms, measured on 1 January with the programs in `bench/rivals`. In brackets: the same 7 cores with 14 threads. Each engine runs its fastest setting that passes the judge; *italic* means it did not pass. The settings are listed in `docs/physics-comparison.md`. In S2 our row is the default of 4 substeps; 8 substeps bring the overlap from 60 to 44 mm, are about 8% slower and fail too.

| Scene | Wimble today | Wimble, trial | PhysX 5 | Box3D |
|---|---|---|---|---|
| S1, 1,980 boxes | 0.205 (0.163) | 0.155 (0.128) | 0.415 (0.352) | 0.214 (0.220) |
| S2, drum, 2,000 stones | *1.00 (0.81)* | *0.96 (0.76)* | *2.34 (1.93)* | *1.37 (1.17)* |
| S3, 160 ragdolls | 0.250 (0.234) | 0.208 (0.192) | 1.34 (1.38) | *0.47 (0.49)* |
| S4, 2,000 stones | 0.44 (0.36) | 0.38 (0.31) | 0.90 (0.78) | *0.63 (0.54)* |

"Trial" is today's code with `[[msvc::flatten]]` on `solve_batches` and `warm_start_contacts` (`solver_contact.cpp`) and on `prepare_joints`, `warm_start_joints` and `solve_joints` (`solver_joint.cpp`): the compiler no longer makes function calls between the 8-wide operations. Its judge values are equal to today's. The tests were not run on it.

What is not good enough:

1. **Stacks.** Box3D is as fast as we are in S1, because it stays stable with 2 substeps. With 2 substeps our boxes drift 203 mm.
2. **The drum.** Stones sink up to 60 mm into each other, the limit is 30 mm. No engine passes reliably. PhysX passes in some runs by stepping twice per frame.
3. **More than one core group.** One physics world is 1.5-3 times slower on 12 or 16 cores than on 8, because it waits for all workers about 100 times per step and a wait between two core groups costs about 3 us instead of 0.23 us. Making the stages aware of the groups helps (5-27% with 7 workers on 4+3 cores) but never catches up with a single group:

| Trial, ms | S1 | S2 | S3 | S4 |
|---|---|---|---|---|
| 16 cores, 16 threads, group-aware | 0.20 | 1.16 | 0.46 | 0.59 |
| 8 cores of one group, 16 threads | 0.12 | 0.62 | 0.21 | 0.36 |
| 4+3 cores as on a console, 14 threads, group-aware | 0.21 | 1.06 | 0.43 | 0.64 |
| 4 cores of one group, 8 threads | 0.17 | 1.00 | 0.28 | 0.55 |

   (These come from `wimble_bench`, which counts slightly differently from the table above. The groups of this computer are probably farther apart than a console's, and a console's group has 4 MB of L3 instead of 32.)
4. **The judge looks at one run.** In S2 a rounding difference moved PhysX's largest overlap from 26 to 38 mm. Our own S3 joint gap is 29.2 mm with a limit of 30.

## Goals

On the 7 physical cores above with 14 threads, back to back, all measured in the same session:

| | Today, 7 threads | Goal |
|---|---|---|
| S1 | 0.205 ms | at most 0.12 ms |
| S2 | 1.00 ms, fails | at most 0.90 ms, passes |
| S3 | 0.250 ms | at most 0.18 ms |
| S4 | 0.44 ms | at most 0.28 ms |

- **Rivals, back to back:** at least 1.5 times faster than the fastest passing setting of PhysX, Box3D and Chaos with the same number of threads. In a scene a rival does not pass, we must be at least as fast as its closest setting, and no ratio is claimed.
- **Rivals, at 60 steps per second:** in no scene slower than a rival that passes. The ratios are published. There is no goal in ms, because the cause of the extra time is not known yet (section 2, waking).
- **Core groups:** a world is never slower on the whole computer than on one core group. On 4 cores of one group at most 1.75 times slower than on 7, which is the ratio of the cores.
- **The whole frame:** while the other core group runs the crowd of `samples/crowd` with 100,000 agents without a pause, the physics step gets at most 10% longer.
- Results stay bit for bit the same for every worker count, as today.

The goals in ms hold for this computer and the first core group (mask `0x3FFF`), which all published comparisons use. The second group (`0x3FFF0000`) is measured too; today the two differ by at most 3%. If the baseline measured in the same session differs from the column "today" by more than 5%, the goals move by the same ratio.

## Not goals

- Vehicles, NPC walking, the crowd and the other parts of physics part 2. They need separate approval.
- Bodies that affect the game on the graphics card. At 2,000 bodies it is not faster (published measurements put the crossover at about 3,000-5,000 stones), the result comes late and the card is busy drawing.
- Running game systems, queries or the bridge while a physics step is in progress. Today's contracts forbid it (`world.h`, `bridge.h`), and making it safe belongs to part 2. This project gives the job system the means and measures it with the crowd, which does not touch physics.
- A physics world spread over two core groups.
- A claim against CryEngine. Its license makes publishing a comparison risky; Crytek would have to be asked in writing first.
- Any public "fastest" claim. The documents state scene, setting, cores and date.

What would make this a failure even if it is fast: results that depend on the number of cores, a scene that passes only in one lucky run, or a rival that was given worse settings than it could have had.

## Approaches considered

1. **Processor first, then debris on the graphics card. Chosen by Fatih.** The gains are measured, and every later system uses the core division.
2. Rigid bodies on the graphics card first. Strong above 10,000 bodies, but late results, and it competes with lighting for the card.
3. Part 2 (vehicles, NPCs) first. Visible sooner, but built on a core division that would still change.

## Design

The order is the order of work. Each step is measured alone against the step before it, the two programs taking turns, at least 10 turns. **A change whose purpose is speed is not kept if it gains less than 1% in every scene or slows a scene down by more than 1%.** Changes for quality (joint gap, drum) have their own limits below.

### 0. A yardstick that holds

- `bench/rivals`: the PhysX and Box3D programs, the sweep script. Already written, Fatih asked for the PhysX comparison.
- **Five starts.** `make_scene(name, variation)`: variation 0 is today's file bit for bit, 1-4 move every dynamic body by at most 0.1 mm in each direction with a fixed random sequence. Parts of one ragdoll move together. A setting passes a scene only if it passes all five. This applies to every engine.
- **Chaos at its best.** Unreal 5.9 has about 15 speed switches for Chaos that are off by default. `run_physics.ps1` sweeps them one by one and then the useful ones together. Until then the ratio 5.7 carries the note "with default switches".
- Chaos gets 14 threads too.

### 1. Solver

| Change | Results | Expected |
|---|---|---|
| The 8-wide operations stay in registers: no function calls inside the loops of `solver_contact.cpp` and `solver_joint.cpp` | same bits | measured: S1 about 25%, S3 17%, S4 13%, S2 4% |
| The pose of a body is computed once per substep | same bits | S1 3-5% |
| Every stage is divided evenly among the workers down to one group of eight | same bits | S3 4-8%, S1 3-5% |
| Warm starting becomes one addition per body instead of a pass over all contacts | changes | S1 6-9% |
| Two substeps for stacks, see below | changes | S1 up to 30% |

"Same bits" is checked with `World::state_hash` over the four scenes.

**Two substeps.** An experiment with a fixed end: find why our boxes drift with 2 substeps while Box3D's do not. With its contact reuse switched off Box3D drifts 24 mm too, so the first suspect is that our friction anchors move. If S1 passes with 2 substeps after this, a game with many stacks can choose 2 in the existing `WorldDesc` setting; the default stays 4 and the comparison uses whichever passes fastest, as for the rivals. If not, this is written down and left. Box3D's source may be read, its code is not copied.

**Joint gap in S3.** Before a change that alters results is kept, the largest gap must come down from 29.2 mm to at most 24 mm in all five starts, so that later rounding differences cannot fail the scene. How is left to the builder; the cost may be at most 3% of S3. It may turn out to be impossible at that price: with 6 substeps the gap was 21.5 mm but the step 44% longer, with 8 it was 28.2. Then a change that alters results is kept only if S3 still passes all five starts, and the narrow margin is written into the comparison.

### 2. Cores

The division of the whole engine, and the change to stage 1:

- **One job system, aware of core groups.** `JobSystem` exposes the number of groups and the group of each worker. When the workers do not fit in one group they are placed group by group, first one per physical core, and no longer in turn. The tests in `tests/jobs/job_system_tests.cpp` and the contract in `docs/stage-1.md` that demand the old order are rewritten.
- **Work can be bound to a group.** Bound work is only ever run by that group's workers. Work that is not bound runs anywhere, as today.
- **A physics world belongs to one core group.** Its stages are bound work and use every worker of that group, on PC both threads of each core. `WorldDesc` gets the group; the default is the one with the largest L3. With a single group nothing changes except that the second threads are used.
- **The rest of the frame** (AI, sound, streaming, preparing the drawing) is bound to the other group while the physics step runs, and is not bound outside it. This is the division Fatih asked for on 27 December: a few cores dedicated to separate systems, the rest carrying the backbone together. The December design wants it compared with the layout in which everything shares all cores; that comparison is made in part 2, when there is a whole frame.
- **On consoles too.** With 4+3 cores physics gets the group of four with both threads and the other three cores stay free for the rest of the frame. In the measurement above this is faster in all four scenes than spreading physics over all seven. Only with four times as many boxes were the seven cores faster (0.51 against 0.61 ms). It costs 4 cores instead of 7, so the December estimate for consoles has to be computed again.
- **Waking.** At 60 steps per second the step is longer than back to back by about 0.14 ms plus 16%. This is the first task of this section, because games run this way and in S1 we are only 1.14 times faster than Box3D there. First the moments at which the workers arrive are recorded. Only if waking is the cause, the first worker wakes the others in one chain at the start of the step. Waking stays inside the measured time.

### 3. Contact search and the world's own work

In this order, each kept or dropped by the 1% rule. The figures are estimates for the whole step.

| Change | S2 | S4 |
|---|---|---|
| Skip edge pairs that cannot be the separating direction, using the spheres inside the two stones | 4-12% | 2-9% |
| Collision events filtered 8 at a time inside the solver | 3-6% | 2-5% |
| Smaller margin with a longer prediction for the pair search | 2-5% | 1.5-5% |
| For separated pairs, test along the known direction instead of the full length of the movement | 1.5-5% | 1-3.5% |
| Terrain neighbors only when a contact needs them | - | up to 1% (S3 1.5-3%) |

They overlap; together about 10-20% of S2 is expected.

### 4. The drum

`WorldDesc::contact_passes`, 1 or 2. With 2, contacts are searched again halfway through the step. Measured on 31 December for all bodies: overlap 60 to 27 mm, S2 36% slower.

The second search is done only for bodies that hit something in the first half or are about to, and for their neighbors; all others keep their contacts. Goal: S2 passes all five starts, and S1, S3 and S4 get at most 2% slower with the setting on. If the second goal holds the default becomes 2, otherwise it stays 1 and the game turns it on where it is needed. If the partial search does not pass the drum, the full one is kept as the setting. Its margin was narrow (neighboring substep counts gave 24-35 mm), so it may fail one of the five starts too. Then the better of the two is kept, S2 is published as failed, and Fatih decides with the numbers whether the drum gets more work. For all bodies the second search makes S1 2.5, S3 2 and S4 1.7 times slower, which is why it cannot be the default.

### 5. The comparison again

Box3D, PhysX and Chaos on the four scenes, five starts, with 7 and 14 threads, back to back and at 60 steps per second. `docs/physics-comparison.md` is rewritten with all settings and with what the comparison does not show. This is the gate: part 6 starts when the goals above are reached, or when Fatih decides with the numbers in front of him.

### 6. Debris on the graphics card

Gets its own design and its own approval. What is fixed now:

- Only what never affects the game: small pieces, dust, sparks. Nothing is read back by the game.
- First, compute shaders in `engine/wimble/gpu`, which has none today, in both the D3D12 and the Vulkan backend.
- Then a prototype with 10,000, 50,000 and 100,000 pieces colliding with the depth image and with the terrain. Its target: 50,000 pieces in at most 1 ms on the RTX 4080 SUPER.

## Constraints

- C++20, no exceptions, RTTI, standard containers or heap in engine code. All five presets build, all tests pass after every step.
- AVX2 on PC. Everything must also build for ARM64, where the operations are 4 wide.
- No code is taken from Box3D, PhysX or Unreal, and none of them goes into the engine.
- Nothing new is downloaded.

## Left to the builder

Names and file division inside the limits above, grain sizes, when the workers of the physics group may take unbound work so that a long job does not delay the step, the exact rule for "about to hit something", how the joint gap is reduced, and the order of the first three solver changes, and how the crowd is run next to physics in the measurement.
