# Physics efficiency: what was tried

Plan: `docs/superpowers/plans/2027-01-01-physics-efficiency.md`. Every step is measured against the one before it with `bench/rivals/compare.py`: the two programs take turns, 7 physical cores of the first core group, steps back to back, mean ms. "Same bits" means every recorded position of every body is equal. Other programs were running on the computer, so single percents are not certain.

## 1. No calls inside the solver's loops: kept

`WIMBLE_FLATTEN` on the loops of `solver_contact.cpp`, `solver_joint.cpp`, `solver_body.cpp` and on `prepare_contacts`. MSVC left calls between the 8-wide operations, and every value went through memory.

| Scene | Before | After | Change |
|---|---|---|---|
| S1 | 0.199 | 0.140 | -29% |
| S2 | 1.068 | 1.021 | -4% |
| S3 | 0.275 | 0.221 | -20% |
| S4 | 0.476 | 0.416 | -13% |

Same bits. Tests passed in `release`, `debug`, `asan` and `stress`, `arm64` builds.

## 2. Five starts

Each scene now has five starts that differ by at most 0.1 mm (`vary_scene`). A setting passes only if all five pass. Ours with 4 substeps, the worst of the five:

| Scene | Passed | Overlap 99% / largest | Drift | Joint gap, largest |
|---|---|---|---|---|
| S1 | 5 of 5 | 0.8 / 0.9 mm | 2.2 mm | - |
| S2 | 0 of 5 | 9.2 / 101 mm | - | - |
| S3 | 5 of 5 | 5.9 / 14.4 mm | - | 29.2 mm |
| S4 | 5 of 5 | 5.0 / 20.1 mm | - | - |

The 60 mm of S2 written so far was a lucky start: the deepest contact reaches 101 mm.

## 3. What depends only on the pose is computed once per substep: kept

Between the last round of a substep and the first round of the next one the bodies do not move. The distance of every contact point and the directions, arms and masses of every joint are now kept instead of computed twice. Same bits.

The price is memory: a world of the default size now takes 64.6 MB, and the limit of the `physics` tag went from 64 to 72 MB.

## 4. Even division of the solver's stages: kept

`StageRunner::add_even`: shares differ by at most one group of eight, and a worker takes half of what is left of its share at a time. Same bits. A lower limit for colors solved on one core (5 or 3 groups instead of 8) gained nothing and was not kept.

| Scene | Step 3, 7 threads | Step 4, 7 threads | Step 4, 14 threads |
|---|---|---|---|
| S1 | -3.2% | -2.8% | -5.2% |
| S2 | 0.0% | -2.5% | -6.4% |
| S3 | -1.5% | -3.4% | -1.9% |
| S4 | -1.7% | -3.6% | -4.8% |

On the quietest measurement with 14 threads after this step: S1 0.114, S2 0.786, S3 0.182, S4 0.305 ms.

## 5. Core groups: kept

The job system knows the L3 groups, can give a job to the workers of one group only, and fills one group before the next. A physics step runs in one group (`WorldDesc::core_group`, by default the group with the largest L3), and the other group is free for other systems. Same bits.

| Scene | 7 threads | 14 threads | 32 threads, before | 32 threads, after |
|---|---|---|---|---|
| S1 | -1.1% | +2.8% | 0.421 ms | 0.108 ms |
| S2 | -0.2% | -0.1% | 1.080 ms | 0.699 ms |
| S3 | +0.8% | -1.3% | 0.475 ms | 0.169 ms |
| S4 | -3.5% | +0.3% | 0.610 ms | 0.271 ms |

With 7 and 14 threads everything was in one group before too, so nothing was expected there. S1 with 14 threads is over the 1% of the keep rule (0.003 ms, four turns). The step is kept for what it does with all threads, which is how the engine runs: 1.5 to 3.9 times faster, on half of the cores.

## 6. Stiffer joints: kept

Joint stiffness went from 60 to 100 Hz at four substeps (`joint_hertz_ratio`). Largest joint gap of S3 in the five starts: 29.2, 22.3, 24.5, 20.6, 19.2 mm before, 17.6, 14.7, 17.0, 17.8, 18.0 mm after. The goal was 24 mm. It is only a constant, the work per step is the same. Section 14 changed it again, to 120 Hz. Extra joint passes were tried and were not better: one more relax pass in the last substep gave up to 32 mm, one in every substep 27 mm.

## 7. Warm start per body: kept, with a correction

Its fault in the joints and the correction are in section 14.

What the constraints changed in a body's velocity during a substep is the effect of all their impulses together. The next substep adds that once per body, and the pass over all contacts and joints at its start is gone, with its synchronizations. Changes the results. Against step 6, 14 threads, four turns:

| Scene | Before | After | Change | Five starts |
|---|---|---|---|---|
| S1 | 0.112 ms | 0.097 ms | -13.4% | 5/5, overlap 0.9 mm, drift 2.2 mm |
| S2 | 0.762 ms | 0.740 ms | -2.8% | 0/5, overlap 53 to 75 mm |
| S3 | 0.186 ms | 0.163 ms | -12.2% | 5/5, gap at most 23.8 mm |
| S4 | 0.294 ms | 0.271 ms | -7.7% | 5/5 |

## 8. Two substeps for stacks: possible now

The suspicion about the friction anchors was wrong. What drifted was the contact stiffness: it is a sixth of the substep rate, but a floor of 30 Hz kept it at 30 with two substeps, a quarter of the rate, and a stack creeps there. Solving friction a second time in each substep did not help (222 mm). With the floor lowered to 15 Hz the ratio gives 20 Hz:

| S1, 14 threads | Step | Overlap | Drift | Five starts |
|---|---|---|---|---|
| 4 substeps | 0.100 ms | 0.8 mm | 2.2 mm | 5/5 |
| 2 substeps, before | - | 8.9 mm | 209 mm | 0/5 |
| 2 substeps, after | 0.070 ms | 3.5 mm | 8.1 mm | 5/5 |

The margin is narrow on one side: 15, 18 and 20 Hz pass, 22 Hz creeps 24 mm. The other three scenes do not pass with two substeps, so the default stays 4 and its results are the same bits as before.

## 9. Edge pairs that cannot be the separating direction are skipped: kept

The direction of an edge pair lies between the normals of the two faces at each edge, and the other body reaches back from its center at least by the sphere inside it. Edges whose bound is not above the better face are left out before any pair is formed. Same bits. A test compares it with the full search on 100,000 random pairs.

| 14 threads, four turns | Before | After | Change |
|---|---|---|---|
| S2 | 0.752 ms | 0.624 ms | -17.1% |
| S3 | 0.160 ms | 0.161 ms | +0.8% |
| S4 | 0.274 ms | 0.253 ms | -7.4% |

## 10. Events look only at pairs with points: kept

Five of six pairs in S2 have no contact point. A bit per pair says so, and the events no longer read the others; what they do read is asked from memory a few pairs ahead. Same bits. 14 threads, four turns: S1 +0.1%, S2 -2.5%, S3 +0.1%, S4 -2.7%.

Filtering eight at a time inside the solver, as the design proposed, was not written: in S2 62% of the pairs that get measured really are friction events, so there is little to filter. Of the 86 us the events take there, 8 are the selection on one core.

## 11. Testing separated pairs along their known direction: dropped

In S2 54% of the separated pairs that were computed again had only moved across their separating axis, or away along it. Skipping them in the 8-wide test gave the same bits in every scene, but 14 threads, four turns: S1 -0.5%, S2 -0.3%, S3 +0.2%, S4 +2.1%. A separated pair already tries its last axis first, so there was little work to save.

## 12. Smaller margin, longer prediction for the pair search: kept

The margin of the enlarged boxes went from 25% of the radius, at most 10 cm, to 10%, at most 4 cm, and the prediction from two steps of velocity to three. Thirteen settings were tried; with a longer prediction than three steps the boxes of fast bodies get long and the contacts slower.

14 threads, four turns: S2 -2.9%, S3 -1.2%, S4 -3.6%. S1 does the same work bit for bit; its time was measured while another program was busy (+0.6% in eight turns). Five starts: S3 and S4 pass all five (largest gap 17.3 mm, largest overlap 19.5 mm); S2 fails all five as before, largest overlap 59-86 mm.

## 13. Terrain neighbors looked up on demand: dropped

The sides of a terrain triangle were computed only when a contact needed them. All tests passed and the bits were the same. 14 threads: S3 -0.0% and S4 -1.2% in six turns, S3 -0.5% and S4 +0.8% in eight turns. The gain is not above the noise.

## 14. The drum: solved by pushing apart at the end of the step

S2 failed all five starts. The largest overlap must be below 30 mm.

Where the overlaps over 30 mm come from was counted in the last 300 steps of five starts: 575 new ones. In 445 the pair touched, its normal was right, and its velocities at the start of the step already led to the overlap: the stone turns at 15-25 rad/s and lands on a corner that is not among the contact's points. In most of the others a neighbor turns the stone after its points were chosen. The solver itself saw the overlap in only 3.

What did not help enough, largest overlap of each start:

| S2 | Starts passed | Largest overlap, mm |
| --- | --- | --- |
| Before | 0/5 | 59-86 |
| The whole step at half length (more than searching contacts twice) | 1/5 | 27, 39, 47, 45, 36 |
| Half length and 8 substeps | 2/5 | 23-38 |
| Points on all sides of fast pairs (`spread_fast_contacts`, +26.5% in S2) | 0/5 | 31, 49, 50, 35, 72 |

A slower push-out speed (2, 1 and 0.5 m/s) did not help either. `spread_fast_contacts` has been removed again.

**What solved it:** not searching more often, but repairing the few that went wrong. At the end of the step the pairs that are more than 20 mm deep are found and pushed apart, see "Separation" in [physics-details.md](physics-details.md). About 3 of 24,000 pairs need it in a step.

| 20 starts each | Starts passed | Largest overlap, mm | 99% |
| --- | --- | --- | --- |
| S2, starts 1-10 | 10/10 | 20.0 | 9.0 |
| S2, starts 11-20, not looked at before the end | 10/10 | 20.0 | 9.1 |
| S1, S3, S4 | 60/60 | 0.9, 14.8, 22.0 | 0.8, 6.2, 5.5 |

The starts differ by at most 0.1 mm. Looking at every step instead of every sixth in the last two seconds, the largest overlap of starts 11-20 is 23 mm.

Its price against the version before it, 14 threads, back to back, fastest of five turns: S1 +0.1%, S2 +2.7% (0.584 to 0.600 ms), S3 +2.4%, S4 +6.3%. This is with contact points that are searched again after 40 mm of motion instead of 20, which gives back 3% to 6%: what it misses is found at the end of the step.

### A fault of section 7 found on the way

The warm start per body made ragdolls gain energy. It repeats the impulses of the last substep with the arms they had then. For a contact that is exact, because its arms stay the same within a step. The arms and axes of a joint turn with the body in every substep, and the missing torque grew over the step: limbs turning at 60 rad/s in empty space got faster by themselves. In S3 it made one start of ten fail, and all ten with 6 or 8 substeps. The five starts of the comparison did not show it. Now each joint subtracts the missing torque. A test lets ragdolls whirl in empty space and requires that their energy never grows; without the correction it fails.

With the fault gone the joints could be made stiffer and less damped (half of the substep rate instead of 1/2.4, damping 1 instead of 2). Largest joint gap of S3 on 20 starts: 29 mm before, 19 mm after; 99% of them 2.1 and 1.6 mm.

## 15. Waking the workers at 60 steps per second: the cause is known, no gain found

Between steps the workers sleep. S1 with 4 substeps, 7 threads: 0.116 ms back to back, 0.238 ms at 60 steps per second, and 0.139 ms at 60 steps per second if the workers never sleep. S3 and S4 look the same with 7 threads: about four fifths of the extra time comes from sleeping.

Most workers arrive 20-40 us after the start of the step, the last two after 100-200 us. Waking them in two levels instead of a chain of halves (2, 3 or 4 wakes by each) did not bring the last two earlier, and the times were within the noise, so nothing was changed.

Keeping the workers awake all the time would cost seven cores. In a game the same workers have other work before the physics step, so they may be awake already; that is a guess until part 2 measures a whole frame.

## 16. The goals

14 threads, back to back, five starts, measured again on 2 January with the drum repaired:

| | Goal | Now |
|---|---|---|
| S1 | 0.12 ms | 0.095 ms with 4 substeps, 0.068 with 2: met |
| S2 | 0.90 ms and passes | 0.60 ms, passes: met |
| S3 | 0.18 ms | 0.166 ms: met |
| S4 | 0.28 ms | 0.257 ms: met |
| Faster than the fastest rival that passes | 1.5 times | 3.2 (S1, Box3D), 9.2 (S3, PhysX), 3.2 (S4, PhysX), no rival passes S2: met |
| Slower than a passing rival at 60 steps per second | in no scene | in none: met |
| 4 cores instead of 7 | at most 1.75 times slower | 1.33 to 1.47, measured on 1 January: met |
| The whole computer against one core group | never slower | 3% to 8% faster: met |
| A crowd of 100,000 on the other core group | at most 10% slower | S1 +6 to 8%, S2 +3%, S3 +5%, S4 +9%, with section 17: met |

The crowd row is from section 17. On 1 January it was +16, +9, +10 and +12%, measured with two copies of the crowd program.

## 17. Priority for the physics workers: kept

Why physics got slower next to the crowd. A load without any memory traffic on the other core group slowed the step as much as one that reads memory all the time, so memory is not the main cause. The other programs of the computer are: while the other group is free Windows puts them there, and when the crowd fills it they come to the cores of physics. A step makes its workers wait for each other about a hundred times, so when one of them is stopped all of them stand still.

`run_on_group` now raises the thread priority of the workers for the call (`THREAD_PRIORITY_TIME_CRITICAL`). Other programs get no time on those cores while a step runs, 0.1 to 0.6 ms in these scenes, and get it back right after. The caller's priority returns at the end, a worker's when it takes another kind of job, so steps back to back make no system calls in the workers. Lowering it at once in every worker was tried first and did not help enough: a worker stopped just before it reports that it is done still holds up the caller. `THREAD_PRIORITY_HIGHEST` was tried too and helped less (S1 +22% against +17%, S4 +21% against +13%, in the same session). `JobSystemDesc::urgent_group_calls` turns it off.

14 threads, one crowd of 100,000 agents without a pause on the other core group, sum of the parts of the step, median of three turns unless noted. 2 January, while other programs used 12 to 19% of the computer:

| | Before, with crowd | Now, with crowd | Now, without crowd against before |
|---|---|---|---|
| S1 | +14.2% | +7.8% | +0.9% |
| S2 | +10.3% | +3.3% | -1.3% |
| S3 | +14.9% | +5.4% | -0.5% |
| S4 | +14.7% | +8.7% | -0.7% |
| S1, nine turns, earlier | +14.6% | +5.8% | -0.4% |
| S1, 60 steps per second, one turn | +13.2% | +4.6% | +1.3% |
| S4, 60 steps per second, one turn | +5.7% | -6.3% | -0.7% |

The busier the computer, the larger the gain: with more programs running the same old version lost 34 to 56%, and an early version of this change, measured in a later session, 10 to 18%. What is left is probably the clock, which falls when all cores work. That was not separated from the other causes.

The rivals were measured without raised priority. On cores that nobody else wants it changes at most about 1%, so the comparison holds.
