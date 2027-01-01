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

## 4. Even division of the solver's stages: kept

`StageRunner::add_even`: shares differ by at most one group of eight, and a worker takes half of what is left of its share at a time. Same bits. A lower limit for colors solved on one core (5 or 3 groups instead of 8) gained nothing and was not kept.

| Scene | Step 3, 7 threads | Step 4, 7 threads | Step 4, 14 threads |
|---|---|---|---|
| S1 | -3.2% | -2.8% | -5.2% |
| S2 | 0.0% | -2.5% | -6.4% |
| S3 | -1.5% | -3.4% | -1.9% |
| S4 | -1.7% | -3.6% | -4.8% |

On the quietest measurement with 14 threads after this step: S1 0.114, S2 0.786, S3 0.182, S4 0.305 ms.
