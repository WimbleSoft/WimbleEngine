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
