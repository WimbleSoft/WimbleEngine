# Physics: Wimble compared with Chaos, PhysX and Box3D

## All four, five starts, 1-2 January 2027

Engine code `7fe08bb`; the rivals were measured a few hours earlier and have not changed. Ryzen 9 9950X3D, the 7 physical cores of the first core group; with 14 threads both threads of each. Unreal 5.9 Shipping build, PhysX 5 at `f87feb8a` (processor only), Box3D at `804557e`. The same scene files and the same judge. Every setting runs from five starts that differ by at most 0.1 mm: the time is the median, and a setting passes only if all five starts are inside the limits.

### Back to back, ms per step

| Scene | Threads | Wimble | PhysX | Box3D | Chaos |
|---|---|---|---|---|---|
| S1, pyramids | 7 | **0.077**, passed | 0.467, passed | 0.197, passed | 1.69, passed |
| | 14 | **0.068**, passed | 0.399, passed | 0.218, passed | 1.34, passed |
| S2, drum | 7 | **0.82**, passed | 2.40, 1/5 | 1.42, 0/5 | 7.21, 0/5 |
| | 14 | **0.60**, passed | 1.99, 1/5 | 1.41, 0/5 | 5.99, 0/5 |
| S3, ragdolls | 7 | **0.195**, passed | 1.63, passed | 0.51, 0/5 | 3.83, 0/5 |
| | 14 | **0.166**, passed | 1.52, passed | 0.53, 0/5 | 3.66, 0/5 |
| S4, rubble | 7 | **0.327**, passed | 0.970, passed | 0.60, 0/5 | 5.45, 0/5 |
| | 14 | **0.257**, passed | 0.832, passed | 0.69, 0/5 | 4.73, 0/5 |

Times faster than the rivals that pass, 7 / 14 threads:

| Scene | PhysX | Box3D | Chaos |
|---|---|---|---|
| S1 | 6.1 / 5.9 | 2.6 / 3.2 | 22 / 20 |
| S3 | 8.4 / 9.2 | - | - |
| S4 | 3.0 / 3.2 | - | - |

No ratio is given for S2: no rival passes it. PhysX comes closest, it passes one start of five and takes 2.9 / 3.3 times as long.

### At 60 steps per second, as in a game

One start, mean ms of a step:

| Scene | Threads | Wimble | PhysX | Box3D | Chaos |
|---|---|---|---|---|---|
| S1 | 7 / 14 | **0.176 / 0.174** | 0.863 / 0.764 | 0.305 / 0.328 | 2.10 / 1.73 |
| S2 | 7 / 14 | **1.16 / 1.00** | 3.16 / 2.60 | 1.74 / 1.55 | 7.36 / 6.51 |
| S3 | 7 / 14 | **0.361 / 0.362** | 2.13 / 2.20 | 0.76 / 0.75 | 4.44 / 4.18 |
| S4 | 7 / 14 | **0.508 / 0.493** | 1.40 / 1.30 | 0.84 / 0.84 | 6.01 / 5.10 |

Our S2 with 14 threads took 0.87 ms in the afternoon, when the rivals were measured. Four turns in the night gave 0.96 ms for that same version and 0.98 for the new one, so most of the difference is the state of the computer.

### Quality, the worst of five starts

| | Limit | Wimble | PhysX | Box3D | Chaos |
|---|---|---|---|---|---|
| S1 drift | 10 mm | 8.1 | 2.9 | 7.6 | 9.7 |
| S2 overlap, 99% / largest | 10 / 30 mm | 9.0 / 20 | 4.0 / **43** | **31 / 203** | **23 / 265** |
| S3 overlap | 10 / 30 mm | 6.2 / 15 | 0.7 / 3.5 | **14 / 55** | 6.6 / **241** |
| S3 joint gap, 99% / largest | 5 / 30 mm | 1.6 / 19 | 2.8 / 28 | **5.9** / 29.5 | 2.8 / 29 |
| S4 overlap | 10 / 30 mm | 5.3 / 22 | 3.1 / 25 | **16 / 146** | **19.5 / 211** |

- **The drum passes since 2 January**, with every one of 20 starts. Before, ours reached 86 mm here and PhysX was closer to the limit than we were. What was wrong and what it cost: section 14 of [physics-efficiency-results.md](physics-efficiency-results.md).
- S1 is measured with 2 substeps for us and for Box3D, the fastest setting of each that passes. With 4 ours takes 0.107 / 0.095 ms and drifts 2.2 mm.
- PhysX passed one start of S1, two of S3 and four of S4 with the settings of the earlier comparison. It got safer ones here (S1, S3 and S4 with 6 iterations) and is a little slower for it. In S2 it has its earlier setting.
- Box3D was also given 8 substeps and two steps per frame in S2, S3 and S4. It did not pass any start.
- Chaos 5.9 has speed switches that are off by default. Thirteen trials of them, one by one, 14 threads: the synchronous solver waves (`FusedWaves`) gave the most, up to 8%, the others mostly less than 5%. Together they gave 4% to 23%, and they are on in these tables. One switch, `MidPhaseIndexThreshold`, is not in this build of the engine. Iterations were not searched again with the switches on.
- At 60 steps per second every engine is slower, because its workers have gone to sleep. See section 15 of the results.

### What it does not show

- We chose the scenes and the limits, and we wrote the referee. It uses no engine's code, it only looks at positions.
- A single computer. Not measured on a console or on ARM.
- S2 and, for Box3D and Chaos, S3 and S4 are not comparisons at equal stability: the rivals do not pass there.
- The rivals do jobs that are not here, such as cloth, fracture and vehicles. PhysX's version for the graphics card was not measured.

### Settings and measuring again

`bench\rivals\build.ps1`, `bench\unreal\run_physics.ps1` once for the Unreal package, then `python bench\rivals\sweep.py <engine> "<settings>" --threads 14 --starts 5`.

- PhysX: S1 `--solver tgs --iterations 6 --velocity 0`, S2 `--solver tgs --iterations 4 --steps 2`, S3 `--solver tgs --iterations 6 --ccd 2 --push-speed 3 --steps 2`, S4 `--solver tgs --iterations 6`; back to back also `--wait spin`.
- Box3D and Wimble: S1 `--substeps 2`, the others `--substeps 4`.
- Chaos: S1 `-iterations=12 -partition=2`, S3 `-iterations=16 -partition=2 -ccd=2`, both with `FusedWaves` and `CollisionScratchUninitialized`; S2 `-iterations=12 -partition=1`, S4 `-iterations=8 -partition=1 -macd`, both with all of the tried ones except `MotionCull`.

# Earlier measurements

## PhysX and Box3D, one start, 1 January 2027

Engine code `3d34d2a`. The 7 physical cores of the first core group of a Ryzen 9 9950X3D. PhysX 5 at `f87feb8a`, processor only, built with AVX2. Box3D at `804557e`, which picks AVX2 itself. The same scene files and the same judge as below. Mean ms of a step; "failed" means outside the judge's limits.

| Scene | Wimble | PhysX | Box3D |
|---|---|---|---|
| S1, back to back | **0.205**, passed | 0.415, passed | 0.214, passed |
| S2 | **1.00**, failed (60 mm) | 2.34, failed (38 mm) | 1.37, failed (140 mm) |
| S3 | **0.250**, passed | 1.34, passed | 0.47, failed (99% 11.5 mm) |
| S4 | **0.44**, passed | 0.90, passed | 0.63, failed (66 mm) |
| S1, 60 steps per second | **0.343** | 0.763 | 0.392 |
| S2 | **1.51** | 3.17 | 1.88 |
| S3 | **0.485** | 2.02 | 0.81 |
| S4 | **0.679** | 1.37 | 0.86 |

With both threads of the 7 cores (14 threads), back to back: Wimble 0.163 / 0.81 / 0.234 / 0.36, PhysX 0.352 / 1.93 / 1.38 / 0.78, Box3D 0.220 / 1.17 / 0.49 / 0.54.

- **S1 is a draw with Box3D.** The difference of 4% is smaller than the noise of a run. It passes with 2 substeps, where our boxes drift 203 mm; we need 4. With 4 substeps its boxes are 0.27 ms.
- **PhysX passes S1, S3 and S4.** S3 needs two PhysX steps per frame; with one, a few thin limbs go through the terrain with every setting, as in Chaos.
- **Nobody passes the drum reliably.** PhysX stepped twice per frame gave 26 mm in one version of the test program and 38 mm in another that differs only in the rounding of the drum's target. One run is not enough to judge S2.
- The S2 rows are not each engine's closest setting: 4 substeps for us and for Box3D, and for PhysX the setting that passed in one version of the program. With 8 substeps ours is 44 mm and about 8% slower.
- PhysX got about 60 combinations: both solvers, 2-32 iterations, both kinds of motion checks, articulations, a limited push speed, 1-4 steps per frame, sleeping and spinning workers. Spinning is the fastest back to back and is used there; at 60 steps per second its workers sleep like those of the others. Box3D got 12: 1-8 substeps, 1-4 steps per frame, contact reuse on and off.
- PhysX's sweeping motion check (`eENABLE_CCD`) crashed or gave invalid positions in S3. Turning off joint friction or limiting the push speed did not help, so it was left out. Whether the cause is in our test program is not known.
- PhysX's articulations close the joints almost perfectly (0.002 mm) but cost 3.2 ms and were unstable with most settings.
- PhysX's version for the graphics card was not measured.

Measuring again: `bench\rivals\build.ps1`, then `python bench\rivals\sweep.py`, which explains its arguments. The settings in the table: PhysX S1 `--solver tgs --iterations 3 --velocity 0`, S2 `--solver tgs --iterations 4 --steps 2`, S3 `--solver tgs --iterations 4 --ccd 2 --push-speed 3 --steps 2`, S4 `--solver tgs --iterations 5`; Box3D S1 `--substeps 2`, the others `--substeps 4`.

## Chaos, 31 December 2026

`11ca1b8`. Ryzen 9 9950X3D, the 7 physical cores of the first core group, Windows 11. Unreal 5.9 Shipping build. The rules are in the "Chaos" section of `docs/physics-details.md`.

### Result

At 60 steps per second as in a game, median of five runs, first step excluded:

| Scene | Wimble | Chaos, best setting | Ratio | Chaos, cheapest setting | Ratio |
|---|---|---|---|---|---|
| S1, 36 box pyramids, 1,980 boxes | 0.340 ms, passed | 1.944 ms, passed (12 iterations) | **5.7** | 1.701 ms, failed | 5.0 |
| S2, rotating drum, 2,000 stones | 1.492 ms, failed (8 substeps) | 9.019 ms, failed | 6.0 | 6.698 ms, failed | 4.5 |
| S3, 160 ragdolls in a valley | 0.443 ms, passed | 4.835 ms, failed | 10.9 | 3.619 ms, failed | 8.2 |
| S4, 2,000 pieces of rubble in a valley | 0.614 ms, passed | 6.037 ms, failed | 9.8 | 5.827 ms, failed | 9.5 |

When the steps run back to back, in the same order (best setting): 8.2 / 7.0 / 17.4 / 14.1 times.

**The firm number is the one from S1: 5.7 times (8.2 back to back).** It is the only scene measured "at equal stability". In the other three at least one engine fails the limit, so the ratios only show direction and do not go into an average. The target was 1.5 times.

### Quality

| | Limit | S2 Wimble / Chaos | S3 Wimble / Chaos | S4 Wimble / Chaos |
|---|---|---|---|---|
| Penetration, 99% | 10 mm | 6.1 / 21.7 | 5.9 / 20.5 | 5.0 / 17.2 |
| Penetration, maximum | 30 mm | **44.2** / 155 | 14.4 / 248 | 20.1 / 61 |
| Joint gap, maximum | 30 mm | - | 29.2 / 21.8 | - |

- **Where we fail is S2.** With 4 substeps the 99% is 9.0 mm and the maximum 60 mm. Most of it lasts a single step: the body is deflected by another collision in the same step.
- In S3 our joint gap is just under the limit (29.2 mm), Chaos's is better.
- In Chaos the thin limbs of S3 go through the terrain. With CCD turned on for all bodies the 99% drops from 214 mm to 20.5 mm, the maximum does not drop.
- In S1 Chaos passes at 12 iterations. At 8, Unreal's default, the drift is 14.9 mm (limit 10).

### What Chaos was given

- 23 settings per scene: 4-24 iterations, three partitions, CCD, motion-aware collision. The best and the cheapest of them all were written down.
- Unreal's own defaults: collision margin, inertia conditioning, joint projection, solver settings. These were missing in the first attempt and Chaos penetrated 78 mm in S4; once fixed, 18 mm.
- Actors, `UWorld`, scene queries, events and bringing the result to the game side (0.14-0.22 ms) are not included in the time. The first step is not counted in either engine.

### What it does not show

- We chose the scenes and the limits, and we wrote the referee. The referee uses neither engine's code, it only looks at positions.
- A single computer. Not measured on a console or on ARM.
- The speed switches of Unreal 5.9 were off. They are on in the newer table at the top.
- Chaos also does many jobs that are not here, such as cloth, fracture and vehicles.
- Some Chaos runs do not end identically (S2). The maximum penetration therefore varies from run to run.

### Measuring again

`tools\build.ps1 -Preset release`, then `bench\unreal\run_physics.ps1`. It takes about 45 minutes, and the computer must be idle. The raw result is `build\unreal\physics-results.json`.
