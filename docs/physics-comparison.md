# Physics: Wimble and Chaos compared

31 December 2026, `11ca1b8`. Ryzen 9 9950X3D, the 7 physical cores of the first core group, Windows 11. Unreal 5.9 Shipping build. The rules are in the "Chaos" section of `docs/physics-details.md`.

## Result

At 60 steps per second as in a game, median of five runs, first step excluded:

| Scene | Wimble | Chaos, best setting | Ratio | Chaos, cheapest setting | Ratio |
|---|---|---|---|---|---|
| S1, 36 box pyramids, 1,980 boxes | 0.340 ms, passed | 1.944 ms, passed (12 iterations) | **5.7** | 1.701 ms, failed | 5.0 |
| S2, rotating drum, 2,000 stones | 1.492 ms, failed (8 substeps) | 9.019 ms, failed | 6.0 | 6.698 ms, failed | 4.5 |
| S3, 160 ragdolls in a valley | 0.443 ms, passed | 4.835 ms, failed | 10.9 | 3.619 ms, failed | 8.2 |
| S4, 2,000 pieces of rubble in a valley | 0.614 ms, passed | 6.037 ms, failed | 9.8 | 5.827 ms, failed | 9.5 |

When the steps run back to back, in the same order (best setting): 8.2 / 7.0 / 17.4 / 14.1 times.

**The firm number is the one from S1: 5.7 times (8.2 back to back).** It is the only scene measured "at equal stability". In the other three at least one engine fails the limit, so the ratios only show direction and do not go into an average. The target was 1.5 times.

## Quality

| | Limit | S2 Wimble / Chaos | S3 Wimble / Chaos | S4 Wimble / Chaos |
|---|---|---|---|---|
| Penetration, 99% | 10 mm | 6.1 / 21.7 | 5.9 / 20.5 | 5.0 / 17.2 |
| Penetration, maximum | 30 mm | **44.2** / 155 | 14.4 / 248 | 20.1 / 61 |
| Joint gap, maximum | 30 mm | - | 29.2 / 21.8 | - |

- **Where we fail is S2.** With 4 substeps the 99% is 9.0 mm and the maximum 60 mm. Most of it lasts a single step: the body is deflected by another collision in the same step.
- In S3 our joint gap is just under the limit (29.2 mm), Chaos's is better.
- In Chaos the thin limbs of S3 go through the terrain. With CCD turned on for all bodies the 99% drops from 214 mm to 20.5 mm, the maximum does not drop.
- In S1 Chaos passes at 12 iterations. At 8, Unreal's default, the drift is 14.9 mm (limit 10).

## What Chaos was given

- 23 settings per scene: 4-24 iterations, three partitions, CCD, motion-aware collision. The best and the cheapest of them all were written down.
- Unreal's own defaults: collision margin, inertia conditioning, joint projection, solver settings. These were missing in the first attempt and Chaos penetrated 78 mm in S4; once fixed, 18 mm.
- Actors, `UWorld`, scene queries, events and bringing the result to the game side (0.14-0.22 ms) are not included in the time. The first step is not counted in either engine.

## What it does not show

- We chose the scenes and the limits, and we wrote the referee. The referee uses neither engine's code, it only looks at positions.
- A single computer. Not measured on a console or on ARM.
- Not compared with PhysX.
- Chaos also does many jobs that are not here, such as cloth, fracture and vehicles.
- Some Chaos runs do not end identically (S2). The maximum penetration therefore varies from run to run.

## Measuring again

`tools\build.ps1 -Preset release`, then `bench\unreal\run_physics.ps1`. It takes about 45 minutes, and the computer must be idle. The raw result is `build\unreal\physics-results.json`.
