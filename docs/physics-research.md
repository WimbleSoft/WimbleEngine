# Physics on the processor or on the graphics card?

Research from 28 December 2026. Fatih's question: "Are you sure the third approach will be the most efficient?"

None of the times here were measured in this engine, all are from published sources. Numbers marked "estimate" are Claude's calculation.

Approaches: **1** everything on the processor, **2** everything on the graphics card, **3** split.

## Conclusion

- There is no definite answer. No publication was found that measures the same scene in both ways on a console.
- What decides it is the number of bodies awake (moving) at the same time. With few bodies the processor is fast, with many the graphics card.
- The best candidate is the 3rd approach in its corrected form below. A processor solver is needed in every approach, because the player, vehicles and ray queries want an immediate result.
- In a crowded open world the bottleneck is usually the processor. This counts against the 3rd approach, so physics must have a hard time limit.

## The corrected 3rd approach (chosen by Fatih on 28 December)

1. The split is not by the type of body but by whether the result affects the game. Every body that pushes, stops, injures or has its own audible sound is on the processor.
2. Water is split in two. The height and current that lift a boat and drag a person are on the processor (a formula or a coarse grid). Wave detail, foam and spray are on the graphics card.
3. Dust and small debris on the graphics card collide with bodies on the processor but do not push them. Information flows from the processor to the graphics card and does not need to come back.
4. The limit for physics on the processor is 2 ms on average on console. If the limit is exceeded, rubble is put to sleep, merged or turned into visuals.
5. The capacity target is 2,000 awake bodies at the same time: for example 100 ragdolls with 12 parts, 30 vehicles, 700 pieces of rubble. In addition 1,000 near NPCs walk with a full capsule and gravity, and they have a separate budget.
6. The solver's data is in plain arrays and color groups, so it can be moved to the graphics card if needed.

A rigid body solver on the graphics card is written only if measurement requires it: if the heaviest scene does not fit in the limit and the graphics card solver shortens the whole frame while lighting is also running.

## Time by number of awake bodies

[PhysMark](https://physmark.dimforge.com/linux/rigid/index.html), 10 October 2026, ms per step. Processor: Rapier, 8 threads. Graphics card: PhysX, RTX 5080. Step 1/120 second, sleep off.

| Awake bodies | Mixed pile, processor / card | Box stack, processor / card |
|---|---|---|
| 128 | 0.09 / 0.49 | 0.07 / 0.42 |
| 1,024 | 0.48 / 0.73 | 0.26 / 0.46 |
| 10,000 | 4.74 / 1.38 | 1.44 / 0.81 |

- The point where the graphics card takes the lead is between 1,100 and 3,400 bodies depending on the scene, assuming a straight line between two measurements (estimate).
- Dimforge, which prepared the test, is also the maker of Rapier. The page says that accuracy was not equalized. The processor model is not stated.
- The graphics card version of PhysX needs CUDA and does not run on consoles with AMD. There are solvers written with compute shaders: [AVBD](https://graphics.cs.utah.edu/research/projects/avbd/Augmented_VBD-SIGGRAPH25.pdf) runs with DirectX 11, [Nexus](https://dimforge.com/blog/2026/10/25/dimforge-Q3-technical-report) also with WebGPU.
- A sleeping body is not free on the graphics card: on an Apple M4 Max, with one of 10,000 bodies awake the step takes 0.35 ms, with all of them awake 0.82 ms. [Measurement](https://raw.githubusercontent.com/sbobyn/three-avbd/main/docs/FINDINGS.md)

[Box3D's own measurements](https://github.com/erincatto/box3d/tree/main/benchmark/amd7950x_avx2), Ryzen 9 7950X, 4.42 GHz, a single core group, AVX2, 60 Hz, 4 substeps. The total in the files was divided by the number of steps.

| Scene | Bodies | 1 thread | 4 threads | 8 threads |
|---|---|---|---|---|
| Box pyramids (sleep off) | 10,780 | 12.65 ms | 3.15 ms | 1.64 ms |
| Rotating drum | 8,000 | 15.68 ms | 4.43 ms | 2.54 ms |
| Stone pile | 10,584 | 22.52 ms | 6.31 ms | 3.65 ms |
| Raining ragdolls (12 parts, 198 on average, about half in the air) | 2,376 | 4.59 ms | 1.37 ms | 0.82 ms |

PS5 estimate: a total factor of 0.40 for clock speed, core generation, the weakened vector unit and two core clusters. With 7 threads, about 2,100 mixed bodies in 2 ms, about 9 ms for 10,000 bodies. The error margin is at least 30%, and none of the factors was measured with physics. With 7 threads it comes to 0.38 microseconds per ragdoll part and 0.38 per stone: 1,200 parts, 700 pieces of rubble and 30 vehicles make about 0.75 ms on that machine, 0.54 ms on Fatih's computer and 1.9 ms on PS5 (estimate). A graphics card solver similar to Nexus could take 1.4-2.9 ms for 1,024 bodies and 2.6-6.0 ms for 10,000 bodies on PS5 (estimate).

## Published games

- **Horizon Forbidden West:** Physics on the processor. In one of its most troublesome scenes 2.1 ms on average, worst step 10 ms. About 20,000 bodies are loaded in the world, the number awake is not stated. There are no cores dedicated to physics: first physics on all cores, then game objects on all cores. [Notes](https://jrouwe.nl/architectingjolt/ArchitectingJoltPhysics_Rouwe_Jorrit_Notes.pdf)
- **Just Cause 4:** A budget of 8.5 ms on 4 threads for physics at 30 fps. Built for hundreds of awake bodies. [Article](https://www.gamedeveloper.com/programming/aerodynamics-of-just-cause-4)
- **Claybook:** Physics on the graphics card (clay and fluid particles), 25% of the graphics card time on Xbox One. This cost does not shrink when the resolution drops. [Developer](https://threadreaderapp.com/thread/1076765876148490240.html)
- **GTA 6:** Rockstar says that the PS5 Pro's processor is not enough to run the simulation above 30 fps (relayed from Kotaku). [News](https://frvr.com/blog/news/40fps-gta-6-on-ps5-pro-isnt-possible-because-the-game-simply-batters-cpus-says-rockstar/)
- **Dragon's Dogma 2:** The bottleneck was the processor: the characters' thinking and physics. Lowering the resolution helped little. [News](https://automaton-media.com/en/news/dragons-dogma-2-frame-rate-issues-were-largely-caused-by-the-npcs-thinking-developers-say/)
- **Assassin's Creed Unity:** Three levels of detail by distance. A near character takes 0.5-5 ms (at most 40 of them), between 12-40 m less than 0.15 ms, farther than 40 m less than 0.025 ms. This includes AI and animation, not only physics. [News, Japanese](https://game.watch.impress.co.jp/docs/news/20150307_691715.html)

No console game was found that solves rigid bodies on the graphics card and pushes the player or vehicles with them. The search was limited, so this does not mean "none exists".

## Reading back from the graphics card

- The price is not copying but latency. Reading without waiting arrives 1-3 frames late. Waiting in the same frame took 5-15 ms in one PC measurement. [Thesis](https://odr.chalmers.se/bitstreams/72eeb17c-9864-4265-8b9f-81ab66f05545/download)
- Late sound is noticed after 125 ms on average (television speech; sounds made by the player may be more sensitive). [ITU](https://www.itu.int/dms_pubrec/itu-r/rec/bt/R-REC-BT.1359-1-199811-I!!PDF-E.pdf)
- In PhysX's mode that runs entirely on the graphics card, ray queries, vehicles, the character controller and collision reports to the processor do not work. [Documentation](https://nvidia-omniverse.github.io/PhysX/physx/5.6.1/docs/DirectGPUAPI.html)

## Water

- War Thunder computes 128x128 waves on the processor for physics and up to 512x512 on the graphics card for the picture (from a copy of the presentation text). [Presentation](https://api.sambuz.com/doc/bringing-waveworks-online-ppt-presentation-97773)
- Uncharted 4 does water-related game queries on the graphics card, 0.1-0.3 ms. [Presentation](https://advances.realtimerendering.com/s2016/Rendering%20rapids%20in%20Uncharted%204.pptx)
- No usable time was found for a flowing water grid on the processor, we must measure it ourselves.

## Still open in the design

- **Core layout:** On console about 7 cores are available to the game, so physics cannot reserve 7-8 cores for itself. Two layouts must be measured: physics runs separately in a single cluster of 4, or it first uses all cores and then releases them (Horizon's layout).
- **Worst step:** It is not the average but suddenly waking bodies that break the frame. A limit must also be set for the worst 1%.
- **Distance levels:** Simple physics for far vehicles and people. The gain was not measured in our scene.
- **Graphics layer:** There is no compute shader support yet, it must be added before the graphics card part of the 3rd approach.
