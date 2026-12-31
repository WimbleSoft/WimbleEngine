# The core of the physics engine: design

28 December 2026. **Status: approved by Fatih on 28 December 2026 (part 1). Part 2 needs separate approval.**

No physics time has been measured in this engine yet. "Target" is a wanted number, "estimate" is a calculation from published measurements. Sources are in `docs/physics-research.md`; the constants and formats needed by whoever writes the code are in `docs/physics-details.md`.

## What we are building and why

The purpose of the engine is an open world where real events happen and a piece of information can reach all objects. Underneath, this needs a physics engine that does two jobs at once: moving many bodies correctly, and reporting every collision to the AI, the audio and the picture. Fatih wants it to be more efficient than Chaos and PhysX.

When the work is done, this scene runs in the viewer: on hilly terrain 1,000 people walk, 30 cars are driven, an explosion throws 770 pieces of rubble and the people around it, then everything settles. The screen shows how many milliseconds physics took. Next to it there is a comparison table with Chaos in the same scenes.

## Targets

| Load | On console, 7 cores | On Fatih's computer, 7 cores |
|---|---|---|
| 2,000 moving bodies, average step during the explosion | 2 ms | 0.58 ms |
| The whole of the same scene, slowest 1% | 4 ms | 1.15 ms |
| Single worst step in the same scene | 8 ms | 2.3 ms |
| Walking of 1,000 near NPCs (separate budget) | 1 ms | 0.29 ms |
| 20,000 sleeping bodies, 10 moving | 0.2 ms | 0.06 ms |

Since we have no console at hand, measurement is done against the right column. The right column is an estimated conversion of the left one, with an error margin of at least 30%. The first three rows cover the whole step except NPC walking: finding bodies, contact, solver, vehicles, records and writing the result.

- **Against Chaos:** in four shared scenes, at equal stability and on 8 cores, at least 1.5 times faster on average, and not slower in any of them.
- **Correctness:** free fall, friction, pendulum and momentum agree with calculation. Stacks stay standing, bodies do not jitter, do not pass through walls, and no visible gap remains when touching the ground.
- **Repeatability:** the same start gives bit for bit the same result no matter how many cores run.
- **Large world:** the step time does not depend on the size of the loaded world. It also works correctly 100 km from the center.
- **Communication:** the place and strength of a collision are written once, and all systems read the same record.

**How hard the target is:** Box3D is one of the fastest known open source engines. When its published times are scaled to our scene, about 0.56 ms comes out on Fatih's computer (estimate). In that measurement about half of the ragdolls are in the air; with all of them on the ground it can exceed 0.7 ms. After approval, Box3D was measured on this computer: 0.30 microseconds per part in the ragdoll scene on 7 cores, so the same calculation gives about 0.62 ms (estimate). So the target is at the level of that engine and has no spare margin. The build order was set up to see this early.

## Out of scope

These are separate projects. Suggested order: water, realistic vehicles, muscled humans and animals, destruction and dust, sound from physics.

- Water height, currents and buoyancy.
- Engine, gearbox and tire detail. Here there is only a test vehicle.
- Humans and animals that balance with their own muscles. Here there is only a limp body (ragdoll).
- Walls breaking apart, dust and debris. Here rubble consists of ready-made pieces.
- Cloth, soft bodies, a solver on the graphics card, network synchronization, an editor.
- Bit for bit identical results across processor types.

## What counts as failure even if it technically works

- Being fast in the test scene and slow in a full open world.
- Having a good average but hitching the frame at the moment of an explosion.
- Bodies hanging in the air, jittering or being launched for no reason.
- Other systems having to wait for physics or copy its result.
- Bloating with features the game does not need.

## Constraints

- C++20, the rules in `docs/stage-1.md`: no exceptions, no STL containers and no heap during the game, warnings count as errors.
- On console about 7 cores are available to the game, on a handheld 4. The ARM64 build does not break.
- Unreal's source code may be read, not copied.
- CLI jobs write the code and the tests. They have no shell and internet access, which is why the numbers are in the document.

## Approaches considered

1. **Everything on the processor.** Simple, the same on all hardware, the result is ready in the same step. Large amounts of dust and spray choke the processor.
2. **Everything on the graphics card.** Fast with tens of thousands of bodies. The result reaches the processor 1-3 frames late, vehicle and ray queries get harder, and it shares the same card with lighting.
3. **Split.** Everything that affects the game on the processor, things that are only visual on the graphics card.

**Fatih chose the 3rd approach.** At 2,000 bodies the processor and a strong graphics card are level in published measurements, but the graphics card is busy with lighting and the result is needed in the same step. This document describes the processor part of the 3rd approach. A ready-made engine (Jolt, Box3D) was the cheapest approach; Fatih wanted our own engine.

## Fatih's decisions

- Our own physics engine is written, it is the first job, and its measure is efficiency.
- 3rd approach: every body that pushes, stops, injures or is heard is on the processor.
- The target is 2,000 moving bodies and 1,000 near NPCs at the same time. A near NPC moves with a full capsule and gravity, a far one only follows the ground height.
- Systems communicate with each other. A few cores are dedicated to large systems, the rest carry the backbone.
- At least 60 fps, future consoles and ARM.

All of the sections after this are Claude's choice.

## What happens in one step

Physics takes 60 steps per second:

1. New and deleted bodies are processed, and requests from other systems (apply force, move) are applied in a fixed order.
2. Near NPCs walk, and the wheel forces of vehicles are computed.
3. Bodies approaching each other are found, contact points are computed.
4. The solver splits the step into four substeps and corrects velocities and positions in each.
5. The path of very fast bodies is checked so that they do not pass through walls.
6. Positions, collision records and the search tree are written. Bodies at rest are put to sleep.
7. AI, audio and the picture read this result.

Drawing runs at its own rate, interpolates between two steps and is at most one step (16.7 ms) behind. If physics cannot keep up, at most two steps are taken in a frame and the remaining time is discarded: the game slows down briefly, it does not lock up.

## Parts

**Body types.** Static (wall, ground), kinematic (elevator, rotating bridge: its path is given from outside, it is not pushed) and moving. A body can consist of more than one shape.

**World.** A body's place is kept in 64-bit numbers, calculations are done in 32 bits relative to the body. The static world is in 256 meter tiles: height map, placed hulls and triangle meshes. A tile is prepared in advance and does not change in the game. Adding a tile means writing one row to a table; nothing is rebuilt. Moving bodies, sleeping bodies and the static world are in separate search trees.

**Contact.** Shapes: sphere, capsule, convex hull (including box, at most 32 vertices), height map, triangle mesh. A contact that hardly moves is not recomputed. Catching on triangle edges on flat ground is prevented. A fast body is checked against the static world. Two fast bodies passing through each other is not prevented in this version; bullets are computed with rays.

**Solver.** The method is a soft constraint with substeps (soft step). It is stable with a heavy body on top of a light one and in long joint chains, its time is predictable, and it is proven in Box3D. Contacts and joints are divided into colors so that no two of the same color touch the same body, which lets the cores work without locks. Each color is processed in groups of 8 with a single instruction. Box3D solves joints one by one; in ours they are in groups of 8 too: because 1,200 of the 2,000 bodies are ragdoll parts, this is where we expect the largest gain.

**Distribution to cores.** In one step all cores need to wait for each other about 170 times (estimate). With today's `parallel_for` this would take 0.07-0.63 ms (estimate), as much as the whole target. So each core stays inside a single job throughout the step and takes the next block itself.

**Sleep.** Bodies that touch each other and have been still for half a second fall asleep together and leave the moving lists. If something touches them, if the support underneath is removed or if a force is applied, they wake together. When the moving count exceeds 2,000, the sleep threshold of rubble is loosened. This decision looks at the count, not the time, otherwise the result would change in every run.

**Near NPC.** A 1.8 meter, 75 kg capsule. It falls with gravity, climbs slopes up to 45 degrees and 30 centimeter steps, slides off steep slopes, stops at walls and is carried by moving ground. The capsule is moved not by the solver but by walking code that processes 1,000 NPCs in bulk; in Unreal too, a walking character is not moved by the solver. Each NPC sweeps its surroundings once per step and does all its calculation with that list. If there is a moving body next to it, it enters the solver as a 75 kg body: a car slows down when it hits the NPC, and the NPC is thrown. It pushes objects with at most 300 N.

**Far NPC.** Walks like today's crowd and takes its height from the terrain. The near boundary adjusts itself so that at most 1,000 people remain, and does not exceed 70 meters; in a very dense crowd with one person per two square meters it drops to about 25 meters. NPCs around vehicles and explosions also count as near, otherwise a distant car would pass through people.

**Ragdoll.** If a hit changes an NPC's velocity by more than 3 m/s, it turns into a 12-part body. There are at most 100 ragdolls from NPCs at the same time, with at most 25 new ones per step. If there is no room, the place of the farthest ragdoll at rest is used; if there is none, the NPC tumbles as a single capsule. After being at rest for a while it gets up; the getting-up animation is not in this project.

**Test vehicle.** A single 1,500 kg body, four wheels find the ground with rays, with springs and a friction limit. It is enough for driving among people and rubble.

## Communication with other systems

- The place of a body managed by physics is kept in one place. The position component in the ECS is an exact copy of it, and only the physics bridge writes it.
- The result is kept in three memories in rotation: the one being written, the last finished step and the one before it. Nobody takes a lock and nobody sees half-written data.
- **Collision record:** who, whom, where, in which direction, how strongly, at what speed, which materials. **Friction record:** force, speed and duration for ongoing sliding and rolling. At most 1,024 and 512 records per step. On overflow the weakest are dropped and their count is written.
- Ray, shape sweep and overlap queries are called in bulk and are free from every core once the step is finished.
- Requests are written to a separate list on each core and applied in a fixed order at the start of the next step.
- Later, the message system between all objects will read these records.

## Cores

Fatih wants large systems to run on their own cores. Physics is written to work in both layouts:

- **Everyone first:** Physics runs on all cores, and the other systems start when it finishes. Part 1 is done with this, because right now there is no AI or audio to run at the same time as physics, and an idle core would be wasted.
- **Dedicated:** Physics runs on its own four cores while the rest carry the backbone at the same time. It is measured at the end of part 2, with a crowd of 100,000 and drawing running together.

Whichever shortens the whole frame stays. The only thing that can be said without measuring is that physics itself will take about 1.55 times longer on four cores (from the Box3D measurement). The dedicated layout gains only if the other cores find work during that time.

## Memory and upper limits

32,768 bodies, 4,096 moving bodies (including NPC bodies), 98,304 contact pairs, 65,536 contact manifolds, 8,192 joints, 1,024 near NPCs. All of it is allocated at startup: 64 MB for bodies, 128 MB for the static world. When a limit is exceeded the engine does not crash; it drops in a fixed order, counts and reports. The only exception is the request list: 16,384 requests per step can only fill up through a bug, and the program stops, as in the ECS. 2,000 moving bodies is the time target, 4,096 is the memory limit.

## How we will know it is correct and fast

- **Comparison with calculation:** free fall, friction on a slope, pendulum, collision, spinning body.
- **Behavior:** stack, ragdoll joint, not passing through walls, not catching on flat ground, sleep and waking, 1,500 kg resting on 10 kg.
- **Sameness:** same result with 1, 2, 7 and 32 workers. The 8-wide code is bit for bit the same as the plain version of the same code.
- **The tests themselves:** each of about ten deliberately broken versions is caught by at least one test.
- **Speed:** six fixed scenes, 1, 4, 7, 8 and 16 cores. The average, the slowest 1% and the worst step are written separately.
- **Chaos:** both engines read the same scene file. A separate program measures penetration, drift and joint error. The fastest setting of each engine that passes these limits is compared.
- **Box3D (Fatih gave permission):** runs in the same scenes as a yardstick, does not go into the engine. It replaces estimates with numbers measured on Fatih's computer.

## Build order

**Part 1: core**

| Step | What is seen when done | Limit |
|---|---|---|
| 1. Math and the 8-wide layer | AVX2 and the plain version are bit for bit the same, ARM64 builds | |
| 2. Boxes, contact, solver, distribution to cores | The time of pyramids with 1,980 boxes | If it exceeds 0.40 ms on 7 cores, stop and fix |
| 3. Physics scene in the viewer | The pyramids fall down | |
| 4. Capsule, sphere, joint, ragdoll | 160 ragdolls fall on flat ground | Joint gap at most 3 cm |
| 5. Sleep and waking | 20,000 sleeping bodies, on flat ground | 0.06 ms |
| 6. Terrain, rubble hulls, triangle meshes, fast bodies, queries | A pile of rubble and ragdolls on terrain, 100,000 static shapes | Nothing passes through a wall, the sleeping world is still 0.06 ms |
| 7. Records, requests, ECS bridge | Collisions flash on screen | |
| 8. Chaos comparison | Speed and stability table | 1.5 times target |

Work stops here, the result is shown to Fatih, and approval for part 2 is requested.

**Part 2: living scene**

| Step | What is seen when done | Limit |
|---|---|---|
| 9. NPC walking | 1,000 people in the test town | 0.29 ms, again in step 10 |
| 10. Near and far NPCs, pushing, switching to ragdoll | A crowd of 100,000 on the hills | |
| 11. Test vehicle | The car drives over rubble and hits a person | |
| 12. Target scene and explosion, speeding up | 2,000 bodies and 1,000 NPCs together | 0.58, 1.15 and 2.3 ms |
| 13. Dedicated core experiment | Comparison of the two layouts | |

**Order if the target is missed:** (1) the slowest part is sped up, at most five rounds; (2) far ragdolls go down to fewer parts; (3) the console limit is reduced to 1,500 moving bodies; (4) only after this is a solver on the graphics card discussed. The handheld's limits are chosen after the 4-core measurement.

## Cost (estimate)

| | Credit | Time |
|---|---|---|
| Part 1 | $40-60 | 4-9 hours |
| Part 2 | $25-45 | 3-7 hours |

Calculated from the cost per job and the speed of the previous two stages. About $130 is left of the 31-day $180 limit.

## Risks

- **Worst step.** In the explosion hundreds of bodies wake at once. Registering new contacts and assigning colors are single-core work and may exceed 4 ms on console. This step is measured separately from the start. Measures: ragdolls start 25 per step, only the torso and head of a ragdoll are looked at in the fast body check, a time limit for single-core work.
- **NPC budget.** Never measured, it may double in a crowded town. Measure: the result of the surroundings sweep is used for several steps, and those outside the nearest 300 people are computed 30 times per second.
- **Cache.** The data touched in one step is about 4.3 MB (estimate); one core cluster of the console has 4 MB. The data size is measured in every scene.
- **Conversion factor.** Because of the error margin in going from the computer to the console, no promise is made for the console, a range is given.

## Left to whoever writes the code

File and naming layout, how the tree is refreshed (at most 0.05 ms on 7 cores), the number of colors and blocks, the algorithm that produces the convex hull, the exact layout of the scenes, the colors of the viewer. The constants in `docs/physics-details.md` are starting values: they can be changed by measurement and with the reason written down. Test thresholds change only with a written reason.
