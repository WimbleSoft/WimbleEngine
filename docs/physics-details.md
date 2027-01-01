# Physics core: constants and formats

The supplement that whoever writes the code needs alongside the design `docs/superpowers/specs/2026-12-28-physics-engine-design.md`. The stage contract comes out of this. The numbers are starting values: they change by measurement, with the reason written down. The source of the solver constants and many ideas is [Box3D](https://github.com/erincatto/box3d) (MIT); no code is copied.

Units are meters, kilograms, seconds. Y is up. Gravity 9.81. Step `dt = 1/60`, substep `h = 1/240`.

## Layout and dependencies

- `core/simd.h`: 8-wide `f32x8`. One register in AVX2, two in NEON, plain `float[8]` in the tests. `<immintrin.h>` and `<arm_neon.h>` only here; the allow list in `docs/stage-1.md` changes accordingly. AVX2 and FMA are checked at startup. `CMakeLists.txt` currently gives `/arch:AVX2` only to `release`; the first job adds it to all x64 presets.
- Only addition, multiplication, division, square root and explicitly written FMA are used. No `rcp`, `rsqrt` or the C library's `sin`/`cos`, we have our own version. AVX2 and `float[8]` must be bit for bit the same. Identical bits are not required for NEON, we have no ARM processor at hand.
- `math/`: vector, quaternion, matrix. `physics/`: knows core, memory, jobs and math, does not know the ECS. `physics/cook/`: convex hull, triangle tree, edge flags, tile generation; runs at load time and uses the caller's memory. `physics_ecs/`: thin bridge that knows both.
- New memory tags: `physics` 72 MB (64 until 1 January 2027), `physics_geometry` 128 MB.

## Data

- **Body type:** static, kinematic, moving. A kinematic body's velocity is given from outside; contact impulses are not written to it, but its position delta advances every substep. It is solved with the softness of a static body, counts as static in the color mask, and while moving does not let what it touches sleep. At most 32 shapes per body, 65,536 shapes for bodies. A contact's key is the numbers of the two shapes; on the static side it is tile, piece and sub-shape.
- **Position record, exactly 64 bytes:** position `f64[3]`, rotation `f32[4]`, velocity `f32[3]`, angular velocity `f32[3]`. Indexed by the body number, which does not change. Entity, shape and flags are in separate arrays.
- **Three copies:** step `k` reads copy `k-1` and writes copy `k`. Drawing interpolates between the last two finished steps, so a third copy is needed while physics runs at the same time as other systems. A body that stops is written for two more steps so that the copies are the same. Step `k+1` does not start before the readers of copy `k-2` have finished. The moving tree has two copies. The tile table, the sleeping trees and the shape arrays have a single copy and change only at the step boundary, while no query is running.
- `f64` exists only in positions, query origins and query results. The relative position of a pair is built once with `f32(positionB - positionA)`.
- **Solver body, 64 bytes:** velocity, angular velocity, position delta, flag, rotation delta. Number 0 is the static world and is never written.
- **Link:** `BodyRef{u32 index, u32 generation}` in the ECS, entity number in the body. The component is added when the entity is created and only filled in later. The position component in the ECS is `Pose{f64 position[3]; f32 rotation[4];}`, defined in `math/`, and for an entity with a body only the bridge writes it. Drawing takes the difference to the camera from the `f64` position and builds the 32-bit matrix itself. `samples/crowd` and its `Transform` stay as they are, the target scene is a new sample.
- A contact pair is about 128 bytes, a contact manifold about 192. A sleeping contact stays in place, moving ones are kept in a separate index.

## Order of one step

Requests, created and deleted bodies, tile changes (at most 2) · collecting the requests of NPCs and vehicles · NPC walking · vehicle forces · merging pushes and wake-ups · pair search · contact · solver · fast body check and writing positions · pushing apart what is too deep · reading back to NPCs, switching to ragdoll · tree · records · sleep · the bridge writing to the ECS · `Schedule::update`.

The step runs on the `JobSystem` it is given and does not know whether it has all workers or one group. In the dedicated core experiment this is a second `JobSystem` instance set up from its own thread; for that, `JobSystemDesc` takes a core mask in step 13, because today's placement puts two small systems in the same group. In that layout the bridge's reading and writing are done in the main system while `Schedule::update` is not running. Idle workers helping the backbone is added only if the experiment requires it.

## Solver

- Substep: integrate velocities, warm start, solve with bias (in contacts only the normal), integrate positions, solve without bias (normal, twist, friction). Restitution once at the end. The warm start adds to each body once what all its constraints did to it in the last substep. A joint's arms and axes turn in between: the torque that is missing from it because of that is subtracted before the joint is solved, otherwise fast limbs gain energy.
- Softness: between two moving bodies one sixth of the substep rate (40 Hz at 4 substeps, 60 at 6 and above) and damping 10; deeper than 5 mm it stiffens with the slope of 60 Hz. With a static body 60 Hz and damping 5, in joints half of the substep rate (30-120 Hz) and damping 1. The constants are in `tuning.h`. Why 40: at 50 and 60 Hz a tall stack drifts with 4 substeps, at 30 a limb under a heavy load penetrates 4 cm (measured 31 December). Push-out velocity is at most 3 m/s in contacts, at most 10 m/s at the joint point (3 m/s would leave the joint open in an impact). Cone, twist and hinge limits are corrected at no more than 10 rad/s. `w = 2*pi*hz`, `a1 = 2*damping + h*w`, `a2 = h*w*a1`, `bias = w/a1`, `mass = a2/(1+a2)`, `impulse = 1/(1+a2)`.
- Limits: 400 m/s, 45 degrees per substep. Restitution above 1 m/s. Friction `sqrt(a*b)`, restitution the larger one. Per manifold, a single 2D friction at the center and one twist row.
- Gyroscopic term for a long spinning body: one implicit iteration per substep if the principal inertias differ by more than 20%.
- Joints: spherical (cone, twist limit, friction torque) and hinge (limit, friction torque). Joints are also in groups of 8 per color and type.
- **Color:** `u32` mask per body. Two moving bodies take the smallest free color, a contact with a static body takes the largest free color. If there is no room, the overflow set, which is solved on a single core and first. The color is given to the manifold, not to the pair, otherwise two manifolds of the same pair would fall into the same group of eight. Colors persist between steps; they are renewed in number order when a manifold appears or disappears, or when one of the bodies falls asleep or wakes.
- **Distribution:** a single job per core per step. The stages are written to a flat array in advance (type, color, first block, block count, remaining counter). The solver's stages are written and opened by the single-block stage that merges the colors, because the counts are known only after contact. A worker takes its own blocks first, then the remaining ones. A block's mark holds the stage number and is taken with CAS from its previous value, so a late worker cannot do the work of an old stage. The last worker to finish the stage opens the next one and skips those with no blocks; there is no fixed manager. `submit`, `wait` or `parallel_for` is not called from inside a stage, it would deadlock. A block is at least 4 groups of eight or 32 bodies. On long waits the thread yields to the operating system, and this is counted.
- **Sameness:** everything that changes the structure (contact begin and end, color, sleep, wake, record) is collected in a bit set per worker, merged, and applied in number order. New pairs that have no number yet are collected in worker lists, sorted by key and then numbered. No floating-point summation is done across workers.

## Contact and fast bodies

- Sphere and capsule pairs with closed formulas. Hull against sphere and capsule with GJK, with SAT when overlapping. Hull against hull and triangle with SAT: first the previous step's separating axis, then faces, then edges with the Gauss map. An edge is chosen if it beats the face by 2.5 mm. At most 4 points per manifold, on terrain at most 4 manifolds per pair.
- A contact is created 20 mm before touching; the rest distance is 0 for every pair. The contact of a fast pair that will touch within the step is searched at the moment of touching and created in advance; a pair that will penetrate less than 10 mm at the end of the step (a grazing one) is not created in advance. This prediction is not made against terrain and triangle meshes.
- Reuse: if the relative motion is below `min(40 mm, 0.5 * small inner radius)`, a quarter of that for a contact at a single point of two edges, the manifold is not recomputed, only its distance is updated. A pair with no contact point is recomputed when its relative motion exceeds `recorded distance - 20 mm`.
- **Separation:** contact points are chosen once per step. A body that turns fast, or is hit by a neighbor after that, can land on a corner that is not among them. At the end of the step the pairs with a free body (moving, without joints) that are more than 20 mm deep are pushed apart until 8 mm are left. Only the pose changes, the velocity is the business of the next step's contact. Those that are pushed into another neighbor push it in the next round, at most 8 rounds. Pairs already deeper than 30 mm at the start of the step were created that way and come apart at the contact's speed. A pair goes back to the side on which it was at the start of the step, and the path of a pushed body is swept like that of a fast one, so nothing comes out at the other side of a thin wall. Two cheap tests, how far the pair moved and the separation along its known axis, leave about 140 of the 24,000 pairs of the drum for the full computation, and about 3 are too deep. The limits are in `tuning.h`.
- Internal edges: cooking writes for every triangle edge whether it is flat, concave, convex or open (below 5 degrees is flat). On a flat or concave edge the triangle's own normal is used.
- Fast body: one whose motion in the step, including the path its farthest shape takes through rotation, exceeds `min(0.5 * inner radius, 0.10 m)` is swept against the static world. In a ragdoll only the pelvis, chest and head. Because a fast body cannot pass through terrain, lifting is only a last resort: a body whose center crossed the terrain from above to below in that step, and whose center is inside one of its shapes, is put back on the surface. A body that entered through a hole or was created below the terrain is not touched.
- If the closing speed of two vehicles exceeds about 50 m/s they may pass through each other; this is a known limit.

## World

- Tile 256 m, height spacing 1 m, `u16` heights with a step of 1/128 m, 259 x 259 samples with the neighbor border. The diagonal is always between (x,z) and (x+1,z+1). Contact, NPC and drawing use the same decoding function. Material is `u8`, 255 is a hole.
- Inside a tile, 32 bits and relative to the tile corner. A rotating 16 x 16 tile table. A body on a tile that has no ground is suspended, not deleted.
- A static piece is an instance of a hull or triangle mesh placed in a tile (position, rotation, shape, material) and does not use up a body number. At most 100 bytes including its share in the tree.
- Sleeping bodies are in a small tree per tile. The moving tree holds only awake bodies and near NPCs.
- Pair search only for a body that leaves its enlarged box: margin `0.10 * radius`, between 2 and 4 cm, plus three steps of velocity.

## Material

The counterpart of PhysicsMat in Unreal, requested by Fatih (28 December).

- A table of 255 rows per world: `world.set_material(id, {.friction, .restitution, .friction_combine, .restitution_combine})`. The default for every row is friction 0.6 and restitution 0. 255 is a hole.
- Where a number is given: shape (`ShapeDesc::material`), body (`world.set_body_material`), every triangle in a triangle mesh (the array given to `cook_mesh`), every 1 m square on terrain.
- If two surfaces want different rules, the priority is: geometric mean < average < minimum < multiply < maximum. The default is geometric mean for friction and maximum for restitution. A surface with restitution 0 that wants to reduce bounce must choose multiply: the default maximum beats minimum.
- When the table changes, an awake contact takes the new value in the next step; sleeping ones are not woken. When a body's number changes, those on top of it wake.

## Sleep

- A body whose fastest point stays below 0.05 m/s for 0.5 seconds is at rest. Once every 8 steps the groups touching each other are found; if the whole group is at rest it falls asleep together.
- A body flagged as rubble counts as at rest at 0.1 seconds and 0.3 m/s once the moving count (excluding NPC bodies) exceeds 2,000.
- A group that wakes comes back with its stored impulses. If the 4,096 limit is full the group does not wake and behaves as static until room opens. Pair limit 98,304, manifold limit 65,536; a slot is taken when the pair touches. When the manifold limit is full, manifolds with the static world are kept and the moving pairs with the largest numbers are dropped.

## NPC and ragdoll

- Capsule 1.8 m, radius 0.30 m; the collision body starts 0.35 m above the feet, so a step needs no separate handling. Ground with 5 vertical rays, `normal.y >= 0.70`. The foot approaches the ground by at most 5 cm per step.
- The surroundings are swept once per step: at most 64 triangles, 16 bodies. At most 8 planes, at most 8 iterations. On the ground, plane normals are flattened to horizontal, and those with a horizontal part below 0.2 are skipped. Falling speed at most 50 m/s.
- NPCs push each other with at most 4 neighbors, up to 2 cm per step. Steering stays in the crowd system.
- An NPC whose sweep finds an awake body enters the solver for that step: mass 75 kg, does not rotate, no gravity, contacts only awake bodies, does not prevent sleeping, wakes nobody. The velocity difference from the solver is added to the NPC.
- Pushing: a total of `300 N * dt` for all bodies. The NPC enters the solver with the part of its walking velocity directed at the body removed, otherwise contact and pushing would both do the same work twice. It wakes a sleeping body only if it will overcome friction.
- The near boundary comes from counting distance to the player in 1 m bins: in at 850 people and at most 60 m, out at 1,000 people and at most 70 m, stays near for at least 1 second. Crowd cells closer than 6 m to a moving vehicle or an explosion are marked, and those inside also become near; at most 300 places are reserved for these, and the player's share shrinks by that much.
- Ragdoll, kg: pelvis 8.4, abdomen 12.2, chest 12.0, head 5.2, upper arm 2.0, forearm 1.7, thigh 10.6, lower leg 4.3 (arms and legs in pairs). Spherical joints: waist and back 25/15 degrees, neck 40/40, hip 60/20, shoulder 80/45. Hinges: knee 0-130, elbow 0-140.
- Trigger: `hit = 0.75 * hit + velocity difference`, 3 m/s and above. At most 25 NPCs per step, the rest in later steps; the limit is only for those converted from an NPC. Landing faster than 7 m/s and getting stuck also trigger it. A ragdoll that has been at rest for the last 1 second and is at least 2 seconds old gets up.

## Test vehicle

Body 4.4 x 1.8 x 0.9 m, 1,500 kg, center of mass 0.5 m. Wheel radius 0.35 m, 3 rays per wheel. Spring 1.5 Hz, damping 0.4 and 0.7, travel 0.25 m. Drive 6 kN, brake 12 kN, total limit `1.0 * N`. The force is computed once at the start of the step. The reaction given to the body underneath is at most twice that body's weight.

## Records

- **Collision, 64 bytes:** two entities, place (`f32` relative to the `f64` origin in the frame header), normal, normal impulse, approach speed, sliding speed and direction, two materials, two piece numbers, flag. Threshold: 0.5 m/s and 0.05 J.
- **Friction, 64 bytes:** contact key, two entities, place, normal force, friction force, sliding speed, travel speed, direction, materials, duration. Threshold: 1 N and 0.1 m/s sliding or 0.3 m/s travel.
- Directions are compressed to 4 bytes, which is how 64 bytes is enough. Records are written in contact number order. On overflow those with the lowest energy are dropped. NPC state changes (staggered, fell, landed, rose) are a separate small array.
- Requests: force, impulse at a point, setting velocity and waking are 48 bytes (body, type, eight `f32`). Moving is 64 bytes in a separate list, with an `f64` position. The order key is not in the record but at the start of the chunk, as in the ECS commands. At most 16,384 in total, exceeding it is a `WIMBLE_CHECK`. Adding a body is not a request: the entity is given a `BodyDesc` component, and the bridge builds the body in row order at the start of the step. If there is no room the entity stays without a body, and it is tried again in the next step. The bridge deletes a body whose entity has died at the start of the step, in body number order.

## Test thresholds

| Test | Threshold |
|---|---|
| Free fall, 2 seconds | At most 1 mm from the substepped formula |
| Friction 0.5 | Less than 1 cm in 10 seconds at 25.5 degrees, 3.22 m ±2% in 2 seconds at 35 degrees |
| Pendulum, 1 m, 10 degrees | Period 2.01 s ±1%, joint gap at most 2 mm |
| Momentum, 200 bodies, 10 seconds | Drift less than one in 10 thousand of the total |
| Spinning thin rod | Energy grows by at most 1% in 10 seconds |
| 10 boxes and a 55-box pyramid, 30 seconds | The top drifts at most 1 cm horizontally |
| 1,500 kg on top of four 10 kg pieces of rubble | Less than 2 cm penetration (about 1 cm by calculation), settles in 2 seconds |
| Rest gap, single body on static ground | -2 mm to +0.5 mm between surfaces |
| Ragdoll | At the moment of impact, joint gap at most impact speed x substep (4.2 cm at 10 m/s, 3.8 measured), 5 mm at rest. An arm left under the body passes the load through the elbow, 3.6 mm measured; 0.4 mm in those lying free |
| Passing through a wall | 10-200 m/s, 10,000 shots, zero passes |
| Frictionless sliding on flat triangles, 10 m/s | Vertical speed at most 0.05 m/s, speed loss at most 1% |
| Reuse | 95% of the manifolds in a settled box stack |
| Sleep | The stack sleeps within 5 seconds, the bits are the same 600 steps later |
| Cost of sleeping bodies | Solver difference below 5% between 0 and 20,000 sleeping |
| World size | Step difference below 5% between 1,000 and 1,000,000 static pieces (without a height map) |
| Distance | Same stack at 100 km, at most 2 mm difference |
| NPC | Climbs 40 degrees and 30 cm, does not climb 50 degrees and 40 cm, enters a wall by at most 2 cm |
| Car hits an NPC at 10 m/s | The car slows by 3-7%, the NPC becomes a ragdoll within 4 steps |
| Synchronization, 170 empty stages, 7 workers | Less than 0.05 ms |
| Sameness | 1, 2, 7, 32 workers, 600 steps, same hash |
| Memory | 0 heap, 0 commit in 300 steps after warm-up |

A threshold that does not hold is first verified with a slow but simple method, then changed with its reason. The test itself is tested too: about ten broken versions, such as a reversed friction sign, a skipped color, a missing warm start and a missed wake-up, must be caught.

## Scenes and measurement

| Scene | Contents |
|---|---|
| S1 | 36 pyramids of 55 boxes (1,980), sleep off |
| S2 | 2,000 mixed convex hulls in a rotating drum. The drum is a single kinematic body built from plates |
| S3 | 160 ragdolls (1,920 parts) falling on sloped terrain. With flat ground in step 4, with terrain after step 6 |
| S4 | A single pile of 2,000 pieces of rubble on terrain, 8-20 vertices |
| S5 | 100,000 static shapes, 20,000 sleeping, 10 moving. Without static shapes in step 5; the tile table arrives in that step |
| S6 | Target scene, 960 steps: 1 km² of terrain, 10,000 sleeping, 1,000 NPCs, 30 vehicles, 50 ragdolls. At step 300 an explosion wakes 770 pieces of rubble and turns 50 NPCs into ragdolls within two steps: 2,000 moving bodies |

- Every scene 5 runs. Because the runs are bit for bit the same, the median of each step over the 5 runs is taken, then the average, the slowest 1% and the worst step are written. In S6 the first 60 steps are discarded, 61-299 calm, 300-419 explosion, 420-960 settling. The average target applies to the explosion phase, the slowest 1% (the ninth slowest step) and the worst step apply to 61-960.
- NPC time: sweep, walking, near and far selection (selection arrives in step 10). Everything else, including the NPCs' bodies in the solver and the bridge's writing, is body time.
- For every step the stage times, moving bodies, contacts, joints, colors, dropped records, the time of single-core work and bytes touched are written.
- The gate measurement is on the 32 MB group of the 9950X3D, one thread per physical core: `0x15550000` for 7, `0x55550000` for 8. Additional: the 96 MB group and 4+3 split over two groups (`0x00150055`). Both back to back and at 60 steps per second.
- Console conversion: `2 ms * 0.68 * 0.641 * 3.5 / f`. `f` is the GHz measured under load, 0.58 ms with an assumption of 5.3. `f` is written with every result.
- Limit for work done on a single core: 0.06 ms in a calm step, 0.20 ms in the explosion.
- The viewer currently takes at most 4 steps per frame and does not know interpolation. The physics scene wants at most 2 steps, and the `Scene` interface also takes the interpolation ratio.

**Chaos:** `bench/unreal` is extended and reads the same binary scene file, S1-S4. With the default setting and with `p.Chaos.Solver.PartitionManager.Partitioning` on, 4-24 position iterations. On our side 2, 4, 6, 8 substeps. A separate referee program that reads the positions measures penetration, drift, joint error and jitter. Limits: after settling, penetration at most 10 mm in 99% of the contacts and more than 30 mm in none; in S1 the top box drifts at most 1 cm horizontally in 10 seconds; in S3 99% of the joint gap is 5 mm and the largest 30 mm (the two steps after the impact step are not counted, in both engines); in the last 2 seconds the median of the speeds is at most 0.02 m/s. Because S2 never settles, only penetration is looked at there. The fastest setting of each engine that passes these limits is compared. Decision: the geometric mean of the speed ratios over the four scenes is at least 1.5, with none below 1 in any scene. If Chaos cannot pass a scene with any setting, its most stable setting is taken and this is written. The time and error of all settings are published.

## Not in this version

To be proposed in part 2: rolling resistance. Needed for vehicles.

Rolling resistance (angular damping instead), trigger volumes (overlap query instead), weld and motor joints, moving triangle meshes, solver contact between NPCs, substep count per body, long record ring (comes with the audio thread), tile loading thread. Rays do not hit a far NPC; if needed, the crowd grid is queried separately.
