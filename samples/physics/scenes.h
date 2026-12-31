#pragma once

#include "wimble/physics/types.h"
#include "wimble/physics/world.h"

// The scenes shared by the tests, the benchmark and the viewer.
namespace samples::physics {

// What receives the bodies of the scene: the physics world itself or a caller that turns them into entities.
// body.shapes lives only during the call, the hulls in it (Hull) for the whole program.
class BodySink {
public:
    using Add = void (*)(void* context, const wimble::physics::BodyDesc& body);

    BodySink(wimble::physics::World& world); // WIMBLE_CHECK if there is no space
    BodySink(void* context, Add add) : context_(context), add_(add) {}
    void add(const wimble::physics::BodyDesc& body) const { add_(context_, body); }

private:
    void* context_;
    Add add_;
};

// S1: a floor with its top at y = 0 and on it pyramids with a base of base boxes. Boxes are 1 m, neighbors touch
// exactly. S1 itself is 36 pyramids with a base of 10 boxes, 1,980 boxes. First the ground is added, then the boxes
// pyramid by pyramid, from the bottom up; if the world is empty the numbers start at 0.
void build_pyramids(const BodySink& world, wimble::u32 pyramids, wimble::u32 base);

// Only in a world built with build_pyramids, with the same counts and between steps: the bottom row of each pyramid is
// pulled sideways, in the z direction, at 20 m/s, and the ones above collapse.
void topple_pyramids(wimble::physics::World& world, wimble::u32 pyramids, wimble::u32 base);

// Only in a world built with pyramids that have a base of 10 boxes, and between steps: adds 500 kg cubes moving at 60
// m/s in the -z direction from in front of the pyramids. They go to the frontmost pyramids of the middle four columns,
// their numbers continue after the last box. front_z is the front face of those pyramids, the default is S1's.
inline constexpr wimble::u32 thrown_box_count = 4;
inline constexpr wimble::f32 thrown_box_half_size = 1.0f;
void throw_boxes(const BodySink& world, wimble::f64 front_z = 8.0);

// Advances until all bodies are asleep or most_steps steps have been taken. Returns the steps taken.
wimble::u32 run_until_asleep(wimble::physics::World& world, wimble::JobSystem& jobs, wimble::u32 most_steps);

// The bodies of S5: a floor, sleeping pyramids with a base of 10 boxes (at most 2,000) and in the corridors between
// them
// balls that never stop rolling (at most 10). The limit of moving bodies does not hold all boxes at once: they are
// added block by block and put to sleep. S5 itself is 2,000 pyramids and 10 balls, with the default limits.
//
// With has_ground no floor body is placed: the caller has provided ground with its top at y = 0 through tiles.
void build_sleeping_field(wimble::physics::World& world, wimble::JobSystem& jobs, wimble::u32 piles, wimble::u32 balls,
                          bool has_ground = false);

// Only as much memory as S1 needs, including its collapsed state and the thrown boxes, sleeping is off.
[[nodiscard]] wimble::physics::WorldDesc pyramid_world();

} // namespace samples::physics
