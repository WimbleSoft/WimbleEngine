#pragma once

#include "wimble/core/types.h"

#include <vector>

namespace wimble::test {

struct ReferenceAgent {
    f32 x = 0;
    f32 z = 0;
    f32 velocity_x = 0;
    f32 velocity_z = 0;
    f32 goal_x = 0;
    f32 goal_z = 0;
    u32 goal_count = 0;
    f32 pref_speed = 0;
    f32 matrix[12] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0};
};

// The scene in docs/stage-1.md written plainly: one thread, no ECS. The only code it shares with samples/crowd is the
// random number generator. What matters is not that it is fast but that it can be compared with the contract line by
// line.
struct ReferenceCrowd {
    explicit ReferenceCrowd(u32 count);

    void step();

    f32 side;
    std::vector<ReferenceAgent> agents; // the order is the agent number
};

} // namespace wimble::test
