#pragma once

#include "wimble/core/types.h"

namespace wimble::crowd {

struct AgentId {
    u32 value;
};
struct Position {
    f32 x;
    f32 z;
};
struct Velocity {
    f32 x;
    f32 z;
};
struct Goal {
    f32 x;
    f32 z;
};
// The number of goals reached.
struct GoalCount {
    u32 value;
};
struct PreferredSpeed {
    f32 value;
};
// 3x4, row by row. The last item of each row is the translation.
struct Transform {
    f32 values[12];
};

} // namespace wimble::crowd
