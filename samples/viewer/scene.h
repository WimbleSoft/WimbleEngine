#pragma once

#include "wimble/core/types.h"
#include "wimble/gpu/device.h"

namespace wimble::viewer {

// The resources belong to the device and are released with it.
class Scene {
public:
    [[nodiscard]] virtual bool init(gpu::Device& device) = 0;
    // The size of the target. Called before the first frame and at every change, between frames. False if a resource
    // cannot be created.
    [[nodiscard]] virtual bool resize(u32 width, u32 height) = 0;
    // The most steps to take in one frame in real time.
    [[nodiscard]] virtual u32 max_steps() const = 0;
    // Steps of 1/60 second. alpha is where the moment to draw lies between the last two steps: 0 the previous, 1 the
    // last step. A scene that does not use it draws the last step. The camera is computed from the total step count
    // too. Returns the time of the simulation, ns.
    [[nodiscard]] virtual u64 advance(u32 steps, f32 alpha) = 0;
    // Called in an open frame. target arrives in color_target use and stays so, it has no previous contents. Returns
    // the time of writing to upload memory, ns.
    [[nodiscard]] virtual u64 record(gpu::CommandList& list, gpu::TextureHandle target) = 0;

protected:
    Scene() = default;
    ~Scene() = default;
    Scene(const Scene&) = delete;
    Scene& operator=(const Scene&) = delete;
};

} // namespace wimble::viewer
