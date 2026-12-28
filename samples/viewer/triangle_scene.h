#pragma once

#include "viewer/scene.h"

namespace wimble::viewer {

// Arayüzün en küçük denemesi. Simülasyonu ve kare başına yüklemesi yok, süreleri sıfırdır.
class TriangleScene final : public Scene {
public:
    [[nodiscard]] bool init(gpu::Device& device) override;
    [[nodiscard]] bool resize(u32 width, u32 height) override;
    [[nodiscard]] u32 max_steps() const override { return 4; }
    [[nodiscard]] u64 advance(u32 steps, f32 alpha) override;
    [[nodiscard]] u64 record(gpu::CommandList& list, gpu::TextureHandle target) override;

private:
    gpu::Device* device_ = nullptr;
    gpu::PipelineHandle pipeline_;
    gpu::BufferHandle vertices_;
    bool uploaded_ = false;
};

} // namespace wimble::viewer
