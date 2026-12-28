#pragma once

#include "wimble/core/types.h"
#include "wimble/gpu/device.h"

namespace wimble::viewer {

// Kaynaklar aygıta aittir, onunla birlikte silinir.
class Scene {
public:
    [[nodiscard]] virtual bool init(gpu::Device& device) = 0;
    // Hedefin boyu. İlk kareden önce ve her değişiklikte, kareler arasında çağrılır. Kaynak kurulamazsa false.
    [[nodiscard]] virtual bool resize(u32 width, u32 height) = 0;
    // Gerçek zamanda bir karede atılacak en çok adım.
    [[nodiscard]] virtual u32 max_steps() const = 0;
    // 1/60 saniyelik adımlar. alpha, çizilecek anın son iki adımın arasındaki yeri: 0 önceki, 1 son adım. Kullanmayan
    // sahne son adımı çizer. Kamera da toplam adım sayısından hesaplanır. Simülasyonun süresini döner, ns.
    [[nodiscard]] virtual u64 advance(u32 steps, f32 alpha) = 0;
    // Açık karede çağrılır. target color_target kullanımında gelir ve öyle kalır, önceki içeriği yoktur.
    // Yükleme belleğine yazmanın süresini döner, ns.
    [[nodiscard]] virtual u64 record(gpu::CommandList& list, gpu::TextureHandle target) = 0;

protected:
    Scene() = default;
    ~Scene() = default;
    Scene(const Scene&) = delete;
    Scene& operator=(const Scene&) = delete;
};

} // namespace wimble::viewer
