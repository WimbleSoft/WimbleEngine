#pragma once

#include "wimble/ecs/entity.h"
#include "wimble/ecs/query.h"
#include "wimble/ecs/world.h"
#include "wimble/jobs/job_system.h"
#include "wimble/math/pose.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/types.h"
#include "wimble/physics/world.h"

namespace wimble::physics_ecs {

// Entity'nin gövdesi. generation 0 ise henüz yok.
struct BodyRef {
    u32 index = 0;
    u32 generation = 0;

    [[nodiscard]] physics::BodyId id() const { return {index, generation}; }
};

// Yalnızca köprü ekler ve kaldırır: BodyRef'i boş duran entity, ölen birinin eksildiğini gizlemesin.
struct HasBody {};

// Kayıtlardaki user alanı. 0 (karo) geçersiz entity verir.
[[nodiscard]] inline u64 user_of(Entity entity) {
    return (static_cast<u64>(entity.generation) << 32) | entity.index;
}
[[nodiscard]] inline Entity entity_of(u64 user) {
    return {static_cast<u32>(user), static_cast<u32>(user >> 32)};
}

// Entity Pose, BodyRef ve physics::BodyDesc ile doğar. Köprü gövdeyi kurunca BodyRef'i doldurur, BodyDesc'i kaldırır;
// fizik dünyasında yer yoksa BodyDesc kalır ve her adım yeniden denenir. BodyDesc'i yeniden eklemek gövdeyi baştan
// kurar, BodyRef'i kaldırmak siler. BodyDesc'in gösterdiği şekiller gövde kurulana kadar yaşamalı.
//
// Köprünün dünyasında bütün gövdeler köprüden doğar ve silinir, gövdesi olan entity'nin Pose'unu yalnızca köprü yazar.
// İki çağrı da sistemlerin dışında, adımın hemen öncesinde ve sonrasında yapılır.
class Bridge {
public:
    // İki dünya da kurulmuş olmalı ve köprüden uzun yaşamalı.
    void init(World& entities, physics::World& bodies);
    // Ölenler gövde numarası, doğanlar satır sırasıyla. İkisi de yoksa uyuyan cisim sayısından bağımsızdır.
    void before_step(JobSystem& jobs);
    // Yalnızca konumu değişmiş olabilecek gövdelere dokunur.
    void after_step(JobSystem& jobs);

private:
    void remove_bodies();
    void create_bodies();
    void write_pose(u32 body);

    World* entities_ = nullptr;
    physics::World* bodies_ = nullptr;
    Arena memory_;
    Entity* born_ = nullptr;
    u32 born_capacity_ = 0;
    usize body_count_ = 0;
    Query<const physics::BodyDesc, With<Pose, BodyRef>> pending_;
    Query<const BodyRef, With<HasBody>, Without<physics::BodyDesc>> linked_;
};

} // namespace wimble::physics_ecs
