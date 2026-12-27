#pragma once

#include "support/job_scope.h"
#include "wimble/core/types.h"
#include "wimble/ecs/schedule.h"
#include "wimble/ecs/world.h"

namespace wimble::test {

// Testlerin ortak bileşenleri. Dolgu baytı olan yok, özet bütün baytlara bakar.
struct Id {
    u64 value;
};
struct Number {
    u64 value;
};
struct Position {
    f32 x;
    f32 z;
};
struct Velocity {
    f32 x;
    f32 z;
};
struct Bytes3 {
    u8 values[3];
};
struct Aligned {
    alignas(64) u8 values[64];
};
struct Large {
    u32 values[750]; // chunk'a birkaç tane sığar
};
struct Huge {
    u8 values[9000]; // chunk'a bir tane sığar
};
struct Tag {};
struct OtherTag {};

// Her testin başında çağrılır, tekrarı zararsızdır.
void register_components();

// Chunk sırasıyla entity tutamaçları ve bileşen baytları.
[[nodiscard]] u64 digest(const World& world);

// Entity tablosu ile chunk satırları birbirini gösteriyor mu, sayılar tutuyor mu, boş chunk kalmış mı.
void require_consistent(const World& world);

// Tek entity'li bir dünyada "suspect" adlı tek sistem çalıştırır. body(SystemContext&, World&, Entity). Bileşenler
// önceden kaydedilmiş olmalı.
template <class F>
void run_one_system(const SystemAccess& access, const F& body) {
    JobScope jobs(JobSystemDesc{.worker_count = 1});
    World world;
    world.init();
    const Entity entity = world.create_entity(Number{1});
    Schedule schedule;
    schedule.init(world, *jobs);
    World* const target = &world;
    schedule.add_system("suspect", access, [target, entity, &body](SystemContext& context) {
        body(context, *target, entity);
    });
    schedule.build();
    schedule.update();
}

} // namespace wimble::test
