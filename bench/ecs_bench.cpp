#include "bench.h"
#include "wimble/core/assert.h"
#include "wimble/core/platform.h"
#include "wimble/ecs/world.h"
#include "wimble/jobs/job_system.h"
#include "wimble/memory/arena.h"

#include <algorithm>
#include <utility>
#include <vector>

#include <emmintrin.h>

using namespace wimble;

namespace {

struct Position {
    float x;
    float z;
};
struct Velocity {
    float x;
    float z;
};

using Kernel = void (*)(Position* positions, const Velocity* velocities, usize count, float dt);

// pos += vel * dt. Elle vektörlü: yavaş bir çekirdek dolaşmanın payını gizlerdi.
void integrate(Position* positions, const Velocity* velocities, usize count, float dt) {
    const __m128 step = _mm_set1_ps(dt);
    usize i = 0;
    for (; i + 4 <= count; i += 4) {
        float* const target = &positions[i].x;
        const float* const source = &velocities[i].x;
        const __m128 low = _mm_add_ps(_mm_loadu_ps(target), _mm_mul_ps(_mm_loadu_ps(source), step));
        const __m128 high = _mm_add_ps(_mm_loadu_ps(target + 4), _mm_mul_ps(_mm_loadu_ps(source + 4), step));
        _mm_storeu_ps(target, low);
        _mm_storeu_ps(target + 4, high);
    }
    for (; i < count; ++i) {
        positions[i].x += velocities[i].x * dt;
        positions[i].z += velocities[i].z * dt;
    }
}

// Adres çalışırken okunur: derleyici çekirdeği iki yere ayrı ayrı açamaz, ikisi de aynı makine kodunu çağırır.
Kernel volatile g_kernel = integrate;

template <class Body>
double time_calls(u64 repeats, const Body& body) {
    // Önbellekte diğer ölçümün verisi var, ilk geçiş sayılmaz.
    body();
    const u64 start = platform::now_ns();
    for (u64 i = 0; i < repeats; ++i) {
        body();
    }
    return static_cast<double>(platform::now_ns() - start);
}

double median_of(std::vector<double> values) {
    std::sort(values.begin(), values.end());
    return (values[(values.size() - 1) / 2] + values[values.size() / 2]) / 2;
}

} // namespace

// Entity başına süre. Temel, aynı veriyi bileşen başına tek parça dizide tutar ve çekirdeği bir kez çağırır.
// İkisi aynı çalıştırmada dönüşümlü ölçülür.
WIMBLE_BENCHMARK(ecs_iterate, {.count = 10'000}, {.count = 100'000}, {.count = 1'000'000}) {
    constexpr float dt = 1.0f / 60.0f;
    constexpr usize warmup = 10;
    constexpr usize sample_count = 300;
    constexpr double sample_ns = 5e5;

    // Yalnızca çağıran thread'i diğer ölçümlerle aynı kurala göre bağlar.
    JobSystem system;
    system.init({.worker_count = 1});
    const usize count = state.count();

    register_component<Position>("position");
    register_component<Velocity>("velocity");
    World world;
    world.init();
    const auto moving = world.query<Position, const Velocity>();
    Arena arena;
    WIMBLE_CHECK(arena.init({.tag = MemoryTag::tests, .reserve_bytes = 64 * mib}));
    Position* const positions = static_cast<Position*>(arena.alloc(count * sizeof(Position), 64));
    Velocity* const velocities = static_cast<Velocity*>(arena.alloc(count * sizeof(Velocity), 64));
    WIMBLE_CHECK(positions != nullptr && velocities != nullptr);
    for (usize i = 0; i < count; ++i) {
        const float value = static_cast<float>(i % 1000);
        positions[i] = {value, -value};
        velocities[i] = {1.0f + value * 0.001f, 2.0f};
        world.create_entity(positions[i], velocities[i]);
    }

    const auto run_ecs = [&world, &moving] {
        const Kernel kernel = g_kernel;
        world.for_each_chunk(moving, [kernel](const ChunkView& chunk, Position* chunk_positions,
                                              const Velocity* chunk_velocities) {
            kernel(chunk_positions, chunk_velocities, chunk.count, dt);
        });
    };
    const auto run_baseline = [positions, velocities, count] {
        const Kernel kernel = g_kernel;
        kernel(positions, velocities, count, dt);
    };

    const double call_ns = time_calls(10, run_baseline) / 10.0;
    const u64 repeats = std::max<u64>(1, static_cast<u64>(sample_ns / std::max(call_ns, 1.0)));
    std::vector<double> ecs_samples;
    std::vector<double> baseline_samples;
    for (usize sample = 0; sample < warmup + sample_count; ++sample) {
        double ecs_ns = 0;
        double baseline_ns = 0;
        if (sample % 2 == 0) {
            ecs_ns = time_calls(repeats, run_ecs);
            baseline_ns = time_calls(repeats, run_baseline);
        } else {
            baseline_ns = time_calls(repeats, run_baseline);
            ecs_ns = time_calls(repeats, run_ecs);
        }
        if (sample >= warmup) {
            ecs_samples.push_back(ecs_ns);
            baseline_samples.push_back(baseline_ns);
        }
    }
    bench::keep(positions[0]);

    const double operations = static_cast<double>(count * repeats);
    const double ecs_min = *std::min_element(ecs_samples.begin(), ecs_samples.end());
    const double baseline_min = *std::min_element(baseline_samples.begin(), baseline_samples.end());
    state.set_field("ratio_min", ecs_min / baseline_min);
    state.set_field("ratio_median", median_of(ecs_samples) / median_of(baseline_samples));
    state.set_field("baseline_min_ns", baseline_min / operations);
    state.set_field("baseline_median_ns", median_of(baseline_samples) / operations);
    state.set_field("entities_per_chunk", static_cast<double>(world.archetypes()[0]->capacity));
    state.set_samples(std::move(ecs_samples), count * repeats);
    state.set_worker_masks({system.worker_mask(0)});
}
