#pragma once

#include <godot_cpp/classes/ref_counted.hpp>

#include <cstdint>

namespace crowd_bench {

// bench/process_meter.h, callable from GDScript. A failed measurement returns 0.
class CrowdMeter : public godot::RefCounted {
    GDCLASS(CrowdMeter, godot::RefCounted)

public:
    int64_t now_ns() const;
    int64_t process_cycles() const;
    // Takes 200 ms.
    int64_t measure_cycles_per_second() const;
    int64_t private_bytes() const;
    int64_t process_mask() const;

protected:
    static void _bind_methods();
};

} // namespace crowd_bench
