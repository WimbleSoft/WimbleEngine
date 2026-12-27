#include "crowd_meter.h"

#include "process_mask.h"
#include "process_meter.h"

#include <godot_cpp/core/class_db.hpp>

namespace crowd_bench {

int64_t CrowdMeter::now_ns() const {
    return static_cast<int64_t>(process_meter::now_ns());
}

int64_t CrowdMeter::process_cycles() const {
    return static_cast<int64_t>(process_meter::process_cycles());
}

int64_t CrowdMeter::measure_cycles_per_second() const {
    return static_cast<int64_t>(process_meter::measure_cycles_per_second());
}

int64_t CrowdMeter::private_bytes() const {
    return static_cast<int64_t>(process_meter::private_bytes());
}

int64_t CrowdMeter::process_mask() const {
    return static_cast<int64_t>(crowd_bench::process_mask());
}

void CrowdMeter::_bind_methods() {
    using godot::ClassDB;
    using godot::D_METHOD;
    ClassDB::bind_method(D_METHOD("now_ns"), &CrowdMeter::now_ns);
    ClassDB::bind_method(D_METHOD("process_cycles"), &CrowdMeter::process_cycles);
    ClassDB::bind_method(D_METHOD("measure_cycles_per_second"), &CrowdMeter::measure_cycles_per_second);
    ClassDB::bind_method(D_METHOD("private_bytes"), &CrowdMeter::private_bytes);
    ClassDB::bind_method(D_METHOD("process_mask"), &CrowdMeter::process_mask);
}

} // namespace crowd_bench
