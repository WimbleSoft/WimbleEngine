#include "state_file.h"

#include <godot_cpp/classes/file_access.hpp>
#include <godot_cpp/classes/ref.hpp>

namespace crowd_bench {

bool write_records(const godot::String& path, const std::vector<StateRecord>& records) {
    const godot::Ref<godot::FileAccess> file = godot::FileAccess::open(path, godot::FileAccess::WRITE);
    if (file.is_null()) {
        return false;
    }
    file->store_buffer(reinterpret_cast<const uint8_t*>(records.data()), records.size() * sizeof(StateRecord));
    const bool written = file->get_error() == godot::OK;
    file->close();
    return written;
}

} // namespace crowd_bench
