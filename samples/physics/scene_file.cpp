#include "physics/scene_file.h"

#include "wimble/core/file.h"
#include "wimble/core/log.h"
#include "wimble/core/types.h"

#include <cstdio>
#include <cstring>
#include <type_traits>

namespace samples::physics {

using namespace wimble;
using namespace physics_scene;

namespace {

template <class T>
void append(std::vector<u8>& bytes, const T* values, usize count) {
    static_assert(std::is_trivially_copyable_v<T>);
    if (count != 0) {
        const usize start = bytes.size();
        bytes.resize(start + count * sizeof(T));
        std::memcpy(bytes.data() + start, values, count * sizeof(T));
    }
}

template <class T>
void append(std::vector<u8>& bytes, const std::vector<T>& values) {
    append(bytes, values.data(), values.size());
}

void append_tables(std::vector<u8>& bytes, const SceneData& scene) {
    append(bytes, scene.materials);
    append(bytes, scene.geometries);
    append(bytes, scene.shapes);
    append(bytes, scene.bodies);
    append(bytes, scene.joints);
    append(bytes, scene.vertices);
    append(bytes, scene.indices);
    append(bytes, scene.heights);
}

bool read_bytes(const char* path, std::vector<u8>& bytes) {
    std::FILE* const file = std::fopen(path, "rb");
    if (file == nullptr) {
        log_error("cannot open %s", path);
        return false;
    }
    constexpr usize block = 4 * mib;
    usize size = 0;
    for (;;) {
        bytes.resize(size + block);
        const usize got = std::fread(bytes.data() + size, 1, block, file);
        size += got;
        if (got != block) {
            break;
        }
    }
    bytes.resize(size);
    const bool ok = std::ferror(file) == 0;
    std::fclose(file);
    if (!ok) {
        log_error("cannot read %s", path);
    }
    return ok;
}

class Reader {
public:
    explicit Reader(const std::vector<u8>& bytes) : bytes_(bytes) {}

    template <class T>
    bool read(T* values, usize count) {
        // The space is checked first so that a broken number in the file does not lead to a giant allocation.
        if (count > (bytes_.size() - offset_) / sizeof(T)) {
            return false;
        }
        if (count != 0) {
            std::memcpy(values, bytes_.data() + offset_, count * sizeof(T));
            offset_ += count * sizeof(T);
        }
        return true;
    }
    template <class T>
    bool read(std::vector<T>& values, usize count) {
        if (count > (bytes_.size() - offset_) / sizeof(T)) {
            return false;
        }
        values.resize(count);
        return read(values.data(), count);
    }
    [[nodiscard]] bool at_end() const { return offset_ == bytes_.size(); }

private:
    const std::vector<u8>& bytes_;
    usize offset_ = 0;
};

bool is_range(u32 first, u32 count, usize size) {
    return static_cast<u64>(first) + count <= size;
}

bool is_geometry_valid(const SceneData& scene, const Geometry& geometry) {
    const usize vertex_count = scene.vertices.size() / 3;
    switch (geometry.kind) {
    case geometry_sphere:
    case geometry_capsule:
    case geometry_box:
        return true;
    case geometry_hull:
        return geometry.vertex_count >= 4 && is_range(geometry.first_vertex, geometry.vertex_count, vertex_count);
    case geometry_mesh:
        if (geometry.index_count == 0 || geometry.index_count % 3 != 0 ||
            !is_range(geometry.first_vertex, geometry.vertex_count, vertex_count) ||
            !is_range(geometry.first_index, geometry.index_count, scene.indices.size())) {
            return false;
        }
        for (u32 i = 0; i < geometry.index_count; ++i) {
            if (scene.indices[geometry.first_index + i] >= geometry.vertex_count) {
                return false;
            }
        }
        return true;
    case geometry_height_field:
        return geometry.samples_x >= 2 && geometry.samples_z >= 2 && geometry.samples_x <= 65536 &&
               geometry.samples_z <= 65536 && geometry.cell_size > 0.0f &&
               static_cast<u64>(geometry.first_height) + static_cast<u64>(geometry.samples_x) * geometry.samples_z <=
                   scene.heights.size();
    default:
        return false;
    }
}

bool is_scene_valid(const SceneData& scene) {
    for (const Geometry& geometry : scene.geometries) {
        if (!is_geometry_valid(scene, geometry)) {
            return false;
        }
    }
    for (const Shape& shape : scene.shapes) {
        if (shape.geometry >= scene.geometries.size() || shape.material >= scene.materials.size()) {
            return false;
        }
    }
    for (const Body& body : scene.bodies) {
        if (body.type > body_dynamic || body.shape_count == 0 ||
            !is_range(body.first_shape, body.shape_count, scene.shapes.size())) {
            return false;
        }
    }
    for (const Joint& joint : scene.joints) {
        if (joint.kind > joint_hinge || joint.body_a >= scene.bodies.size() || joint.body_b >= scene.bodies.size() ||
            joint.body_a == joint.body_b) {
            return false;
        }
    }
    return true;
}

template <usize N>
bool is_text(const char (&text)[N]) {
    return std::memchr(text, 0, N) != nullptr;
}

bool write_bytes(const char* path, const std::vector<u8>& bytes) {
    if (!write_file(path, bytes.data(), bytes.size())) {
        log_error("cannot write %s", path);
        return false;
    }
    return true;
}

} // namespace

u64 scene_content_id(const SceneData& scene) {
    std::vector<u8> bytes;
    append_tables(bytes, scene);
    u64 hash = 0xCBF29CE484222325;
    for (const u8 byte : bytes) {
        hash = (hash ^ byte) * 0x100000001B3;
    }
    return hash;
}

bool write_scene(const char* path, const SceneData& scene) {
    SceneHeader header = scene.header;
    header.magic = scene_magic;
    header.version = format_version;
    header.material_count = static_cast<u32>(scene.materials.size());
    header.geometry_count = static_cast<u32>(scene.geometries.size());
    header.shape_count = static_cast<u32>(scene.shapes.size());
    header.body_count = static_cast<u32>(scene.bodies.size());
    header.joint_count = static_cast<u32>(scene.joints.size());
    header.vertex_count = static_cast<u32>(scene.vertices.size() / 3);
    header.index_count = static_cast<u32>(scene.indices.size());
    header.height_count = static_cast<u32>(scene.heights.size());
    std::vector<u8> bytes;
    append(bytes, &header, 1);
    append_tables(bytes, scene);
    return write_bytes(path, bytes);
}

bool read_scene(const char* path, SceneData& scene) {
    std::vector<u8> bytes;
    if (!read_bytes(path, bytes)) {
        return false;
    }
    Reader reader(bytes);
    SceneHeader& header = scene.header;
    if (!reader.read(&header, 1) || header.magic != scene_magic || header.version != format_version ||
        !is_text(header.name)) {
        log_error("%s is not a version %u physics scene", path, format_version);
        return false;
    }
    const bool whole = reader.read(scene.materials, header.material_count) &&
                       reader.read(scene.geometries, header.geometry_count) &&
                       reader.read(scene.shapes, header.shape_count) && reader.read(scene.bodies, header.body_count) &&
                       reader.read(scene.joints, header.joint_count) &&
                       reader.read(scene.vertices, static_cast<usize>(header.vertex_count) * 3) &&
                       reader.read(scene.indices, header.index_count) &&
                       reader.read(scene.heights, header.height_count) && reader.at_end();
    if (!whole || !is_scene_valid(scene)) {
        log_error("%s is a damaged physics scene", path);
        return false;
    }
    return true;
}

bool write_record(const char* path, const RecordData& record) {
    RecordHeader header = record.header;
    header.magic = record_magic;
    header.version = format_version;
    header.step_count = static_cast<u32>(record.step_ns.size());
    header.frame_count = static_cast<u32>(record.frame_steps.size());
    std::vector<u8> bytes;
    append(bytes, &header, 1);
    append(bytes, record.step_ns);
    append(bytes, record.poses);
    append(bytes, record.frame_steps);
    return write_bytes(path, bytes);
}

bool read_record(const char* path, RecordData& record) {
    std::vector<u8> bytes;
    if (!read_bytes(path, bytes)) {
        return false;
    }
    Reader reader(bytes);
    RecordHeader& header = record.header;
    if (!reader.read(&header, 1) || header.magic != record_magic || header.version != format_version ||
        !is_text(header.engine) || !is_text(header.settings)) {
        log_error("%s is not a version %u physics record", path, format_version);
        return false;
    }
    bool whole = reader.read(record.step_ns, header.step_count) &&
                 reader.read(record.poses, static_cast<usize>(header.frame_count) * header.body_count) &&
                 reader.read(record.frame_steps, header.frame_count) && reader.at_end();
    for (usize i = 0; whole && i < record.frame_steps.size(); ++i) {
        const u32 step = record.frame_steps[i];
        whole = step >= 1 && step <= header.step_count && (i == 0 || step > record.frame_steps[i - 1]);
    }
    if (!whole) {
        log_error("%s is a damaged physics record", path);
        return false;
    }
    return true;
}

} // namespace samples::physics
