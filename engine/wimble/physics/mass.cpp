#include "wimble/physics/mass.h"

#include "wimble/core/assert.h"
#include "wimble/physics/hull.h"

namespace wimble::physics {

MassProperties shape_mass(const ShapeDesc& shape) {
    constexpr f32 pi = 3.14159265f;
    const f32 r = shape.radius;
    const f32 h = shape.half_height;

    f32 mass = 0.0f;
    Vec3 center{};
    Mat3 inertia{};
    switch (shape.type) {
    case ShapeType::sphere: {
        mass = shape.density * (4.0f / 3.0f) * pi * r * r * r;
        const f32 moment = 0.4f * mass * r * r;
        inertia = {{moment, 0.0f, 0.0f}, {0.0f, moment, 0.0f}, {0.0f, 0.0f, moment}};
        break;
    }
    case ShapeType::capsule: {
        const f32 cylinder = shape.density * pi * r * r * 2.0f * h;
        const f32 caps = shape.density * (4.0f / 3.0f) * pi * r * r * r;
        mass = cylinder + caps;
        const f32 along = (0.5f * cylinder + 0.4f * caps) * r * r;
        // The center of mass of a hemisphere is 3r/8 away from its flat face.
        const f32 across = cylinder * (0.25f * r * r + h * h / 3.0f) + caps * (0.4f * r * r + h * h + 0.75f * h * r);
        inertia = {{across, 0.0f, 0.0f}, {0.0f, along, 0.0f}, {0.0f, 0.0f, across}};
        break;
    }
    case ShapeType::hull:
        mass = shape.density * shape.hull->volume;
        center = shape.hull->center;
        inertia = {shape.hull->inertia.cx * shape.density, shape.hull->inertia.cy * shape.density,
                   shape.hull->inertia.cz * shape.density};
        break;
    case ShapeType::mesh: // only in a static body, its mass is not read
    case ShapeType::terrain:
        break;
    }

    const Mat3 turn = mat3_from_quat(normalize(shape.rotation));
    return {mass, shape.offset + turn * center, turn * inertia * transpose(turn)};
}

MassProperties body_mass(const ShapeDesc* shapes, u32 count) {
    WIMBLE_ASSERT(count >= 1 && count <= max_shapes_per_body);
    MassProperties total{};
    for (u32 i = 0; i < count; ++i) {
        const MassProperties part = shape_mass(shapes[i]);
        total.mass += part.mass;
        total.center = total.center + part.center * part.mass;
    }
    total.center = total.center * (1.0f / total.mass);
    for (u32 i = 0; i < count; ++i) {
        const MassProperties part = shape_mass(shapes[i]);
        // The parallel axis theorem.
        const Vec3 d = part.center - total.center;
        const f32 square = dot(d, d);
        total.inertia.cx = total.inertia.cx + part.inertia.cx + (Vec3{square, 0.0f, 0.0f} - d * d.x) * part.mass;
        total.inertia.cy = total.inertia.cy + part.inertia.cy + (Vec3{0.0f, square, 0.0f} - d * d.y) * part.mass;
        total.inertia.cz = total.inertia.cz + part.inertia.cz + (Vec3{0.0f, 0.0f, square} - d * d.z) * part.mass;
    }
    return total;
}

} // namespace wimble::physics
