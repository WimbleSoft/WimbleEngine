#pragma once

#include "wimble/math/quat.h"
#include "wimble/math/vec.h"
#include "wimble/physics/body.h"
#include "wimble/physics/collide_hull.h"
#include "wimble/physics/mesh.h"
#include "wimble/physics/tiles.h"

namespace wimble::physics {

inline constexpr u32 max_mesh_surfaces = 4;

// Üçgen model A'dır. rotation ve position, B şeklinin modele göre duruşudur. Normalleri yakın üçgenler tek yüzeyde
// toplanır. Dönen: yüzey sayısı, en derini başta. Yüzey yoksa separation gerçek uzaklığı aşmaz.
[[nodiscard]] u32 collide_mesh(const TriangleMesh& mesh, const Shape& b, const Quat& rotation, const Vec3& position,
                               HullContact (&surfaces)[max_mesh_surfaces], f32& separation);
// Karonun arazisi için aynısı, position karonun köşesine göredir. Komşu karonun üstlendiği temas burada kurulmaz.
[[nodiscard]] u32 collide_terrain(const Terrain& terrain, const Shape& b, const Quat& rotation, const Vec3& position,
                                  HullContact (&surfaces)[max_mesh_surfaces], f32& separation);

} // namespace wimble::physics
