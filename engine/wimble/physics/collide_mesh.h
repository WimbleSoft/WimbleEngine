#pragma once

#include "wimble/math/quat.h"
#include "wimble/math/vec.h"
#include "wimble/physics/body.h"
#include "wimble/physics/collide_hull.h"
#include "wimble/physics/mesh.h"
#include "wimble/physics/tiles.h"

namespace wimble::physics {

inline constexpr u32 max_mesh_surfaces = 4;

// The triangle mesh is A. rotation and position are the pose of shape B relative to the mesh. Triangles with close
// normals are gathered into one surface. Returns the number of surfaces, the deepest first. Without a surface,
// separation does not exceed the true distance.
[[nodiscard]] u32 collide_mesh(const TriangleMesh& mesh, const Shape& b, const Quat& rotation, const Vec3& position,
                               HullContact (&surfaces)[max_mesh_surfaces], f32& separation);
// The same for a tile's terrain, position is relative to the tile's corner. A contact claimed by the neighboring tile
// is not made here.
[[nodiscard]] u32 collide_terrain(const Terrain& terrain, const Shape& b, const Quat& rotation, const Vec3& position,
                                  HullContact (&surfaces)[max_mesh_surfaces], f32& separation);

} // namespace wimble::physics
