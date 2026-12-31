#include "support/test.h"
#include "viewer/person.h"

#include <algorithm>

using namespace wimble;
using viewer::PersonMesh;
using viewer::PersonVertex;

TEST_CASE(person_stands_on_the_ground) {
    REQUIRE_LE(viewer::person_index_count / 3, 150);
    const PersonMesh mesh = viewer::make_person_mesh();
    f32 low[3] = {1e9f, 1e9f, 1e9f};
    f32 high[3] = {-1e9f, -1e9f, -1e9f};
    for (const PersonVertex& vertex : mesh.vertices) {
        for (int axis = 0; axis < 3; ++axis) {
            low[axis] = std::min(low[axis], vertex.position[axis]);
            high[axis] = std::max(high[axis], vertex.position[axis]);
        }
    }
    REQUIRE_EQ(low[1], 0.0f);
    REQUIRE_EQ(high[1], 1.8f);
    // Its right and left are the same, its front (+Z) is longer than its back.
    REQUIRE_EQ(low[0], -high[0]);
    REQUIRE_GT(high[2], -low[2] + 0.05f);
}

TEST_CASE(person_triangles_face_outwards) {
    constexpr u32 box_indices = 36;
    const PersonMesh mesh = viewer::make_person_mesh();
    for (u32 box = 0; box < viewer::person_box_count; ++box) {
        const u32* const indices = mesh.indices + usize{box} * box_indices;
        f32 low[3] = {1e9f, 1e9f, 1e9f};
        f32 high[3] = {-1e9f, -1e9f, -1e9f};
        for (u32 i = 0; i < box_indices; ++i) {
            REQUIRE_LT(indices[i], viewer::person_vertex_count);
            for (int axis = 0; axis < 3; ++axis) {
                low[axis] = std::min(low[axis], mesh.vertices[indices[i]].position[axis]);
                high[axis] = std::max(high[axis], mesh.vertices[indices[i]].position[axis]);
            }
        }

        f32 area = 0.0f;
        for (u32 i = 0; i < box_indices; i += 3) {
            const PersonVertex& a = mesh.vertices[indices[i]];
            const PersonVertex& b = mesh.vertices[indices[i + 1]];
            const PersonVertex& c = mesh.vertices[indices[i + 2]];
            f32 ab[3] = {};
            f32 ac[3] = {};
            f32 outward[3] = {}; // from the middle of the box to the middle of the triangle
            for (int axis = 0; axis < 3; ++axis) {
                ab[axis] = b.position[axis] - a.position[axis];
                ac[axis] = c.position[axis] - a.position[axis];
                outward[axis] = (a.position[axis] + b.position[axis] + c.position[axis]) / 3.0f -
                                (low[axis] + high[axis]) * 0.5f;
            }
            const f32 cross[3] = {ab[1] * ac[2] - ab[2] * ac[1], ab[2] * ac[0] - ab[0] * ac[2],
                                  ab[0] * ac[1] - ab[1] * ac[0]};
            f32 winding = 0.0f; // the projection of the winding onto the normal, twice the area of the triangle
            f32 facing = 0.0f;
            for (int axis = 0; axis < 3; ++axis) {
                REQUIRE_EQ(a.normal[axis], b.normal[axis]);
                REQUIRE_EQ(a.normal[axis], c.normal[axis]);
                winding += cross[axis] * a.normal[axis];
                facing += outward[axis] * a.normal[axis];
            }
            REQUIRE_GT(winding, 0.0f);
            REQUIRE_GT(facing, 0.0f);
            area += winding * 0.5f;
        }
        // All faces are there: the total area is that of the box.
        const f32 x = high[0] - low[0];
        const f32 y = high[1] - low[1];
        const f32 z = high[2] - low[2];
        const f32 difference = area - 2.0f * (x * y + y * z + z * x);
        REQUIRE(difference < 1e-4f && difference > -1e-4f);
    }
}
