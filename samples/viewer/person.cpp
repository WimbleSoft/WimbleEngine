#include "viewer/person.h"

namespace wimble::viewer {

namespace {

struct Box {
    f32 low[3];
    f32 high[3];
    PersonPart part;
};

// Meters.
constexpr Box boxes[person_box_count] = {
    {{-0.17f, 0.00f, -0.09f}, {-0.02f, 0.85f, 0.09f}, PersonPart::trousers}, // legs
    {{0.02f, 0.00f, -0.09f}, {0.17f, 0.85f, 0.09f}, PersonPart::trousers},
    {{-0.21f, 0.85f, -0.12f}, {0.21f, 1.48f, 0.12f}, PersonPart::shirt}, // body
    {{-0.31f, 0.80f, -0.06f}, {-0.22f, 1.46f, 0.06f}, PersonPart::shirt}, // arms
    {{0.22f, 0.80f, -0.06f}, {0.31f, 1.46f, 0.06f}, PersonPart::shirt},
    {{-0.10f, 1.48f, -0.11f}, {0.10f, 1.80f, 0.11f}, PersonPart::skin}, // head
    // A cap visor that shows which side is the front.
    {{-0.09f, 1.68f, 0.11f}, {0.09f, 1.73f, 0.25f}, PersonPart::shirt},
};

// The two triangles of a face.
constexpr u32 face_corners[] = {0, 1, 2, 0, 2, 3};

} // namespace

PersonMesh make_person_mesh() {
    PersonMesh mesh{};
    u32 vertex = 0;
    u32 index = 0;
    for (const Box& box : boxes) {
        for (u32 axis = 0; axis < 3; ++axis) {
            const u32 u_axis = (axis + 1) % 3;
            const u32 v_axis = (axis + 2) % 3;
            for (u32 end = 0; end < 2; ++end) {
                const bool high = end == 1;
                for (u32 corner = 0; corner < 4; ++corner) {
                    // The order turns from u to v and is counterclockwise seen from the +axis. On the opposite face u
                    // and v swap.
                    const bool first = corner == 1 || corner == 2;
                    const bool second = corner >= 2;
                    const bool u_high = high ? first : second;
                    const bool v_high = high ? second : first;
                    PersonVertex& target = mesh.vertices[vertex + corner];
                    target.position[axis] = high ? box.high[axis] : box.low[axis];
                    target.position[u_axis] = u_high ? box.high[u_axis] : box.low[u_axis];
                    target.position[v_axis] = v_high ? box.high[v_axis] : box.low[v_axis];
                    target.normal[axis] = high ? 1.0f : -1.0f;
                    target.part = box.part;
                }
                for (const u32 corner : face_corners) {
                    mesh.indices[index++] = vertex + corner;
                }
                vertex += 4;
            }
        }
    }
    return mesh;
}

} // namespace wimble::viewer
