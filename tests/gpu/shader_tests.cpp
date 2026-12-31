#include "support/test.h"

#include "shaders/triangle.ps.dxil.h"
#include "shaders/triangle.ps.spv.h"
#include "shaders/triangle.vs.dxil.h"
#include "shaders/triangle.vs.spv.h"

#include <algorithm>
#include <cstring>

using namespace wimble;

namespace {

void require_dxil(const unsigned char* bytes, usize size) {
    REQUIRE_GT(size, 32);
    REQUIRE(std::memcmp(bytes, "DXBC", 4) == 0);
    // The hash of an unsigned container is zero, the driver rejects it.
    // Not memcmp: MSVC 14.52 with /arch:AVX2 reads an unaligned address with vmovaps in a memcmp against an array of
    // zeros.
    REQUIRE(std::any_of(bytes + 4, bytes + 20, [](unsigned char byte) { return byte != 0; }));
}

void require_spirv(const unsigned char* bytes, usize size) {
    REQUIRE_GT(size, 20);
    REQUIRE_EQ(size % 4, 0);
    u32 magic = 0;
    std::memcpy(&magic, bytes, sizeof(magic));
    REQUIRE_EQ(magic, 0x07230203u);
}

} // namespace

TEST_CASE(shaders_are_embedded_for_both_apis) {
    require_dxil(triangle_vs_dxil, sizeof(triangle_vs_dxil));
    require_dxil(triangle_ps_dxil, sizeof(triangle_ps_dxil));
    require_spirv(triangle_vs_spv, sizeof(triangle_vs_spv));
    require_spirv(triangle_ps_spv, sizeof(triangle_ps_spv));
}
