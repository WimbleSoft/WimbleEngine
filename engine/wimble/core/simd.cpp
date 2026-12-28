#include "wimble/core/simd.h"

#include "wimble/core/platform.h"

namespace wimble {

void check_cpu_features() {
#if defined(WIMBLE_X64)
    const platform::CpuFeatures features = platform::query_cpu_features();
    WIMBLE_CHECK(features.avx2 && features.fma && features.ymm_enabled,
                 "this CPU or system is not supported: avx2=%d fma=%d ymm=%d", features.avx2 ? 1 : 0,
                 features.fma ? 1 : 0, features.ymm_enabled ? 1 : 0);
#endif
}

} // namespace wimble
