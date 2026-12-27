#include "wimble/core/assert.h"

#include "wimble/core/log.h"
#include "wimble/core/platform.h"

#include <cstdarg>
#include <cstdio>

namespace wimble::detail {

void check_failed(const char* expression, const char* file, int line, const char* format, ...) {
    char message[1024];
    va_list arguments;
    va_start(arguments, format);
    std::vsnprintf(message, sizeof(message), format, arguments);
    va_end(arguments);
    log_error("check failed: %s\n  at %s:%d\n  %s", expression, file, line, message);
    std::fflush(nullptr);
    platform::terminate_process(3);
}

} // namespace wimble::detail
