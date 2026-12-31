#include "wimble/core/log.h"

#include <cstdarg>
#include <cstdio>

namespace wimble {

void log_error(const char* format, ...) {
    // A single fputs: messages of different threads must not mix.
    constexpr int capacity = 2048;
    char text[capacity];
    va_list arguments;
    va_start(arguments, format);
    int length = std::vsnprintf(text, capacity - 1, format, arguments);
    va_end(arguments);
    if (length < 0) {
        length = 0;
    } else if (length > capacity - 2) {
        length = capacity - 2;
    }
    text[length] = '\n';
    text[length + 1] = '\0';
    std::fputs(text, stderr);
}

} // namespace wimble
