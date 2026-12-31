#pragma once

namespace wimble {

// Writes a single printf-formatted message and a newline to stderr.
void log_error(const char* format, ...);

} // namespace wimble
