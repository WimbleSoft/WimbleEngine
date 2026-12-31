#pragma once

// The wimble side of the Godot comparison, docs/godot-comparison.md. Both return the process exit code.
namespace wimble::bench {

// The arguments are those after "--crowd": --agents N --threads T --out <json> --state <bin>, all required. --pace 60
// is optional: the measured steps start 1/60 second apart, otherwise they run back to back.
[[nodiscard]] int run_crowd(int argc, char** argv);

// 0 if valid, 1 if invalid, 2 if a file cannot be read, is corrupt or the sizes differ.
[[nodiscard]] int compare_crowd_states(const char* path_a, const char* path_b);

} // namespace wimble::bench
