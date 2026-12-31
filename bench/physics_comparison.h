#pragma once

// The wimble side of the Chaos comparison, docs/physics-details.md. Both return the process exit code.
namespace wimble::bench {

// Writes S1-S4 into an existing folder as S1.scene ... S4.scene.
[[nodiscard]] int write_physics_scenes(const char* folder);

// The arguments are those after "--physics-run": --scene <file> --threads T --substeps 2|4|6|8 --out <record>, all
// required. --pace 60 is optional: steps start 1/60 second apart, otherwise they run back to back.
[[nodiscard]] int run_physics(int argc, char** argv);

} // namespace wimble::bench
