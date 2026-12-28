#pragma once

// Chaos karşılaştırmasının wimble tarafı, docs/fizik-ayrinti.md. İkisi de süreç çıkış kodunu döndürür.
namespace wimble::bench {

// S1-S4'ü, var olan klasöre S1.scene ... S4.scene olarak yazar.
[[nodiscard]] int write_physics_scenes(const char* folder);

// Argümanlar "--physics-run"dan sonrakilerdir: --scene <dosya> --threads T --substeps 2|4|6|8 --out <kayıt>, hepsi
// zorunlu. --pace 60 isteğe bağlıdır: adımlar 1/60 saniye arayla başlar, yoksa art arda çalışır.
[[nodiscard]] int run_physics(int argc, char** argv);

} // namespace wimble::bench
