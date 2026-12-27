#pragma once

// Godot karşılaştırmasının wimble tarafı, docs/godot-karsilastirma.md. İkisi de süreç çıkış kodunu döndürür.
namespace wimble::bench {

// Argümanlar "--crowd"dan sonrakilerdir: --agents N --threads T --out <json> --state <bin>, hepsi zorunlu.
// --pace 60 isteğe bağlıdır: ölçülen adımlar 1/60 saniye arayla başlar, yoksa art arda çalışır.
[[nodiscard]] int run_crowd(int argc, char** argv);

// Geçerliyse 0, geçersizse 1, dosya okunamazsa, bozuksa ya da boyutlar farklıysa 2.
[[nodiscard]] int compare_crowd_states(const char* path_a, const char* path_b);

} // namespace wimble::bench
