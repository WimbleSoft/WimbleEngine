#pragma once

#include "physics/scene_file.h"

#include <cstdint>
#include <optional>
#include <string>

// Ölçüler, sınırlar ve istisnalar: docs/fizik-ayrinti.md, "Chaos". Yalnızca konumlara bakar, kaydı hangi motorun
// yazdığına bakmaz.
namespace physics_judge {

inline constexpr double settled_seconds = 2.0; // sahnenin sonunda durulmuş sayılan süre
inline constexpr std::uint32_t penetration_stride = 6; // gömülme o sürenin her kaçıncı adımında ölçülür
inline constexpr double touching = 0.001; // m, bundan yakın iki şekil temastadır. Ayrık temasın gömülmesi eksidir

inline constexpr double max_penetration_p99 = 0.010; // m
inline constexpr double max_penetration = 0.030;
inline constexpr double max_drift = 0.010;
inline constexpr double max_joint_gap_p99 = 0.005;
inline constexpr double max_joint_gap = 0.030;
inline constexpr double max_median_speed = 0.02; // m/s

struct Quantiles {
    double p99;
    double most;
};

struct Judgement {
    double mean_ms = 0.0;
    double slowest_1_percent_ms = 0.0;
    double worst_ms = 0.0;

    bool finite = true; // değilse ölçülere bakılmamıştır
    // Sahnenin en alçak yerinin 5 m altına inen gövdeler: bir sınırdan 30 mm'den çok gömülüp geçmişlerdir, ama artık
    // hiçbir şeye değmedikleri için gömülme ölçüsünde görünmezler. Bir tane bile olsa kayıt kalır.
    std::uint32_t fallen_bodies = 0;
    std::uint64_t contacts = 0; // ölçülen adımların toplamı. 0 ise kayıt kalır
    Quantiles penetration{0.0, 0.0};
    std::optional<double> drift; // body_track_drift gövdesi varsa
    std::optional<Quantiles> joint_gap; // eklem varsa
    double excluded_joint_ratio = 0.0; // çarpma yüzünden sayılmayan eklem ölçümlerinin payı
    std::optional<double> median_speed; // dönen kinematik gövde yoksa

    bool passed = false;
};

// Sahne ile kayıt uyuşmuyorsa ya da gereken kareler eksikse false döner ve error'u doldurur.
[[nodiscard]] bool judge(const samples::physics::SceneData& scene, const samples::physics::RecordData& record,
                         Judgement& result, std::string& error);

} // namespace physics_judge
