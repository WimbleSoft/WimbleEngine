#pragma once

#include "wimble/core/types.h"

// Ölçülerek seçilen sabitler, birlikte denensinler diye tek yerde.
namespace wimble::physics::tuning {

// --- Sertlik ---

// Alt adım başına tek yinelemede, yavaş sallanan yığının sönmesi kabaca (2 pi hertz h)^2 < 2 ister: 240 Hz alt adımda
// 54 Hz. 40 Hz'te pay iki kattır. Yüksek yığın 50 Hz'te kaymaya başlar.
inline constexpr f32 contact_hertz_ratio = 1.0f / 6.0f; // alt adım hızının katı
inline constexpr f32 contact_damping = 10.0f;
// Ağır yükün altındaki hafif cisim F / (m w^2) kadar gömülür. deep_contact'ten derinde temas, deep_hertz_ratio'nun
// verdiği frekans kadar dik sertleşir. Duran yığın o derinliğe inmez, kararlılığı değişmez.
inline constexpr f32 deep_contact = 0.005f; // m
inline constexpr f32 deep_hertz_ratio = 0.25f; // alt adım hızının katı
inline constexpr f32 max_deep_stiffening = 2.0f; // temasınkinin katı
inline constexpr f32 joint_hertz_ratio = 0.25f;
inline constexpr f32 joint_damping = 2.0f;
// Oranlardan çıkan temas ve eklem frekansları bu aralıkta tutulur.
inline constexpr f32 min_hertz = 30.0f;
inline constexpr f32 max_hertz = 60.0f;

// --- Değme anının tahmini ---

// Adımın sonunda bundan az iç içe girecek çift önceden kurulmaz: ucuzlatır ve hızlı cisim, kenarını birkaç milimetre
// sıyırdığı cisme kafadan çarpmış sayılmaz. Sonraki adım onu en yakın yöne iter.
inline constexpr f32 unpredicted_depth = 0.01f; // m
// Hızlı cismin, değen yüzeye bu adımda varabilecek noktalarına en çok bu uzaklıkta bakılır.
inline constexpr f32 max_point_reach = 0.08f; // m
// Tek noktada çaprazlaşan iki kenarın yüzeyi, başka köşe inmeden yenilenir. reuse_motion'ın katı.
inline constexpr f32 edge_reuse = 0.25f;
// Adımın içinde hızı değişen gövde, adımın sonunda çiftlerinin arandığı yoldan bu kadar sapacaksa çiftlerine yeniden
// bakılır.
inline constexpr f32 late_deviation = 0.01f; // m

} // namespace wimble::physics::tuning
