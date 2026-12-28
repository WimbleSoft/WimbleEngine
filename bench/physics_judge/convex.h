#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

// Hakemin kendi çarpışma hesabı. Motorun kodunu kullanmaz ve ona benzemeye çalışmaz: hızlı değil, kaba kuvvetle ve 64
// bitte hesaplar. Motorun hatası burada da tekrarlansaydı hiç görünmezdi.
namespace physics_judge {

struct Point {
    double x;
    double y;
    double z;
};

inline Point operator+(const Point& a, const Point& b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}
inline Point operator-(const Point& a, const Point& b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
inline Point operator*(const Point& a, double s) {
    return {a.x * s, a.y * s, a.z * s};
}
inline double dot(const Point& a, const Point& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
inline Point cross(const Point& a, const Point& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double length(const Point& a) {
    return std::sqrt(dot(a, a));
}

struct Turn {
    double x;
    double y;
    double z;
    double w;
};
// Birim uzunluğa getirir: kayıttaki dönüş 32 bitliktir.
[[nodiscard]] Turn make_turn(const float (&q)[4]);
[[nodiscard]] Point rotate(const Turn& turn, const Point& v);

struct Plane {
    Point normal; // birim, dışarı
    double offset;
};

struct Edge {
    std::uint32_t a;
    std::uint32_t b;
};

// Çekirdeği radius kadar şişirilmiş cisim. Küre tek nokta, kapsül tek kenar, kutu ve taş yarıçapı 0 olan çokyüzlüdür.
struct Solid {
    std::vector<Point> points;
    std::vector<Plane> planes; // küre ve kapsülde boş
    std::vector<Edge> edges;
    std::vector<Point> directions; // kenarların birim yönleri, paralel olanlar bir kez
    double radius = 0.0;
};

// Noktaları saran çokyüzlü. Her üçlünün düzlemini dener.
[[nodiscard]] Solid make_polyhedron(std::vector<Point> points);
// a ile b aynıysa küre.
[[nodiscard]] Solid make_round(const Point& a, const Point& b, double radius);
[[nodiscard]] Solid transform(const Solid& solid, const Turn& turn, const Point& position);

// İkisini ayırmaya yeten en kısa itme. Ayrıklarsa eksi: aralarındaki uzaklığın bir alt sınırı kadar.
[[nodiscard]] double overlap_depth(const Solid& a, const Solid& b);

} // namespace physics_judge
