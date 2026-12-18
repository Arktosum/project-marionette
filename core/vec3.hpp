#pragma once

#include <cmath>
#include <stdexcept>

namespace rsim {

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr Vec3() = default;
    constexpr Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}
};

inline constexpr Vec3 operator+(const Vec3& a, const Vec3& b) {
    return Vec3{a.x + b.x, a.y + b.y, a.z + b.z};
}

inline constexpr Vec3 operator-(const Vec3& a, const Vec3& b) {
    return Vec3{a.x - b.x, a.y - b.y, a.z - b.z};
}

inline constexpr Vec3 operator-(const Vec3& v) {
    return Vec3{-v.x, -v.y, -v.z};
}

inline constexpr Vec3 operator*(double s, const Vec3& v) {
    return Vec3{s * v.x, s * v.y, s * v.z};
}

inline constexpr Vec3 operator*(const Vec3& v, double s) {
    return Vec3{v.x * s, v.y * s, v.z * s};
}

inline constexpr double dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline constexpr Vec3 cross(const Vec3& a, const Vec3& b) {
    return Vec3{
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

inline double norm(const Vec3& v) {
    return std::sqrt(dot(v, v));
}

inline Vec3 normalized(const Vec3& v) {
    constexpr double kNormEps = 1e-12;
    const double n = norm(v);
    if (n <= kNormEps) {
        throw std::invalid_argument("Cannot normalize a zero-length vector");
    }
    const double inv = 1.0 / n;
    return Vec3{v.x * inv, v.y * inv, v.z * inv};
}

}  // namespace rsim
