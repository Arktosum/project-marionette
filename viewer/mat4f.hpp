#pragma once

#include <array>
#include <cstddef>

#include "core/transform.hpp"

namespace rsim::viewer {

struct Vec3f {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    constexpr Vec3f() = default;
    constexpr Vec3f(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}
};

inline constexpr Vec3f operator+(const Vec3f& a, const Vec3f& b) {
    return Vec3f{a.x + b.x, a.y + b.y, a.z + b.z};
}

inline constexpr Vec3f operator-(const Vec3f& a, const Vec3f& b) {
    return Vec3f{a.x - b.x, a.y - b.y, a.z - b.z};
}

inline constexpr Vec3f operator-(const Vec3f& v) {
    return Vec3f{-v.x, -v.y, -v.z};
}

inline constexpr Vec3f operator*(float s, const Vec3f& v) {
    return Vec3f{s * v.x, s * v.y, s * v.z};
}

inline constexpr Vec3f operator*(const Vec3f& v, float s) {
    return Vec3f{v.x * s, v.y * s, v.z * s};
}

inline constexpr float dot(const Vec3f& a, const Vec3f& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline constexpr Vec3f cross(const Vec3f& a, const Vec3f& b) {
    return Vec3f{
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

float norm(const Vec3f& v);
Vec3f normalized(const Vec3f& v);

// Column-major 4x4 float matrix for OpenGL: element (r, c) is at m[c * 4 + r].
struct Mat4f {
    std::array<float, 16> m{};

    constexpr Mat4f() = default;
    constexpr explicit Mat4f(const std::array<float, 16>& data) : m(data) {}

    constexpr float operator()(std::size_t r, std::size_t c) const {
        return m[c * 4 + r];
    }

    constexpr float& operator()(std::size_t r, std::size_t c) {
        return m[c * 4 + r];
    }

    const float* data() const { return m.data(); }

    static Mat4f identity();
    static Mat4f translate(float x, float y, float z);
    static Mat4f scale(float sx, float sy, float sz);
    static Mat4f perspective(float fov_y_rad, float aspect, float near_z, float far_z);
    static Mat4f lookAt(const Vec3f& eye, const Vec3f& target, const Vec3f& up);
    static Mat4f fromTransform(const rsim::Transform& t);
};

Mat4f operator*(const Mat4f& a, const Mat4f& b);
std::array<float, 4> mulVec4(const Mat4f& m, float x, float y, float z, float w);
Vec3f transformPoint(const Mat4f& m, const Vec3f& p);

}  // namespace rsim::viewer
