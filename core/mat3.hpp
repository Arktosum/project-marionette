#pragma once

#include <array>
#include <cstddef>

#include "core/vec3.hpp"

namespace rsim {

// Row-major 3x3 matrix: element (r, c) is stored at m[r * 3 + c].
struct Mat3 {
    std::array<double, 9> m{};

    constexpr Mat3() = default;
    constexpr explicit Mat3(const std::array<double, 9>& data) : m(data) {}

    constexpr double operator()(std::size_t r, std::size_t c) const {
        return m[r * 3 + c];
    }

    constexpr double& operator()(std::size_t r, std::size_t c) {
        return m[r * 3 + c];
    }

    static constexpr Mat3 identity() {
        return Mat3{{
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0
        }};
    }
};

inline constexpr Mat3 operator*(const Mat3& a, const Mat3& b) {
    Mat3 out{};
    for (std::size_t r = 0; r < 3; ++r) {
        for (std::size_t c = 0; c < 3; ++c) {
            out(r, c) = a(r, 0) * b(0, c)
                      + a(r, 1) * b(1, c)
                      + a(r, 2) * b(2, c);
        }
    }
    return out;
}

inline constexpr Vec3 operator*(const Mat3& a, const Vec3& v) {
    return Vec3{
        a(0, 0) * v.x + a(0, 1) * v.y + a(0, 2) * v.z,
        a(1, 0) * v.x + a(1, 1) * v.y + a(1, 2) * v.z,
        a(2, 0) * v.x + a(2, 1) * v.y + a(2, 2) * v.z
    };
}

inline constexpr Mat3 transpose(const Mat3& a) {
    return Mat3{{
        a(0, 0), a(1, 0), a(2, 0),
        a(0, 1), a(1, 1), a(2, 1),
        a(0, 2), a(1, 2), a(2, 2)
    }};
}

inline constexpr double determinant(const Mat3& a) {
    return a(0, 0) * (a(1, 1) * a(2, 2) - a(1, 2) * a(2, 1))
         - a(0, 1) * (a(1, 0) * a(2, 2) - a(1, 2) * a(2, 0))
         + a(0, 2) * (a(1, 0) * a(2, 1) - a(1, 1) * a(2, 0));
}

}  // namespace rsim
