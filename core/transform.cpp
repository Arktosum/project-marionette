#include "core/transform.hpp"

#include <cmath>

namespace rsim {

Transform Transform::identity() {
    return Transform{Mat3::identity(), Vec3{0.0, 0.0, 0.0}};
}

Transform Transform::inverse() const {
    // Since R is orthonormal (SO(3)), R^-1 = R^T avoids general 3x3 inversion.
    const Mat3 Rt = transpose(R);
    return Transform{Rt, -(Rt * p)};
}

Vec3 Transform::transformPoint(const Vec3& point) const {
    return R * point + p;
}

Vec3 Transform::transformDirection(const Vec3& dir) const {
    return R * dir;
}

std::array<double, 16> Transform::toMatrix4() const {
    return std::array<double, 16>{
        R(0, 0), R(0, 1), R(0, 2), p.x,
        R(1, 0), R(1, 1), R(1, 2), p.y,
        R(2, 0), R(2, 1), R(2, 2), p.z,
        0.0,     0.0,     0.0,     1.0
    };
}

Transform operator*(const Transform& a, const Transform& b) {
    return Transform{a.R * b.R, a.R * b.p + a.p};
}

Transform rotX(double angle) {
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    return Transform{
        Mat3{{
            1.0, 0.0, 0.0,
            0.0,   c,  -s,
            0.0,   s,   c
        }},
        Vec3{0.0, 0.0, 0.0}
    };
}

Transform rotY(double angle) {
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    return Transform{
        Mat3{{
             c, 0.0,  s,
            0.0, 1.0, 0.0,
            -s, 0.0,  c
        }},
        Vec3{0.0, 0.0, 0.0}
    };
}

Transform rotZ(double angle) {
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    return Transform{
        Mat3{{
              c,  -s, 0.0,
              s,   c, 0.0,
            0.0, 0.0, 1.0
        }},
        Vec3{0.0, 0.0, 0.0}
    };
}

Transform translate(double x, double y, double z) {
    return Transform{Mat3::identity(), Vec3{x, y, z}};
}

Transform axisAngle(const Vec3& axis, double angle) {
    const Vec3 k = normalized(axis);
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    const double one_minus_c = 1.0 - c;

    // Rodrigues' formula: R = I + sin(theta)*K + (1 - cos(theta))*K^2.
    const double xx = k.x * k.x;
    const double yy = k.y * k.y;
    const double zz = k.z * k.z;
    const double xy = k.x * k.y;
    const double xz = k.x * k.z;
    const double yz = k.y * k.z;

    return Transform{
        Mat3{{
            c + xx * one_minus_c,         xy * one_minus_c - k.z * s, xz * one_minus_c + k.y * s,
            xy * one_minus_c + k.z * s,   c + yy * one_minus_c,       yz * one_minus_c - k.x * s,
            xz * one_minus_c - k.y * s,   yz * one_minus_c + k.x * s, c + zz * one_minus_c
        }},
        Vec3{0.0, 0.0, 0.0}
    };
}

}  // namespace rsim
