#pragma once

// Conventions:
// - Right-handed coordinate system, angles in radians, double precision.
// - Mat3 is stored in row-major order.
// - Transform T_AB maps coordinates from child frame B to parent frame A:
//     point_A = R * point_B + p
// - Composition order: T_AC = T_AB * T_BC = (R1 * R2, R1 * p2 + p1).

#include <array>

#include "core/mat3.hpp"
#include "core/vec3.hpp"

namespace rsim {

struct Transform {
    Mat3 R = Mat3::identity();
    Vec3 p{};

    Transform() = default;
    Transform(const Mat3& R_, const Vec3& p_) : R(R_), p(p_) {}

    static Transform identity();

    Transform inverse() const;
    Vec3 transformPoint(const Vec3& point) const;
    Vec3 transformDirection(const Vec3& dir) const;
    std::array<double, 16> toMatrix4() const;
};

Transform operator*(const Transform& a, const Transform& b);

Transform rotX(double angle);
Transform rotY(double angle);
Transform rotZ(double angle);
Transform translate(double x, double y, double z);
Transform axisAngle(const Vec3& axis, double angle);

}  // namespace rsim
