#include "viewer/mat4f.hpp"

#include <cmath>

namespace rsim::viewer {

float norm(const Vec3f& v) {
    return std::sqrt(dot(v, v));
}

Vec3f normalized(const Vec3f& v) {
    const float n = norm(v);
    if (n <= 1e-12f) {
        return Vec3f{0.0f, 0.0f, 0.0f};
    }
    const float inv = 1.0f / n;
    return Vec3f{v.x * inv, v.y * inv, v.z * inv};
}

Mat4f Mat4f::identity() {
    Mat4f out{};
    out(0, 0) = 1.0f;
    out(1, 1) = 1.0f;
    out(2, 2) = 1.0f;
    out(3, 3) = 1.0f;
    return out;
}

Mat4f Mat4f::translate(float x, float y, float z) {
    Mat4f out = identity();
    out(0, 3) = x;
    out(1, 3) = y;
    out(2, 3) = z;
    return out;
}

Mat4f Mat4f::scale(float sx, float sy, float sz) {
    Mat4f out{};
    out(0, 0) = sx;
    out(1, 1) = sy;
    out(2, 2) = sz;
    out(3, 3) = 1.0f;
    return out;
}

Mat4f Mat4f::perspective(float fov_y_rad, float aspect, float near_z, float far_z) {
    const float f = 1.0f / std::tan(fov_y_rad * 0.5f);
    Mat4f out{};
    out(0, 0) = f / aspect;
    out(1, 1) = f;
    out(2, 2) = (far_z + near_z) / (near_z - far_z);
    out(2, 3) = (2.0f * far_z * near_z) / (near_z - far_z);
    out(3, 2) = -1.0f;
    return out;
}

Mat4f Mat4f::lookAt(const Vec3f& eye, const Vec3f& target, const Vec3f& up) {
    const Vec3f forward = normalized(target - eye);
    const Vec3f backward = -forward;
    const Vec3f right = normalized(cross(forward, up));
    const Vec3f true_up = cross(backward, right);

    Mat4f out = identity();
    out(0, 0) = right.x;
    out(0, 1) = right.y;
    out(0, 2) = right.z;
    out(0, 3) = -dot(right, eye);

    out(1, 0) = true_up.x;
    out(1, 1) = true_up.y;
    out(1, 2) = true_up.z;
    out(1, 3) = -dot(true_up, eye);

    out(2, 0) = backward.x;
    out(2, 1) = backward.y;
    out(2, 2) = backward.z;
    out(2, 3) = -dot(backward, eye);
    return out;
}

Mat4f Mat4f::fromTransform(const rsim::Transform& t) {
    Mat4f out = identity();
    for (std::size_t r = 0; r < 3; ++r) {
        for (std::size_t c = 0; c < 3; ++c) {
            out(r, c) = static_cast<float>(t.R(r, c));
        }
    }
    out(0, 3) = static_cast<float>(t.p.x);
    out(1, 3) = static_cast<float>(t.p.y);
    out(2, 3) = static_cast<float>(t.p.z);
    return out;
}

Mat4f operator*(const Mat4f& a, const Mat4f& b) {
    Mat4f out{};
    for (std::size_t c = 0; c < 4; ++c) {
        for (std::size_t r = 0; r < 4; ++r) {
            out(r, c) = a(r, 0) * b(0, c)
                      + a(r, 1) * b(1, c)
                      + a(r, 2) * b(2, c)
                      + a(r, 3) * b(3, c);
        }
    }
    return out;
}

std::array<float, 4> mulVec4(const Mat4f& m, float x, float y, float z, float w) {
    return std::array<float, 4>{
        m(0, 0) * x + m(0, 1) * y + m(0, 2) * z + m(0, 3) * w,
        m(1, 0) * x + m(1, 1) * y + m(1, 2) * z + m(1, 3) * w,
        m(2, 0) * x + m(2, 1) * y + m(2, 2) * z + m(2, 3) * w,
        m(3, 0) * x + m(3, 1) * y + m(3, 2) * z + m(3, 3) * w
    };
}

Vec3f transformPoint(const Mat4f& m, const Vec3f& p) {
    const auto v = mulVec4(m, p.x, p.y, p.z, 1.0f);
    return Vec3f{v[0], v[1], v[2]};
}

}  // namespace rsim::viewer
