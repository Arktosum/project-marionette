#include "viewer/camera.hpp"

#include <algorithm>
#include <cmath>

namespace rsim::viewer {

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kMaxElevationRad = 89.0f * kPi / 180.0f;
constexpr float kMinDistance = 0.15f;
constexpr float kMaxDistance = 20.0f;

}  // namespace

OrbitCamera::OrbitCamera() = default;

void OrbitCamera::orbit(float d_azimuth_rad, float d_elevation_rad) {
    azimuth_ += d_azimuth_rad;
    elevation_ = std::clamp(elevation_ + d_elevation_rad, -kMaxElevationRad, kMaxElevationRad);
}

void OrbitCamera::pan(float d_right, float d_up) {
    const Vec3f forward = normalized(target_ - eye());
    const Vec3f up_world{0.0f, 0.0f, 1.0f};
    const Vec3f right = normalized(cross(forward, up_world));
    const Vec3f true_up = cross(-forward, right);

    const float scale = distance_ * 0.002f;
    target_ = target_ + (right * (-d_right * scale)) + (true_up * (d_up * scale));
}

void OrbitCamera::zoom(float scroll_delta) {
    distance_ = std::clamp(distance_ * std::pow(0.9f, scroll_delta), kMinDistance, kMaxDistance);
}

void OrbitCamera::reset() {
    target_ = Vec3f{0.3f, 0.0f, 0.2f};
    distance_ = 1.5f;
    azimuth_ = 0.65f;
    elevation_ = 0.40f;
}

Vec3f OrbitCamera::eye() const {
    const float cos_el = std::cos(elevation_);
    return Vec3f{
        target_.x + distance_ * cos_el * std::cos(azimuth_),
        target_.y + distance_ * cos_el * std::sin(azimuth_),
        target_.z + distance_ * std::sin(elevation_)
    };
}

Mat4f OrbitCamera::viewMatrix() const {
    return Mat4f::lookAt(eye(), target_, Vec3f{0.0f, 0.0f, 1.0f});
}

}  // namespace rsim::viewer
