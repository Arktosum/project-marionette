#pragma once

#include "viewer/mat4f.hpp"

namespace rsim::viewer {

// Orbit camera in a right-handed +Z-up world.
// Spherical convention: azimuth = 0, elevation = 0 places the eye on the +X axis
// relative to the target (target + (distance, 0, 0)).
class OrbitCamera {
public:
    OrbitCamera();

    void orbit(float d_azimuth_rad, float d_elevation_rad);
    void pan(float d_right, float d_up);
    void zoom(float scroll_delta);
    void reset();

    Vec3f target() const { return target_; }
    float distance() const { return distance_; }
    float azimuth() const { return azimuth_; }
    float elevation() const { return elevation_; }

    Vec3f eye() const;
    Mat4f viewMatrix() const;

private:
    Vec3f target_{0.3f, 0.0f, 0.2f};
    float distance_ = 1.5f;
    float azimuth_ = 0.65f;
    float elevation_ = 0.40f;
};

}  // namespace rsim::viewer
