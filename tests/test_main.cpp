#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "core/mat3.hpp"
#include "core/transform.hpp"
#include "core/vec3.hpp"
#include "model/joint.hpp"
#include "model/robot.hpp"
#include "robots/arm5dof.hpp"

#ifdef RSIM_HAS_VIEWER_MATH
#include "viewer/camera.hpp"
#include "viewer/mat4f.hpp"
#endif

namespace {

constexpr double kTol = 1e-9;
constexpr double kPi = 3.14159265358979323846;

bool near(double a, double b) {
    return std::abs(a - b) <= kTol;
}

bool vecNear(const rsim::Vec3& a, const rsim::Vec3& b) {
    return near(a.x, b.x) && near(a.y, b.y) && near(a.z, b.z);
}

bool matNear(const rsim::Mat3& a, const rsim::Mat3& b) {
    for (std::size_t r = 0; r < 3; ++r) {
        for (std::size_t c = 0; c < 3; ++c) {
            if (!near(a(r, c), b(r, c))) {
                return false;
            }
        }
    }
    return true;
}

bool transformNear(const rsim::Transform& a, const rsim::Transform& b) {
    return matNear(a.R, b.R) && vecNear(a.p, b.p);
}

bool isOrthonormalRightHanded(const rsim::Mat3& m) {
    const rsim::Vec3 c0{m(0, 0), m(1, 0), m(2, 0)};
    const rsim::Vec3 c1{m(0, 1), m(1, 1), m(2, 1)};
    const rsim::Vec3 c2{m(0, 2), m(1, 2), m(2, 2)};

    return near(rsim::norm(c0), 1.0)
        && near(rsim::norm(c1), 1.0)
        && near(rsim::norm(c2), 1.0)
        && near(rsim::dot(c0, c1), 0.0)
        && near(rsim::dot(c1, c2), 0.0)
        && near(rsim::dot(c2, c0), 0.0)
        && near(rsim::determinant(m), 1.0);
}

bool testRotationOrthonormality() {
    const std::vector<double> angles{-2.3, -kPi / 2.0, 0.0, 0.37, kPi / 2.0, 1.9};
    const std::vector<rsim::Vec3> axes{
        {1.0, 0.0, 0.0},
        {0.0, 1.0, 0.0},
        {0.0, 0.0, 1.0},
        {1.0, 2.0, -3.0}
    };

    for (double a : angles) {
        if (!isOrthonormalRightHanded(rsim::rotX(a).R)) return false;
        if (!isOrthonormalRightHanded(rsim::rotY(a).R)) return false;
        if (!isOrthonormalRightHanded(rsim::rotZ(a).R)) return false;
        for (const auto& ax : axes) {
            if (!isOrthonormalRightHanded(rsim::axisAngle(ax, a).R)) return false;
        }
    }
    return true;
}

bool testPrincipalAxisRotations() {
    const rsim::Vec3 x{1.0, 0.0, 0.0};
    const rsim::Vec3 y{0.0, 1.0, 0.0};
    const rsim::Vec3 z{0.0, 0.0, 1.0};

    return vecNear(rsim::rotX(kPi / 2.0).transformDirection(y), z)
        && vecNear(rsim::rotY(kPi / 2.0).transformDirection(z), x)
        && vecNear(rsim::rotY(kPi / 2.0).transformDirection(x), rsim::Vec3{0.0, 0.0, -1.0})
        && vecNear(rsim::rotZ(kPi / 2.0).transformDirection(x), y);
}

bool testAxisAngleMatchesPrincipal() {
    const std::vector<double> angles{-1.7, -kPi / 2.0, 0.0, 0.42, kPi / 3.0, kPi};
    for (double a : angles) {
        if (!transformNear(rsim::axisAngle({1.0, 0.0, 0.0}, a), rsim::rotX(a))) return false;
        if (!transformNear(rsim::axisAngle({0.0, 1.0, 0.0}, a), rsim::rotY(a))) return false;
        if (!transformNear(rsim::axisAngle({0.0, 0.0, 1.0}, a), rsim::rotZ(a))) return false;
    }
    return true;
}

bool testNonCommutativity() {
    const rsim::Vec3 x{1.0, 0.0, 0.0};
    const rsim::Transform xz = rsim::rotX(kPi / 2.0) * rsim::rotZ(kPi / 2.0);
    const rsim::Transform zx = rsim::rotZ(kPi / 2.0) * rsim::rotX(kPi / 2.0);

    const rsim::Vec3 res_xz = xz.transformDirection(x);
    const rsim::Vec3 res_zx = zx.transformDirection(x);

    return vecNear(res_xz, rsim::Vec3{0.0, 0.0, 1.0})
        && vecNear(res_zx, rsim::Vec3{0.0, 1.0, 0.0})
        && !vecNear(res_xz, res_zx);
}

bool testInverseAndAssociativity() {
    const rsim::Transform t1 =
        rsim::translate(1.2, -0.5, 0.3) * rsim::axisAngle({1.0, 2.0, 3.0}, 0.75);
    const rsim::Transform t2 =
        rsim::translate(-0.4, 2.1, 1.1) * rsim::axisAngle({-2.0, 1.0, 0.5}, -1.1);
    const rsim::Transform t3 =
        rsim::translate(0.7, 0.8, -1.9) * rsim::axisAngle({0.0, 1.0, -1.0}, 2.2);

    const bool inv_ok = transformNear(t1 * t1.inverse(), rsim::Transform::identity())
                     && transformNear(t1.inverse() * t1, rsim::Transform::identity());
    const bool assoc_ok = transformNear((t1 * t2) * t3, t1 * (t2 * t3));
    return inv_ok && assoc_ok;
}

bool testPlanar2LinkSanity() {
    rsim::Robot planar;
    const int l1 = planar.addLink(
        rsim::Link{"link1", -1, rsim::Transform::identity(), rsim::JointType::Revolute, {0.0, 0.0, 1.0}});
    const int l2 = planar.addLink(
        rsim::Link{"link2", l1, rsim::translate(1.0, 0.0, 0.0), rsim::JointType::Revolute, {0.0, 0.0, 1.0}});
    planar.addLink(
        rsim::Link{"tip", l2, rsim::translate(1.0, 0.0, 0.0), rsim::JointType::Fixed});

    const rsim::Vec3 tip_a = planar.endEffectorPose({kPi / 2.0, -kPi / 2.0}).p;
    const rsim::Vec3 tip_b = planar.endEffectorPose({0.0, kPi / 2.0}).p;

    return vecNear(tip_a, rsim::Vec3{1.0, 1.0, 0.0})
        && vecNear(tip_b, rsim::Vec3{1.0, 1.0, 0.0});
}

bool testArm5Dof() {
    const rsim::Robot arm = rsim::makeArm5Dof(0.1, 0.3, 0.25, 0.1, 0.05);

    if (!vecNear(arm.endEffectorPose({0.0, 0.0, 0.0, 0.0, 0.0}).p, {0.7, 0.0, 0.1})) {
        return false;
    }
    if (!vecNear(arm.endEffectorPose({kPi / 2.0, 0.0, 0.0, 0.0, 0.0}).p, {0.0, 0.7, 0.1})) {
        return false;
    }
    if (!vecNear(arm.endEffectorPose({0.0, kPi / 2.0, 0.0, 0.0, 0.0}).p, {0.0, 0.0, -0.6})) {
        return false;
    }
    if (!vecNear(arm.endEffectorPose({0.0, kPi / 2.0, 0.0, -kPi / 2.0, 0.0}).p, {0.15, 0.0, -0.45})) {
        return false;
    }

    const rsim::Transform roll0 = arm.endEffectorPose({0.2, -0.3, 0.4, 0.1, 0.0});
    const rsim::Transform roll1 = arm.endEffectorPose({0.2, -0.3, 0.4, 0.1, 1.23});
    if (!vecNear(roll0.p, roll1.p) || matNear(roll0.R, roll1.R)) {
        return false;
    }

    const rsim::Robot arm_flipped = rsim::makeArm5Dof(0.1, 0.3, 0.25, 0.1, 0.05, true);
    if (!vecNear(arm_flipped.endEffectorPose({0.0, kPi / 2.0, 0.0, 0.0, 0.0}).p, {0.0, 0.0, 0.8})) {
        return false;
    }

    return true;
}

bool testWrongQLengthThrows() {
    const rsim::Robot arm = rsim::makeArm5Dof(0.1, 0.3, 0.25, 0.1, 0.05);
    bool threw_short = false;
    bool threw_long = false;

    try {
        (void)arm.forwardKinematics({0.0, 0.0, 0.0});
    } catch (const std::invalid_argument&) {
        threw_short = true;
    }

    try {
        (void)arm.endEffectorPose({0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
    } catch (const std::invalid_argument&) {
        threw_long = true;
    }

    return threw_short && threw_long;
}

bool testPrismaticJoint() {
    rsim::Robot slider;
    slider.addLink(
        rsim::Link{"slider", -1, rsim::Transform::identity(), rsim::JointType::Prismatic, {1.0, 0.0, 0.0}});

    const rsim::Vec3 tip = slider.endEffectorPose({0.5}).p;
    return vecNear(tip, rsim::Vec3{0.5, 0.0, 0.0});
}

#ifdef RSIM_HAS_VIEWER_MATH

constexpr float kFloatTol = 1e-6f;

bool nearF(float a, float b) {
    return std::abs(a - b) <= kFloatTol;
}

bool vecNearF(const rsim::viewer::Vec3f& a, const rsim::viewer::Vec3f& b) {
    return nearF(a.x, b.x) && nearF(a.y, b.y) && nearF(a.z, b.z);
}

bool testPerspectiveDepthMapping() {
    const float near_z = 0.1f;
    const float far_z = 50.0f;
    const rsim::viewer::Mat4f proj =
        rsim::viewer::Mat4f::perspective(45.0f * static_cast<float>(kPi) / 180.0f, 1.6f, near_z, far_z);

    const auto clip_near = rsim::viewer::mulVec4(proj, 0.0f, 0.0f, -near_z, 1.0f);
    const auto clip_far = rsim::viewer::mulVec4(proj, 0.0f, 0.0f, -far_z, 1.0f);

    const float ndc_near_z = clip_near[2] / clip_near[3];
    const float ndc_far_z = clip_far[2] / clip_far[3];
    return nearF(ndc_near_z, -1.0f) && nearF(ndc_far_z, 1.0f);
}

bool testLookAtConventions() {
    const rsim::viewer::Vec3f eye{0.0f, -5.0f, 0.0f};
    const rsim::viewer::Vec3f target{0.0f, 0.0f, 0.0f};
    const rsim::viewer::Vec3f up{0.0f, 0.0f, 1.0f};
    const rsim::viewer::Mat4f view = rsim::viewer::Mat4f::lookAt(eye, target, up);

    const rsim::viewer::Vec3f eye_view = rsim::viewer::transformPoint(view, eye);
    const rsim::viewer::Vec3f target_view = rsim::viewer::transformPoint(view, target);
    const float expected_dist = rsim::viewer::norm(target - eye);

    const rsim::viewer::Vec3f plus_x_view =
        rsim::viewer::transformPoint(view, rsim::viewer::Vec3f{1.0f, -5.0f, 0.0f});
    const rsim::viewer::Vec3f plus_z_view =
        rsim::viewer::transformPoint(view, rsim::viewer::Vec3f{0.0f, -5.0f, 1.0f});

    return vecNearF(eye_view, {0.0f, 0.0f, 0.0f})
        && vecNearF(target_view, {0.0f, 0.0f, -expected_dist})
        && vecNearF(plus_x_view, {1.0f, 0.0f, 0.0f})
        && vecNearF(plus_z_view, {0.0f, 1.0f, 0.0f});
}

bool testTransformToMat4f() {
    const rsim::Transform t =
        rsim::translate(0.35, -1.2, 0.75) * rsim::axisAngle({1.0, -2.0, 0.5}, 1.15);
    const rsim::Vec3 pt_d{0.4, -0.7, 1.3};
    const rsim::Vec3 expected = t.transformPoint(pt_d);

    const rsim::viewer::Mat4f m = rsim::viewer::Mat4f::fromTransform(t);
    const rsim::viewer::Vec3f actual = rsim::viewer::transformPoint(
        m, rsim::viewer::Vec3f{static_cast<float>(pt_d.x),
                               static_cast<float>(pt_d.y),
                               static_cast<float>(pt_d.z)});

    return vecNearF(actual,
                    rsim::viewer::Vec3f{static_cast<float>(expected.x),
                                        static_cast<float>(expected.y),
                                        static_cast<float>(expected.z)});
}

bool testOrbitCamera() {
    rsim::viewer::OrbitCamera cam;
    const float max_el = 89.0f * static_cast<float>(kPi) / 180.0f;

    cam.orbit(0.0f, 10.0f);
    if (!nearF(cam.elevation(), max_el)) return false;

    cam.orbit(0.0f, -20.0f);
    if (!nearF(cam.elevation(), -max_el)) return false;

    // Reset and move to azimuth = 0, elevation = 0: eye should lie on +X from target.
    cam.reset();
    cam.orbit(-cam.azimuth(), -cam.elevation());
    const rsim::viewer::Vec3f expected_eye =
        cam.target() + rsim::viewer::Vec3f{cam.distance(), 0.0f, 0.0f};
    return vecNearF(cam.eye(), expected_eye);
}

#endif  // RSIM_HAS_VIEWER_MATH

int runTest(const std::string& name, bool (*fn)()) {
    const bool ok = fn();
    std::cout << (ok ? "PASS: " : "FAIL: ") << name << "\n";
    return ok ? 0 : 1;
}

}  // namespace

int main() {
    int failures = 0;
    failures += runTest("1. Rotation orthonormality and det +1", testRotationOrthonormality);
    failures += runTest("2. Principal axis 90-deg rotations", testPrincipalAxisRotations);
    failures += runTest("3. axisAngle matches rotX/rotY/rotZ", testAxisAngleMatchesPrincipal);
    failures += runTest("4. Rotation non-commutativity", testNonCommutativity);
    failures += runTest("5. Transform inverse and associativity", testInverseAndAssociativity);
    failures += runTest("6. Planar 2-link sanity", testPlanar2LinkSanity);
    failures += runTest("7. 5-DOF arm forward kinematics", testArm5Dof);
    failures += runTest("8. Wrong q length throws std::invalid_argument", testWrongQLengthThrows);
    failures += runTest("9. Prismatic joint forward kinematics", testPrismaticJoint);
#ifdef RSIM_HAS_VIEWER_MATH
    failures += runTest("10. Perspective near/far NDC mapping", testPerspectiveDepthMapping);
    failures += runTest("11. LookAt view-space conventions", testLookAtConventions);
    failures += runTest("12. Transform -> Mat4f conversion", testTransformToMat4f);
    failures += runTest("13. OrbitCamera clamping and +X zero pose", testOrbitCamera);
#endif
    return failures == 0 ? 0 : 1;
}
