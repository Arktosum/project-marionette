#include "robots/arm5dof.hpp"

namespace rsim {

Robot makeArm5Dof(double l0,
                  double l1,
                  double l2,
                  double l3,
                  double l4,
                  bool flip_pitch) {
    const Vec3 pitch_axis = flip_pitch ? Vec3{0.0, -1.0, 0.0} : Vec3{0.0, 1.0, 0.0};

    Robot robot;
    const int l1_idx = robot.addLink(
        Link{"link1", -1, Transform::identity(), JointType::Revolute, Vec3{0.0, 0.0, 1.0}});
    const int l2_idx = robot.addLink(
        Link{"link2", l1_idx, translate(0.0, 0.0, l0), JointType::Revolute, pitch_axis});
    const int l3_idx = robot.addLink(
        Link{"link3", l2_idx, translate(l1, 0.0, 0.0), JointType::Revolute, pitch_axis});
    const int l4_idx = robot.addLink(
        Link{"link4", l3_idx, translate(l2, 0.0, 0.0), JointType::Revolute, pitch_axis});
    const int l5_idx = robot.addLink(
        Link{"link5", l4_idx, translate(l3, 0.0, 0.0), JointType::Revolute, Vec3{1.0, 0.0, 0.0}});
    robot.addLink(
        Link{"tool", l5_idx, translate(l4, 0.0, 0.0), JointType::Fixed});

    return robot;
}

}  // namespace rsim
