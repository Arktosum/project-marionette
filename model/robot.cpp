#include "model/robot.hpp"

#include <stdexcept>

namespace rsim {

int Robot::addLink(const Link& link) {
    const int next_index = static_cast<int>(links_.size());
    // Enforce topological ordering so FK can evaluate links in a single forward pass.
    if (link.parent < -1 || link.parent >= next_index) {
        throw std::invalid_argument(
            "Link parent index must be -1 (world) or strictly less than child index");
    }

    links_.push_back(link);
    if (link.joint_type != JointType::Fixed) {
        ++num_dof_;
    }
    return next_index;
}

std::size_t Robot::numLinks() const {
    return links_.size();
}

std::size_t Robot::numDof() const {
    return num_dof_;
}

const std::vector<Link>& Robot::links() const {
    return links_;
}

std::vector<Transform> Robot::forwardKinematics(const std::vector<double>& q) const {
    if (q.size() != num_dof_) {
        throw std::invalid_argument("Joint vector size does not match robot DOF");
    }

    std::vector<Transform> poses;
    poses.reserve(links_.size());

    std::size_t qi = 0;
    for (const Link& link : links_) {
        const Transform parent_pose = (link.parent == -1)
            ? Transform::identity()
            : poses[static_cast<std::size_t>(link.parent)];

        Transform motion = Transform::identity();
        switch (link.joint_type) {
            case JointType::Revolute:
                motion = axisAngle(link.axis, q[qi++]);
                break;
            case JointType::Prismatic: {
                const double d = q[qi++];
                motion = translate(link.axis.x * d, link.axis.y * d, link.axis.z * d);
                break;
            }
            case JointType::Fixed:
                break;
        }

        poses.push_back(parent_pose * link.offset * motion);
    }

    return poses;
}

Transform Robot::endEffectorPose(const std::vector<double>& q) const {
    if (links_.empty()) {
        throw std::invalid_argument("Cannot compute end-effector pose for an empty robot");
    }
    return forwardKinematics(q).back();
}

}  // namespace rsim
