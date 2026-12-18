#pragma once

// Conventions:
// - Right-handed coordinate system, angles in radians, double precision.
// - Links are stored in topological order (parent index < child index, or -1 for world),
//   so forward kinematics runs as a single forward pass and supports general trees.
// - Link frame formula for link i with parent p:
//     T_world_link_i = T_world_link_p * offset_i * motion_i(q_i)
//   where T_world_link_-1 is identity, and motion_i is:
//     Revolute  -> axisAngle(axis, q_i)
//     Prismatic -> translate(axis * q_i)
//     Fixed     -> identity

#include <cstddef>
#include <vector>

#include "core/transform.hpp"
#include "model/joint.hpp"

namespace rsim {

class Robot {
public:
    int addLink(const Link& link);

    std::size_t numLinks() const;
    std::size_t numDof() const;
    const std::vector<Link>& links() const;

    std::vector<Transform> forwardKinematics(const std::vector<double>& q) const;
    Transform endEffectorPose(const std::vector<double>& q) const;

private:
    std::vector<Link> links_;
    std::size_t num_dof_ = 0;
};

}  // namespace rsim
