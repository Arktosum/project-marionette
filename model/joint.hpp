#pragma once

#include <optional>
#include <string>
#include <utility>

#include "core/transform.hpp"
#include "core/vec3.hpp"

namespace rsim {

enum class JointType {
    Revolute,
    Prismatic,
    Fixed
};

struct Link {
    std::string name;
    int parent = -1;
    Transform offset = Transform::identity();
    JointType joint_type = JointType::Fixed;
    Vec3 axis{0.0, 0.0, 1.0};
    std::optional<double> lower_limit;
    std::optional<double> upper_limit;

    Link(std::string name_,
         int parent_,
         const Transform& offset_,
         JointType joint_type_,
         const Vec3& axis_ = Vec3{0.0, 0.0, 1.0},
         std::optional<double> lower_limit_ = std::nullopt,
         std::optional<double> upper_limit_ = std::nullopt)
        : name(std::move(name_)),
          parent(parent_),
          offset(offset_),
          joint_type(joint_type_),
          axis(joint_type_ == JointType::Fixed ? Vec3{0.0, 0.0, 0.0} : normalized(axis_)),
          lower_limit(lower_limit_),
          upper_limit(upper_limit_) {}
};

}  // namespace rsim
