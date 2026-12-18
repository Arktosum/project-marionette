#pragma once

#include "model/robot.hpp"

namespace rsim {

Robot makeArm5Dof(double l0,
                  double l1,
                  double l2,
                  double l3,
                  double l4,
                  bool flip_pitch = false);

}  // namespace rsim
