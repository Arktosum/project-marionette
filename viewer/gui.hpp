#pragma once

#include <vector>

#include "model/robot.hpp"
#include "viewer/renderer.hpp"

namespace rsim::viewer {

void drawControlPanel(const rsim::Robot& robot,
                      std::vector<double>& q,
                      const rsim::Transform& end_effector_pose,
                      RenderOptions& options,
                      float fps);

}  // namespace rsim::viewer
