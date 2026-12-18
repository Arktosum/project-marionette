#include "viewer/gui.hpp"

#include <algorithm>
#include <cstddef>

#include <imgui.h>

namespace rsim::viewer {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kDegToRad = kPi / 180.0;

}  // namespace

void drawControlPanel(const rsim::Robot& robot,
                      std::vector<double>& q,
                      const rsim::Transform& end_effector_pose,
                      RenderOptions& options,
                      float fps) {
    ImGui::SetNextWindowPos(ImVec2(12.0f, 12.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(320.0f, 520.0f), ImGuiCond_FirstUseEver);

    if (!ImGui::Begin("Robot Controls")) {
        ImGui::End();
        return;
    }

    ImGui::Text("FPS: %.1f", static_cast<double>(fps));
    ImGui::Separator();

    ImGui::TextUnformatted("Joints");
    std::size_t qi = 0;
    for (const rsim::Link& link : robot.links()) {
        if (link.joint_type == rsim::JointType::Fixed) {
            continue;
        }
        if (qi >= q.size()) {
            break;
        }

        if (link.joint_type == rsim::JointType::Revolute) {
            float deg = static_cast<float>(q[qi] * kRadToDeg);
            const float min_deg = link.lower_limit
                ? static_cast<float>(*link.lower_limit * kRadToDeg)
                : -180.0f;
            const float max_deg = link.upper_limit
                ? static_cast<float>(*link.upper_limit * kRadToDeg)
                : 180.0f;
            if (ImGui::SliderFloat(link.name.c_str(), &deg, min_deg, max_deg, "%.1f deg")) {
                q[qi] = static_cast<double>(deg) * kDegToRad;
            }
        } else {
            float val = static_cast<float>(q[qi]);
            const float min_val = link.lower_limit ? static_cast<float>(*link.lower_limit) : -1.0f;
            const float max_val = link.upper_limit ? static_cast<float>(*link.upper_limit) : 1.0f;
            if (ImGui::SliderFloat(link.name.c_str(), &val, min_val, max_val, "%.3f m")) {
                q[qi] = static_cast<double>(val);
            }
        }
        ++qi;
    }

    if (ImGui::Button("Reset to Zero")) {
        std::fill(q.begin(), q.end(), 0.0);
    }

    ImGui::Separator();
    ImGui::TextUnformatted("Display");
    ImGui::Checkbox("Show frame triads", &options.show_frame_triads);
    ImGui::Checkbox("Show joint markers", &options.show_joint_markers);
    ImGui::Checkbox("Show grid", &options.show_grid);

    ImGui::Separator();
    ImGui::TextUnformatted("End-Effector Pose");
    ImGui::Text("Pos: (%.4f, %.4f, %.4f)",
                end_effector_pose.p.x,
                end_effector_pose.p.y,
                end_effector_pose.p.z);
    ImGui::TextUnformatted("Rotation (3x3):");
    for (std::size_t r = 0; r < 3; ++r) {
        ImGui::Text("  [%8.4f %8.4f %8.4f]",
                    end_effector_pose.R(r, 0),
                    end_effector_pose.R(r, 1),
                    end_effector_pose.R(r, 2));
    }

    ImGui::End();
}

}  // namespace rsim::viewer
