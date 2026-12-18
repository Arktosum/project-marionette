#pragma once

#include <vector>

#include "model/robot.hpp"
#include "viewer/mat4f.hpp"
#include "viewer/mesh.hpp"
#include "viewer/shader.hpp"

namespace rsim::viewer {

struct RenderOptions {
    bool show_grid = true;
    bool show_joint_markers = true;
    bool show_frame_triads = true;
};

class Renderer {
public:
    void init(float grid_extent = 2.0f);

    void render(const rsim::Robot& robot,
                const std::vector<rsim::Transform>& poses,
                const Mat4f& view,
                const Mat4f& projection,
                const RenderOptions& options) const;

private:
    ShaderProgram lit_shader_;
    ShaderProgram line_shader_;
    Mesh unit_cube_;
    Mesh grid_lines_;
    Mesh world_axes_;
    Mesh triad_axes_;
};

}  // namespace rsim::viewer
