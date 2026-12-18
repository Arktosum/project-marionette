#include "viewer/renderer.hpp"

#include <cmath>
#include <cstddef>

namespace rsim::viewer {

namespace {

constexpr const char* kLitVertexShader = R"glsl(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aNormal;

uniform mat4 uModel;
uniform mat4 uView;
uniform mat4 uProj;

out vec3 vNormalWorld;

void main() {
    vNormalWorld = mat3(uModel) * aNormal;
    gl_Position = uProj * uView * uModel * vec4(aPos, 1.0);
}
)glsl";

constexpr const char* kLitFragmentShader = R"glsl(
#version 330 core
in vec3 vNormalWorld;

uniform vec3 uColor;
uniform vec3 uLightDir;

out vec4 FragColor;

void main() {
    vec3 n = normalize(vNormalWorld);
    float diff = max(dot(n, normalize(uLightDir)), 0.0);
    vec3 lit = uColor * (0.32 + 0.68 * diff);
    FragColor = vec4(lit, 1.0);
}
)glsl";

constexpr const char* kLineVertexShader = R"glsl(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aColor;

uniform mat4 uModel;
uniform mat4 uView;
uniform mat4 uProj;

out vec3 vColor;

void main() {
    vColor = aColor;
    gl_Position = uProj * uView * uModel * vec4(aPos, 1.0);
}
)glsl";

constexpr const char* kLineFragmentShader = R"glsl(
#version 330 core
in vec3 vColor;
out vec4 FragColor;

void main() {
    FragColor = vec4(vColor, 1.0);
}
)glsl";

// Builds a rigid Transform centered at the midpoint of [p0, p1] with local +X
// aligned from p0 toward p1.
rsim::Transform segmentTransform(const rsim::Vec3& p0, const rsim::Vec3& p1, double length) {
    const rsim::Vec3 x_axis = (p1 - p0) * (1.0 / length);
    const rsim::Vec3 helper_up =
        (std::abs(x_axis.z) < 0.99) ? rsim::Vec3{0.0, 0.0, 1.0} : rsim::Vec3{1.0, 0.0, 0.0};
    const rsim::Vec3 y_axis = rsim::normalized(rsim::cross(helper_up, x_axis));
    const rsim::Vec3 z_axis = rsim::cross(x_axis, y_axis);

    const rsim::Mat3 rot{{
        x_axis.x, y_axis.x, z_axis.x,
        x_axis.y, y_axis.y, z_axis.y,
        x_axis.z, y_axis.z, z_axis.z
    }};
    const rsim::Vec3 mid = 0.5 * (p0 + p1);
    return rsim::Transform{rot, mid};
}

}  // namespace

void Renderer::init(float grid_extent) {
    lit_shader_ = ShaderProgram::create(kLitVertexShader, kLitFragmentShader);
    line_shader_ = ShaderProgram::create(kLineVertexShader, kLineFragmentShader);
    unit_cube_ = Mesh::createUnitCube();
    grid_lines_ = Mesh::createLines(buildGridLines(grid_extent, 0.1f, 1.0f));
    world_axes_ = Mesh::createLines(buildAxesLines(0.25f));
    triad_axes_ = Mesh::createLines(buildAxesLines(0.06f));
}

void Renderer::render(const rsim::Robot& robot,
                      const std::vector<rsim::Transform>& poses,
                      const Mat4f& view,
                      const Mat4f& projection,
                      const RenderOptions& options) const {
    if (options.show_grid) {
        line_shader_.use();
        line_shader_.setMat4("uModel", Mat4f::identity());
        line_shader_.setMat4("uView", view);
        line_shader_.setMat4("uProj", projection);
        grid_lines_.draw();
        world_axes_.draw();
    }

    const auto& links = robot.links();
    if (poses.size() != links.size()) {
        return;
    }

    lit_shader_.use();
    lit_shader_.setMat4("uView", view);
    lit_shader_.setMat4("uProj", projection);
    lit_shader_.setVec3("uLightDir", 0.45f, 0.55f, 0.85f);

    // Draw link bodies between each link and its parent origin.
    lit_shader_.setVec3("uColor", 0.35f, 0.55f, 0.82f);
    constexpr float kLinkThickness = 0.02f;
    for (std::size_t i = 0; i < links.size(); ++i) {
        const int parent = links[i].parent;
        const rsim::Vec3 p0 = (parent == -1)
            ? rsim::Vec3{0.0, 0.0, 0.0}
            : poses[static_cast<std::size_t>(parent)].p;
        const rsim::Vec3 p1 = poses[i].p;
        const double len = rsim::norm(p1 - p0);
        if (len > 1e-6) {
            const rsim::Transform seg_t = segmentTransform(p0, p1, len);
            const Mat4f model = Mat4f::fromTransform(seg_t)
                * Mat4f::scale(static_cast<float>(len), kLinkThickness, kLinkThickness);
            lit_shader_.setMat4("uModel", model);
            unit_cube_.draw();
        }
    }

    // Draw joint markers at every non-Fixed joint origin.
    if (options.show_joint_markers) {
        lit_shader_.setVec3("uColor", 0.92f, 0.48f, 0.16f);
        constexpr float kJointSize = 0.035f;
        for (std::size_t i = 0; i < links.size(); ++i) {
            if (links[i].joint_type == rsim::JointType::Fixed) {
                continue;
            }
            const Mat4f model = Mat4f::fromTransform(poses[i])
                * Mat4f::scale(kJointSize, kJointSize, kJointSize);
            lit_shader_.setMat4("uModel", model);
            unit_cube_.draw();
        }
    }

    // Draw local frame triads at every link origin.
    if (options.show_frame_triads) {
        line_shader_.use();
        line_shader_.setMat4("uView", view);
        line_shader_.setMat4("uProj", projection);
        for (std::size_t i = 0; i < links.size(); ++i) {
            line_shader_.setMat4("uModel", Mat4f::fromTransform(poses[i]));
            triad_axes_.draw();
        }
    }
}

}  // namespace rsim::viewer
