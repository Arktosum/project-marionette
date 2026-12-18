#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

#include <GL/glew.h>
#include <GLFW/glfw3.h>
#include <imgui.h>
#include <imgui_impl_glfw.h>
#include <imgui_impl_opengl3.h>

#include "robots/arm5dof.hpp"
#include "viewer/camera.hpp"
#include "viewer/gui.hpp"
#include "viewer/mat4f.hpp"
#include "viewer/renderer.hpp"

namespace {

constexpr float kPi = 3.14159265358979323846f;

struct InputState {
    rsim::viewer::OrbitCamera camera;
    double last_x = 0.0;
    double last_y = 0.0;
    bool dragging_orbit = false;
    bool dragging_pan = false;
};

void scrollCallback(GLFWwindow* window, double /*xoffset*/, double yoffset) {
    if (ImGui::GetIO().WantCaptureMouse) {
        return;
    }
    auto* state = static_cast<InputState*>(glfwGetWindowUserPointer(window));
    if (state != nullptr) {
        state->camera.zoom(static_cast<float>(yoffset));
    }
}

void keyCallback(GLFWwindow* window, int key, int /*scancode*/, int action, int /*mods*/) {
    if (ImGui::GetIO().WantCaptureKeyboard) {
        return;
    }
    if (key == GLFW_KEY_R && action == GLFW_PRESS) {
        auto* state = static_cast<InputState*>(glfwGetWindowUserPointer(window));
        if (state != nullptr) {
            state->camera.reset();
        }
    }
}

void handleMouseDrag(GLFWwindow* window, InputState& state) {
    if (ImGui::GetIO().WantCaptureMouse) {
        state.dragging_orbit = false;
        state.dragging_pan = false;
        return;
    }

    double x = 0.0;
    double y = 0.0;
    glfwGetCursorPos(window, &x, &y);

    const bool left_down = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
    const bool middle_down = glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;
    const bool shift_down =
        glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS
        || glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS;

    const bool want_pan = middle_down || (left_down && shift_down);
    const bool want_orbit = left_down && !shift_down;

    if (want_pan) {
        if (state.dragging_pan) {
            const float dx = static_cast<float>(x - state.last_x);
            const float dy = static_cast<float>(y - state.last_y);
            state.camera.pan(dx, dy);
        }
        state.dragging_pan = true;
        state.dragging_orbit = false;
    } else if (want_orbit) {
        if (state.dragging_orbit) {
            const float dx = static_cast<float>(x - state.last_x);
            const float dy = static_cast<float>(y - state.last_y);
            state.camera.orbit(-dx * 0.006f, dy * 0.006f);
        }
        state.dragging_orbit = true;
        state.dragging_pan = false;
    } else {
        state.dragging_orbit = false;
        state.dragging_pan = false;
    }

    state.last_x = x;
    state.last_y = y;
}

}  // namespace

int main() {
    if (!glfwInit()) {
        std::cerr << "Failed to initialize GLFW\n";
        return 1;
    }

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
#ifdef __APPLE__
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
#endif
    glfwWindowHint(GLFW_SAMPLES, 4);

    GLFWwindow* window = glfwCreateWindow(1280, 800, "rsim 3D Viewer", nullptr, nullptr);
    if (window == nullptr) {
        std::cerr << "Failed to create GLFW window\n";
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    glfwSwapInterval(1);

    glewExperimental = GL_TRUE;
    if (glewInit() != GLEW_OK) {
        std::cerr << "Failed to initialize GLEW\n";
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_MULTISAMPLE);

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::StyleColorsDark();
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init("#version 330 core");

    InputState input_state;
    glfwSetWindowUserPointer(window, &input_state);
    glfwSetScrollCallback(window, scrollCallback);
    glfwSetKeyCallback(window, keyCallback);

    rsim::viewer::Renderer renderer;
    try {
        renderer.init(2.0f);
    } catch (const std::exception& e) {
        std::cerr << "Renderer initialization error: " << e.what() << "\n";
        ImGui_ImplOpenGL3_Shutdown();
        ImGui_ImplGlfw_Shutdown();
        ImGui::DestroyContext();
        glfwDestroyWindow(window);
        glfwTerminate();
        return 1;
    }

    // Robot selection: swap this single line to visualize a different robot.
    const rsim::Robot robot = rsim::makeArm5Dof(0.1, 0.3, 0.25, 0.1, 0.05);

    std::vector<double> q(robot.numDof(), 0.0);
    rsim::viewer::RenderOptions render_options;

    while (!glfwWindowShouldClose(window)) {
        glfwPollEvents();
        handleMouseDrag(window, input_state);

        // Physics update hook: future time-stepping will be called here.

        const std::vector<rsim::Transform> poses = robot.forwardKinematics(q);
        const rsim::Transform ee_pose = poses.empty()
            ? rsim::Transform::identity()
            : poses.back();

        int fb_width = 0;
        int fb_height = 0;
        glfwGetFramebufferSize(window, &fb_width, &fb_height);
        glViewport(0, 0, fb_width, fb_height);
        glClearColor(0.11f, 0.12f, 0.14f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        if (fb_width > 0 && fb_height > 0) {
            const float aspect = static_cast<float>(fb_width) / static_cast<float>(fb_height);
            const rsim::viewer::Mat4f proj =
                rsim::viewer::Mat4f::perspective(45.0f * kPi / 180.0f, aspect, 0.02f, 100.0f);
            const rsim::viewer::Mat4f view = input_state.camera.viewMatrix();
            renderer.render(robot, poses, view, proj, render_options);
        }

        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        rsim::viewer::drawControlPanel(
            robot, q, ee_pose, render_options, ImGui::GetIO().Framerate);

        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        glfwSwapBuffers(window);
    }

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
