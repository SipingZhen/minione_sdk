#include "simulation.hpp"

#define GLFW_INCLUDE_NONE
#include <GLFW/glfw3.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <iostream>
#include <stdexcept>

namespace minione::mujoco_sim
{
namespace
{
struct Glfw
{
    Glfw()
    {
        if (!glfwInit()) throw std::runtime_error("could not start GLFW; use --headless without a display");
    }
    ~Glfw() { glfwTerminate(); }
};

struct RenderContext
{
    mjvScene scene{};
    mjrContext context{};

    explicit RenderContext(const mjModel* model)
    {
        mjv_defaultScene(&scene);
        mjr_defaultContext(&context);
        mjv_makeScene(model, &scene, 2000);
        mjr_makeContext(model, &context, mjFONTSCALE_150);
    }
    ~RenderContext()
    {
        mjr_freeContext(&context);
        mjv_freeScene(&scene);
    }
};

enum class Action { None, ToggleMode, Pause, Reset };

class ViewerInput
{
public:
    ViewerInput(GLFWwindow* window, const mjModel* model, mjvScene& scene) : window_(window), model_(model), scene_(scene)
    {
        mjv_defaultCamera(&camera);
        camera.azimuth = 135;
        camera.elevation = -16;
        camera.distance = 2.15;
        camera.lookat[2] = 0.53;
        glfwSetWindowUserPointer(window_, this);
        glfwSetKeyCallback(window_, [](GLFWwindow* window, int key, int, int state, int) {
            if (state != GLFW_PRESS) return;
            auto& input = from(window);
            switch (key)
            {
                case GLFW_KEY_ENTER: input.action = Action::ToggleMode; break;
                case GLFW_KEY_SPACE: input.action = Action::Pause; break;
                case GLFW_KEY_R: input.action = Action::Reset; break;
                case GLFW_KEY_ESCAPE: glfwSetWindowShouldClose(window, GLFW_TRUE); break;
            }
        });
        glfwSetCursorPosCallback(window_, [](GLFWwindow* window, double x, double y) { from(window).drag(x, y); });
        glfwSetScrollCallback(window_, [](GLFWwindow* window, double, double dy) {
            auto& input = from(window);
            mjv_moveCamera(input.model_, mjMOUSE_ZOOM, 0, -0.06 * dy, &input.scene_, &input.camera);
        });
        glfwGetCursorPos(window_, &last_x_, &last_y_);
    }

    Velocity velocity() const
    {
        if (!glfwGetWindowAttrib(window_, GLFW_FOCUSED)) return {};
        const auto down = [this](int key) { return glfwGetKey(window_, key) == GLFW_PRESS ? 1 : 0; };
        return {0.8 * (down(GLFW_KEY_W) - down(GLFW_KEY_S)),
                0.4 * (down(GLFW_KEY_A) - down(GLFW_KEY_D)),
                0.6 * (down(GLFW_KEY_Q) - down(GLFW_KEY_E))};
    }

    Action action = Action::None;
    mjvCamera camera{};

private:
    static ViewerInput& from(GLFWwindow* window)
    {
        return *static_cast<ViewerInput*>(glfwGetWindowUserPointer(window));
    }

    void drag(double x, double y)
    {
        const double dx = x - last_x_;
        const double dy = y - last_y_;
        last_x_ = x;
        last_y_ = y;
        const bool rotate = glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;
        const bool pan = glfwGetMouseButton(window_, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;
        if (rotate || pan)
        {
            int width = 0;
            int height = 0;
            glfwGetWindowSize(window_, &width, &height);
            const auto move = rotate ? mjMOUSE_ROTATE_V : mjMOUSE_MOVE_V;
            mjv_moveCamera(model_, move, dx / std::max(1, height), dy / std::max(1, height), &scene_, &camera);
        }
    }

    GLFWwindow* window_;
    const mjModel* model_;
    mjvScene& scene_;
    double last_x_ = 0;
    double last_y_ = 0;
};
} // namespace

int run_viewer(Simulation& simulation, double duration)
{
    const Glfw glfw;
    const std::unique_ptr<GLFWwindow, decltype(&glfwDestroyWindow)> window(
        glfwCreateWindow(1180, 760, "Minione MuJoCo", nullptr, nullptr), glfwDestroyWindow);
    if (!window) throw std::runtime_error("could not create the MuJoCo window");
    glfwMakeContextCurrent(window.get());
    glfwSwapInterval(1);
    RenderContext render(simulation.model());
    ViewerInput input(window.get(), simulation.model(), render.scene);
    mjvOption visual{};
    mjv_defaultOption(&visual);
    visual.geomgroup[3] = 0; // Hide collision primitives and show the robot meshes.

    using Clock = std::chrono::steady_clock;
    auto previous = Clock::now();
    double elapsed = 0;
    double budget = 0;
    bool paused = false;
    std::string fault;
    auto last_base = simulation.base_position();
    input.camera.lookat[0] = last_base[0];
    input.camera.lookat[1] = last_base[1];
    while (!glfwWindowShouldClose(window.get()) && (duration == 0 || elapsed < duration))
    {
        glfwPollEvents();
        const auto now = Clock::now();
        budget += std::min(0.05, std::chrono::duration<double>(now - previous).count());
        previous = now;
        if (input.action == Action::Reset)
        {
            simulation.reset();
            simulation.set_mode(Mode::Hold);
            fault.clear();
            paused = false;
            budget = 0;
        }
        if (fault.empty())
        {
            if (input.action == Action::Pause) paused = !paused;
            if (input.action == Action::ToggleMode)
            {
                simulation.set_mode(simulation.mode() == Mode::Hold ? Mode::Policy : Mode::Hold);
            }
        }
        input.action = Action::None;
        if (paused) budget = 0;
        const auto velocity = !paused && simulation.mode() == Mode::Policy ? input.velocity() : Velocity{};
        try
        {
            const auto step = simulation.timestep();
            while (budget >= step)
            {
                simulation.step(velocity);
                budget -= step;
                elapsed += step;
            }
        }
        catch (const std::exception& error)
        {
            fault = error.what();
            std::cerr << "minione mujoco: " << fault << '\n';
            paused = true;
            if (duration > 0) return 1;
        }

        const auto base = simulation.base_position();
        input.camera.lookat[0] += base[0] - last_base[0];
        input.camera.lookat[1] += base[1] - last_base[1];
        last_base = base;
        mjrRect viewport{0, 0, 0, 0};
        glfwGetFramebufferSize(window.get(), &viewport.width, &viewport.height);
        mjv_updateScene(simulation.model(), simulation.data(), &visual, nullptr, &input.camera, mjCAT_ALL, &render.scene);
        mjr_render(viewport, &render.scene, &render.context);
        char status[128];
        std::snprintf(status, sizeof(status), "%s%s    %.2f s\nvx %+.2f  vy %+.2f  yaw %+.2f",
                      simulation.mode() == Mode::Hold ? "HOLD" : "POLICY", paused ? " (PAUSED)" : "",
                      simulation.time(), velocity[0], velocity[1], velocity[2]);
        mjr_overlay(mjFONT_NORMAL, mjGRID_TOPLEFT, viewport, status, nullptr, &render.context);
        mjr_overlay(mjFONT_NORMAL, mjGRID_BOTTOMLEFT, viewport,
                    fault.empty() ? "Enter  Mode | Space  Pause | R  Reset | W/S A/D Q/E  Move" : fault.c_str(),
                    nullptr, &render.context);
        glfwSwapBuffers(window.get());
    }
    return 0;
}
} // namespace minione::mujoco_sim
