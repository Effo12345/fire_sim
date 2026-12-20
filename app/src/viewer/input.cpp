#include "viewer/input.hpp"

#include <GLFW/glfw3.h>
#include <imgui.h>

#include <algorithm>
#include <cmath>

namespace fire_sim::app {
namespace {
ImGuiKey keyNamed(const std::string &name) {
    if (name.size() == 1) {
        const char c = name[0];
        return ImGuiKey(c >= 'A' ? ImGuiKey_A + (c - 'A') : ImGuiKey_0 + (c - '0'));
    }

    return name == "Up" ? ImGuiKey_UpArrow
                        : (name == "Down" ? ImGuiKey_DownArrow
                                          : (name == "Left" ? ImGuiKey_LeftArrow : ImGuiKey_RightArrow));
}

std::int8_t analog(double value) {
    return static_cast<std::int8_t>(std::lround(std::clamp(value, -1.0, 1.0) * 127));
}

// In controller_digital_e_t order, from L1. The triggers are axes
constexpr int kPadButtons[] = {GLFW_GAMEPAD_BUTTON_LEFT_BUMPER,  -1,
                               GLFW_GAMEPAD_BUTTON_RIGHT_BUMPER, -1,
                               GLFW_GAMEPAD_BUTTON_DPAD_UP,      GLFW_GAMEPAD_BUTTON_DPAD_DOWN,
                               GLFW_GAMEPAD_BUTTON_DPAD_LEFT,    GLFW_GAMEPAD_BUTTON_DPAD_RIGHT,
                               GLFW_GAMEPAD_BUTTON_X,            GLFW_GAMEPAD_BUTTON_B,
                               GLFW_GAMEPAD_BUTTON_Y,            GLFW_GAMEPAD_BUTTON_A};
constexpr std::size_t kL2 = 1, kR2 = 3;

bool readPad(link::Controller &out, std::string &name, double deadband) {
    for (int id = GLFW_JOYSTICK_1; id <= GLFW_JOYSTICK_LAST; ++id) {
        GLFWgamepadstate pad;
        if (!glfwJoystickIsGamepad(id) || !glfwGetGamepadState(id, &pad)) {
            continue;
        }

        const auto axis = [&](int index) {
            const double value = pad.axes[index];
            return std::abs(value) < deadband ? 0 : value;
        };

        out.analog = {analog(axis(GLFW_GAMEPAD_AXIS_LEFT_X)), analog(-axis(GLFW_GAMEPAD_AXIS_LEFT_Y)),
                      analog(axis(GLFW_GAMEPAD_AXIS_RIGHT_X)), analog(-axis(GLFW_GAMEPAD_AXIS_RIGHT_Y))};
        for (std::size_t i = 0; i < std::size(kPadButtons); ++i) {
            out.buttons[i] = kPadButtons[i] >= 0 && pad.buttons[kPadButtons[i]] == GLFW_PRESS;
        }
        out.buttons[kL2] = pad.axes[GLFW_GAMEPAD_AXIS_LEFT_TRIGGER] > 0;
        out.buttons[kR2] = pad.axes[GLFW_GAMEPAD_AXIS_RIGHT_TRIGGER] > 0;
        name = glfwGetGamepadName(id);

        return true;
    }

    return false;
}
} // namespace

Driver readDriver(const fire::config::Sim &sim) {
    Driver driver;
    if (!readPad(driver.controller, driver.source, sim.deadband)) {
        driver.source = "Keyboard";
    }

    if (ImGui::GetIO().WantTextInput) {
        return driver;
    }

    // Keys work beside a gamepad. Shift makes the sticks go half way
    const auto down = [&](std::size_t control) { return ImGui::IsKeyDown(keyNamed(sim.keys[control])); };
    const double reach = ImGui::GetIO().KeyShift ? 0.5 : 1;
    const auto stick = [&](std::size_t axis, std::size_t more, std::size_t less) {
        if (down(more) != down(less)) {
            driver.controller.analog[axis] = analog(down(more) ? reach : -reach);
        }
    };
    stick(1, 0, 1); // Left stick up and down
    stick(0, 3, 2);
    stick(3, 4, 5);
    stick(2, 7, 6);

    for (std::size_t i = 8; i < sim.keys.size(); ++i) {
        if (down(i)) {
            driver.controller.buttons[i - 8] = 1;
        }
    }

    return driver;
}

} // namespace fire_sim::app
