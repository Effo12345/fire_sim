// Feeds mouse and key events to the scene and the keyboard driver. ImGui needs no window for that.
#include "viewer/input.hpp"
#include "viewer/scene.hpp"

#include <imgui.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <numbers>

using namespace fire_sim;
using namespace fire_sim::app;

namespace {
constexpr float kWidth = 800, kHeight = 800;

void check(bool ok, const char *what) {
    std::printf("%s  %s\n", ok ? "pass" : "FAIL", what);
    if (!ok) {
        std::exit(1);
    }
}

// One frame with the scene filling the display
std::optional<link::Pose> frame(Scene &scene, const SceneInput &input, Driver &driver) {
    ImGui::NewFrame();
    driver = readDriver(input.sim);
    ImGui::SetNextWindowPos({0, 0});
    ImGui::SetNextWindowSize({kWidth, kHeight});
    ImGui::Begin("field", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove);
    const auto held = scene.draw(input);
    ImGui::End();
    ImGui::Render();

    return held;
}
} // namespace

int main(int argc, char **argv) {
    if (argc > 1) {
        return 0; // The program the session starts
    }

    ImGui::CreateContext();
    ImGuiIO &io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.DisplaySize = {kWidth, kHeight};
    io.ConfigInputTrickleEventQueue = false;
    unsigned char *pixels = nullptr;
    int width = 0, height = 0;
    io.Fonts->GetTexDataAsRGBA32(&pixels, &width, &height);

    fire::RobotConfig robot;
    robot.length = robot.width = 0.4f;
    fire::config::Sim sim;
    Session session({argv[0], "child"});
    const auto scene = flatScene();
    const SceneInput input{robot, sim, session};
    Driver driver;

    //=== Mouse ===//
    // The robot starts in the middle of the field, which is the middle of the view
    const float x = kWidth / 2, y = (kHeight - ImGui::GetStyle().WindowPadding.y) / 2;
    io.AddMousePosEvent(x, y);
    check(!frame(*scene, input, driver) && !frame(*scene, input, driver), "the mouse alone holds nothing");

    io.AddMouseButtonEvent(0, true);
    auto held = frame(*scene, input, driver);
    check(held && std::abs(held->x) < 1e-9 && std::abs(held->y) < 1e-9, "a click picks the robot up where it is");

    io.AddMousePosEvent(x + 100, y - 50);
    held = frame(*scene, input, driver);
    check(held && held->x > 0.3 && held->x < 0.8 && std::abs(held->y - held->x / 2) < 1e-6, "dragging moves it");
    const link::Pose moved = *held;

    io.AddKeyEvent(ImGuiMod_Shift, true);
    io.AddKeyEvent(ImGuiKey_LeftShift, true);
    io.AddMousePosEvent(x + 100, y - 150);
    held = frame(*scene, input, driver);
    check(held && held->x == moved.x && held->y == moved.y && std::abs(held->yaw - std::numbers::pi / 2) < 0.1,
          "with Shift it turns towards the mouse");

    io.AddMouseButtonEvent(0, false);
    io.AddKeyEvent(ImGuiMod_Shift, false);
    io.AddKeyEvent(ImGuiKey_LeftShift, false);
    check(!frame(*scene, input, driver), "letting go puts it down");
    const int shown = ImGui::GetDrawData()->TotalVtxCount;

    // The checkbox in the corner hides the true robot
    io.AddMousePosEvent(ImGui::GetStyle().WindowPadding.x + 5, ImGui::GetStyle().WindowPadding.y + 5);
    io.AddMouseButtonEvent(0, true);
    frame(*scene, input, driver);
    io.AddMouseButtonEvent(0, false);
    frame(*scene, input, driver);
    check(ImGui::GetDrawData()->TotalVtxCount < shown, "hiding the true pose draws less");
    io.AddMouseButtonEvent(0, true);
    frame(*scene, input, driver);
    io.AddMouseButtonEvent(0, false);
    frame(*scene, input, driver);
    check(ImGui::GetDrawData()->TotalVtxCount == shown, "and showing it again draws the same");

    io.AddMousePosEvent(100, 100);
    io.AddMouseButtonEvent(0, true);
    check(!frame(*scene, input, driver), "a click on the floor holds nothing");
    io.AddMouseButtonEvent(0, false);
    frame(*scene, input, driver);

    //=== Keyboard ===//
    check(driver.controller.analog == link::Controller{}.analog, "no keys, no stick");
    io.AddKeyEvent(ImGuiKey_W, true);
    io.AddKeyEvent(ImGuiKey_LeftArrow, true);
    io.AddKeyEvent(ImGuiKey_E, true);
    frame(*scene, input, driver);
    check(driver.controller.analog[1] == 127 && driver.controller.analog[2] == -127, "keys push the sticks");
    check(driver.controller.buttons[2] == 1 && driver.controller.buttons[0] == 0, "and press R1 but not L1");

    io.AddKeyEvent(ImGuiKey_S, true);
    frame(*scene, input, driver);
    check(driver.controller.analog[1] == 0, "opposite keys cancel");

    io.AddKeyEvent(ImGuiKey_S, false);
    io.AddKeyEvent(ImGuiMod_Shift, true);
    frame(*scene, input, driver);
    check(driver.controller.analog[1] == 64, "Shift halves them");

    ImGui::DestroyContext();

    return 0;
}
