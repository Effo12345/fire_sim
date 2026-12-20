#include "sim/setup.hpp"

#include <initializer_list>

namespace fire_sim {
namespace {
constexpr float kInch = 0.0254f;
constexpr float kPound = 0.45359237f;

// v5_device_e_t
constexpr std::uint8_t kRotation = 4;
constexpr std::uint8_t kImu = 6;
constexpr std::uint8_t kDistance = 7;
constexpr std::uint8_t kOptical = 16;

void addSide(fire::RobotConfig &robot, std::uint8_t group, std::initializer_list<int> ports, float cartridge,
             float ratio) {
    for (const int port : ports) {
        robot.motors[robot.motor_count++] = {static_cast<std::int8_t>(port), fire::MotorType::W11, cartridge, ratio,
                                             group};
    }
}

// Three 3.25 in omni wheels a side, 6 in apart and 12 in between sides. Placeholder positions from robot_toml.md
void addWheelsAndBody(fire::RobotConfig &robot) {
    for (const std::uint8_t group : {fire::kLeftGroup, fire::kRightGroup}) {
        for (const float x : {6.0f, 0.0f, -6.0f}) {
            const float y = group == fire::kLeftGroup ? 6.0f : -6.0f;
            robot.wheels[robot.wheel_count++] = {x * kInch, y * kInch, 3.25f / 2 * kInch, 1, fire::WheelType::Omni,
                                                 group};
        }
    }

    robot.length = 17 * kInch;
    robot.width = 15 * kInch;

    const float mass = 15 * kPound;
    robot.parameters.mass = {mass};
    robot.parameters.yaw_inertia = {mass * (robot.length * robot.length + robot.width * robot.width) / 12};
}
} // namespace

bool builtInSetup(const std::string &name, Setup &out) {
    out = {};
    out.name = name;

    // fire_docs/.agent/robot.md: blue cartridges, 36:48
    if (name == "fire_docs") {
        addSide(out.robot, fire::kLeftGroup, {-1, -2, -3}, 6, 48.0f / 36);
        addSide(out.robot, fire::kRightGroup, {4, 5, 6}, 6, 48.0f / 36);
        out.free_motors = {{7, 18}};
        out.devices = {{8, kImu}, {9, kRotation}, {10, kRotation}, {11, kDistance}, {12, kOptical}};
    } else if (name == "pros_template") {
        // Ports from the kernel template's main.cpp. The rest isn't specified there: green, direct drive
        addSide(out.robot, fire::kLeftGroup, {1, -2, 3}, 18, 1);
        addSide(out.robot, fire::kRightGroup, {-4, 5, -6}, 18, 1);
    } else {
        return false;
    }

    addWheelsAndBody(out.robot);

    return true;
}

} // namespace fire_sim
