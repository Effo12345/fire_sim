#include "check.hpp"

#include <fire/config.hpp>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <numbers>
#include <stdexcept>

namespace fire_sim::app {
namespace {
constexpr double kInch = 0.0254;
constexpr double kPound = 0.45359237;

const char *statusName(fire::ParameterStatus status) {
    switch (status) {
    case fire::ParameterStatus::Identified:
        return "identified";
    case fire::ParameterStatus::Validated:
        return "validated";
    case fire::ParameterStatus::Prior:
        break;
    }

    return "prior";
}

void printSide(const fire::RobotConfig &c, std::uint8_t group, const char *name) {
    std::string ports;
    double top = 0;

    for (std::size_t i = 0; i < c.motor_count; ++i) {
        const fire::DriveMotor &motor = c.motors[i];
        if (motor.group != group) {
            continue;
        }

        // The slowest motor limits the side
        const double speed = c.parameters.rotor_speed_limit.value / (motor.cartridge * motor.ratio);
        top = ports.empty() ? speed : std::min(top, speed);
        ports += (ports.empty() ? "" : ", ") + std::to_string(motor.port);
    }

    for (std::size_t i = 0; i < c.wheel_count; ++i) {
        const fire::DriveWheel &wheel = c.wheels[i];
        if (wheel.group == group) {
            const double rpm = top * wheel.ratio * 60 / (2 * std::numbers::pi);
            const double speed = top * wheel.ratio * wheel.radius;
            std::printf("  %-6s motors %s, wheels up to %.0f rpm, %.2f m/s (%.1f in/s)\n", name, ports.c_str(), rpm, speed,
                        speed / kInch);
            return;
        }
    }
}
} // namespace

void checkRobot(const std::string &file) {
    std::ifstream stream(std::filesystem::path(std::u8string(file.begin(), file.end())), std::ios::binary);
    if (!stream) {
        throw std::runtime_error("can't read " + file);
    }

    const std::string text{std::istreambuf_iterator<char>(stream), {}};
    const fire::config::Robot robot = fire::config::parseRobot(text, file);
    const fire::RobotConfig &c = robot.config;
    const fire::Parameters &p = c.parameters;

    std::printf("%s, hash %06x\n\nDrivetrain, before friction and slip\n", robot.name.c_str(), unsigned(c.hash));
    printSide(c, fire::kLeftGroup, "left");
    printSide(c, fire::kRightGroup, "right");

    std::printf("\nBody\n  mass            %.2f kg (%.1f lb)\n  center of mass  %.3f, %.3f m from the origin\n"
                "  yaw inertia     %.4f kg m^2\n",
                p.mass.value, p.mass.value / kPound, p.com_x.value, p.com_y.value, p.yaw_inertia.value);

    std::printf("\nTracking wheels\n");
    for (std::size_t i = 0; i < c.tracking_count; ++i) {
        const fire::TrackingWheel &wheel = c.tracking[i];
        std::printf("  %-14s diameter %.4f m, offset %.4f m, %s\n", wheel.name.data(), wheel.diameter.value,
                    wheel.offset.value, statusName(wheel.diameter.status));
    }

    std::printf("\nModel parameters\n");
    for (const fire::ParameterInfo &info : fire::kParameterInfo) {
        const fire::Parameter &value = p.*info.member;
        const bool by_hand = std::ranges::find(robot.hand_priors, info.name) != robot.hand_priors.end();
        const char *source = by_hand ? "set in [model.parameters]" : info.source;
        std::printf("  %-26s %10.5g %-10s %s\n", info.name, value.value, info.unit,
                    value.status == fire::ParameterStatus::Prior ? source : statusName(value.status));
    }

    for (const std::string &warning : robot.warnings) {
        std::printf("\nwarning: %s\n", warning.c_str());
    }
}

} // namespace fire_sim::app
