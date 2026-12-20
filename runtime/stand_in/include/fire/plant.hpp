#pragma once
// Stand-in for Agent B's plant, with the interface from docs/contract/interfaces.md: an ideal differential drive whose
// wheels follow the voltage with a first-order lag. No slip, no scrub, no load. Remove this folder once model/ has one.
#include "fire/robot_config.hpp"

#include <array>
#include <cstdint>
#include <span>

namespace fire {

struct Vec2 {
    double x = 0, y = 0;
};

struct Pose {
    double x = 0, y = 0, yaw = 0;
};

struct Wrench {
    double fx = 0, fy = 0, mz = 0;
};

struct MotorInput {
    enum class Mode : std::uint8_t { Voltage, Coast, Brake };
    Mode mode = Mode::Coast;
    double voltage = 0; // Forward-positive
    double temperature = 25;
    double current_limit = 2.5;
};

struct PlantState {
    Pose pose;
    double vx = 0, vy = 0, yaw_rate = 0;       // Body frame, at the origin
    std::array<double, kGroups> group_angle{}; // rad
    std::array<double, kGroups> group_speed{}; // rad/s, positive drives forward
};

struct PlantOutput {
    std::array<double, kMaxDriveMotors> motor_current{}; // A
    std::array<double, kMaxDriveMotors> motor_torque{};  // N m at the motor's output shaft
    double battery_voltage = 12.8;
    double battery_current = 0;
};

class Plant {
  public:
    explicit Plant(const RobotConfig &config);

    void reset(const Pose &pose);
    void step(std::span<const MotorInput> motors, const Wrench &external, double dt);
    void applyImpulse(Vec2 point, Vec2 impulse);

    const PlantState &state() const {
        return state_;
    }

    const PlantOutput &output() const {
        return output_;
    }

  private:
    RobotConfig config_;
    PlantState state_;
    PlantOutput output_;
    std::array<double, kGroups> wheel_scale_{}; // Ground speed per rad/s of the group, m
    double track_ = 0;                          // Distance between the wheel lines, m
};

} // namespace fire
