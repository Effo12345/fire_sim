#include "fire/plant.hpp"

#include <algorithm>
#include <cmath>

namespace fire {
namespace {
constexpr double kDriveLag = 0.10;      // s, command to speed. Placeholder
constexpr double kCoastLag = 0.60;      // s, rolling to a stop with no power. Placeholder
constexpr double kSupplyVoltage = 12.8; // V, nominal battery
constexpr double kMaxCommand = 12.0;    // V
} // namespace

Plant::Plant(const RobotConfig &config) : config_(config) {
    std::array<double, kGroups> lines{};

    for (std::size_t g = 0; g < kGroups; ++g) {
        int count = 0;

        for (std::size_t k = 0; k < config_.wheel_count; ++k) {
            const DriveWheel &wheel = config_.wheels[k];
            if (wheel.group != g) {
                continue;
            }

            wheel_scale_[g] += wheel.radius * wheel.ratio;
            lines[g] += wheel.y;
            ++count;
        }

        wheel_scale_[g] /= std::max(count, 1);
        lines[g] /= std::max(count, 1);
    }

    track_ = lines[kLeftGroup] - lines[kRightGroup];
}

void Plant::reset(const Pose &pose) {
    state_ = {};
    state_.pose = pose;
    output_ = {};
}

void Plant::step(std::span<const MotorInput> motors, const Wrench &, double dt) {
    const double ke = config_.parameters.back_emf_constant.value;
    const double kt = config_.parameters.torque_constant.value;
    const double resistance = config_.parameters.resistance.value;
    const double limit = config_.parameters.rotor_speed_limit.value;

    // Every powered motor pulls its group toward the speed its voltage asks for. Braking asks for zero
    std::array<double, kGroups> target{};
    std::array<int, kGroups> powered{};
    output_.battery_current = config_.idle_current;

    for (std::size_t i = 0; i < config_.motor_count; ++i) {
        const DriveMotor &motor = config_.motors[i];
        const MotorInput &input = motors[i];
        const double rotor = state_.group_speed[motor.group] * motor.ratio * motor.cartridge;

        output_.motor_current[i] = 0;
        output_.motor_torque[i] = 0;
        if (input.mode == MotorInput::Mode::Coast) {
            continue;
        }

        const double volts =
            input.mode == MotorInput::Mode::Voltage ? std::clamp(input.voltage, -kMaxCommand, kMaxCommand) : 0;
        target[motor.group] += volts / kMaxCommand * limit / (motor.ratio * motor.cartridge);
        ++powered[motor.group];

        // Only for telemetry. The stand-in's motion doesn't follow from torque
        const double current = std::clamp((volts - ke * rotor) / resistance, -input.current_limit, input.current_limit);
        output_.motor_current[i] = current;
        output_.motor_torque[i] = kt * current * motor.cartridge;
        output_.battery_current += std::max(0.0, volts * current / kSupplyVoltage);
    }

    std::array<double, kGroups> ground{};
    for (std::size_t g = 0; g < kGroups; ++g) {
        const double goal = powered[g] ? target[g] / powered[g] : 0;
        const double lag = powered[g] ? kDriveLag : kCoastLag;
        const double before = state_.group_speed[g];

        state_.group_speed[g] = goal + (before - goal) * std::exp(-dt / lag);
        const double average = (before + state_.group_speed[g]) / 2;
        state_.group_angle[g] += average * dt;
        ground[g] = average * wheel_scale_[g];
    }

    const double v = (ground[kLeftGroup] + ground[kRightGroup]) / 2;
    const double w = track_ > 0 ? (ground[kRightGroup] - ground[kLeftGroup]) / track_ : 0;
    const double middle = state_.pose.yaw + w * dt / 2;

    state_.pose.x += v * std::cos(middle) * dt;
    state_.pose.y += v * std::sin(middle) * dt;
    state_.pose.yaw += w * dt;
    state_.vx = v;
    state_.yaw_rate = w;
    output_.battery_voltage = kSupplyVoltage - config_.parameters.battery_resistance.value * output_.battery_current;
}

// The stand-in has no mass to push
void Plant::applyImpulse(Vec2, Vec2) {}

} // namespace fire
