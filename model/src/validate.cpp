// Checks that a RobotConfig describes a robot the models can simulate, naming the first bad field.
#include "fire/validate.hpp"

#include <cmath>
#include <initializer_list>

namespace fire {
namespace {
enum class Range { Finite, Nonnegative, Positive };

Range rangeOf(const Parameter Parameters::*member) {
    using P = Parameters;
    for (const auto m : {&P::com_x, &P::com_y}) {
        if (member == m) {
            return Range::Finite;
        }
    }

    for (const auto m :
         {&P::com_height, &P::resistance_temp_slope, &P::torque_temp_slope, &P::motor_delay, &P::friction_torque_left,
          &P::friction_torque_right, &P::viscous_friction_left, &P::viscous_friction_right, &P::battery_resistance,
          &P::rolling_resistance, &P::imu_delay, &P::tracking_delay, &P::motor_sensor_delay}) {
        if (member == m) {
            return Range::Nonnegative;
        }
    }

    return Range::Positive;
}

const char *check(float value, Range range) {
    if (!std::isfinite(value)) {
        return "must be finite";
    }

    if (range == Range::Positive && value <= 0) {
        return "must be positive";
    }

    if (range == Range::Nonnegative && value < 0) {
        return "must not be negative";
    }

    return nullptr;
}
} // namespace

ConfigError validate(const RobotConfig &c) {
    for (const auto &info : kParameterInfo) {
        if (const char *problem = check((c.parameters.*info.member).value, rangeOf(info.member))) {
            return {info.name, problem};
        }
    }

    const struct {
        const char *name;
        float value;
        Range range;
    } settings[] = {
        {"idle_current", c.idle_current, Range::Nonnegative},
        {"nominal_battery", c.nominal_battery, Range::Positive},
        {"gravity", c.gravity, Range::Positive},
        {"load_filter_time", c.load_filter_time, Range::Nonnegative},
        {"motor_settings.max_voltage", c.motor_settings.max_voltage, Range::Positive},
        {"smoothing.voltage", c.smoothing.voltage, Range::Positive},
        {"smoothing.load", c.smoothing.load, Range::Positive},
        {"smoothing.friction_limit", c.smoothing.friction_limit, Range::Positive},
        {"smoothing.friction_most", c.smoothing.friction_most, Range::Positive},
        {"smoothing.friction_corner", c.smoothing.friction_corner, Range::Positive},
        {"smoothing.traction_limit", c.smoothing.traction_limit, Range::Positive},
        {"smoothing.creep", c.smoothing.creep, Range::Positive},
        {"smoothing.slip_speed", c.smoothing.slip_speed, Range::Positive},
        {"smoothing.friction_speed", c.smoothing.friction_speed, Range::Positive},
        {"motor_settings.speed_limit_width", c.motor_settings.speed_limit_width, Range::Positive},
        {"motor_settings.current_limit_width", c.motor_settings.current_limit_width, Range::Positive},
        {"motor_settings.small_torque_scale", c.motor_settings.small_torque_scale, Range::Positive},
        {"motor_settings.small_back_emf_scale", c.motor_settings.small_back_emf_scale, Range::Positive},
        {"motor_settings.small_resistance_scale", c.motor_settings.small_resistance_scale, Range::Positive},
    };
    for (const auto &s : settings) {
        if (const char *problem = check(s.value, s.range)) {
            return {s.name, problem};
        }
    }

    const auto &derating = c.motor_settings;
    for (std::size_t i = 0; i < derating.derating_share.size(); ++i) {
        if (!(derating.derating_share[i] >= 0 && derating.derating_share[i] <= 1)) {
            return {"motor_settings.derating_share", "must be from 0 to 1"};
        }
        if (!std::isfinite(derating.derating_temperature[i]) ||
            (i > 0 && derating.derating_temperature[i] <= derating.derating_temperature[i - 1])) {
            return {"motor_settings.derating_temperature", "must rise from one level to the next"};
        }
    }

    if (c.motor_count > kMaxDriveMotors) {
        return {"motor_count", "is more than kMaxDriveMotors"};
    }

    if (c.wheel_count > kMaxDriveWheels) {
        return {"wheel_count", "is more than kMaxDriveWheels"};
    }

    if (c.tracking_count > kMaxTrackingWheels) {
        return {"tracking_count", "is more than kMaxTrackingWheels"};
    }

    for (int i = 0; i < c.motor_count; ++i) {
        const auto &m = c.motors[i];
        if (m.group >= kGroups) {
            return {"motors.group", "must be left or right", i};
        }

        if (check(m.cartridge, Range::Positive) || check(m.ratio, Range::Positive)) {
            return {"motors.ratio", "and cartridge must be positive", i};
        }
    }

    std::array<int, kGroups> wheels{};
    std::array<float, kGroups> side{};
    for (int i = 0; i < c.wheel_count; ++i) {
        const auto &w = c.wheels[i];
        if (w.group >= kGroups) {
            return {"wheels.group", "must be left or right", i};
        }

        if (check(w.radius, Range::Positive)) {
            return {"wheels.radius", "must be positive", i};
        }

        if (check(w.ratio, Range::Positive)) {
            return {"wheels.ratio", "must be positive", i};
        }

        if (check(w.x, Range::Finite) || check(w.y, Range::Finite)) {
            return {"wheels.x", "and y must be finite", i};
        }

        ++wheels[w.group];
        side[w.group] += w.y;
    }

    if (wheels[kLeftGroup] == 0 || wheels[kRightGroup] == 0) {
        return {"wheels", "are missing on one side"};
    }

    if (side[kLeftGroup] / wheels[kLeftGroup] <= side[kRightGroup] / wheels[kRightGroup]) {
        return {"wheels.y", "puts the left wheels right of the right wheels"};
    }

    for (int i = 0; i < c.tracking_count; ++i) {
        const auto &t = c.tracking[i];
        if (check(t.diameter.value, Range::Positive) || check(t.ratio, Range::Positive)) {
            return {"tracking.diameter", "and ratio must be positive", i};
        }
    }

    return {};
}

} // namespace fire
