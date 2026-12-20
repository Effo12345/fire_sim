// The motor functions of pros/motors.h. Port signs are handled as the kernel's vdml_motors.c does.
#include "pros/motors.h"

#include "pros/apix.h"
#include "registry.hpp"
#include "sim/simulation.hpp"

#include <algorithm>
#include <cstdlib>

using namespace pros;
using namespace pros::c;

namespace {
constexpr std::int32_t kMoveRange = 127;
constexpr std::int32_t kVoltageRange = 12000; // mV

fire_sim::Motor *claimMotor(std::int8_t port) {
    const int number = std::abs(static_cast<int>(port));

    return fire_sim::claim(number, E_DEVICE_MOTOR) ? fire_sim::Simulation::get().motor(number) : nullptr;
}

int sign(std::int8_t port) {
    return port < 0 ? -1 : 1;
}

template <class Action> std::int32_t change(std::int8_t port, Action action) {
    fire_sim::Motor *motor = claimMotor(port);
    if (!motor) {
        return PROS_ERR;
    }

    action(*motor);

    return PROS_SUCCESS;
}

template <class Action> std::int32_t command(std::int8_t port, Action action) {
    return change(port, [&](fire_sim::Motor &motor) {
        fire_sim::Simulation::get().commanded(std::abs(static_cast<int>(port)));
        action(motor);
    });
}

template <class Result, class Getter> Result read(std::int8_t port, Result error, Getter getter) {
    const fire_sim::Motor *motor = claimMotor(port);

    return motor ? static_cast<Result>(getter(*motor)) : error;
}
} // namespace

namespace pros::c {
extern "C" {

//================================ Movement =================================//

std::int32_t motor_move(std::int8_t port, std::int32_t voltage) {
    voltage = std::clamp(voltage, -kMoveRange, kMoveRange) * sign(port);

    // The kernel's integer math, which truncates
    const std::int32_t millivolts = (voltage + kMoveRange) * kVoltageRange / kMoveRange - kVoltageRange;

    return motor_move_voltage(static_cast<std::int8_t>(std::abs(port)), millivolts);
}

std::int32_t motor_brake(std::int8_t port) {
    return motor_move_velocity(port, 0);
}

std::int32_t motor_move_absolute(std::int8_t port, double position, std::int32_t velocity) {
    return command(port, [&](auto &motor) { motor.setAbsoluteTarget(sign(port) * position, velocity); });
}

std::int32_t motor_move_relative(std::int8_t port, double position, std::int32_t velocity) {
    return command(port, [&](auto &motor) { motor.setRelativeTarget(sign(port) * position, velocity); });
}

std::int32_t motor_move_velocity(std::int8_t port, std::int32_t velocity) {
    return command(port, [&](auto &motor) { motor.setVelocity(sign(port) * velocity); });
}

std::int32_t motor_move_voltage(std::int8_t port, std::int32_t voltage) {
    return command(port, [&](auto &motor) { motor.setVoltage(sign(port) * voltage); });
}

std::int32_t motor_modify_profiled_velocity(std::int8_t port, std::int32_t velocity) {
    return change(port, [&](auto &motor) { motor.updateProfileVelocity(sign(port) * velocity); });
}

//================================ Telemetry ================================//

double motor_get_target_position(std::int8_t port) {
    return read<double>(port, PROS_ERR_F, [&](auto &motor) { return sign(port) * motor.targetPosition(); });
}

std::int32_t motor_get_target_velocity(std::int8_t port) {
    return read<std::int32_t>(port, PROS_ERR, [&](auto &motor) { return sign(port) * motor.targetVelocity(); });
}

double motor_get_actual_velocity(std::int8_t port) {
    return read<double>(port, PROS_ERR_F, [&](auto &motor) { return sign(port) * motor.velocity(); });
}

std::int32_t motor_get_current_draw(std::int8_t port) {
    return read<std::int32_t>(port, PROS_ERR, [](auto &motor) { return motor.current(); });
}

std::int32_t motor_get_direction(std::int8_t port) {
    return read<std::int32_t>(port, PROS_ERR,
                              [&](auto &motor) { return sign(port) * (motor.velocity() < 0 ? -1 : 1); });
}

double motor_get_efficiency(std::int8_t port) {
    return read<double>(port, PROS_ERR_F, [](auto &motor) { return motor.efficiency(); });
}

std::int32_t motor_is_over_current(std::int8_t port) {
    return read<std::int32_t>(port, PROS_ERR, [](auto &motor) { return motor.overCurrent(); });
}

std::int32_t motor_is_over_temp(std::int8_t port) {
    return read<std::int32_t>(port, PROS_ERR, [](auto &motor) { return motor.overTemperature(); });
}

std::uint32_t motor_get_faults(std::int8_t port) {
    return read<std::uint32_t>(port, PROS_ERR, [](auto &motor) {
        return (motor.overTemperature() ? E_MOTOR_FAULT_MOTOR_OVER_TEMP : 0) |
               (motor.overCurrent() ? E_MOTOR_FAULT_OVER_CURRENT : 0);
    });
}

std::uint32_t motor_get_flags(std::int8_t port) {
    return read<std::uint32_t>(port, PROS_ERR,
                               [](auto &motor) { return motor.moving() ? 0 : E_MOTOR_FLAGS_ZERO_VELOCITY; });
}

std::int32_t motor_get_raw_position(std::int8_t port, std::uint32_t *const timestamp) {
    return read<std::int32_t>(port, PROS_ERR, [&](auto &motor) {
        if (timestamp) {
            *timestamp = motor.timestamp();
        }

        return sign(port) * motor.rawPosition();
    });
}

double motor_get_position(std::int8_t port) {
    return read<double>(port, PROS_ERR_F, [&](auto &motor) { return sign(port) * motor.position(); });
}

double motor_get_power(std::int8_t port) {
    return read<double>(port, PROS_ERR_F, [](auto &motor) { return motor.power(); });
}

double motor_get_temperature(std::int8_t port) {
    return read<double>(port, PROS_ERR_F, [](auto &motor) { return motor.temperature(); });
}

double motor_get_torque(std::int8_t port) {
    return read<double>(port, PROS_ERR_F, [](auto &motor) { return motor.torque(); });
}

std::int32_t motor_get_voltage(std::int8_t port) {
    return read<std::int32_t>(port, PROS_ERR, [&](auto &motor) { return sign(port) * motor.voltage(); });
}

//============================== Configuration ==============================//

// Like the kernel, this one ignores the port's sign
std::int32_t motor_set_zero_position(std::int8_t port, const double position) {
    return change(port, [&](auto &motor) { motor.setZero(position); });
}

std::int32_t motor_tare_position(std::int8_t port) {
    return change(port, [](auto &motor) { motor.tare(); });
}

std::int32_t motor_set_brake_mode(std::int8_t port, const motor_brake_mode_e_t mode) {
    return change(port, [&](auto &motor) { motor.brake_mode = static_cast<fire_sim::BrakeMode>(mode); });
}

std::int32_t motor_set_current_limit(std::int8_t port, const std::int32_t limit) {
    return change(port, [&](auto &motor) { motor.current_limit = limit; });
}

std::int32_t motor_set_encoder_units(std::int8_t port, const motor_encoder_units_e_t units) {
    return change(port, [&](auto &motor) { motor.units = static_cast<fire_sim::EncoderUnits>(units); });
}

std::int32_t motor_set_gearing(std::int8_t port, const motor_gearset_e_t gearset) {
    return change(port, [&](auto &motor) { motor.setGearset(gearset); });
}

std::int32_t motor_set_reversed(std::int8_t port, const bool reverse) {
    return change(port, [&](auto &motor) { motor.reversed = reverse; });
}

std::int32_t motor_set_voltage_limit(std::int8_t port, const std::int32_t limit) {
    return change(port, [&](auto &motor) { motor.voltage_limit = limit; });
}

motor_brake_mode_e_t motor_get_brake_mode(std::int8_t port) {
    return read(port, E_MOTOR_BRAKE_INVALID, [](auto &motor) { return motor.brake_mode; });
}

std::int32_t motor_get_current_limit(std::int8_t port) {
    return read<std::int32_t>(port, PROS_ERR, [](auto &motor) { return motor.current_limit; });
}

motor_encoder_units_e_t motor_get_encoder_units(std::int8_t port) {
    return read(port, E_MOTOR_ENCODER_INVALID, [](auto &motor) { return motor.units; });
}

motor_gearset_e_t motor_get_gearing(std::int8_t port) {
    return read(port, E_MOTOR_GEARSET_INVALID, [](auto &motor) { return motor.gearset(); });
}

std::int32_t motor_is_reversed(std::int8_t port) {
    return read<std::int32_t>(port, PROS_ERR, [](auto &motor) { return motor.reversed; });
}

std::int32_t motor_get_voltage_limit(std::int8_t port) {
    return read<std::int32_t>(port, PROS_ERR, [](auto &motor) { return motor.voltage_limit; });
}

motor_type_e_t motor_get_type(std::int8_t port) {
    return read(port, static_cast<motor_type_e_t>(PROS_ERR), [](auto &) { return 0; });
}
}
} // namespace pros::c
