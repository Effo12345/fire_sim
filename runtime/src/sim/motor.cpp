#include "sim/motor.hpp"

#include <algorithm>
#include <cmath>

namespace fire_sim {
namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kMaxVoltage = 12.0;
constexpr double kMaxCurrent = 2.5;
constexpr double kCountsPerRotorTurn = 50; // 1800, 900 and 300 counts per output turn at 36, 18 and 6:1

double rpmToRadians(double rpm) {
    return rpm * 2 * kPi / 60;
}
} // namespace

Motor::Motor(float cartridge, bool cartridge_known, const MotorTuning &tuning, const fire::RobotConfig &robot)
    : cartridge_(cartridge), cartridge_known_(cartridge_known), tuning_(tuning),
      rated_speed_(robot.parameters.rotor_speed_limit.value), resistance_(robot.parameters.resistance.value),
      torque_constant_(robot.parameters.torque_constant.value),
      back_emf_constant_(robot.parameters.back_emf_constant.value) {
    now_.temperature = tuning.ambient;
    published_ = now_;
}

//================================ Commands =================================//

void Motor::setVoltage(std::int32_t millivolts) {
    mode_ = Mode::Voltage;
    target_voltage_ = std::clamp(millivolts, -12000, 12000);
}

void Motor::setVelocity(std::int32_t rpm) {
    mode_ = Mode::Velocity;
    target_velocity_ = rpm;
}

void Motor::updateProfileVelocity(std::int32_t rpm) {
    target_velocity_ = rpm;
}

void Motor::setAbsoluteTarget(double position, std::int32_t rpm) {
    mode_ = Mode::Position;
    target_position_ = position;
    target_velocity_ = rpm;
}

void Motor::setRelativeTarget(double distance, std::int32_t rpm) {
    setAbsoluteTarget(position() + distance, rpm);
}

void Motor::setZero(double position) {
    zero_ = published_.angle - direction() * position / unitsPerRotorRad();
}

void Motor::tare() {
    zero_ = published_.angle;
}

void Motor::setGearset(int gearset) {
    gearset_ = gearset;

    // Nothing says which cartridge an unlisted motor has, so believe the code
    if (!cartridge_known_) {
        const double output = now_.angle / cartridge_;
        cartridge_ = static_cast<float>(codeRatio());
        now_.angle = output * cartridge_;
    }
}

//================================ Telemetry ================================//

double Motor::codeRatio() const {
    return gearset_ == 0 ? 36 : (gearset_ == 2 ? 6 : 18);
}

double Motor::unitsPerRotorRad() const {
    switch (units) {
    case EncoderUnits::Degrees:
        return 360 / (2 * kPi) / codeRatio();
    case EncoderUnits::Rotations:
        return 1 / (2 * kPi) / codeRatio();
    case EncoderUnits::Counts:
        break;
    }

    return kCountsPerRotorTurn / (2 * kPi);
}

double Motor::position() const {
    return direction() * (published_.angle - zero_) * unitsPerRotorRad();
}

std::int32_t Motor::rawPosition() const {
    return static_cast<std::int32_t>(std::lround(direction() * published_.angle * kCountsPerRotorTurn / (2 * kPi)));
}

double Motor::velocity() const {
    return direction() * published_.speed * 60 / (2 * kPi) / codeRatio();
}

std::int32_t Motor::voltage() const {
    return static_cast<std::int32_t>(std::lround(direction() * published_.voltage * 1000));
}

std::int32_t Motor::current() const {
    return static_cast<std::int32_t>(std::lround(std::abs(published_.current) * 1000));
}

double Motor::torque() const {
    return std::abs(published_.torque);
}

double Motor::power() const {
    return std::abs(published_.torque * published_.speed / cartridge_);
}

double Motor::efficiency() const {
    const double input = std::abs(published_.voltage * published_.current);

    return input > 0.01 ? std::min(100.0, 100 * power() / input) : 0;
}

double Motor::temperature() const {
    return published_.temperature;
}

bool Motor::overTemperature() const {
    return published_.temperature >= tuning_.over_temperature;
}

bool Motor::overCurrent() const {
    return current() >= current_limit;
}

bool Motor::moving() const {
    return std::abs(velocity()) >= 1;
}

//================================ Simulation ===============================//

double Motor::rotorSpeed(double rpm) const {
    return std::clamp(rpmToRadians(rpm) * codeRatio(), -rated_speed_, rated_speed_);
}

fire::MotorInput Motor::control(double dt) {
    fire::MotorInput input;
    input.temperature = now_.temperature;
    input.current_limit = std::clamp(current_limit / 1000.0, 0.0, kMaxCurrent);

    if (mode_ == Mode::Voltage && target_voltage_ != 0) {
        holding_ = false;
        input.mode = fire::MotorInput::Mode::Voltage;
        input.voltage = direction() * target_voltage_ / 1000.0;
    } else if (mode_ == Mode::Velocity && target_velocity_ != 0) {
        holding_ = false;
        input.mode = fire::MotorInput::Mode::Voltage;
        input.voltage = velocityLoop(direction() * rotorSpeed(target_velocity_), dt);
    } else if (mode_ == Mode::Position) {
        holding_ = false;
        const double target = zero_ + direction() * target_position_ / unitsPerRotorRad();
        const double limit = std::abs(rotorSpeed(target_velocity_));
        input.mode = fire::MotorInput::Mode::Voltage;
        input.voltage = velocityLoop(std::clamp(tuning_.position_kp * (target - now_.angle), -limit, limit), dt);
    } else {
        // Zero volts and zero velocity both follow the brake mode
        const fire::MotorInput stopped = stop(dt);
        input.mode = stopped.mode;
        input.voltage = stopped.voltage;
    }

    // The header says volts, but its example passes 10000. Accept both
    if (voltage_limit != 0) {
        const double limit = std::abs(voltage_limit) <= 12 ? std::abs(voltage_limit) : std::abs(voltage_limit) / 1000.0;
        input.voltage = std::clamp(input.voltage, -limit, limit);
    }

    now_.voltage = input.mode == fire::MotorInput::Mode::Voltage ? input.voltage : 0;

    return input;
}

fire::MotorInput Motor::stop(double dt) {
    fire::MotorInput input;

    if (brake_mode == BrakeMode::Hold) {
        if (!holding_) {
            holding_ = true;
            hold_angle_ = now_.angle;
            integral_ = 0;
        }

        input.mode = fire::MotorInput::Mode::Voltage;
        input.voltage =
            velocityLoop(std::clamp(tuning_.position_kp * (hold_angle_ - now_.angle), -rated_speed_, rated_speed_), dt);

        return input;
    }

    holding_ = false;
    integral_ = 0;
    input.mode = brake_mode == BrakeMode::Brake ? fire::MotorInput::Mode::Brake : fire::MotorInput::Mode::Coast;

    return input;
}

double Motor::velocityLoop(double target, double dt) {
    since_loop_ += dt;
    if (since_loop_ < tuning_.period) {
        return loop_voltage_;
    }

    since_loop_ = 0;

    const double error = target - now_.speed;
    const double feedforward = kMaxVoltage * target / rated_speed_;
    const double wanted = feedforward + tuning_.velocity_kp * error + integral_;
    loop_voltage_ = std::clamp(wanted, -kMaxVoltage, kMaxVoltage);

    // Don't wind up while saturated
    if (wanted == loop_voltage_) {
        integral_ += tuning_.velocity_ki * error * tuning_.period;
    }

    return loop_voltage_;
}

void Motor::sense(double angle, double speed, double current, double torque, double dt) {
    now_.angle = angle * cartridge_;
    now_.speed = speed * cartridge_;
    now_.current = current;
    now_.torque = torque;

    const double loss = current * current * resistance_;
    now_.temperature += (loss - tuning_.cooling * (now_.temperature - tuning_.ambient)) / tuning_.heat_capacity * dt;
}

void Motor::spinFree(const fire::MotorInput &input, double dt) {
    const bool coasting = input.mode == fire::MotorInput::Mode::Coast;
    const double volts = input.mode == fire::MotorInput::Mode::Voltage ? input.voltage : 0;
    const double goal = volts / kMaxVoltage * rated_speed_;
    const double speed =
        goal + (now_.speed - goal) * std::exp(-dt / (coasting ? tuning_.free_coast_lag : tuning_.free_lag));
    const double angle = now_.angle + (now_.speed + speed) / 2 * dt;

    const double limit = input.current_limit;
    const double current = coasting ? 0 : std::clamp((volts - back_emf_constant_ * speed) / resistance_, -limit, limit);

    sense(angle / cartridge_, speed / cartridge_, current, torque_constant_ * current * cartridge_, dt);
}

void Motor::publish(std::uint32_t tick) {
    published_ = now_;
    timestamp_ = tick;
}

} // namespace fire_sim
