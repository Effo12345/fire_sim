#include "sim/sensors.hpp"

#include <cmath>
#include <numbers>

namespace fire_sim {
namespace {
constexpr double kDegrees = 180 / std::numbers::pi;
constexpr double kGravity = 9.80665;
constexpr std::uint64_t kCalibrationTime = 2000; // ms. pros/imu.h: "should print about 2000 ms"

// Into 0 up to `period`
double wrapped(double value, double period) {
    const double rest = std::fmod(value, period);
    const double positive = rest < 0 ? rest + period : rest;

    return positive >= period ? 0 : positive;
}
} // namespace

double Encoder::shaftAngle() const {
    return wrapped(direction() * published_angle_, 2 * std::numbers::pi);
}

void Inertial::calibrate(std::uint64_t now) {
    now_ = now;
    ready_ = now + kCalibrationTime;
}

void Inertial::sense(const fire::PlantState &state, double turned) {
    sensed_turned_ -= scale_ * turned * kDegrees;
    sensed_rate_ = -scale_ * state.w * kDegrees;

    // The body's acceleration, felt away from the origin
    sensed_forward_ = (state.ax - state.yaw_accel * y_ - state.w * state.w * x_) / kGravity;
    sensed_left_ = (state.ay + state.yaw_accel * x_ - state.w * state.w * y_) / kGravity;
}

void Inertial::publish(std::uint64_t now) {
    const bool was_calibrating = calibrating();
    now_ = now;

    turned_ = sensed_turned_;
    rate_ = sensed_rate_;
    forward_ = sensed_forward_;
    left_ = sensed_left_;

    // Calibration ends with everything at zero
    if (was_calibrating) {
        rotation_zero_ = heading_zero_ = yaw_zero_ = turned_;
    }
}

double Inertial::heading() const {
    return wrapped(turned_ - heading_zero_, 360);
}

double Inertial::yaw() const {
    const double angle = wrapped(turned_ - yaw_zero_, 360);

    return angle > 180 ? angle - 360 : angle;
}

} // namespace fire_sim
