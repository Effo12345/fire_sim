#include "sim/sensors.hpp"

#include <algorithm>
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

//================================= Distance ================================//

namespace {
// VEX: 20 to 2000 mm
constexpr double kNearest = 0.020, kFarthest = 2.000;
constexpr int kRays = 5;

// pros/distance.h: below 200 mm the confidence is 10
constexpr double kNearRange = 0.200;
constexpr std::int32_t kNearConfidence = 10;

// Assumed: a wall fills the view, and confidence halves by full range
constexpr std::int32_t kWallSize = 400;
constexpr double kRangeLoss = 0.5;
} // namespace

DistanceSensor::DistanceSensor(const fire::DistanceSensor &mount, const fire::config::Sim &sim)
    : mount_(mount), model_(sim.distance), ideal_(sim.ideal), sees_walls_(mount.height <= sim.wall_height),
      random_(std::uint64_t(sim.seed) << 8 | mount.port), next_(sim.distance.startup) {
    fixed_ = normal();
}

double DistanceSensor::normal() {
    double sum = -6;
    for (int i = 0; i < 12; ++i) {
        sum += double(random_() >> 11) * 0x1p-53;
    }

    return sum;
}

void DistanceSensor::sense(const fire::World &world, const fire::Pose &pose, double time) {
    if (time + 1e-9 < next_) {
        return;
    }
    next_ += model_.period;

    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    const fire::Vec2 from{pose.x + c * mount_.x - s * mount_.y, pose.y + s * mount_.x + c * mount_.y};
    std::optional<fire::Hit> nearest;

    for (int i = 0; sees_walls_ && i < kRays; ++i) {
        const double aside = model_.cone * (double(i) / (kRays - 1) - 0.5);
        const auto hit = world.cast(from, pose.yaw + mount_.heading + aside, kFarthest);
        if (hit && (!nearest || hit->distance < nearest->distance)) {
            nearest = hit;
        }
    }

    // Drawn every time, so what the sensor sees doesn't change later draws
    const double noise = normal();
    const bool had_last = ready_ && last_ >= 0;
    ready_ = true;

    if (!nearest) {
        distance_ = kNothing;
        confidence_ = 0;
        size_ = -1;
        velocity_ = 0;
        last_ = -1;
        return;
    }

    // The documented band counts as two standard deviations
    const double d = nearest->distance;
    const double sigma = ideal_ ? 0 : std::max(model_.near_error, model_.relative_error * d) / 2;
    const double error = sigma * (std::sqrt(model_.fixed_share) * fixed_ + std::sqrt(1 - model_.fixed_share) * noise);
    const double reading = std::max(kNearest, d + error);

    distance_ = static_cast<std::int32_t>(std::lround(reading * 1000));
    confidence_ = reading < kNearRange ? kNearConfidence
                                       : static_cast<std::int32_t>(std::lround(
                                             63 * std::cos(nearest->incidence) * (1 - kRangeLoss * d / kFarthest)));
    size_ = kWallSize;
    velocity_ = had_last ? (d - last_) / model_.period : 0;
    last_ = d;
}

} // namespace fire_sim
