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

double Noise::normal() {
    double sum = -6;
    for (int i = 0; i < 12; ++i) {
        sum += double(random_() >> 11) * 0x1p-53;
    }

    return sum;
}

double Encoder::shaftAngle() const {
    return wrapped(direction() * published_angle_, 2 * std::numbers::pi);
}

Inertial::Inertial(const fire::Imu &mount, double scale, const fire::config::Sim &sim)
    : x_(mount.x), y_(mount.y), scale_(scale), model_(sim.inertial), ideal_(sim.ideal), noise_(sim.seed, mount.port) {
    drift_ = model_.drift * kDegrees * noise_.normal();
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
    const double elapsed = double(now - now_) / 1000;
    now_ = now;

    turned_ = sensed_turned_;
    rate_ = sensed_rate_;
    forward_ = sensed_forward_;
    left_ = sensed_left_;

    if (!ideal_) {
        const double wrong = drift_ + model_.rate_noise * kDegrees * noise_.normal();
        sensed_turned_ += wrong * elapsed;
        turned_ = sensed_turned_;
        rate_ += wrong;
        forward_ += model_.accel_noise * noise_.normal();
        left_ += model_.accel_noise * noise_.normal();
    }

    // Calibration ends with everything at zero
    if (was_calibrating) {
        rotation_zero_ = heading_zero_ = yaw_zero_ = turned_;
    }
}

void Inertial::setHeading(double degrees) {
    // 360 is 0, and kept as 360 it can read back just under 360
    heading_zero_ = turned_ - wrapped(degrees, 360);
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
      noise_(sim.seed, mount.port), next_(sim.distance.startup) {
    fixed_ = noise_.normal();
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
    const double noise = noise_.normal();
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

//=================================== GPS ===================================//

GpsSensor::GpsSensor(const fire::config::Device &mount, const fire::config::Sim &sim)
    : mount_(mount), model_(sim.gps), ideal_(sim.ideal), noise_(sim.seed, mount.port) {}

void GpsSensor::sense(const fire::PlantState &state, double time) {
    if (time + 1e-9 < next_) {
        return;
    }
    next_ += model_.period;

    const double c = std::cos(state.pose.yaw), s = std::sin(state.pose.yaw);
    const double spread = error();
    x_ = state.pose.x + c * mount_.x - s * mount_.y + spread * noise_.normal();
    y_ = state.pose.y + s * mount_.x + c * mount_.y + spread * noise_.normal();

    const double wrong = (ideal_ ? 0 : model_.heading_noise) * noise_.normal();
    turned_ = 90 - (state.pose.yaw + mount_.heading + wrong) * kDegrees;
    heading_ = wrapped(turned_, 360);
    rate_ = -state.w * kDegrees;
}

double GpsSensor::x() const {
    return x_ - offset_x * std::cos(heading_ / kDegrees) - offset_y * std::sin(heading_ / kDegrees);
}

double GpsSensor::y() const {
    return y_ + offset_x * std::sin(heading_ / kDegrees) - offset_y * std::cos(heading_ / kDegrees);
}

} // namespace fire_sim
