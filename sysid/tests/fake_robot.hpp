#pragma once
// A simulated robot and its operator behind the routine's Io: the plant seen through delayed, noisy PROS readings, and
// someone who reads the prompts, pushes the robot by hand and holds the button.
#include "../src/routine.hpp"

#include "fire/plant.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>
#include <numbers>
#include <random>
#include <string>
#include <string_view>

namespace fire::testing {

class FakeRobot : public sysid::Io {
  public:
    FakeRobot(const RobotConfig &truth, double taped_distance, std::uint64_t seed = 1)
        : truth_(truth), plant_(std::make_unique<Plant>(truth)), taped_(taped_distance), random_(seed) {
        temperature_.fill(truth.motor_settings.reference_temperature);
        history_.assign(kHistory, {});
    }

    // Trouble to cause. Times are in ticks of 10 ms
    long let_go_at = -1, let_go_for = 60;
    long unplug_imu_at = -1;
    int backward_port = 0; // This motor is wired against its side
    long backward_from = 0;
    int weak_port = 0;  // Draws half the current
    bool heats = false; // Motors warm up and report it in steps of 5 C. Thermal values assumed

    // What really happened
    double farthest_x = 0, farthest_y = 0; // m, of any corner from the middle of the area
    double speed_after_release = 0;        // m/s, 0.4 s after letting go
    long ticks = 0;
    int prompts = 0;
    std::string last_text;

    void tick() override {
        for (int i = 0; i < 10; ++i) {
            advance();
        }
        ++ticks;
        ++since_prompt_;

        if (let_go_at >= 0 && ticks == let_go_at + 40) {
            speed_after_release = std::hypot(plant_->state().vx, plant_->state().vy);
        }
        if (placed_) {
            watchArea();
        }
    }

    void read(sysid::Reading &out) override {
        constexpr double pi = std::numbers::pi;
        const auto &p = truth_.parameters;
        const auto &motors = past(p.motor_sensor_delay.value);
        const auto &tracking = past(p.tracking_delay.value);
        const auto &imu = past(p.imu_delay.value);

        out.t_us = static_cast<std::uint32_t>(ms_ * 1000);
        for (int i = 0; i < truth_.motor_count; ++i) {
            const auto &m = truth_.motors[i];
            const double sign =
                (m.port < 0 ? -1 : 1) * (std::abs(m.port) == backward_port && ticks >= backward_from ? -1 : 1);
            auto &r = out.motors[i];
            r.ok = true;
            r.position = static_cast<std::int32_t>(
                std::floor(sign * motors.shaft[m.group] * m.cartridge * m.ratio * 50 / (2 * pi) + 0.13 * i));
            r.timestamp = static_cast<std::uint32_t>(
                std::max(0.0, double(ms_) - std::round(p.motor_sensor_delay.value * 1000.0)));
            r.velocity = sign * motors.speed[m.group] * m.ratio * 60 / (2 * pi);
            r.current = static_cast<std::int32_t>(std::abs(std::abs(motors.current[i]) + noise(0.03)) *
                                                  (std::abs(m.port) == weak_port ? 500 : 1000));
            r.torque = std::abs(motors.current[i]) * p.torque_constant.value * m.cartridge;
            r.temperature = std::floor(temperature_[i] / 5) * 5;
            r.voltage = std::isnan(volts_[m.group]) ? 0 : static_cast<std::int32_t>(sign * volts_[m.group] * 1000);
        }

        for (int i = 0; i < truth_.tracking_count; ++i) {
            const auto &wheel = truth_.tracking[i];
            const double angle = (tracking.rolled[i] + noise(8e-4)) * wheel.ratio * (wheel.port < 0 ? -1 : 1);
            out.tracking[i] = {true, static_cast<std::int32_t>(std::floor(angle * 18000 / pi)), 0};
        }

        out.imu_ok = unplug_imu_at < 0 || ticks < unplug_imu_at;
        out.rotation = -(imu.yaw * p.gyro_scale.value + 4e-5 * ms_ * 1e-3 + noise(5e-4)) * 180 / pi;
        out.gyro_z = -imu.w * 180 / pi;
        out.accel = {0, 0, 1};

        const auto &battery = plant_->output();
        out.battery_voltage = static_cast<std::int32_t>((battery.battery_voltage + noise(0.02)) * 1000);
        out.battery_current = static_cast<std::int32_t>(battery.battery_current * 1000);
    }

    void drive(double left, double right) override {
        volts_ = {left, right};
    }

    bool held() override {
        return let_go_at < 0 || ticks < let_go_at || ticks >= let_go_at + let_go_for;
    }

    // A person takes a moment, and finishes pushing first
    bool confirm() override {
        if (!waiting_ || since_prompt_ < 40 || (push_ && rested_ < 300)) {
            return false;
        }

        if (push_ == Push::None && last_text.find("against a wall") != std::string::npos) {
            wall_ = plant_->state().pose;
        }
        if (last_text.find("middle\nof the clear area") != std::string::npos) {
            middle_ = plant_->state().pose;
            placed_ = true;
        }
        waiting_ = false;
        push_ = Push::None;

        return true;
    }

    void show(const char *, const char *text) override {
        last_text = text;
        const bool question =
            last_text.find("ress confirm") != std::string::npos || last_text.find("ress\nconfirm") != std::string::npos;
        if (!question) {
            return;
        }

        ++prompts;
        waiting_ = true;
        since_prompt_ = 0;
        rested_ = 0;
        const auto &pose = plant_->state().pose;
        if (last_text.find("Push it straight") != std::string::npos) {
            push_ = Push::Hand;
            target_ = {pose.x + taped_ * std::cos(pose.yaw), pose.y + taped_ * std::sin(pose.yaw), pose.yaw};
        } else if (last_text.find("same wall again") != std::string::npos) {
            push_ = Push::Hand;
            const double turns = std::round((pose.yaw - wall_.yaw) / (2 * std::numbers::pi));
            target_ = {wall_.x, wall_.y, wall_.yaw + turns * 2 * std::numbers::pi};
        }
    }

  private:
    enum Push { None = 0, Hand = 1 };
    static constexpr std::size_t kHistory = 100; // ms

    struct Snapshot {
        std::array<double, kMaxTrackingWheels> rolled{};
        std::array<double, kGroups> shaft{}, speed{};
        std::array<double, kMaxDriveMotors> current{};
        double yaw = 0, w = 0;
    };

    const Snapshot &past(double delay) const {
        return history_[history_.size() - 1 - static_cast<std::size_t>(std::lround(delay * 1000))];
    }

    double noise(double sigma) {
        return sigma * normal_(random_);
    }

    void advance() {
        std::array<MotorInput, kMaxDriveMotors> inputs{};
        for (int i = 0; i < truth_.motor_count; ++i) {
            const double volts = volts_[truth_.motors[i].group];
            inputs[i].mode = std::isnan(volts) ? MotorInput::Mode::Coast : MotorInput::Mode::Voltage;
            inputs[i].voltage = std::isnan(volts) ? 0 : volts;
            inputs[i].temperature = temperature_[i];
        }

        const PlantState before = plant_->state();
        plant_->step({inputs.data(), truth_.motor_count}, push_ ? hand() : Wrench{}, 1e-3);
        const auto &now = plant_->state();
        ++ms_;
        for (int i = 0; heats && i < truth_.motor_count; ++i) {
            const double current = plant_->output().motor_current[i];
            const double power = current * current * truth_.parameters.resistance.value;
            temperature_[i] += 1e-3 * (power / 40 - (temperature_[i] - 25) / 1200);
        }

        Snapshot next = history_.back();
        for (int i = 0; i < truth_.tracking_count; ++i) {
            const auto &wheel = truth_.tracking[i];
            const double along = 0.5 * (before.vx + now.vx), across = 0.5 * (before.vy + now.vy);
            const double speed = std::cos(wheel.direction) * along + std::sin(wheel.direction) * across +
                                 wheel.offset.value * 0.5 * (before.w + now.w);
            next.rolled[i] += speed * 1e-3 / (0.5 * wheel.diameter.value);
        }
        next.shaft = now.angle;
        next.speed = now.speed;
        next.current = plant_->output().motor_current;
        next.yaw = now.pose.yaw;
        next.w = now.w;
        history_.pop_front();
        history_.push_back(next);
    }

    // A stiff but slow hand, so the robot ends within a millimeter of the mark
    Wrench hand() {
        const auto &s = plant_->state();
        const double c = std::cos(s.pose.yaw), sn = std::sin(s.pose.yaw);
        const double vx = c * s.vx - sn * s.vy, vy = sn * s.vx + c * s.vy;
        const double ex = target_.x - s.pose.x, ey = target_.y - s.pose.y, turn = target_.yaw - s.pose.yaw;

        const bool there = std::hypot(ex, ey) < 1.5e-3 && std::abs(turn) < 2e-3 && std::hypot(vx, vy) < 5e-3;
        rested_ = there ? rested_ + 1 : 0;

        // Walking pace at most
        const double far = std::max(1e-9, std::hypot(ex, ey)), pace = std::min(0.4, 8 * far);
        const auto force = [](double want, double have) { return std::clamp(400 * (want - have), -60.0, 60.0); };

        return {force(pace * ex / far, vx), force(pace * ey / far, vy),
                std::clamp(40 * (std::clamp(8 * turn, -1.0, 1.0) - s.w), -8.0, 8.0)};
    }

    void watchArea() {
        const auto &pose = plant_->state().pose;
        for (const double x : {-0.5, 0.5}) {
            for (const double y : {-0.5, 0.5}) {
                const double bx = x * truth_.length, by = y * truth_.width;
                const double dx = pose.x - middle_.x + bx * std::cos(pose.yaw) - by * std::sin(pose.yaw);
                const double dy = pose.y - middle_.y + bx * std::sin(pose.yaw) + by * std::cos(pose.yaw);
                const double c = std::cos(middle_.yaw), s = std::sin(middle_.yaw);
                farthest_x = std::max(farthest_x, std::abs(c * dx + s * dy));
                farthest_y = std::max(farthest_y, std::abs(c * dy - s * dx));
            }
        }
    }

    RobotConfig truth_;
    std::unique_ptr<Plant> plant_;
    double taped_;
    std::mt19937_64 random_;
    std::normal_distribution<double> normal_;

    std::deque<Snapshot> history_; // One per ms, newest last
    std::array<double, kGroups> volts_{};
    std::array<double, kMaxDriveMotors> temperature_{}; // C
    long ms_ = 0;

    bool waiting_ = false, placed_ = false;
    int push_ = Push::None;
    long since_prompt_ = 0, rested_ = 0;
    Pose target_, wall_, middle_;
};

} // namespace fire::testing
