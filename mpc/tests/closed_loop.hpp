#pragma once
// Closed loop on the PC: the controller drives fire::Plant at 1 kHz, from the true state or from a stand-in estimator
// with delay and noise. Reports tracking error, constraint violations and solve time.
#include "fire/mpc/controller.hpp"
#include "fire/plant.hpp"
#include "fire/prediction.hpp"

#include "../../model/tests/robots.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <memory>
#include <random>
#include <vector>

namespace fire::mpc::testing {

using fire::testing::kInch;
using fire::testing::RobotOptions;

// B's test robots (model/tests/prediction_test.cpp)
inline std::vector<RobotOptions> robots() {
    return {
        {},
        {.traction_center = true},
        {.motors_per_side = 2, .wheels_per_side = 2, .cartridge = 18, .ratio = 1, .diameter = 4 * kInch, .mass = 4.5f},
        {.motors_per_side = 4, .wheels_per_side = 4, .ratio = 60.0f / 36.0f, .mass = 9.0f}};
}

inline const char *robotName(std::size_t i) {
    static const char *names[] = {"6 omni", "traction center", "4 motor 18:1", "8 motor"};
    return names[i];
}

// The stand-in estimator. Delays are the contract's priors, noise is assumed
struct EstimatorNoise {
    bool enabled = false;
    double delay = 0.010;    // s, tracking_delay and imu_delay priors
    double position = 0.002; // m
    double yaw = 0.003;      // rad
    double speed = 0.02;     // m/s, v and vy
    double turn_rate = 0.02; // rad/s

    bool stamped = true;  // The estimate carries its readings' time. False: stamped now, as if the delay were unknown
    bool zero_vy = false; // No perpendicular tracking wheel: vy reads 0
};

struct Report {
    double max_cross = 0, rms_cross = 0; // m, true pose against the track
    double max_heading = 0;              // rad, against the track
    double final_position = 0;           // m from the goal
    double final_heading = 0;            // rad from the goal
    double final_speed = 0;              // m/s
    double finished = -1;                // s when done() first held, -1 never
    double duration = 0;                 // s simulated

    double window_excess = 0;  // V, worst command outside the model's current and traction window
    double lateral_excess = 0; // m/s^2, worst |v w| over the limit
    double speed_excess = 0;   // m/s, worst wheel speed over the limit

    double mean_solve_us = 0, max_solve_us = 0; // update() on this PC
    int max_iterations = 0, iteration_limits = 0, failures = 0, cycles = 0, retries = 0;
};

inline PredictionState<double> fromPlant(const PlantState &s) {
    return {s.pose.x, s.pose.y, s.pose.yaw, s.vx, s.w, s.vy};
}

// `begin` sets the controller's goal. With a path, tracking error is measured against it and its end is the goal
template <class T>
Report run(const RobotConfig &config, const std::function<void(Controller<T> &)> &begin, const Path<T> *path,
           double goal_x, double goal_y, double goal_yaw, double duration, const EstimatorNoise &noise = {},
           const Settings<T> &settings = {}, const RobotConfig *plant_config = nullptr) {
    constexpr double kTick = 1e-3;
    const auto controller = std::make_unique<Controller<T>>(config, settings);
    const int every = static_cast<int>(std::lround(double(settings.period) / kTick));
    const PredictionModel<double> model(config);

    Plant plant(plant_config != nullptr ? *plant_config : config);
    plant.reset({});
    begin(*controller);

    Track<double> track;
    if (path != nullptr) {
        Path<double> copy;
        for (std::size_t i = 0; i < path->size(); ++i) {
            copy.add((*path)[i].x, (*path)[i].y);
        }
        if (path->hasStartHeading()) {
            copy.startHeading(path->startHeading());
        }
        if (path->hasEndHeading()) {
            copy.endHeading(path->endHeading());
        }
        copy.reverse = path->reverse;
        track.build(copy, 0.005);

        // A path's goal is its end
        const auto end = track.at(track.length());
        goal_x = end.x;
        goal_y = end.y;
        goal_yaw = end.heading;
    }

    std::mt19937 rng(11);
    std::normal_distribution<double> normal(0, 1);
    std::vector<PlantState> past;
    const int lag = static_cast<int>(std::lround(noise.delay / kTick));

    Report report;
    std::vector<MotorInput> in(config.motor_count);
    Command<T> command{};
    double progress = 0, cross_sum = 0, solve_sum = 0;
    int cross_count = 0;

    const int ticks = static_cast<int>(std::lround(duration / kTick));
    for (int tick = 0; tick < ticks; ++tick) {
        const double now = tick * kTick;
        past.push_back(plant.state());

        if (tick % every == 0) {
            Estimate<T> estimate;
            PlantState seen = plant.state();
            double seen_time = now;
            if (noise.enabled) {
                const int back = std::min(lag, int(past.size()) - 1);
                seen = past[past.size() - 1 - std::size_t(back)];
                seen_time = now - back * kTick;
            }

            auto s = fromPlant(seen);
            if (noise.enabled) {
                s.x += noise.position * normal(rng);
                s.y += noise.position * normal(rng);
                s.yaw += noise.yaw * normal(rng);
                s.v += noise.speed * normal(rng);
                s.vy += noise.speed * normal(rng);
                s.w += noise.turn_rate * normal(rng);
            }
            if (noise.zero_vy) {
                s.vy = 0;
            }
            estimate.state = {T(s.x), T(s.y), T(s.yaw), T(s.v), T(s.w), T(s.vy)};
            estimate.time = T(noise.stamped ? seen_time : now);

            const auto t0 = std::chrono::steady_clock::now();
            command = controller->update(estimate, T(now));
            const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
            solve_sum += us;
            report.max_solve_us = std::max(report.max_solve_us, us);
            ++report.cycles;

            const auto &d = controller->diagnostics();
            report.max_iterations = std::max(report.max_iterations, d.qp.iterations);
            report.iteration_limits += d.qp.status == QpStatus::IterationLimit ? 1 : 0;
            report.failures += d.fallback ? 1 : 0;
            report.retries = d.retries;
            if (controller->done() && report.finished < 0) {
                report.finished = now;
            }

            for (int i = 0; i < config.motor_count; ++i) {
                in[std::size_t(i)].mode = MotorInput::Mode::Voltage;
                in[std::size_t(i)].voltage = double(config.motors[i].group == 0 ? command.left : command.right);
            }
        }

        // Constraints at the true state, against the command acting now
        const auto truth = fromPlant(plant.state());
        const auto limits = model.limits(truth);
        const std::array<double, 2> volts{double(command.left), double(command.right)};
        for (std::size_t g = 0; g < kGroups; ++g) {
            const auto &side = limits.side[g];
            report.window_excess = std::max(
                {report.window_excess, volts[g] - side.voltage_max, side.voltage_min - volts[g]});

            const double wheel = plant.state().speed[g] * config.wheels[0].radius;
            report.speed_excess = std::max(report.speed_excess, std::abs(wheel) - side.speed);
        }
        report.lateral_excess = std::max(report.lateral_excess, std::abs(truth.v * truth.w) - limits.lateral_accel);

        if (!track.empty()) {
            progress = track.project(truth.x, truth.y, progress, 0.5);
            const auto p = track.at(progress);
            const double cross = -std::sin(p.heading) * (truth.x - p.x) + std::cos(p.heading) * (truth.y - p.y);
            const double heading = std::remainder(truth.yaw - p.heading, 2 * 3.14159265358979);

            // Only along the path, not while settling at its end
            if (progress < track.length() - 0.05) {
                report.max_cross = std::max(report.max_cross, std::abs(cross));
                report.max_heading = std::max(report.max_heading, std::abs(heading));
                cross_sum += cross * cross;
                ++cross_count;
            }
        }

        plant.step(in, {}, kTick);
    }

    const auto end = fromPlant(plant.state());
    report.final_position = std::hypot(end.x - goal_x, end.y - goal_y);
    report.final_heading = std::abs(std::remainder(end.yaw - goal_yaw, 2 * 3.14159265358979));
    report.final_speed = std::hypot(end.v, end.vy);
    report.rms_cross = cross_count > 0 ? std::sqrt(cross_sum / cross_count) : 0;
    report.mean_solve_us = solve_sum / std::max(report.cycles, 1);
    report.duration = duration;

    return report;
}

inline void print(const char *robot, const char *scenario, const char *estimator, const Report &r) {
    std::printf("  %-16s %-10s %-5s cross %5.1f/%5.1f mm  heading %4.1f deg  end %5.1f mm %4.1f deg %4.2f m/s  "
                "done %5.2f s  over: %4.2f V %4.2f m/s2 %4.2f m/s  solve %5.0f/%5.0f us  it %2d lim %3d fail %d "
                "retry %d\n",
                robot, scenario, estimator, 1000 * r.rms_cross, 1000 * r.max_cross, r.max_heading * 57.2958,
                1000 * r.final_position, r.final_heading * 57.2958, r.final_speed, r.finished, r.window_excess,
                r.lateral_excess, r.speed_excess, r.mean_solve_us, r.max_solve_us, r.max_iterations,
                r.iteration_limits, r.failures, r.retries);
}

} // namespace fire::mpc::testing
