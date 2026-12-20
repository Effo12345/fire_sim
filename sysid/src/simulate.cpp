// Delays are applied here and not in either model: commands are shifted on the way in, sensors on the way out.
#include "simulate.hpp"

#include "fire/plant.hpp"
#include "fire/prediction.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>

namespace fire::sysid {
namespace {
constexpr double kTick = 1e-3; // s, of the plant

// Totals since the window began, and their rates
struct Sample {
    double t = 0;
    Row value{}, rate{};
};

// Cubic Hermite between samples
double at(const std::vector<Sample> &path, std::size_t output, double t) {
    std::size_t i = 1;
    while (i + 1 < path.size() && path[i].t < t) {
        ++i;
    }

    const auto &a = path[i - 1], &b = path[i];
    const double h = b.t - a.t, s = (t - a.t) / h;
    if (output >= kCurrentLeft || s < 0) {
        const double u = std::clamp(s, 0.0, 1.0);
        return a.value[output] + u * (b.value[output] - a.value[output]) +
               (output < kCurrentLeft ? (t - a.t) * a.rate[output] : 0);
    }

    const double s2 = s * s, s3 = s2 * s;
    return (2 * s3 - 3 * s2 + 1) * a.value[output] + (s3 - 2 * s2 + s) * h * a.rate[output] +
           (3 * s2 - 2 * s3) * b.value[output] + (s3 - s2) * h * b.rate[output];
}

struct Levers {
    double forward_cos, forward_sin, forward_offset;
    double sideways_cos, sideways_sin, sideways_offset;
};

void setRates(Row &rate, const Levers &l, double v, double w, double vy, double left, double right) {
    rate[kForward] = l.forward_cos * v + l.forward_sin * vy + l.forward_offset * w;
    rate[kSideways] = l.sideways_cos * v + l.sideways_sin * vy + l.sideways_offset * w;
    rate[kYaw] = w;
    rate[kShaftLeft] = left;
    rate[kShaftRight] = right;
}

// When the command acting just after `t` gives way to the next one
double nextChange(const Dataset &data, std::size_t near, double t) {
    std::size_t k = std::min(near, data.t.size() - 1);
    while (k > 0 && data.t[k] > t + 1e-9) {
        --k;
    }

    return k + 1 < data.t.size() && data.t[k + 1] > t + 1e-9 ? data.t[k + 1] : 1e18;
}
} // namespace

double commanded(const Dataset &data, std::size_t side, std::size_t near, double from, double to) {
    const auto &t = data.t;
    const auto &volts = data.volts[side];

    std::size_t k = std::min(near, t.size() - 1);
    while (k > 0 && t[k] > from) {
        --k;
    }

    double sum = 0, coasting = 0;
    for (double now = from; now < to - 1e-12;) {
        const double until = k + 1 < t.size() ? std::min(to, std::max(t[k + 1], now)) : to;
        if (std::isnan(volts[k])) {
            coasting += until - now;
        } else {
            sum += volts[k] * (until - now);
        }
        now = until;
        k += k + 1 < t.size() ? 1 : 0;
    }

    return coasting > 0.5 * (to - from) ? std::numeric_limits<double>::quiet_NaN() : sum / (to - from - coasting);
}

Row logged(const Dataset &d, std::size_t k) {
    return {d.tracking[d.forward][k], d.tracking[d.sideways][k], d.gyro[k],
            d.shaft[kLeftGroup][k],   d.shaft[kRightGroup][k],   d.current[kLeftGroup][k],
            d.current[kRightGroup][k]};
}

void simulate(const Dataset &data, const RobotConfig &config, Engine engine, const Window &window, const Motion &start,
              std::vector<Row> &out, std::vector<std::array<double, 3>> *pose) {
    const auto &p = config.parameters;
    const auto &forward = config.tracking[data.forward], &sideways = config.tracking[data.sideways];
    const Levers levers{std::cos(forward.direction),  std::sin(forward.direction),  forward.offset.value,
                        std::cos(sideways.direction), std::sin(sideways.direction), sideways.offset.value};
    const double delay = p.motor_delay.value;
    const std::size_t rows = window.end - window.begin + 1;

    // No-load battery voltage: what was measured plus the sag, averaged so one noisy reading can't bias a window
    double battery = start.volts;
    for (std::size_t k = window.begin; k <= window.end; ++k) {
        battery += (data.battery_voltage[k] + p.battery_resistance.value * data.battery_current[k]) / double(rows);
    }

    const double temperature = data.temperature[window.begin];

    std::vector<Sample> path;
    path.assign(rows, {});
    if (pose != nullptr) {
        pose->assign(rows, {0, 0, 0});
    }

    if (engine == Engine::Prediction) {
        const PredictionModel<double> model(config, temperature, battery);
        PredictionState<double> s{0, 0, 0, start.v, start.w, start.vy};
        for (std::size_t i = 0; i < rows; ++i) {
            const std::size_t k = window.begin + i;
            const double t = data.t[k];
            const double next = k + 1 < data.t.size() ? data.t[k + 1] : t + 0.01;
            const double left = commanded(data, kLeftGroup, k, t - delay, next - delay);
            const double right = commanded(data, kRightGroup, k, t - delay, next - delay);
            const auto sides = model.sides(s, left, right);

            auto &now = path[i];
            now.t = t;
            setRates(now.rate, levers, s.v, s.w, s.vy, sides[kLeftGroup].shaft_speed, sides[kRightGroup].shaft_speed);
            now.value[kYaw] = s.yaw;
            now.value[kCurrentLeft] = std::abs(sides[kLeftGroup].current);
            now.value[kCurrentRight] = std::abs(sides[kRightGroup].current);

            // Trapezoid, as the model integrates its own position
            if (i > 0) {
                const auto &last = path[i - 1];
                for (const std::size_t c : {kForward, kSideways, kShaftLeft, kShaftRight}) {
                    now.value[c] = last.value[c] + 0.5 * (t - last.t) * (last.rate[c] + now.rate[c]);
                }
            }

            if (pose != nullptr) {
                (*pose)[i] = {s.x, s.y, s.yaw};
            }
            s = model.step(s, left, right, next - t);
        }
    } else {
        auto undelayed = config;
        undelayed.parameters.motor_delay.value = 0;

        // Too big for a task's stack
        const auto owned = std::make_unique<Plant>(undelayed);
        Plant &plant = *owned;
        plant.setBatteryVoltage(battery);
        plant.reset({});

        // Shafts start rolling without slip and settle within a few milliseconds
        PlantState s;
        s.vx = start.v;
        s.w = start.w;
        s.vy = start.vy;
        std::array<double, kGroups> y{}, radius{}, count{};
        for (int i = 0; i < config.wheel_count; ++i) {
            const auto &wheel = config.wheels[i];
            y[wheel.group] += wheel.y;
            radius[wheel.group] += wheel.radius * wheel.ratio;
            ++count[wheel.group];
        }
        for (std::size_t g = 0; g < kGroups; ++g) {
            s.speed[g] = (start.v - y[g] / count[g] * start.w) / (radius[g] / count[g]);
        }
        plant.setState(s);

        std::array<MotorInput, kMaxDriveMotors> inputs{};
        Row total{};
        for (std::size_t i = 0; i < rows; ++i) {
            const std::size_t k = window.begin + i;
            const double t = data.t[k];
            const auto &state = plant.state();

            auto &now = path[i];
            now.t = t;
            setRates(now.rate, levers, state.vx, state.w, state.vy, state.speed[0], state.speed[1]);
            now.value = total;
            now.value[kYaw] = state.pose.yaw;
            now.value[kShaftLeft] = state.angle[kLeftGroup];
            now.value[kShaftRight] = state.angle[kRightGroup];
            now.value[kCurrentLeft] = now.value[kCurrentRight] = 0;
            for (int m = 0; m < config.motor_count; ++m) {
                const auto group = config.motors[m].group;
                const double share = 2.0 / config.motor_count;
                now.value[kCurrentLeft + group] += share * std::abs(plant.output().motor_current[m]);
            }

            if (pose != nullptr) {
                (*pose)[i] = {state.pose.x, state.pose.y, state.pose.yaw};
            }
            if (i + 1 == rows) {
                break;
            }

            // Whole stretches of constant command, so a delay between ticks never blurs driving into coasting
            const double end = data.t[k + 1];
            for (double from = t; from < end - 1e-9;) {
                const double to = std::min(end, nextChange(data, k + 1, from - delay) + delay);
                const double stretch = std::max(to - from, 1e-9);
                for (int m = 0; m < config.motor_count; ++m) {
                    const double u = commanded(data, config.motors[m].group, k + 1, from - delay, to - delay);
                    inputs[m].mode = std::isnan(u) ? MotorInput::Mode::Coast : MotorInput::Mode::Voltage;
                    inputs[m].voltage = std::isnan(u) ? 0 : u;
                    inputs[m].temperature = temperature;
                }

                const int ticks = std::max(1, static_cast<int>(std::ceil(stretch / kTick - 1e-6)));
                const double tick = stretch / ticks;
                for (int j = 0; j < ticks; ++j) {
                    Row before{}, after{};
                    setRates(before, levers, state.vx, state.w, state.vy, 0, 0);
                    plant.step({inputs.data(), config.motor_count}, {}, tick);
                    setRates(after, levers, state.vx, state.w, state.vy, 0, 0);
                    total[kForward] += 0.5 * tick * (before[kForward] + after[kForward]);
                    total[kSideways] += 0.5 * tick * (before[kSideways] + after[kSideways]);
                }
                from = from + stretch;
            }
        }
    }

    // Through the sensors
    out.resize(rows);
    for (std::size_t i = 0; i < rows; ++i) {
        const std::size_t k = window.begin + i;
        const double t = data.t[k];
        out[i][kForward] = at(path, kForward, t - p.tracking_delay.value) / (0.5 * forward.diameter.value);
        out[i][kSideways] = at(path, kSideways, t - p.tracking_delay.value) / (0.5 * sideways.diameter.value);
        out[i][kYaw] = at(path, kYaw, t - p.imu_delay.value) * p.gyro_scale.value;
        out[i][kShaftLeft] = at(path, kShaftLeft, data.shaft_time[kLeftGroup][k]);
        out[i][kShaftRight] = at(path, kShaftRight, data.shaft_time[kRightGroup][k]);
        out[i][kCurrentLeft] = at(path, kCurrentLeft, t - p.motor_sensor_delay.value);
        out[i][kCurrentRight] = at(path, kCurrentRight, t - p.motor_sensor_delay.value);
    }
}

} // namespace fire::sysid
