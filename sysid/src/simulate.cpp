// Delays are applied here and not in either model: commands are shifted on the way in, sensors on the way out.
#include "simulate.hpp"

#include "fire/plant.hpp"
#include "fire/prediction.hpp"
#include "fire/skid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>

namespace fire::sysid {
namespace {
constexpr double kTick = 1e-3; // s, of the plant

// Cubic Hermite between samples. `near` is a row close to t
double at(const Path &path, std::size_t near, std::size_t motion, double t) {
    std::size_t i = std::clamp<std::size_t>(near, 1, path.size() - 1);
    while (i > 1 && path[i - 1].t >= t) {
        --i;
    }
    while (i + 1 < path.size() && path[i].t < t) {
        ++i;
    }

    const auto &a = path[i - 1], &b = path[i];
    const double h = b.t - a.t, s = (t - a.t) / h;
    if (motion >= kLeftAmps || s < 0) {
        const double u = std::clamp(s, 0.0, 1.0);
        return a.value[motion] + u * (b.value[motion] - a.value[motion]) +
               (motion < kLeftAmps ? (t - a.t) * a.rate[motion] : 0);
    }

    const double s2 = s * s, s3 = s2 * s;
    return (2 * s3 - 3 * s2 + 1) * a.value[motion] + (s3 - 2 * s2 + s) * h * a.rate[motion] +
           (3 * s2 - 2 * s3) * b.value[motion] + (s3 - s2) * h * b.rate[motion];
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

void replay(const Dataset &data, const RobotConfig &config, Engine engine, const Window &window, const Motion &start,
            Path &path, std::vector<std::array<double, 3>> *pose) {
    const auto &p = config.parameters;
    const double delay = p.motor_delay.value;
    const std::size_t rows = window.end - window.begin + 1;

    // No-load battery voltage: what was measured plus the sag, averaged so one noisy reading can't bias a window
    double battery = start.volts;
    for (std::size_t k = window.begin; k <= window.end; ++k) {
        battery += (data.battery_voltage[k] + p.battery_resistance.value * data.battery_current[k]) / double(rows);
    }

    const double temperature = data.temperature[window.begin];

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

            // Nothing needs the step after the last row
            std::array<SideLoad<double>, kGroups> sides;
            auto after = s;
            if (i + 1 < rows) {
                after = model.step(s, left, right, next - t, &sides);
            } else {
                sides = model.sides(s, left, right);
            }

            auto &now = path[i];
            now.t = t;
            now.rate = {s.v, s.vy, s.w, s.w, sides[kLeftGroup].shaft_speed, sides[kRightGroup].shaft_speed, 0, 0};
            now.value[kAngle] = s.yaw;
            now.value[kLeftAmps] = std::abs(sides[kLeftGroup].current);
            now.value[kRightAmps] = std::abs(sides[kRightGroup].current);

            // Trapezoid, as the model integrates its own position
            if (i > 0) {
                const auto &last = path[i - 1];
                for (const std::size_t c : {kAlong, kAcross, kTurned, kLeftTurned, kRightTurned}) {
                    now.value[c] = last.value[c] + 0.5 * (t - last.t) * (last.rate[c] + now.rate[c]);
                }
            }

            if (pose != nullptr) {
                (*pose)[i] = {s.x, s.y, s.yaw};
            }
            s = after;
        }
    } else if (engine == Engine::Skid) {
        const SkidModel<double> model(config, temperature, battery);
        SkidState<double> s{0, 0, 0, start.v, start.w, start.vy, 0, 0};
        model.roll(s);
        for (std::size_t i = 0; i < rows; ++i) {
            const std::size_t k = window.begin + i;
            const double t = data.t[k];
            const double next = k + 1 < data.t.size() ? data.t[k + 1] : t + 0.01;
            const double left = commanded(data, kLeftGroup, k, t - delay, next - delay);
            const double right = commanded(data, kRightGroup, k, t - delay, next - delay);

            std::array<SideLoad<double>, kGroups> sides;
            auto after = s;
            if (i + 1 < rows) {
                sides = model.sides(s, left, right);

                // Steps end where the delayed command changes, as an MPC's commands change only between its steps
                for (double from = t; from < next - 1e-9;) {
                    const double to = std::min(next, nextChange(data, k + 1, from - delay) + delay);
                    const double l = commanded(data, kLeftGroup, k, from - delay, to - delay);
                    const double r = commanded(data, kRightGroup, k, from - delay, to - delay);
                    after = model.step(after, l, r, std::max(to - from, 1e-9));
                    from = to;
                }
            } else {
                sides = model.sides(s, left, right);
            }

            auto &now = path[i];
            now.t = t;
            now.rate = {s.v, s.vy, s.w, s.w, s.left, s.right, 0, 0};
            now.value[kAngle] = s.yaw;
            now.value[kLeftAmps] = std::abs(sides[kLeftGroup].current);
            now.value[kRightAmps] = std::abs(sides[kRightGroup].current);

            if (i > 0) {
                const auto &last = path[i - 1];
                for (const std::size_t c : {kAlong, kAcross, kTurned, kLeftTurned, kRightTurned}) {
                    now.value[c] = last.value[c] + 0.5 * (t - last.t) * (last.rate[c] + now.rate[c]);
                }
            }

            if (pose != nullptr) {
                (*pose)[i] = {s.x, s.y, s.yaw};
            }
            s = after;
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
        double along = 0, across = 0, turned = 0;
        for (std::size_t i = 0; i < rows; ++i) {
            const std::size_t k = window.begin + i;
            const double t = data.t[k];
            const auto &state = plant.state();

            auto &now = path[i];
            now.t = t;
            now.rate = {state.vx, state.vy, state.w, state.w, state.speed[kLeftGroup], state.speed[kRightGroup], 0, 0};
            now.value = {along, across, turned, state.pose.yaw, state.angle[kLeftGroup], state.angle[kRightGroup],
                         0,     0};
            for (int m = 0; m < config.motor_count; ++m) {
                const auto group = config.motors[m].group;
                const double share = 2.0 / config.motor_count;
                now.value[kLeftAmps + group] += share * std::abs(plant.output().motor_current[m]);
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
                    const double vx = state.vx, vy = state.vy, w = state.w;
                    plant.step({inputs.data(), config.motor_count}, {}, tick);
                    along += 0.5 * tick * (vx + state.vx);
                    across += 0.5 * tick * (vy + state.vy);
                    turned += 0.5 * tick * (w + state.w);
                }
                from = from + stretch;
            }
        }
    }
}

void sense(const Dataset &data, const RobotConfig &config, const Window &window, const Path &path,
           std::vector<Row> &out) {
    const auto &p = config.parameters;
    const auto &forward = config.tracking[data.forward], &sideways = config.tracking[data.sideways];
    const double forward_cos = std::cos(forward.direction), forward_sin = std::sin(forward.direction);
    const double sideways_cos = std::cos(sideways.direction), sideways_sin = std::sin(sideways.direction);

    const std::size_t rows = path.size();
    out.resize(rows);
    for (std::size_t i = 0; i < rows; ++i) {
        const std::size_t k = window.begin + i;
        const double t = data.t[k];
        const double along = at(path, i, kAlong, t - p.tracking_delay.value);
        const double across = at(path, i, kAcross, t - p.tracking_delay.value);
        const double turned = at(path, i, kTurned, t - p.tracking_delay.value);

        out[i][kForward] = (forward_cos * along + forward_sin * across + forward.offset.value * turned) /
                           (0.5 * forward.diameter.value);
        out[i][kSideways] = (sideways_cos * along + sideways_sin * across + sideways.offset.value * turned) /
                            (0.5 * sideways.diameter.value);
        out[i][kYaw] = at(path, i, kAngle, t - p.imu_delay.value) * p.gyro_scale.value;
        out[i][kShaftLeft] = at(path, i, kLeftTurned, data.shaft_time[kLeftGroup][k]);
        out[i][kShaftRight] = at(path, i, kRightTurned, data.shaft_time[kRightGroup][k]);
        out[i][kCurrentLeft] = at(path, i, kLeftAmps, t - p.motor_sensor_delay.value);
        out[i][kCurrentRight] = at(path, i, kRightAmps, t - p.motor_sensor_delay.value);
    }
}

void simulate(const Dataset &data, const RobotConfig &config, Engine engine, const Window &window, const Motion &start,
              std::vector<Row> &out, std::vector<std::array<double, 3>> *pose) {
    Path path;
    replay(data, config, engine, window, start, path, pose);
    sense(data, config, window, path, out);
}

} // namespace fire::sysid
