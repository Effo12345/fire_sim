// The truth is simulated once over the whole routine, then read through delayed, noisy, quantized sensors.
#include "harness.hpp"

#include "../src/simulate.hpp"

#include <fire/log.hpp>
#include <fire/plant.hpp>
#include <fire/prediction.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <string>

namespace fire::testing {
namespace {
using sysid::Stage;
constexpr double kPi = 3.14159265358979323846;
constexpr double kPeriod = 0.01;
constexpr double kNan = std::numeric_limits<double>::quiet_NaN();

struct Leg {
    Stage stage;
    double seconds;
    double left, right;                     // V; NaN coasts
    double left_end = 1e9, right_end = 1e9; // For ramps
};

std::vector<Leg> routine() {
    std::vector<Leg> legs;
    const auto add = [&](Stage s, double seconds, double l, double r) { legs.push_back({s, seconds, l, r}); };
    const auto ramp = [&](double seconds, double l, double r) {
        legs.push_back({Stage::Ramps, seconds, 0, 0, l, r});
        add(Stage::Ramps, 0.6, 0, 0);
    };

    add(Stage::Still, 10, 0, 0);
    add(Stage::Distance, 4, 2.5, 2.5);
    add(Stage::Distance, 1, 0, 0);
    add(Stage::Turns, 6, -3, 3);
    add(Stage::Turns, 1, 0, 0);

    for (int i = 0; i < 2; ++i) {
        ramp(3.5, 7, 7);
        ramp(3.5, -7, -7);
        ramp(3.5, -7, 7);
        ramp(3.5, 7, -7);
    }

    for (const double volts : {4.0, 7.0, 10.0, 12.0}) {
        for (const double sign : {1.0, -1.0}) {
            add(Stage::Steps, 1.3, sign * volts, sign * volts);
            add(Stage::Steps, 0.7, kNan, kNan);
            add(Stage::Steps, 0.6, 0, 0);
        }
    }

    for (const double volts : {3.0, 5.0, 8.0}) {
        for (const double sign : {1.0, -1.0}) {
            add(Stage::SpinSteps, 0.8, -sign * volts, sign * volts);
            add(Stage::SpinSteps, 0.6, 0, 0);
            add(Stage::SpinSteps, 0.25, -sign * volts, sign * volts);
            add(Stage::SpinSteps, 0.25, sign * volts, -sign * volts);
        }
    }

    for (const double volts : {4.0, 7.0}) {
        for (const double sign : {1.0, -1.0}) {
            for (const double share : {0.75, 0.4}) {
                add(Stage::Arcs, 1.4, sign * volts, sign * volts * share);
                add(Stage::Arcs, 1.4, sign * volts * share, sign * volts);
                add(Stage::Arcs, 0.4, 0, 0);
            }
        }
    }

    for (const auto &[l, r] : {std::pair{6.0, 6.0},
                               {8.0, 5.0},
                               {3.0, 7.0},
                               {-4.0, 4.0},
                               {-6.0, -5.0},
                               {5.0, 2.0},
                               {9.0, 9.0},
                               {2.0, 4.0},
                               {-5.0, -7.0},
                               {0.0, 0.0}}) {
        add(Stage::Holdout, 0.9, l, r);
    }

    return legs;
}

// Noise that doesn't depend on call order, after amr_sim's sensors/random.hpp
std::uint64_t mix(std::uint64_t x) {
    x += 0x9e3779b97f4a7c15ull;
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ull;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebull;

    return x ^ (x >> 31);
}

class Noise {
  public:
    Noise(std::uint64_t seed, double scale) : key_(mix(seed)), scale_(scale) {}

    double operator()(std::uint64_t stream, std::uint64_t counter, double sigma) const {
        const auto uniform = [&](std::uint64_t i) {
            return (double(mix(mix(key_ ^ stream) ^ mix(2 * counter + i)) >> 11) + 0.5) * 0x1.0p-53;
        };
        return scale_ * sigma * std::sqrt(-2 * std::log(uniform(0))) * std::cos(2 * kPi * uniform(1));
    }

  private:
    std::uint64_t key_;
    double scale_;
};
} // namespace

std::vector<std::uint8_t> recordRoutine(const RobotConfig &truth, const HarnessOptions &options) {
    const auto &p = truth.parameters;

    // The commands, as a dataset the simulator can replay
    sysid::Dataset d;
    d.forward = 0;
    d.sideways = 1;
    struct Mark {
        std::size_t row;
        Stage stage;
        bool begin;
    };
    std::vector<Mark> marks;

    const auto legs = routine();
    for (std::size_t i = 0; i < legs.size(); ++i) {
        const auto &leg = legs[i];
        if (i == 0 || legs[i - 1].stage != leg.stage) {
            marks.push_back({d.t.size(), leg.stage, true});
        }

        const int rows = static_cast<int>(std::lround(leg.seconds / kPeriod));
        for (int k = 0; k < rows; ++k) {
            const double share = double(k) / rows;
            const std::array<double, 2> volts{
                leg.left_end < 1e8 ? leg.left + share * (leg.left_end - leg.left) : leg.left,
                leg.right_end < 1e8 ? leg.right + share * (leg.right_end - leg.right) : leg.right};
            for (std::size_t g = 0; g < kGroups; ++g) {
                // Whole millivolts, as PROS takes them
                d.volts[g].push_back(std::round(volts[g] * 1000) / 1000);
            }
            d.t.push_back(double(d.t.size()) * kPeriod);
        }

        if (i + 1 == legs.size() || legs[i + 1].stage != leg.stage) {
            marks.push_back({d.t.size() - 1, leg.stage, false});
        }
    }

    // The prediction model can't coast, so its robot brakes instead
    if (options.engine == sysid::Engine::Prediction) {
        for (auto &volts : d.volts) {
            for (auto &v : volts) {
                v = std::isnan(v) ? 0 : v;
            }
        }
    }

    const std::size_t rows = d.t.size();
    d.temperature.assign(rows, truth.motor_settings.reference_temperature);
    constexpr double open_circuit = 12.8;
    d.battery_voltage.assign(rows, open_circuit);
    d.battery_current.assign(rows, 0);
    for (std::size_t g = 0; g < kGroups; ++g) {
        d.shaft_time[g].resize(rows);
        for (std::size_t k = 0; k < rows; ++k) {
            // Motors stamp in whole milliseconds
            d.shaft_time[g][k] = std::floor((d.t[k] - p.motor_sensor_delay.value) * 1000 + 0.5) / 1000;
        }
    }

    std::vector<sysid::Row> seen;
    std::vector<std::array<double, 3>> path;
    sysid::simulate(d, truth, options.engine, {0, rows - 1}, {}, seen, &path);

    // What the operator measures
    const Noise noise(options.seed, options.noise);
    double taped = 0, turned = 0;
    for (std::size_t i = 0; i < marks.size(); i += 2) {
        const auto &a = path[marks[i].row], &b = path[marks[i + 1].row];
        if (marks[i].stage == Stage::Distance) {
            taped = std::hypot(b[0] - a[0], b[1] - a[1]) + noise(90, 0, 1e-3);
        } else if (marks[i].stage == Stage::Turns) {
            turned = (b[2] - a[2]) + noise(91, 0, 3e-3);
        }
    }

    std::vector<std::string> names;
    for (int i = 0; i < truth.motor_count; ++i) {
        names.push_back("motor_" + std::to_string(std::abs(truth.motors[i].port)));
    }
    std::vector<std::string> text;
    std::vector<log::ChannelType> types;
    const auto channel = [&](std::string name, log::ChannelType type) {
        text.push_back(std::move(name));
        types.push_back(type);
    };
    for (const auto &name : names) {
        channel(name + ".command", log::ChannelType::I16);
        channel(name + ".position", log::ChannelType::I32);
        channel(name + ".timestamp", log::ChannelType::I32);
        channel(name + ".current", log::ChannelType::I16);
        channel(name + ".temperature", log::ChannelType::F32);
    }
    channel("tracking_forward.position", log::ChannelType::I32);
    channel("tracking_sideways.position", log::ChannelType::I32);
    channel("imu.rotation", log::ChannelType::F32);
    channel("battery.voltage", log::ChannelType::I32);
    channel("battery.current", log::ChannelType::I32);

    const auto unit = [](const std::string &name) {
        const auto ends = [&](const char *suffix) { return name.ends_with(suffix); };
        return ends("command") || ends("voltage") ? "mV"
               : ends("timestamp")                ? "ms"
               : ends("current")                  ? "mA"
               : ends("temperature")              ? "C"
               : ends("rotation")                 ? "deg"
               : name.starts_with("tracking")     ? "cdeg"
                                                  : "ticks";
    };
    std::vector<log::Channel> channels;
    for (std::size_t i = 0; i < text.size(); ++i) {
        channels.push_back({text[i], types[i], unit(text[i])});
    }

    char measured[160];
    std::snprintf(measured, sizeof(measured), "[operator]\ntaped_distance = %.6f\nturn_angle = %.6f\n", taped,
                  turned * 180 / kPi);

    std::vector<std::uint8_t> buffer(16u << 20);
    log::Writer writer(buffer);
    writer.begin({"fire_sysid test harness", "sim", "", measured}, channels);

    constexpr double gyro_bias = 4e-5; // rad/s
    std::size_t mark = 0;
    for (std::size_t k = 0; k < rows; ++k) {
        const auto t_us = static_cast<std::uint32_t>(std::lround(d.t[k] * 1e6));
        for (; mark < marks.size() && marks[mark].row == k; ++mark) {
            writer.event(t_us, marks[mark].begin ? sysid::kStageBegin : sysid::kStageEnd,
                         float(static_cast<int>(marks[mark].stage)), "");
        }

        std::vector<double> row;
        double total = truth.idle_current;
        for (int i = 0; i < truth.motor_count; ++i) {
            const auto &m = truth.motors[i];
            const double sign = m.port < 0 ? -1 : 1;
            const double volts = d.volts[m.group][k];
            const double amps = std::abs(seen[k][sysid::kCurrentLeft + m.group]);
            total += amps;

            row.push_back(std::isnan(volts) ? sysid::kCoast : sign * volts * 1000);
            row.push_back(std::floor(
                sign * seen[k][sysid::kShaftLeft + m.group] * m.cartridge * m.ratio * 50 / (2 * kPi) + 0.13 * i));
            row.push_back(d.shaft_time[m.group][k] * 1000);
            row.push_back(std::abs(amps + noise(10 + i, k, 0.03)) * 1000);
            row.push_back(d.temperature[k]);
        }

        for (std::size_t i = 0; i < 2; ++i) {
            row.push_back(std::floor((seen[k][sysid::kForward + i] + noise(40 + i, k, 8e-4)) * 180 / kPi * 100));
        }
        row.push_back(-(seen[k][sysid::kYaw] + gyro_bias * d.t[k] + noise(50, k, 5e-4)) * 180 / kPi);
        row.push_back((open_circuit - p.battery_resistance.value * total + noise(60, k, 0.02)) * 1000);
        row.push_back(total * 1000);
        writer.sample(t_us, row);
    }
    buffer.resize(writer.bytes().size());

    return buffer;
}

} // namespace fire::testing
