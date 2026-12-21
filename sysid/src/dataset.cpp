// PROS units and signs to SI. Motors are read by their positive port number, so a negative port in the config flips
// both what was commanded and what was measured.
#include "fire/sysid/dataset.hpp"

#include <cmath>
#include <cstdlib>
#include <limits>

namespace fire::sysid {
namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kTicksPerRotorTurn = 50; // 1800 per output turn at 36:1, 900 at 18:1, 300 at 6:1

double number(const std::string &toml, const std::string &key) {
    const auto at = toml.find("\n" + key + " = ");
    return at == std::string::npos ? 0 : std::strtod(toml.c_str() + at + key.size() + 4, nullptr);
}

// A pair written as [a, b]
std::array<double, 2> pair(const std::string &toml, const std::string &key) {
    const auto at = toml.find("\n" + key + " = [");
    if (at == std::string::npos) {
        return {};
    }

    char *end = nullptr;
    const double a = std::strtod(toml.c_str() + at + key.size() + 5, &end);

    return {a, *end == ',' ? std::strtod(end + 1, nullptr) : 0};
}

// The forward-most and the sideways-most tracking wheels
void pickTracking(const RobotConfig &config, Dataset &out) {
    for (int i = 0; i < config.tracking_count; ++i) {
        const double along = std::abs(std::cos(config.tracking[i].direction));
        if (along > 0.9 && out.forward < 0) {
            out.forward = i;
        } else if (along < 0.1 && out.sideways < 0) {
            out.sideways = i;
        }
    }
}
} // namespace

Dataset convert(const log::Recording &r, const RobotConfig &config) {
    Dataset out;
    if (!r.error.empty()) {
        out.error = r.error;
        return out;
    }

    const auto column = [&](const std::string &name) {
        const int c = r.find(name);
        if (c < 0 && out.error.empty()) {
            out.error = "the recording has no channel " + name;
        }

        return c;
    };

    struct Motor {
        int command, position, stamp, current, temperature;
        double sign, radians; // Group rad per tick
        std::size_t group;
    };
    std::vector<Motor> motors;
    std::array<double, kGroups> count{};
    for (int i = 0; i < config.motor_count; ++i) {
        const auto &m = config.motors[i];
        const std::string name = "motor_" + std::to_string(std::abs(m.port));
        motors.push_back({column(name + ".command"), column(name + ".position"), column(name + ".timestamp"),
                          column(name + ".current"), column(name + ".temperature"), m.port < 0 ? -1.0 : 1.0,
                          2 * kPi / (kTicksPerRotorTurn * m.cartridge * m.ratio), m.group});
        ++count[m.group];
    }

    pickTracking(config, out);
    std::vector<int> tracking;
    std::vector<double> roll; // Wheel rad per count
    for (int i = 0; i < config.tracking_count; ++i) {
        const auto &wheel = config.tracking[i];
        tracking.push_back(column("tracking_" + std::string(wheel.name.data()) + ".position"));

        // Rotation sensors count hundredths of a degree, three-wire encoders whole ones
        const bool adi = wheel.sensor == TrackingSensor::AdiEncoder;
        const bool reversed = adi ? wheel.reversed : wheel.port < 0;
        roll.push_back((reversed ? -1 : 1) * (adi ? 1 : 0.01) * kPi / 180 / wheel.ratio);
    }

    const int rotation = column("imu.rotation");
    const int voltage = column("battery.voltage"), current = column("battery.current");
    if (out.error.empty() && (out.forward < 0 || out.sideways < 0)) {
        out.error = "identification needs one forward and one sideways tracking wheel";
    }
    if (!out.error.empty()) {
        return out;
    }

    const std::size_t rows = r.t_us.size();
    for (std::size_t k = 0; k < rows; ++k) {
        out.t.push_back(r.t_us[k] * 1e-6);

        std::array<double, kGroups> volts{}, shaft{}, stamp{}, amps{};
        double temperature = 0;
        for (const auto &m : motors) {
            const double command = r.at(k, m.command);
            const double share = 1 / count[m.group];
            volts[m.group] +=
                command == kCoast ? std::numeric_limits<double>::quiet_NaN() : share * m.sign * command * 1e-3;
            shaft[m.group] += share * m.sign * m.radians * r.at(k, m.position);
            stamp[m.group] += share * r.at(k, m.stamp) * 1e-3;
            amps[m.group] += share * std::abs(r.at(k, m.current)) * 1e-3;
            temperature += r.at(k, m.temperature) / double(motors.size());
        }

        for (std::size_t g = 0; g < kGroups; ++g) {
            out.volts[g].push_back(volts[g]);
            out.shaft[g].push_back(shaft[g]);
            out.shaft_time[g].push_back(stamp[g]);
            out.current[g].push_back(amps[g]);
        }
        out.temperature.push_back(temperature);

        // PROS counts rotation clockwise
        out.gyro.push_back(-r.at(k, rotation) * kPi / 180);
        out.battery_voltage.push_back(r.at(k, voltage) * 1e-3);
        out.battery_current.push_back(r.at(k, current) * 1e-3);

        for (int i = 0; i < config.tracking_count; ++i) {
            out.tracking[i].push_back(r.at(k, tracking[i]) * roll[i]);
        }
    }

    // Events are in order with the samples, so one pass finds each stage's rows
    std::size_t row = 0;
    for (const auto &e : r.events) {
        while (row < rows && r.t_us[row] < e.t_us) {
            ++row;
        }

        if (e.kind == kStageBegin) {
            out.segments.push_back({static_cast<Stage>(static_cast<int>(e.value)), row, rows});
        } else if (e.kind == kStageEnd && !out.segments.empty()) {
            out.segments.back().end = row;
        }
    }

    out.measured.taped_distance = number(r.header, "taped_distance");
    out.measured.turn_angle = number(r.header, "turn_angle") * kPi / 180;
    out.measured.area = pair(r.header, "area");

    return out;
}

} // namespace fire::sysid
