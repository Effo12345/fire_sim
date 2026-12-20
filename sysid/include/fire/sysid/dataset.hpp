#pragma once
// A recording in the units the model uses. This is the only place where PROS units and signs are converted, so a
// mistake here never ruins a recording (docs/contract/log_format.md).
#include "fire/log.hpp"
#include "fire/robot_config.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace fire::sysid {

enum class Stage : std::uint16_t { Preflight, Still, Distance, Turns, Ramps, Steps, SpinSteps, Arcs, Holdout, Warm };

// Event kinds in the log
inline constexpr std::uint16_t kStageBegin = 1; // Value: the stage
inline constexpr std::uint16_t kStageEnd = 2;

// Commanded millivolts that mean "coast". No voltage reaches it
inline constexpr int kCoast = -32768;

struct Segment {
    Stage stage = Stage::Preflight;
    std::size_t begin = 0, end = 0; // Rows
};

// What the operator measured, from the log header. Zero when absent.
struct Measurements {
    double taped_distance = 0;    // m driven in the Distance stage
    double turn_angle = 0;        // rad turned in the Turns stage, between the two times it was squared to the wall
    std::array<double, 2> area{}; // m, the clear floor the runs were planned for
};

struct Dataset {
    std::string error; // Empty when usable

    std::vector<double> t;                                        // s
    std::array<std::vector<double>, kGroups> volts;               // Commanded, forward-positive. NaN: coasting
    std::array<std::vector<double>, kGroups> shaft;               // rad, mean of the side's motors
    std::array<std::vector<double>, kGroups> shaft_time;          // s, when the motors measured it
    std::array<std::vector<double>, kGroups> current;             // A per motor, magnitude
    std::vector<double> temperature;                              // C, mean of the drive motors
    std::vector<double> gyro;                                     // rad counterclockwise, as reported
    std::array<std::vector<double>, kMaxTrackingWheels> tracking; // rad turned by each wheel
    std::vector<double> battery_voltage, battery_current;

    std::vector<Segment> segments;
    Measurements measured;
    int forward = -1, sideways = -1; // Which tracking wheels
};

Dataset convert(const log::Recording &recording, const RobotConfig &config);

} // namespace fire::sysid
