#pragma once
// Replays a window of logged voltage through a model and reads it back through the robot's sensors.
#include "fire/sysid/dataset.hpp"
#include "fire/sysid/fit.hpp"

#include <array>
#include <vector>

namespace fire::sysid {

// What both the log and a simulation give at every row. Distances and angles count from anywhere
enum Output : std::size_t { kForward, kSideways, kYaw, kShaftLeft, kShaftRight, kCurrentLeft, kCurrentRight, kOutputs };

struct Window {
    std::size_t begin = 0, end = 0; // Rows; the last is included
};

// What a window starts with
struct Motion {
    double v = 0, w = 0, vy = 0;
    double volts = 0; // Battery, above what was measured over the window
};

using Row = std::array<double, kOutputs>;

// What the robot did, before any sensor saw it. Totals since the window began, and their rates
enum Motions : std::size_t {
    kAlong,
    kAcross,
    kTurned,
    kAngle,
    kLeftTurned,
    kRightTurned,
    kLeftAmps,
    kRightAmps,
    kMotions
};

struct Sample {
    double t = 0;
    std::array<double, kMotions> value{}, rate{};
};
using Path = std::vector<Sample>;

// Commanded volts of one side, averaged over [from, to], which may lie before the window. NaN: coasting
double commanded(const Dataset &data, std::size_t side, std::size_t near, double from, double to);

// Drives a window. `pose`, if given, gets the true path.
void replay(const Dataset &data, const RobotConfig &config, Engine engine, const Window &window, const Motion &start,
            Path &out, std::vector<std::array<double, 3>> *pose = nullptr);

// Reads a replay through the robot's sensors. Only their delays, scales, diameters and offsets matter here, so changing
// those needs no new replay
void sense(const Dataset &data, const RobotConfig &config, const Window &window, const Path &path,
           std::vector<Row> &out);

// Both: outputs at each row of the window, as the sensors would report them
void simulate(const Dataset &data, const RobotConfig &config, Engine engine, const Window &window, const Motion &start,
              std::vector<Row> &out, std::vector<std::array<double, 3>> *pose = nullptr);

// The logged outputs, in the same units
Row logged(const Dataset &data, std::size_t row);

} // namespace fire::sysid
