#pragma once
// A simulated robot that drives the routine and records it as .firelog bytes, the way fire_sysid will on a brain.
#include <fire/robot_config.hpp>
#include <fire/sysid/fit.hpp>

#include <cstdint>
#include <vector>

namespace fire::testing {

struct HarnessOptions {
    sysid::Engine engine = sysid::Engine::Plant;
    std::uint64_t seed = 1;
    double noise = 1; // Scales every sensor's noise; encoder steps stay
};

// Runs every stage. `truth` is the robot; the fit is given something else.
std::vector<std::uint8_t> recordRoutine(const RobotConfig &truth, const HarnessOptions &options);

} // namespace fire::testing
