#pragma once
// `fire_sim check`: reads a robot.toml and prints what the simulator works out from it.
#include <string>

namespace fire_sim::app {

// Throws std::runtime_error naming the file, line and key if the description is wrong
void checkRobot(const std::string &file);

} // namespace fire_sim::app
