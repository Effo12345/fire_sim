#pragma once
#include <string>
#include <vector>

namespace fire_sim::app {

// Runs a program and waits for it. Output goes to ours. Returns its exit code, or -1 if it couldn't start
int runProcess(const std::vector<std::string> &command);

// Same, but collects stdout and stderr instead of showing them
int runProcess(const std::vector<std::string> &command, std::string &output);

} // namespace fire_sim::app
