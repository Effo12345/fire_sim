#pragma once
#include <fire/config.hpp>

#include <functional>
#include <string>
#include <vector>

namespace fire_sim::app {

struct ViewerSettings {
    std::vector<std::string> command; // The robot program and its options
    fire::config::Robot robot;
    fire::config::Sim sim;
    std::function<void()> rebuild; // Compiles the project again. Throws if that fails

    std::string snapshot;    // Save a picture here and close, without showing the window
    double snapshot_at = 10; // s of simulated time
};

// Shows the window until it is closed. Returns the exit code
int runViewer(const ViewerSettings &settings);

} // namespace fire_sim::app
