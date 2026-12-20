#pragma once
// The gamepad or keyboard as a V5 controller.
#include "sim/link.hpp"

#include <fire/config.hpp>

#include <string>

namespace fire_sim::app {

struct Driver {
    link::Controller controller;
    std::string source; // For people
};

Driver readDriver(const fire::config::Sim &sim);

} // namespace fire_sim::app
