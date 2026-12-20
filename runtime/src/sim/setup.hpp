#pragma once
// What is plugged into the brain. Built in for now: the TOML loader fills this in milestone A2.
#include "fire/robot_config.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace fire_sim {

// A motor that isn't on the drivetrain. It spins freely
struct FreeMotor {
    std::int8_t port = 0;
    float cartridge = 18; // Rotor turns per output turn
};

// Anything else on a smart port. Type values match v5_device_e_t
struct OtherDevice {
    std::uint8_t port = 0;
    std::uint8_t type = 0;
};

struct Setup {
    std::string name;
    fire::RobotConfig robot;
    std::vector<FreeMotor> free_motors;
    std::vector<OtherDevice> devices;
};

// Returns false if there is no built-in robot with that name
bool builtInSetup(const std::string &name, Setup &out);

} // namespace fire_sim
