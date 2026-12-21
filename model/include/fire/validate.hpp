#pragma once
// Up-front checks of a RobotConfig, for the PC loader and the brain alike: no exceptions, no allocation.
#include "fire/robot_config.hpp"

namespace fire {

struct ConfigError {
    const char *field = nullptr; // First bad field, named as in RobotConfig; null when the config is usable
    const char *problem = nullptr;
    int index = -1; // Which motor, wheel or tracking wheel

    explicit operator bool() const {
        return field != nullptr;
    }
};

// Geometry, drivetrain and parameters that the models can't run without.
ConfigError validate(const RobotConfig &config);

} // namespace fire
