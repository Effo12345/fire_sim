#pragma once
// Identifies a robot from inside a team's PROS 4 program:
//
//     #include "fire_sysid.hpp"
//     #include "fire_robot.hpp" // From `fire_sim robot-header`
//
//     void opcontrol() {
//         fire::sysid::Options options;
//         options.area = {2.4, 2.4};
//         options.taped_distance = 1.8;
//         options.robot_toml = robot_toml;
//         fire::sysid::run(robot, options);
//     }
#include "fire/robot_config.hpp"

#include "pros/misc.h"

#include <array>

namespace fire::sysid {

struct Options {
    std::array<double, 2> area{2.4, 2.4}; // m of clear floor, along and across the robot
    double taped_distance = 1.8;          // m between the tape marks
    int turns = 5;                        // Between the two times it is squared to a wall

    bool warm_repeat = false; // Warms the motors for several minutes, then measures how heat weakens the motors

    pros::controller_digital_e_t drive_button = pros::E_CONTROLLER_DIGITAL_R1; // Held to allow motion
    pros::controller_digital_e_t confirm_button = pros::E_CONTROLLER_DIGITAL_A;

    double recording_seconds = 450; // Memory to set aside: about 2.5 MB a minute for six motors
    double fit_seconds = 240;       // The fit stops here with its best values so far

    const char *robot_toml = ""; // The hand-written file, kept in the recording
};

// Runs every stage, fits, and prints the TOML to the terminal. With an SD card it also saves the TOML and the
// recording. Blocks until done. Nothing else may command the drive motors meanwhile.
void run(const RobotConfig &robot, const Options &options = {});

} // namespace fire::sysid
