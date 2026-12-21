// A project with the fire_sysid template: fire_sim builds the library from its own source, and the routine starts
// and asks for its first step on the brain screen
#include "check.hpp"

#include "fire_robot.hpp"
#include "fire_sysid.hpp"

#include <string>

// As a team declares its drive, which sets each motor's gearing
pros::MotorGroup left({-1, -2, -3}, pros::MotorGearset::blue);
pros::MotorGroup right({4, 5, 6}, pros::MotorGearset::blue);

void opcontrol() {
    pros::Task task([] {
        fire::sysid::Options options;
        options.robot_toml = robot_toml;
        fire::sysid::run(robot, options);
    });

    const std::uint32_t start = pros::millis();
    while (fire_sim::screenText().empty() && pros::millis() - start < 5000) {
        pros::delay(10);
    }

    const std::string text = fire_sim::screenText();
    std::printf("screen: %s\n", text.c_str());
    CHECK(!text.empty());
    CHECK(text.find("Can't start") == std::string::npos);
    finishTest();
}
