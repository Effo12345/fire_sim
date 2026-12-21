#include "init.hpp"

#include <fire/config.hpp>

#include <doctest/doctest.h>

#include <regex>
#include <string>

using namespace fire;
using namespace fire_sim::app;
using doctest::Approx;

TEST_CASE("init reads ports and cartridges out of the code") {
    const std::string code = "// pros::MotorGroup leftOld({9, 10});\n"
                             "pros::MotorGroup leftDrive({-1, -2, -3}, pros::MotorGearset::blue);\n"
                             "pros::MotorGroup right_mg({4, 5, 6}, pros::v5::MotorGears::rpm_200);\n"
                             "pros::Motor lift(-7, pros::MotorGears::red);\npros::Motor again(4);\n"
                             "pros::Imu imu(8);\npros::Distance front(11);\n";
    const config::Robot robot = config::parseRobot(robotTemplate(code), "robot.toml");

    REQUIRE(robot.config.motor_count == 6);
    CHECK(robot.config.motors[0].port == -1);
    CHECK(robot.config.motors[0].cartridge == 6);
    CHECK(robot.config.motors[5].port == 6);
    CHECK(robot.config.motors[5].cartridge == 18);
    REQUIRE(robot.free_motors.size() == 1);
    CHECK(robot.free_motors[0].port == -7);
    CHECK(robot.free_motors[0].cartridge == 36);
    CHECK(robot.config.imus[0].port == 8);
    CHECK(robot.config.distances[0].port == 11);
}

TEST_CASE("init still writes a valid robot when the code says nothing") {
    const std::string text = robotTemplate("void opcontrol() {}\n");

    CHECK(config::parseRobot(text, "robot.toml").config.motor_count == 6);
    CHECK(text.find("# CHECK: signed") != std::string::npos);
}

TEST_CASE("init's sim.toml shows the real defaults") {
    const std::string text = simTemplate();
    const config::Sim plain = config::parseSim(text, "sim.toml");
    CHECK(plain.walls);

    // Uncommenting every key changes nothing
    const std::string full = std::regex_replace(text, std::regex("\n# (\\w+ = )"), "\n$1");
    REQUIRE(full != text);
    const config::Sim sim = config::parseSim(full, "sim.toml");
    const config::Sim defaults;

    CHECK(sim.size_x == Approx(defaults.size_x));
    CHECK(sim.wall_height == Approx(defaults.wall_height));
    CHECK(sim.seed == defaults.seed);
    CHECK(sim.ideal == defaults.ideal);
    CHECK(sim.speed == defaults.speed);
    CHECK(sim.unlisted_motors_spin == defaults.unlisted_motors_spin);
    CHECK(!plain.battery_voltage);
    CHECK(sim.battery_voltage.value_or(0) == Approx(RobotConfig{}.nominal_battery).epsilon(1e-6));
    CHECK(sim.motor_temperature == defaults.motor_temperature);
    CHECK(sim.autonomous_time == defaults.autonomous_time);
    CHECK(sim.driver_time == defaults.driver_time);
    CHECK(sim.distance.near_error == Approx(defaults.distance.near_error).epsilon(1e-5));
    CHECK(sim.distance.relative_error == defaults.distance.relative_error);
    CHECK(sim.distance.fixed_share == defaults.distance.fixed_share);
    CHECK(sim.distance.period == defaults.distance.period);
    CHECK(sim.distance.startup == defaults.distance.startup);
    CHECK(sim.distance.cone == Approx(defaults.distance.cone).epsilon(1e-5));
    CHECK(sim.inertial.drift == Approx(defaults.inertial.drift));
    CHECK(sim.inertial.rate_noise == Approx(defaults.inertial.rate_noise));
    CHECK(sim.inertial.accel_noise == defaults.inertial.accel_noise);
    CHECK(sim.gps.position_noise == Approx(defaults.gps.position_noise).epsilon(1e-5));
    CHECK(sim.gps.heading_noise == Approx(defaults.gps.heading_noise));
    CHECK(sim.gps.period == defaults.gps.period);
    CHECK(sim.sd_card == "sdcard");
    CHECK(sim.keys == defaults.keys);
    CHECK(sim.deadband == defaults.deadband);
}
