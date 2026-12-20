// fire_robot.hpp is written by `fire_sim robot-header` from robots/sensors.toml during the build
#include "fire_robot.hpp"

#include <fire/config.hpp>

#include <doctest/doctest.h>

#include <fstream>
#include <iterator>
#include <string>

using namespace fire;

TEST_CASE("the robot header holds the same robot as the TOML") {
    std::ifstream file(FIRE_TEST_DIR "/robots/sensors.toml", std::ios::binary);
    const std::string text{std::istreambuf_iterator<char>(file), {}};
    const config::Robot parsed = config::parseRobot(text, "sensors.toml");

    config::Robot included;
    included.config = robot;
    CHECK(config::robotHeader(included, text) == config::robotHeader(parsed, text));
    CHECK(robot.hash == parsed.config.hash);
    CHECK(robot.tracking_count == 4);
    CHECK(std::string(robot.tracking[0].name.data()) == "forward");
    CHECK(robot_toml == text);
}

TEST_CASE("the robot header leaves out the identified block") {
    config::Robot any;
    const std::string header =
        config::robotHeader(any, "schema_version = 1\n# >>> fire_sysid begin (replace)\n[identified]\nstatus = 1\n");

    CHECK(header.find("R\"fire_toml(schema_version = 1\n)fire_toml\"") != std::string::npos);
}
