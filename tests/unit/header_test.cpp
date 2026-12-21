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

TEST_CASE("the robot header writes every [model] value") {
    std::ifstream file(FIRE_TEST_DIR "/robots/sensors.toml", std::ios::binary);
    const std::string text{std::istreambuf_iterator<char>(file), {}};
    const std::string model = "\n[model]\nidle_current = 0.71\nnominal_battery = 12.51\ngravity = 9.81\n"
                              "load_filter_time = 0.0041\n[model.parameters]\nrolling_resistance = 0.031\n"
                              "[model.motor]\nmax_voltage = 11.1\nderating_share = [0.61, 0.31, 0.11, 0.01]\n"
                              "[model.smoothing]\nfriction_most = 0.91\nfriction_corner = 0.051\n"
                              "traction_limit = 0.021\ncreep = 0.011\n";
    const std::string header = config::robotHeader(config::parseRobot(text + model, "sensors.toml"), text + model);

    for (const char *line :
         {"c.idle_current = 0.709999979f;", "c.nominal_battery = 12.5100002f;", "c.gravity = 9.81000042f;",
          "c.load_filter_time = 0.00410000002f;", "c.parameters.rolling_resistance = {0.0309999995f",
          "c.motor_settings.max_voltage = 11.1000004f;", "c.motor_settings.derating_share[0] = 0.610000014f;",
          "c.motor_settings.derating_share[3] = 0.00999999978f;", "c.smoothing.friction_most = 0.910000026f;",
          "c.smoothing.friction_corner = 0.050999999f;", "c.smoothing.traction_limit = 0.0209999997f;",
          "c.smoothing.creep = 0.0109999999f;"}) {
        INFO(std::string(line));
        CHECK(header.find(line) != std::string::npos);
    }
    CHECK(header.find("c.rolling_resistance") == std::string::npos);
}
