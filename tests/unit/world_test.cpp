#include <fire/config.hpp>
#include <fire/world.hpp>

#include <doctest/doctest.h>

#include <array>
#include <cmath>
#include <fstream>
#include <iterator>
#include <numbers>

using namespace fire;
using doctest::Approx;

namespace {
constexpr double kPi = std::numbers::pi;
constexpr double kSize = 3.5687;

RobotConfig robot() {
    std::ifstream file(FIRE_TEST_DIR "/robots/fire_docs/robot.toml", std::ios::binary);

    return config::parseRobot(std::string{std::istreambuf_iterator<char>(file), {}}, "robot.toml").config;
}

void drive(Plant &plant, const World &world, const RobotConfig &config, double left, double right, double seconds) {
    std::array<MotorInput, 6> inputs;
    for (std::size_t i = 0; i < inputs.size(); ++i) {
        inputs[i] = {MotorInput::Mode::Voltage, i < 3 ? left : right};
    }

    for (int i = 0; i < std::lround(seconds * 1000); ++i) {
        plant.step(inputs, {}, 0.001);
        world.collide(plant, config, 0.001);
    }
}
} // namespace

TEST_CASE("rays meet the walls at the right distance and angle") {
    const World world(perimeter(kSize, kSize));

    CHECK(world.cast({0.5, 0.2}, 0, 5)->distance == Approx(kSize / 2 - 0.5));
    CHECK(world.cast({0.5, 0.2}, kPi / 2, 5)->distance == Approx(kSize / 2 - 0.2));
    CHECK(world.cast({0.5, 0.2}, kPi, 5)->distance == Approx(kSize / 2 + 0.5));
    CHECK(world.cast({0, 0}, kPi / 6, 5)->distance == Approx(kSize / 2 / std::cos(kPi / 6)));
    CHECK(world.cast({0, 0}, kPi / 6, 5)->incidence == Approx(kPi / 6));
    CHECK_FALSE(world.cast({0, 0}, 0, 1));

    // Just inside a wall, looking in and looking out
    CHECK(world.cast({kSize / 2 + 1e-4, 0}, 0, 5)->distance == 0);
    CHECK(world.cast({kSize / 2 + 1e-4, 0}, kPi, 5)->distance == Approx(kSize).epsilon(0.001));
    CHECK_FALSE(World().cast({0, 0}, 0, 1000));
}

TEST_CASE("a robot pushed into a wall at an angle squares up against it") {
    const RobotConfig config = robot();
    const World world(perimeter(kSize, kSize));

    for (const double degrees : {-15.0, 5.0, 15.0}) {
        Plant plant(config);
        plant.reset({0.8, 0, degrees * kPi / 180});
        drive(plant, world, config, 4, 4, 3);

        INFO("started at ", degrees, " degrees, ended at ", plant.state().pose.yaw * 180 / kPi);
        CHECK(std::abs(plant.state().pose.yaw) < 0.25 * kPi / 180);
        CHECK(plant.state().pose.x == Approx(kSize / 2 - config.length / 2).epsilon(0.002));
        CHECK(std::abs(plant.state().vx) < 0.005);
    }
}

TEST_CASE("full speed into a wall neither passes through nor bounces") {
    const RobotConfig config = robot();
    const World world(perimeter(kSize, kSize));
    Plant plant(config);
    plant.reset({-1, 0, 0});

    double farthest = -1, after = 0;
    bool hit = false;
    for (int i = 0; i < 3000; ++i) {
        drive(plant, world, config, 12, 12, 0.001);
        farthest = std::max(farthest, plant.state().pose.x);
        hit = hit || plant.state().pose.x > kSize / 2 - config.length / 2 - 1e-4;
        if (hit) {
            after = std::min(after, plant.state().vx);
        }
    }

    CHECK(hit);
    CHECK(farthest < kSize / 2 - config.length / 2 + 0.005);
    CHECK(after > -0.05);
}

TEST_CASE("a corner holds the robot on both sides, and it can drive away") {
    const RobotConfig config = robot();
    const World world(perimeter(kSize, kSize));
    Plant plant(config);
    plant.reset({1.3, 1.3, kPi / 4});

    drive(plant, world, config, 8, 8, 2);
    CHECK(std::hypot(plant.state().vx, plant.state().vy) < 0.05);
    CHECK(plant.state().pose.x < kSize / 2);
    CHECK(plant.state().pose.y < kSize / 2);

    const Pose stuck = plant.state().pose;
    drive(plant, world, config, -8, -8, 1);
    CHECK(std::hypot(plant.state().pose.x - stuck.x, plant.state().pose.y - stuck.y) > 0.3);
}

TEST_CASE("touching nothing changes nothing") {
    const RobotConfig config = robot();
    Plant walled(config), open(config);
    drive(walled, World(perimeter(kSize, kSize)), config, 3, 4, 1);
    drive(open, World(), config, 3, 4, 1);

    CHECK(walled.state().pose.x == open.state().pose.x);
    CHECK(walled.state().pose.yaw == open.state().pose.yaw);
}
