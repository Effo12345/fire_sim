#include "sim/motor.hpp"
#include "sim/setup.hpp"

#include <doctest/doctest.h>

#include <array>
#include <cmath>

using namespace fire_sim;

namespace {
Setup fireDocs() {
    Setup setup;
    REQUIRE(builtInSetup("fire_docs", setup));

    return setup;
}

void drive(fire::Plant &plant, double left, double right, double seconds) {
    std::array<fire::MotorInput, 6> inputs;
    for (std::size_t i = 0; i < inputs.size(); ++i) {
        inputs[i] = {fire::MotorInput::Mode::Voltage, i < 3 ? left : right};
    }

    for (int i = 0; i < std::lround(seconds * 1000); ++i) {
        plant.step(inputs, {}, 0.001);
    }
}
} // namespace

TEST_CASE("drives straight at the geared speed") {
    fire::Plant plant(fireDocs().robot);
    drive(plant, 12, 12, 3);

    // 600 rpm through 36:48 on a 3.25 in wheel
    const double speed = 600 * 0.75 / 60 * 3.14159265 * 3.25 * 0.0254;
    CHECK(plant.state().vx == doctest::Approx(speed).epsilon(0.001));
    CHECK(plant.state().pose.y == doctest::Approx(0));
    CHECK(plant.state().pose.yaw == doctest::Approx(0));
}

TEST_CASE("more power on the right turns left, about the point between the wheels") {
    fire::Plant plant(fireDocs().robot);
    drive(plant, -6, 6, 1);

    CHECK(plant.state().pose.yaw > 1);
    CHECK(std::hypot(plant.state().pose.x, plant.state().pose.y) < 1e-9);
}

TEST_CASE("a stalled motor heats and an idle one cools") {
    const Setup setup = fireDocs();
    const MotorTuning tuning;
    Motor motor(18, true, tuning, setup.robot);

    for (int i = 0; i < 60000; ++i) {
        motor.sense(0, 0, 2.5, 1, 0.001);
    }
    motor.publish(0);
    const double hot = motor.temperature();
    CHECK(hot > 30);

    for (int i = 0; i < 60000; ++i) {
        motor.sense(0, 0, 0, 0, 0.001);
    }
    motor.publish(0);
    CHECK(motor.temperature() < hot);
    CHECK(motor.temperature() > tuning.ambient);
}
