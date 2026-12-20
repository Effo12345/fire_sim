#include "sim/motor.hpp"

#include <doctest/doctest.h>

using namespace fire_sim;

TEST_CASE("a stalled motor heats and an idle one cools") {
    const fire::RobotConfig robot;
    const MotorTuning tuning;
    Motor motor(18, true, tuning, robot);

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
