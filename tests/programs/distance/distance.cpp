// The distance sensor through PROS, and a wall that stops the robot
#include "check.hpp"

#include <cerrno>
#include <cmath>

pros::MotorGroup left({-1, -2, -3}, pros::MotorGearset::blue);
pros::MotorGroup right({4, 5, 6}, pros::MotorGearset::blue);
pros::Distance front(11);

void opcontrol() {
    errno = 0;
    CHECK(front.get_distance() == PROS_ERR && errno == EAGAIN);
    pros::delay(300);

    // From 8.5 in ahead of the middle to a wall 70.25 in away
    CHECK_NEAR(front.get_distance(), (70.25 - 8.5) * 25.4, 1);
    CHECK(front.get_confidence() > 10 && front.get_confidence() <= 63);

    left.move_voltage(5000);
    right.move_voltage(5000);
    pros::delay(700);
    CHECK(front.get_object_velocity() < -0.3);

    // Pushing against the wall, with the sensor flush with the front of the robot. It can't measure under 20 mm
    pros::delay(4000);
    CHECK_NEAR(front.get_distance(), 20, 1);
    CHECK(front.get_confidence() == 10);
    CHECK_NEAR(left.get_actual_velocity(), right.get_actual_velocity(), 1);

    finishTest();
}
