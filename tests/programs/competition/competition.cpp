// Runs a whole match. The runner checks the order of the callbacks in the trace.
#include "check.hpp"

namespace {
int autonomous_loops = 0;
int sessions = 0;

struct Guard {
    ~Guard() {
        CHECK(!"autonomous was unwound instead of deleted");
    }
};
} // namespace

void initialize() {
    CHECK(pros::competition::is_disabled());
    pros::delay(300);
}

void competition_initialize() {
    CHECK(pros::competition::is_connected());
    CHECK(pros::competition::is_disabled());
}

void disabled() {
    ++sessions;

    pros::Motor motor(1);
    for (;;) {
        motor.move(127);
        pros::delay(20);
        CHECK_NEAR(motor.get_actual_velocity(), 0, 20); // No power while disabled
    }
}

void autonomous() {
    CHECK(pros::competition::is_autonomous());
    Guard guard;

    for (;;) {
        ++autonomous_loops;
        pros::delay(10);
    }
}

void opcontrol() {
    CHECK(!pros::competition::is_autonomous() && !pros::competition::is_disabled());
    CHECK_NEAR(autonomous_loops, 1500, 2);
    CHECK(sessions == 1);

    const int loops = autonomous_loops;
    pros::delay(100);
    CHECK(autonomous_loops == loops);
    finishTest();
}
