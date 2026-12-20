// What global constructors do before PROS starts. Both 7316X robots build their chassis and tasks this way.
#include "check.hpp"

namespace {
bool initialized = false;
int loops = 0;
bool ran_before_initialize = false;

pros::Mutex mutex;
pros::MotorGroup drive({-1, -2, -3}, pros::MotorGearset::blue);
const int global_result = drive.set_brake_mode_all(pros::MotorBrake::hold);

pros::Task background([] {
    ran_before_initialize = !initialized;
    for (;;) {
        mutex.take();
        ++loops;
        mutex.give();
        pros::delay(10);
    }
});

const int loops_in_constructor = loops;

struct Waits {
    Waits() {
        pros::delay(50); // Nothing to wait on yet. Warns and returns
    }
} waits;
} // namespace

void initialize() {
    CHECK(pros::millis() < 10);
    pros::delay(100);
    initialized = true;
}

void opcontrol() {
    CHECK(global_result == 1);
    CHECK(loops_in_constructor == 0);
    CHECK(ran_before_initialize);
    CHECK(loops >= 10);
    CHECK(drive.get_brake_mode(0) == pros::MotorBrake::hold);
    finishTest();
}
