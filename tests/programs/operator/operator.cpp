// The operator calls of fire_sim.hpp: buttons held by the code, the brain screen's text, and pushes by hand. The
// script checks the true poses in the trace
#include "check.hpp"

#include <cmath>
#include <numbers>

pros::MotorGroup left({-1, -2, -3}, pros::MotorGearset::blue);
pros::MotorGroup right({4, 5, 6}, pros::MotorGearset::blue);
pros::Imu imu(8);
pros::Rotation forward(9);
pros::Controller master(pros::E_CONTROLLER_MASTER);

namespace {
constexpr double kWheel = 2.75 * 0.0254; // m, the forward tracking wheel

double rolled() { // m
    return forward.get_position() / 36000.0 * std::numbers::pi * kWheel;
}

void waitForPush(int most) { // ms
    const std::uint32_t start = pros::millis();
    while (fire_sim::pushing() && pros::millis() - start < std::uint32_t(most)) {
        pros::delay(10);
    }
    CHECK(!fire_sim::pushing());
}

void testButtons() {
    CHECK(!master.get_digital(pros::E_CONTROLLER_DIGITAL_A));
    fire_sim::press(pros::E_CONTROLLER_DIGITAL_A, 50);
    CHECK(master.get_digital(pros::E_CONTROLLER_DIGITAL_A));
    CHECK(master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A));
    pros::delay(60);
    CHECK(!master.get_digital(pros::E_CONTROLLER_DIGITAL_A));

    fire_sim::hold(pros::E_CONTROLLER_DIGITAL_R1);
    pros::delay(500);
    CHECK(master.get_digital(pros::E_CONTROLLER_DIGITAL_R1));
    fire_sim::hold(pros::E_CONTROLLER_DIGITAL_R1, false);
    CHECK(!master.get_digital(pros::E_CONTROLLER_DIGITAL_R1));
}

void testScreen() {
    pros::screen::erase();
    pros::screen::print(pros::E_TEXT_LARGE, 0, "Title");
    pros::screen::print(pros::E_TEXT_MEDIUM, 3, "Press %s", "confirm");
    CHECK(fire_sim::screenText() == "Title\n\n\nPress confirm");

    pros::delay(2);
    const std::uint32_t revision = fire_sim::screenRevision();

    // The same text again changes nothing
    pros::screen::erase();
    pros::screen::print(pros::E_TEXT_LARGE, 0, "Title");
    pros::screen::print(pros::E_TEXT_MEDIUM, 3, "Press confirm");
    pros::delay(2);
    CHECK(fire_sim::screenRevision() == revision);

    pros::screen::print(pros::E_TEXT_MEDIUM, 10, 100, "at five");
    pros::delay(2);
    CHECK(fire_sim::screenRevision() == revision + 1);
    CHECK(fire_sim::screenText() == "Title\n\n\nPress confirm\n\nat five");

    master.set_text(0, 0, "Push it");
    master.rumble(".");
}

void testPush() {
    left.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);
    right.set_brake_mode(pros::E_MOTOR_BRAKE_COAST);

    // Forward a meter: the tracking wheel rolls the whole way
    const double before = rolled();
    fire_sim::pushBy(1.0, 0, 0);
    CHECK(fire_sim::pushing());
    waitForPush(8000);
    CHECK_NEAR(rolled() - before, 1.0, 0.002);

    // A quarter turn left, which the inertial sensor counts clockwise
    const double heading = imu.get_rotation();
    fire_sim::pushBy(0, 0, std::numbers::pi / 2);
    waitForPush(8000);
    CHECK_NEAR(imu.get_rotation() - heading, -90, 0.2);

    // Back to the start, in the usual VEX convention: inches, heading 0 along +y, clockwise
    fire_sim::push(0, 0, 90);
    waitForPush(10000);
    pros::delay(500);
}

// Into the field wall, so the hand gives up after a while
void testGivingUp() {
    fire_sim::pushBy(2.5, 0, 0);
    waitForPush(20000);
}
} // namespace

void initialize() {
    imu.reset(true);
}

void opcontrol() {
    testButtons();
    testScreen();
    testPush();
    testGivingUp();
    finishTest();
}
