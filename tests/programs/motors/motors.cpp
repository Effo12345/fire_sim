// Motors and motor groups on the fire_docs robot: ports -1, -2, -3 and 4, 5, 6, blue, 36:48, and a green motor on 7.
#include "check.hpp"

#include <cerrno>
#include <cmath>
#include <vector>

namespace {
pros::MotorGroup left({-1, -2, -3}, pros::MotorGearset::blue);
pros::MotorGroup right({4, 5, 6}, pros::MotorGearset::blue);

void stopAndSettle() {
    left.move(0);
    right.move(0);
    pros::delay(1500);
}

void testGroupDrives() {
    CHECK(left.size() == 3);
    CHECK(left.move(127) == 1);
    right.move(127);
    pros::delay(1000);

    // 600 rpm at 12 V, the same from every motor however it is mounted
    for (int i = 0; i < 3; ++i) {
        CHECK_NEAR(left.get_actual_velocity(i), 600, 5);
        CHECK_NEAR(right.get_actual_velocity(i), 600, 5);
        CHECK(left.get_voltage(i) == 12000);
    }

    CHECK(left.get_position() > 1000);
    CHECK_NEAR(left.get_position(), right.get_position(), 1e-6);

    // The same motor without the sign reads the other way
    CHECK_NEAR(pros::Motor(1, pros::MotorGearset::blue).get_position(), -left.get_position(), 1e-6);

    stopAndSettle();
    CHECK(left.tare_position_all() == 1);
    CHECK_NEAR(left.get_position(2), 0, 1e-6);
}

void testKernelMapping() {
    pros::Motor motor(7, pros::MotorGearset::green);

    // Integer math from the kernel: (power + 127) * 12000 / 127 - 12000, truncated
    const int expected[][2] = {{1, 94}, {64, 6047}, {-64, -6048}, {127, 12000}, {200, 12000}, {-200, -12000}};
    for (const auto &[power, millivolts] : expected) {
        motor.move(power);
        pros::delay(20);
        CHECK(motor.get_voltage() == millivolts);
    }

    motor.move(0);
    pros::delay(3000);
}

void testLiterals() {
    using namespace pros::literals;
    CHECK((5_mtr).get_port() == 5);
    CHECK((5_rmtr).get_port() == -5);
}

void testErrors() {
    pros::MotorGroup empty(std::vector<std::int8_t>{});
    errno = 0;
    CHECK(empty.move(50) == PROS_ERR && errno == EDOM);
    CHECK(std::isinf(empty.get_position()) && errno == EDOM);

    errno = 0;
    CHECK(std::isinf(left.get_position(3)) && errno == EOVERFLOW);
    CHECK(left.get_position_all().size() == 3);
    CHECK(left.get_voltage_all().size() == 3);

    errno = 0;
    CHECK(pros::c::motor_move(22, 10) == PROS_ERR && errno == ENXIO);
    CHECK(pros::c::motor_move(0, 10) == PROS_ERR && errno == ENXIO);

    // Port 8 has an inertial sensor
    errno = 0;
    CHECK(pros::c::motor_move(8, 10) == PROS_ERR && errno == EADDRINUSE);
}

// One group across both sides and the free green motor, and a motor that is in two groups
void testMixedGroups() {
    pros::MotorGroup mixed({-1, 4, 7});
    CHECK(mixed.get_gearing(0) == pros::MotorGears::blue);
    CHECK(mixed.get_gearing(2) == pros::MotorGears::green);

    mixed.tare_position_all();
    mixed.move_voltage(6000);
    pros::delay(1000);

    const std::vector<double> speeds = mixed.get_actual_velocity_all();
    const std::vector<std::int32_t> currents = mixed.get_current_draw_all();

    // The winding takes its share of the 6 V and back-EMF balances the rest, with the priors from robot_config.hpp
    for (int i = 0; i < 2; ++i) {
        const double rotor = (6 - currents[i] / 1000.0 * 2.54) / 0.0259;
        CHECK_NEAR(speeds[i], rotor / 6 * 60 / (2 * 3.14159265), 5);
    }

    // Nothing loads the free motor, so half voltage is half of 200 rpm
    CHECK_NEAR(speeds[2], 100, 3);

    pros::MotorGroup overlap({4, 5});
    CHECK_NEAR(overlap.get_position(0), mixed.get_position(1), 1e-6);
    mixed.move(0);
    stopAndSettle();
}

void testUnits() {
    pros::Motor motor(7, pros::MotorGearset::green);
    motor.tare_position();
    motor.move_voltage(12000);
    pros::delay(1005);
    motor.brake();
    pros::delay(3000);

    const double degrees = motor.get_position();
    motor.set_encoder_units(pros::MotorUnits::rotations);
    CHECK_NEAR(motor.get_position(), degrees / 360, 1e-9);
    motor.set_encoder_units(pros::MotorUnits::counts);
    CHECK_NEAR(motor.get_position(), degrees / 360 * 900, 1e-6);

    // The code's gearset only changes the scale, as on a real motor
    motor.set_encoder_units(pros::MotorUnits::degrees);
    motor.set_gearing(pros::MotorGearset::blue);
    CHECK_NEAR(motor.get_position(), degrees * 3, 1e-6);
    motor.set_gearing(pros::MotorGearset::green);

    // Zero can move, and the next absolute move is measured from it
    motor.set_zero_position(80);
    CHECK_NEAR(motor.get_position(), 80, 1e-6);
}

void testClosedLoop() {
    pros::Motor motor(-7, pros::MotorGearset::green);
    motor.move_velocity(120);
    pros::delay(1500);
    CHECK_NEAR(motor.get_actual_velocity(), 120, 2);
    CHECK(motor.get_target_velocity() == 120);

    motor.tare_position();
    motor.move_absolute(720, 150);
    pros::delay(4000);
    CHECK_NEAR(motor.get_position(), 720, 3);

    motor.move_relative(-360, 100);
    pros::delay(4000);
    CHECK_NEAR(motor.get_position(), 360, 3);
    CHECK_NEAR(motor.get_target_position(), 360, 3);

    motor.set_brake_mode(pros::MotorBrake::hold);
    motor.brake();
    pros::delay(500);
    CHECK_NEAR(motor.get_position(), 360, 3);
}
} // namespace

void opcontrol() {
    testGroupDrives();
    testKernelMapping();
    testLiterals();
    testErrors();
    testMixedGroups();
    testUnits();
    testClosedLoop();
    finishTest();
}
