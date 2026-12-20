// The inertial sensor, rotation sensors and three-wire encoders, against PROS's documented behavior and each other
#include "check.hpp"

#include <cerrno>
#include <cmath>

pros::MotorGroup left({-1, -2, -3}, pros::MotorGearset::blue);
pros::MotorGroup right({4, 5, 6}, pros::MotorGearset::blue);
pros::Imu imu(8);
pros::Rotation forward(9);
pros::Rotation shaft(13);
pros::adi::Encoder encoder('E', 'F');
pros::adi::Encoder expander({15, 'G', 'H'}, true);

namespace {
void drive(int left_voltage, int right_voltage, int time) {
    left.move_voltage(left_voltage);
    right.move_voltage(right_voltage);
    pros::delay(time);
    left.brake();
    right.brake();
    pros::delay(1500);
}

void testCalibration() {
    const std::uint32_t start = pros::millis();
    CHECK(imu.reset() == 1);
    CHECK(imu.is_calibrating());

    errno = 0;
    CHECK(std::isinf(imu.get_heading()) && errno == EAGAIN);
    errno = 0;
    CHECK(imu.reset() == PROS_ERR && errno == EAGAIN);

    while (imu.is_calibrating()) {
        pros::delay(1);
    }
    CHECK_NEAR(double(pros::millis() - start), 2000, 20);
    CHECK_NEAR(imu.get_rotation(), 0, 1e-9);

    errno = 0;
    CHECK(pros::c::imu_get_heading(9) == PROS_ERR_F && errno == EADDRINUSE);
    errno = 0;
    CHECK(pros::c::rotation_get_position(22) == PROS_ERR && errno == ENXIO);
}

void testTurning() {
    // Turning left is counterclockwise, which the sensor counts down
    drive(-6000, 6000, 700);
    const double rotation = imu.get_rotation();
    CHECK(rotation < -90);
    CHECK_NEAR(imu.get_heading(), std::fmod(std::fmod(rotation, 360) + 360, 360), 1e-9);
    CHECK_NEAR(imu.get_yaw(), std::remainder(rotation, 360), 1e-9);

    imu.set_heading(90);
    CHECK_NEAR(imu.get_heading(), 90, 1e-9);
    CHECK_NEAR(imu.get_rotation(), rotation, 1e-9);
    imu.set_heading(400);
    CHECK_NEAR(imu.get_heading(), 0, 1e-9);
    imu.tare_rotation();
    CHECK_NEAR(imu.get_rotation(), 0, 1e-9);
}

void testEncoders() {
    forward.reset_position();
    shaft.reset_position();
    encoder.reset();
    expander.reset();
    left.tare_position_all();
    right.tare_position_all();
    drive(6000, 6000, 1000);

    // All on 2.75 in wheels. The expander's is reversed in the robot and again in the code
    const double degrees = forward.get_position() / 100.0;
    CHECK(degrees > 360);
    CHECK_NEAR(encoder.get_value(), degrees, 1);
    CHECK_NEAR(expander.get_value(), degrees, 1);

    // The drive shaft turns at three quarters of the motor, and this sensor counts backward
    CHECK_NEAR(shaft.get_position() / 100.0, -0.75 * right.get_position(), 1);

    CHECK(forward.get_angle() >= 0 && forward.get_angle() < 36000);
    forward.set_position(1234);
    CHECK_NEAR(forward.get_position(), 1234, 1);
    forward.reverse();
    forward.reset_position();
    drive(6000, 6000, 300);
    CHECK(forward.get_position() < -1000);

    errno = 0;
    CHECK(pros::c::adi_encoder_init('D', 'E', false) == PROS_ERR && errno == EINVAL);
}
} // namespace

void opcontrol() {
    testCalibration();
    testTurning();
    testEncoders();
    finishTest();
}
