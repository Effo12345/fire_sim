// Drives a route with every kind of motion while the fire_docs tracker runs
#include "main.h"

#include "globals.hpp"
#include "odometry.hpp"

#ifdef FIRE_SIM
#include "fire_sim.hpp"
#endif

pros::MotorGroup leftDrive({-1, -2, -3}, pros::MotorGearset::blue);
pros::MotorGroup rightDrive({4, 5, 6}, pros::MotorGearset::blue);
pros::Imu imu(8);
pros::Rotation forwardTracker(9);
pros::Rotation sidewaysTracker(10);

static void report() {
#ifdef FIRE_SIM
    lib::Pose pose = getPose();
    fire_sim::reportPose(pose.x, pose.y, pose.theta, {0.0254, false, 0, false});
#endif
}

static void drive(int left, int right, int time) {
    leftDrive.move_voltage(left);
    rightDrive.move_voltage(right);

    for(int i = 0; i < time; i += 10) {
        report();
        pros::delay(10);
    }
}

void initialize() {
    imu.reset(true);
    forwardTracker.reset_position();
    sidewaysTracker.reset_position();

    setPose({0.0, 0.0, 0.0});
    startTracking();
}

void autonomous() {
    drive(10000, 10000, 1200);
    drive(9000, 4000, 1500);
    drive(-8000, 8000, 1300);
    drive(5000, 11000, 1500);
    drive(-9000, -7000, 1500);
    drive(0, 0, 2500);
}

// Arcade drive, for trying the tracker by hand
void opcontrol() {
    pros::Controller master(pros::E_CONTROLLER_MASTER);

    while(true) {
        int forward = master.get_analog(ANALOG_LEFT_Y);
        int turn = master.get_analog(ANALOG_RIGHT_X);
        leftDrive.move(forward + turn);
        rightDrive.move(forward - turn);

        report();
        pros::delay(10);
    }
}
