// The fire_docs robot after First Autonomous. Code from these pages, unchanged apart from being put together:
// first-robot-program/inside-a-pros-project.mdx, driver-control.mdx and first-autonomous.mdx
#include "main.h"

pros::MotorGroup leftDrive({-1, -2, -3}, pros::MotorGearset::blue);
pros::MotorGroup rightDrive({4, 5, 6}, pros::MotorGearset::blue);
pros::Motor intake(7, pros::MotorGearset::green);
pros::Controller master(pros::E_CONTROLLER_MASTER);

void initialize() {
    pros::lcd::initialize();
    pros::lcd::set_text(1, "My first program");

    leftDrive.set_brake_mode_all(pros::MotorBrake::brake);
    rightDrive.set_brake_mode_all(pros::MotorBrake::brake);
    intake.set_brake_mode(pros::MotorBrake::coast);
}

void disabled() {}

void competition_initialize() {}

void driveFor(int voltage, int ms) {
    leftDrive.move_voltage(voltage);
    rightDrive.move_voltage(voltage);
    pros::delay(ms);

    leftDrive.brake();
    rightDrive.brake();

    // Let it finish rolling before the next move
    pros::delay(150);
}

// Positive voltage turns right
void turnFor(int voltage, int ms) {
    leftDrive.move_voltage(voltage);
    rightDrive.move_voltage(-voltage);
    pros::delay(ms);

    leftDrive.brake();
    rightDrive.brake();

    pros::delay(150);
}

void autonomous() {
    driveFor(6000, 1000);
    turnFor(4000, 460);

    intake.move(127);
    driveFor(6000, 1000);
    intake.brake();
}

void opcontrol() {
    bool intakeOn = false;

    while(true) {
        int forward = master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int turn = master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);

        double left = forward + turn;
        double right = forward - turn;

        // Over 127 on either side: shrink both so their ratio survives
        double biggest = std::max(std::abs(left), std::abs(right));
        if(biggest > 127) {
            left = left * 127 / biggest;
            right = right * 127 / biggest;
        }

        leftDrive.move(left);
        rightDrive.move(right);

        if(master.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_R1)) {
            intakeOn = !intakeOn;
        }

        if(master.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
            intake.move(-127);
        } else if(intakeOn) {
            intake.move(127);
        } else {
            intake.brake();
        }

        pros::delay(10);
    }
}
