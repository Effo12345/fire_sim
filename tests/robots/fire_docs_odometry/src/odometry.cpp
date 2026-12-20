// Copied from the fire_docs page "The Math of Position Tracking", unchanged below the includes and angle helpers
#include "main.h"

#include "globals.hpp"
#include "odometry.hpp"

#include <cmath>
#include <numbers>

double degreesToRadians(double degrees) {
    return degrees * std::numbers::pi / 180.0;
}

double wrapRadians(double radians) {
    return std::remainder(radians, 2.0 * std::numbers::pi);
}

// From Units and Coordinate Frames, with degreesToRadians
double wrapRadians(double radians);

const double TRACKER_DIAMETER = 2.75;  // inches
const double FORWARD_OFFSET = 1.5;     // forward wheel's line, inches right of the tracking center
const double SIDEWAYS_OFFSET = 4.0;    // sideways wheel's line, inches behind the tracking center

// What the sensors read at the end of the last update
static double lastForward = 0.0;
static double lastSideways = 0.0;
static double lastRotation = 0.0;
static bool started = false;

// Inches a tracker has rolled since its last reset, or not-a-number if the read failed
static double trackerInches(pros::Rotation& tracker) {
    int32_t position = tracker.get_position();

    if(position == PROS_ERR) {
        return std::nan("");
    }

    return position / 36000.0 * std::numbers::pi * TRACKER_DIAMETER;
}

// The pose after one step, if the center moved along a single arc
static lib::Pose arcStep(lib::Pose pose, double forward, double sideways, double turn) {
    // Take out what the turn did to each wheel
    double centerForward = forward - FORWARD_OFFSET * turn;
    double centerLeft = sideways + SIDEWAYS_OFFSET * turn;

    // Chord over arc, which is 1 when there was no turn
    double chordScale = 1.0;

    if(std::abs(turn) > 1e-9) {
        chordScale = 2.0 * std::sin(turn / 2.0) / turn;
    }

    double localForward = centerForward * chordScale;
    double localLeft = centerLeft * chordScale;

    // The chord points halfway through the turn
    double angle = pose.theta + turn / 2.0;

    pose.x += localForward * std::cos(angle) - localLeft * std::sin(angle);
    pose.y += localForward * std::sin(angle) + localLeft * std::cos(angle);
    pose.theta += turn;

    return pose;
}

static pros::MutexVar<lib::Pose> robotPose;

static void updatePose() {
    double forward = trackerInches(forwardTracker);
    double sideways = trackerInches(sidewaysTracker);
    double rotation = imu.get_rotation();

    // A failed read skips the update, so the next good one catches up
    if(!std::isfinite(forward) || !std::isfinite(sideways) || !std::isfinite(rotation)) {
        return;
    }

    // The first good read is the starting line, so it adds nothing
    if(!started) {
        lastForward = forward;
        lastSideways = sideways;
        lastRotation = rotation;
        started = true;
    }

    // The IMU counts clockwise, theta counts counterclockwise
    double turn = -degreesToRadians(rotation - lastRotation);

    pros::MutexVarLock<lib::Pose> pose = robotPose.lock();
    *pose = arcStep(*pose, forward - lastForward, sideways - lastSideways, turn);

    lastForward = forward;
    lastSideways = sideways;
    lastRotation = rotation;
}

void startTracking() {
    pros::Task tracker([]() {
        uint32_t now = pros::millis();

        while(true) {
            updatePose();

            pros::Task::delay_until(&now, 10);
        }
    });
}

lib::Pose getPose() {
    lib::Pose pose = *robotPose.lock();
    pose.theta = wrapRadians(pose.theta);

    return pose;
}

void setPose(lib::Pose pose) {
    *robotPose.lock() = pose;
}
