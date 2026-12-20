// include/odometry.hpp
#pragma once

#include "types.hpp"

// Starts the task that tracks the pose. Call it once in initialize(), after the IMU has calibrated
void startTracking();

// Where the robot is: inches in the field frame, theta in radians (standard position)
lib::Pose getPose();

// Tells the tracker where the robot really is, at the start or after a reset
void setPose(lib::Pose pose);
