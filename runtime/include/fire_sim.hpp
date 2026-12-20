#pragma once
// For a team's code, in simulator builds only:
//
//     #ifdef FIRE_SIM
//     #include "fire_sim.hpp"
//     #endif
#ifndef FIRE_SIM
#error "fire_sim.hpp only exists in the simulator. Put its #include inside #ifdef FIRE_SIM"
#endif

namespace fire_sim {

// How the team's own code measures its pose. The defaults are the usual VEX convention: inches, with a heading in
// degrees that is 0 along +y and grows clockwise.
struct PoseConvention {
    double meters_per_unit = 0.0254;
    bool degrees = true;
    double zero_heading = 90; // Where heading 0 points, in degrees counterclockwise from +x
    bool clockwise = true;
};

// Records where the code thinks the robot is, next to the true pose
void reportPose(double x, double y, double heading, const PoseConvention &convention = {});

// Records a value over time
void plot(const char *name, double value);

// Ends a run early. The code becomes the program's exit code, for tests
[[noreturn]] void stop(int code = 0);

} // namespace fire_sim
