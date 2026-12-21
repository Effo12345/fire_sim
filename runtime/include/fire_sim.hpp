#pragma once
// For a team's code, in simulator builds only:
//
//     #ifdef FIRE_SIM
//     #include "fire_sim.hpp"
//     #endif
#ifndef FIRE_SIM
#error "fire_sim.hpp only exists in the simulator. Put its #include inside #ifdef FIRE_SIM"
#endif

#include "pros/misc.h"

#include <cstdint>
#include <string>

namespace fire_sim {

// How the team's own code measures its pose. The defaults are the usual VEX convention: inches, with a heading in
// degrees that is 0 along +y and grows clockwise.
struct PoseConvention {
    double meters_per_unit = 0.0254;
    bool degrees = true;
    double zero_heading = 90; // Where heading 0 points, in degrees counterclockwise from +x
    bool clockwise = true;
};

// Meters and radians, counterclockwise from +x: the simulator's own frame
inline constexpr PoseConvention kSi{1, false, 0, false};

// Records where the code thinks the robot is, next to the true pose
void reportPose(double x, double y, double heading, const PoseConvention &convention = {});

// Records a value over time
void plot(const char *name, double value);

//=== An operator, for code that stands in for a person, such as one that answers fire_sysid's prompts ===//

// Holds a controller button down, or lets it go. The real controller and the script still count
void hold(pros::controller_digital_e_t button, bool down = true);

// Holds it for this many ms, from now
void press(pros::controller_digital_e_t button, std::uint32_t ms = 100);

// The brain screen's text, one line per printed line. The revision changes whenever the text does
std::string screenText();
std::uint32_t screenRevision();

// Pushes the robot by hand, rolling its wheels through the simulated floor, to a pose in the code's frame. Slow, up to
// 0.4 m/s, with a smooth start and stop. Returns at once; pushing() says when the robot rests there. Turns the short
// way round. A new push replaces one under way
void push(double x, double y, double heading, const PoseConvention &convention = {});

// The same, by meters forward and left of the robot and radians counterclockwise, from where it is now
void pushBy(double forward, double left, double turn);

// False once the robot rests at the target, or when the push gave up because something holds the robot
bool pushing();

// Ends a run early. The code becomes the program's exit code, for tests
[[noreturn]] void stop(int code = 0);

} // namespace fire_sim
