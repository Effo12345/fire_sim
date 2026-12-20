// include/types.hpp
#pragma once

namespace lib {

struct PidGains {
    double kP = 0.0;
    double kI = 0.0;
    double kD = 0.0;
};

struct Point {
    double x = 0.0;    // inches, field frame
    double y = 0.0;
};

struct Pose {
    double x = 0.0;      // inches, field frame
    double y = 0.0;
    double theta = 0.0;  // radians, standard position (0 along +x, counterclockwise)
};

}
