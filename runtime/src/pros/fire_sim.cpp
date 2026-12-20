#include "fire_sim.hpp"

#include "sim/simulation.hpp"

namespace fire_sim {

void reportPose(double x, double y, double heading, const PoseConvention &convention) {
    constexpr double kRadians = 3.14159265358979323846 / 180;
    const double turned = convention.degrees ? heading * kRadians : heading;
    const double yaw = convention.zero_heading * kRadians + (convention.clockwise ? -turned : turned);

    Simulation::get().reportPose(x * convention.meters_per_unit, y * convention.meters_per_unit, yaw);
}

void plot(const char *name, double value) {
    Simulation::get().plot(name, value);
}

void stop(int code) {
    Simulation::get().finish(static_cast<Exit>(code), "stopped by the code");
}

} // namespace fire_sim
