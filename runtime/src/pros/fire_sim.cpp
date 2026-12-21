#include "fire_sim.hpp"

#include "kernel/scheduler.hpp"
#include "sim/simulation.hpp"

#include <numbers>

namespace fire_sim {

namespace {
// In the contract frame: m and rad
double yawOf(double heading, const PoseConvention &convention) {
    constexpr double kRadians = std::numbers::pi / 180;
    const double turned = convention.degrees ? heading * kRadians : heading;

    return convention.zero_heading * kRadians + (convention.clockwise ? -turned : turned);
}

std::size_t buttonIndex(pros::controller_digital_e_t button) {
    const int index = button - pros::E_CONTROLLER_DIGITAL_L1;
    if (index < 0 || index >= static_cast<int>(kButtonCount)) {
        Simulation::get().finish(Exit::BadArguments, "fire_sim::press or hold got a button that doesn't exist");
    }

    return static_cast<std::size_t>(index);
}
} // namespace

void reportPose(double x, double y, double heading, const PoseConvention &convention) {
    Simulation::get().reportPose(x * convention.meters_per_unit, y * convention.meters_per_unit,
                                 yawOf(heading, convention));
}

void hold(pros::controller_digital_e_t button, bool down) {
    Scheduler::get().enter();
    Simulation::get().hold(buttonIndex(button), down);
}

void press(pros::controller_digital_e_t button, std::uint32_t ms) {
    Scheduler::get().enter();
    Simulation::get().press(buttonIndex(button), ms);
}

std::string screenText() {
    Scheduler::get().enter();

    return Simulation::get().screenText();
}

std::uint32_t screenRevision() {
    Scheduler::get().enter();

    return Simulation::get().screenRevision();
}

void push(double x, double y, double heading, const PoseConvention &convention) {
    Scheduler::get().enter();
    Simulation::get().push(
        {x * convention.meters_per_unit, y * convention.meters_per_unit, yawOf(heading, convention)});
}

void pushBy(double forward, double left, double turn) {
    Scheduler::get().enter();
    Simulation::get().pushBy(forward, left, turn);
}

bool pushing() {
    Scheduler::get().enter();

    return Simulation::get().pushing();
}

void plot(const char *name, double value) {
    Simulation::get().plot(name, value);
}

void stop(int code) {
    Simulation::get().finish(static_cast<Exit>(code), "stopped by the code");
}

} // namespace fire_sim
