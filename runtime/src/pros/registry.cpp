#include "registry.hpp"

#include "vdml/vdml.h"

#include "kernel/scheduler.hpp"
#include "sim/simulation.hpp"

#include <array>
#include <cerrno>
#include <string>

using namespace pros;
using namespace pros::c;

namespace {
// What the code registered each port as, from 0. Zero-initialized, so it is ready before any constructor runs
std::array<v5_smart_device_s_t, fire_sim::kPortCount> bound;

bool validPort(int port) {
    return port >= 0 && port < fire_sim::kPortCount;
}

v5_device_e_t plugged(int port) {
    return static_cast<v5_device_e_t>(fire_sim::Simulation::get().pluggedType(port + 1));
}
} // namespace

namespace fire_sim {

bool claim(int port, v5_device_e_t type) {
    Scheduler::get().enter();

    const int index = port - 1;
    if (!validPort(index)) {
        errno = ENXIO;
        return false;
    }

    // A motor the robot description doesn't list still exists, but spins freely
    if (type == E_DEVICE_MOTOR) {
        Simulation::get().motor(port);
    }

    v5_device_e_t &slot = bound[static_cast<std::size_t>(index)].device_type;
    const v5_device_e_t actual = plugged(index);
    if (slot == E_DEVICE_NONE) {
        slot = actual;
    }

    if (slot == type && actual == type) {
        return true;
    }

    Simulation::get().warnOnce("the code uses port " + std::to_string(port) + " as a different device than " +
                               (actual == E_DEVICE_NONE ? "the empty port it is" : "the one plugged in there"));
    errno = actual == E_DEVICE_NONE ? ENODEV : EADDRINUSE;

    return false;
}

} // namespace fire_sim

// The registry functions take ports from 0, unlike the rest of the API
namespace pros::c {
extern "C" {

int registry_bind_port(std::uint8_t port, v5_device_e_t type) {
    if (!validPort(port)) {
        errno = ENXIO;
        return PROS_ERR;
    }

    const v5_device_e_t actual = plugged(port);
    if (bound[port].device_type != E_DEVICE_NONE || (actual != type && actual != E_DEVICE_NONE)) {
        errno = EADDRINUSE;
        return PROS_ERR;
    }

    bound[port].device_type = type;

    return 1;
}

int registry_unbind_port(std::uint8_t port) {
    if (!validPort(port)) {
        errno = ENXIO;
        return PROS_ERR;
    }

    bound[port].device_type = E_DEVICE_NONE;

    return 1;
}

v5_device_e_t registry_get_bound_type(std::uint8_t port) {
    if (!validPort(port)) {
        errno = ENXIO;
        return E_DEVICE_UNDEFINED;
    }

    return bound[port].device_type;
}

v5_device_e_t registry_get_plugged_type(std::uint8_t port) {
    if (!validPort(port)) {
        errno = ENXIO;
        return static_cast<v5_device_e_t>(-1);
    }

    return plugged(port);
}

v5_device_e_t get_plugged_type(std::uint8_t port) {
    fire_sim::Scheduler::get().enter();

    return registry_get_plugged_type(port - 1);
}
}
} // namespace pros::c

extern "C" v5_smart_device_s_t *registry_get_device(std::uint8_t port) {
    if (!validPort(port)) {
        errno = ENXIO;
        return nullptr;
    }

    return &bound[port];
}

// Only one task runs at a time, so a port is never busy. Taking it still counts as a call
extern "C" int port_mutex_take(std::uint8_t port) {
    fire_sim::Scheduler::get().enter();

    if (!validPort(port)) {
        errno = ENXIO;
    }

    return 1;
}

extern "C" int port_mutex_give(std::uint8_t) {
    return 1;
}
