#pragma once
// The parts of the kernel's device layer that the vendored wrappers use.
#include "pros/apix.h"

#include <cerrno>
#include <cstdint>

extern "C" int port_mutex_take(std::uint8_t port);
extern "C" int port_mutex_give(std::uint8_t port);

struct v5_smart_device_s_t {
    pros::c::v5_device_e_t device_type;
};

// Takes ports from 0
extern "C" v5_smart_device_s_t *registry_get_device(std::uint8_t port);

#define return_port(port, value)                                                                                       \
    port_mutex_give(port);                                                                                             \
    return value;
