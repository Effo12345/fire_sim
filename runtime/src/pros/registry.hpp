#pragma once
// Which device type the code has claimed on each port, with the kernel's error codes.
#include "pros/apix.h"

#include <cstdint>

namespace fire_sim {

// Charges the call and checks the port, numbered from 1. Returns false with errno set if the kernel would refuse:
// ENXIO for a bad port, ENODEV for an empty one, EADDRINUSE for a different device
bool claim(int port, pros::c::v5_device_e_t type);

} // namespace fire_sim
