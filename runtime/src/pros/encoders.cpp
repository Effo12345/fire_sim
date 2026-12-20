// The rotation sensor functions of pros/rotation.h and the three-wire encoder functions of pros/adi.h and ext_adi.h.
#include "pros/apix.h"

#include "kernel/scheduler.hpp"
#include "registry.hpp"
#include "sim/sensors.hpp"
#include "sim/simulation.hpp"

#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <numbers>
#include <string>

using namespace pros;
using namespace pros::c;
using fire_sim::Encoder;

namespace {
constexpr double kCentidegrees = 18000 / std::numbers::pi;
constexpr double kTicks = 180 / std::numbers::pi; // 360 per turn

std::int32_t centidegrees(double radians) {
    return static_cast<std::int32_t>(std::lround(radians * kCentidegrees));
}

// Runs `use` on the rotation sensor, or returns PROS_ERR with errno set
template <class Use> std::int32_t onRotation(std::uint8_t port, Use use) {
    if (!fire_sim::claim(port, E_DEVICE_ROTATION)) {
        return PROS_ERR;
    }

    return use(*fire_sim::Simulation::get().rotation(port));
}

// 1 to 8, 'a' to 'h' or 'A' to 'H' as 0 to 7, or -1
int adiIndex(std::uint8_t port) {
    if (port >= 'a' && port <= 'h') {
        return port - 'a';
    }

    if (port >= 'A' && port <= 'H') {
        return port - 'A';
    }

    return port >= 1 && port <= 8 ? port - 1 : -1;
}

// The encoder behind a handle from init. One that the robot description doesn't list reads zero
Encoder *adiEncoder(std::int32_t handle) {
    fire_sim::Scheduler::get().enter();

    const int smart = handle & 0xff;

    return fire_sim::Simulation::get().adiEncoder(smart == INTERNAL_ADI_PORT ? 0 : smart, (handle >> 16) & 0xff);
}
} // namespace

namespace pros::c {
extern "C" {

//============================= Rotation sensor =============================//

// The position becomes the shaft's absolute angle
int32_t rotation_reset(uint8_t port) {
    return onRotation(port, [](Encoder &sensor) {
        sensor.setPosition(sensor.shaftAngle());
        return PROS_SUCCESS;
    });
}

// Shared memory updates every 10 ms whatever the rate
int32_t rotation_set_data_rate(uint8_t port, uint32_t) {
    return onRotation(port, [](Encoder &) { return PROS_SUCCESS; });
}

int32_t rotation_set_position(uint8_t port, int32_t position) {
    return onRotation(port, [&](Encoder &sensor) {
        sensor.setPosition(position / kCentidegrees);
        return PROS_SUCCESS;
    });
}

int32_t rotation_reset_position(uint8_t port) {
    return rotation_set_position(port, 0);
}

int32_t rotation_get_position(uint8_t port) {
    return onRotation(port, [](Encoder &sensor) { return centidegrees(sensor.position()); });
}

int32_t rotation_get_velocity(uint8_t port) {
    return onRotation(port, [](Encoder &sensor) { return centidegrees(sensor.speed()); });
}

int32_t rotation_get_angle(uint8_t port) {
    return onRotation(port, [](Encoder &sensor) { return centidegrees(sensor.shaftAngle()) % 36000; });
}

int32_t rotation_set_reversed(uint8_t port, bool value) {
    return onRotation(port, [&](Encoder &sensor) {
        sensor.reversed = value;
        return PROS_SUCCESS;
    });
}

int32_t rotation_reverse(uint8_t port) {
    return onRotation(port, [](Encoder &sensor) {
        sensor.reversed = !sensor.reversed;
        return PROS_SUCCESS;
    });
}

int32_t rotation_init_reverse(uint8_t port, bool reverse_flag) {
    return rotation_set_reversed(port, reverse_flag);
}

int32_t rotation_get_reversed(uint8_t port) {
    return onRotation(port, [](Encoder &sensor) { return static_cast<std::int32_t>(sensor.reversed); });
}

//============================ Three-wire encoder ===========================//

ext_adi_encoder_t ext_adi_encoder_init(uint8_t smart_port, uint8_t adi_port_top, uint8_t adi_port_bottom, bool reverse) {
    fire_sim::Scheduler::get().enter();

    if (smart_port != INTERNAL_ADI_PORT && !fire_sim::claim(smart_port, E_DEVICE_ADI)) {
        return PROS_ERR;
    }

    const int top = adiIndex(adi_port_top), bottom = adiIndex(adi_port_bottom);
    if (top < 0 || bottom < 0 || top / 2 != bottom / 2 || top == bottom) {
        errno = EINVAL;
        return PROS_ERR;
    }

    const std::int32_t handle = (top / 2 * 2) << 16 | smart_port;
    if (Encoder *encoder = adiEncoder(handle)) {
        encoder->reversed = reverse != (top > bottom);
        encoder->setPosition(0);
    } else {
        fire_sim::Simulation::get().warnOnce(std::string("the code uses an encoder on three-wire ports ") +
                                             char('A' + top) + " and " + char('A' + bottom) +
                                             ", which isn't in the robot description. It reads zero");
    }

    return handle;
}

int32_t ext_adi_encoder_get(ext_adi_encoder_t enc) {
    const Encoder *encoder = adiEncoder(enc);

    return encoder ? static_cast<std::int32_t>(std::floor(encoder->position() * kTicks + 0.5)) : 0;
}

int32_t ext_adi_encoder_reset(ext_adi_encoder_t enc) {
    if (Encoder *encoder = adiEncoder(enc)) {
        encoder->setPosition(0);
    }

    return PROS_SUCCESS;
}

int32_t ext_adi_encoder_shutdown(ext_adi_encoder_t) {
    fire_sim::Scheduler::get().enter();

    return PROS_SUCCESS;
}

adi_encoder_t adi_encoder_init(uint8_t port_top, uint8_t port_bottom, bool reverse) {
    return ext_adi_encoder_init(INTERNAL_ADI_PORT, port_top, port_bottom, reverse);
}

int32_t adi_encoder_get(adi_encoder_t enc) {
    return ext_adi_encoder_get(enc);
}

int32_t adi_encoder_reset(adi_encoder_t enc) {
    return ext_adi_encoder_reset(enc);
}

int32_t adi_encoder_shutdown(adi_encoder_t enc) {
    return ext_adi_encoder_shutdown(enc);
}
}
} // namespace pros::c
