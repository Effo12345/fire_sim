// The inertial sensor functions of pros/imu.h. The robot stays flat, so pitch and roll only hold what the code sets.
#include "pros/apix.h"

#include "registry.hpp"
#include "sim/sensors.hpp"
#include "sim/simulation.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <numbers>

using namespace pros;
using namespace pros::c;
using fire_sim::Inertial;

namespace {
struct Tilt {
    double pitch = 0, roll = 0;
};

std::array<Tilt, fire_sim::kPortCount + 1> tilts;

// Null with errno set if the port has no inertial sensor or it is calibrating
Inertial *ready(std::uint8_t port) {
    if (!fire_sim::claim(port, E_DEVICE_IMU)) {
        return nullptr;
    }

    Inertial *imu = fire_sim::Simulation::get().imu(port);
    if (imu->calibrating()) {
        errno = EAGAIN;
        return nullptr;
    }

    return imu;
}

template <class Read> double read(std::uint8_t port, Read value) {
    const Inertial *imu = ready(port);

    return imu ? value(*imu) : PROS_ERR_F;
}

template <class Change> std::int32_t change(std::uint8_t port, Change apply) {
    Inertial *imu = ready(port);
    if (!imu) {
        return PROS_ERR;
    }

    apply(*imu);

    return PROS_SUCCESS;
}

double halfTurn(double degrees) {
    return std::clamp(degrees, -180.0, 180.0);
}
} // namespace

namespace pros::c {
extern "C" {

//=============================== Calibration ===============================//

int32_t imu_reset(uint8_t port) {
    const std::int32_t started =
        change(port, [](Inertial &imu) { imu.calibrate(fire_sim::Simulation::get().now()); });

    // The kernel waits at least this long for the status flag
    if (started == PROS_SUCCESS) {
        delay(5);
    }

    return started;
}

int32_t imu_reset_blocking(uint8_t port) {
    if (imu_reset(port) == PROS_ERR) {
        return PROS_ERR;
    }

    while (fire_sim::Simulation::get().imu(port)->calibrating()) {
        delay(5);
    }

    return PROS_SUCCESS;
}

imu_status_e_t imu_get_status(uint8_t port) {
    if (!fire_sim::claim(port, E_DEVICE_IMU)) {
        return E_IMU_STATUS_ERROR;
    }

    return fire_sim::Simulation::get().imu(port)->calibrating() ? E_IMU_STATUS_CALIBRATING : E_IMU_STATUS_READY;
}

// Shared memory updates every 10 ms whatever the rate
int32_t imu_set_data_rate(uint8_t port, uint32_t) {
    return change(port, [](Inertial &) {});
}

//================================= Readings ================================//

double imu_get_rotation(uint8_t port) {
    return read(port, [](const Inertial &imu) { return imu.rotation(); });
}

double imu_get_heading(uint8_t port) {
    return read(port, [](const Inertial &imu) { return imu.heading(); });
}

double imu_get_yaw(uint8_t port) {
    return read(port, [](const Inertial &imu) { return imu.yaw(); });
}

double imu_get_pitch(uint8_t port) {
    return read(port, [&](const Inertial &) { return tilts[port].pitch; });
}

double imu_get_roll(uint8_t port) {
    return read(port, [&](const Inertial &) { return tilts[port].roll; });
}

euler_s_t imu_get_euler(uint8_t port) {
    const Inertial *imu = ready(port);
    euler_s_t euler{};
    euler.pitch = imu ? tilts[port].pitch : PROS_ERR_F;
    euler.roll = imu ? tilts[port].roll : PROS_ERR_F;
    euler.yaw = imu ? imu->yaw() : PROS_ERR_F;

    return euler;
}

quaternion_s_t imu_get_quaternion(uint8_t port) {
    const Inertial *imu = ready(port);
    quaternion_s_t q{};

    // Counterclockwise about the vertical. The sensor's own sign wasn't checked
    const double half = imu ? -imu->yaw() * std::numbers::pi / 360 : 0;
    q.x = q.y = imu ? 0 : PROS_ERR_F;
    q.z = imu ? std::sin(half) : PROS_ERR_F;
    q.w = imu ? std::cos(half) : PROS_ERR_F;

    return q;
}

imu_gyro_s_t imu_get_gyro_rate(uint8_t port) {
    const Inertial *imu = ready(port);
    imu_gyro_s_t rate{};
    rate.x = rate.y = imu ? 0 : PROS_ERR_F;
    rate.z = imu ? imu->rate() : PROS_ERR_F;

    return rate;
}

// Axes assume the sensor's x points forward and y left, which wasn't checked on a robot
imu_accel_s_t imu_get_accel(uint8_t port) {
    const Inertial *imu = ready(port);
    imu_accel_s_t accel{};
    accel.x = imu ? imu->forwardAccel() : PROS_ERR_F;
    accel.y = imu ? imu->leftAccel() : PROS_ERR_F;
    accel.z = imu ? 1 : PROS_ERR_F;

    return accel;
}

imu_orientation_e_t imu_get_physical_orientation(uint8_t port) {
    return ready(port) ? E_IMU_Z_UP : E_IMU_ORIENTATION_ERROR;
}

//================================= Setting =================================//

int32_t imu_set_rotation(uint8_t port, double target) {
    return change(port, [&](Inertial &imu) { imu.setRotation(target); });
}

int32_t imu_set_heading(uint8_t port, double target) {
    return change(port, [&](Inertial &imu) { imu.setHeading(std::clamp(target, 0.0, 360.0)); });
}

int32_t imu_set_yaw(uint8_t port, double target) {
    return change(port, [&](Inertial &imu) { imu.setYaw(halfTurn(target)); });
}

int32_t imu_set_pitch(uint8_t port, double target) {
    return change(port, [&](Inertial &) { tilts[port].pitch = halfTurn(target); });
}

int32_t imu_set_roll(uint8_t port, double target) {
    return change(port, [&](Inertial &) { tilts[port].roll = halfTurn(target); });
}

int32_t imu_set_euler(uint8_t port, euler_s_t target) {
    return change(port, [&](Inertial &imu) {
        tilts[port] = {halfTurn(target.pitch), halfTurn(target.roll)};
        imu.setYaw(halfTurn(target.yaw));
    });
}

int32_t imu_tare_rotation(uint8_t port) {
    return imu_set_rotation(port, 0);
}

int32_t imu_tare_heading(uint8_t port) {
    return imu_set_heading(port, 0);
}

int32_t imu_tare_yaw(uint8_t port) {
    return imu_set_yaw(port, 0);
}

int32_t imu_tare_pitch(uint8_t port) {
    return imu_set_pitch(port, 0);
}

int32_t imu_tare_roll(uint8_t port) {
    return imu_set_roll(port, 0);
}

int32_t imu_tare_euler(uint8_t port) {
    return imu_set_euler(port, euler_s_t{});
}

int32_t imu_tare(uint8_t port) {
    return change(port, [&](Inertial &imu) {
        tilts[port] = {};
        imu.setRotation(0);
        imu.setHeading(0);
        imu.setYaw(0);
    });
}
}
} // namespace pros::c
