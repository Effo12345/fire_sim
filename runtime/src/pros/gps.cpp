// The GPS functions of pros/gps.h, except the accelerometer. The robot stays flat, so pitch and roll are zero.
#include "pros/apix.h"

#include "registry.hpp"
#include "sim/sensors.hpp"
#include "sim/simulation.hpp"

using namespace pros;
using namespace pros::c;
using fire_sim::GpsSensor;

namespace {
template <class Result, class Use> Result on(std::uint8_t port, Result error, Use use) {
    if (!fire_sim::claim(port, E_DEVICE_GPS)) {
        return error;
    }

    return use(*fire_sim::Simulation::get().gps(port));
}

template <class Read> double read(std::uint8_t port, Read value) {
    return on<double>(port, PROS_ERR_F, value);
}

constexpr gps_position_s_t kNoPosition{PROS_ERR_F, PROS_ERR_F};
} // namespace

namespace pros::c {
extern "C" {

//================================== Setup ==================================//

int32_t gps_set_offset(uint8_t port, double xOffset, double yOffset) {
    return on<int32_t>(port, PROS_ERR, [&](GpsSensor &gps) {
        gps.offset_x = xOffset;
        gps.offset_y = yOffset;
        return PROS_SUCCESS;
    });
}

gps_position_s_t gps_get_offset(uint8_t port) {
    return on<gps_position_s_t>(port, kNoPosition, [](GpsSensor &gps) {
        return gps_position_s_t{gps.offset_x, gps.offset_y};
    });
}

// The starting guess only matters until the sensor sees the field strip, which here it always does
int32_t gps_set_position(uint8_t port, double, double, double) {
    return on<int32_t>(port, PROS_ERR, [](GpsSensor &) { return PROS_SUCCESS; });
}

int32_t gps_initialize_full(uint8_t port, double, double, double, double xOffset, double yOffset) {
    return gps_set_offset(port, xOffset, yOffset);
}

// Readings come at the rate in sim.toml whatever the code asks
int32_t gps_set_data_rate(uint8_t port, uint32_t) {
    return on<int32_t>(port, PROS_ERR, [](GpsSensor &) { return PROS_SUCCESS; });
}

//================================= Readings ================================//

double gps_get_error(uint8_t port) {
    return read(port, [](const GpsSensor &gps) { return gps.error(); });
}

gps_status_s_t gps_get_position_and_orientation(uint8_t port) {
    constexpr gps_status_s_t kError{PROS_ERR_F, PROS_ERR_F, PROS_ERR_F, PROS_ERR_F, PROS_ERR_F};

    return on<gps_status_s_t>(port, kError, [](const GpsSensor &gps) {
        return gps_status_s_t{gps.x(), gps.y(), 0, 0, gps.heading()};
    });
}

gps_position_s_t gps_get_position(uint8_t port) {
    return on<gps_position_s_t>(port, kNoPosition, [](const GpsSensor &gps) { return gps_position_s_t{gps.x(), gps.y()}; });
}

double gps_get_position_x(uint8_t port) {
    return read(port, [](const GpsSensor &gps) { return gps.x(); });
}

double gps_get_position_y(uint8_t port) {
    return read(port, [](const GpsSensor &gps) { return gps.y(); });
}

gps_orientation_s_t gps_get_orientation(uint8_t port) {
    constexpr gps_orientation_s_t kError{PROS_ERR_F, PROS_ERR_F, PROS_ERR_F};

    return on<gps_orientation_s_t>(port, kError,
                                   [](const GpsSensor &gps) { return gps_orientation_s_t{0, 0, gps.heading()}; });
}

double gps_get_pitch(uint8_t port) {
    return read(port, [](const GpsSensor &) { return 0.0; });
}

double gps_get_roll(uint8_t port) {
    return read(port, [](const GpsSensor &) { return 0.0; });
}

// 0 up to 360, as pros/gps.h says
double gps_get_yaw(uint8_t port) {
    return gps_get_heading(port);
}

double gps_get_heading(uint8_t port) {
    return read(port, [](const GpsSensor &gps) { return gps.heading(); });
}

double gps_get_heading_raw(uint8_t port) {
    return read(port, [](const GpsSensor &gps) { return gps.turned(); });
}

gps_gyro_s_t gps_get_gyro_rate(uint8_t port) {
    constexpr gps_gyro_s_t kError{PROS_ERR_F, PROS_ERR_F, PROS_ERR_F};

    return on<gps_gyro_s_t>(port, kError, [](const GpsSensor &gps) { return gps_gyro_s_t{0, 0, gps.rate()}; });
}

double gps_get_gyro_rate_x(uint8_t port) {
    return read(port, [](const GpsSensor &) { return 0.0; });
}

double gps_get_gyro_rate_y(uint8_t port) {
    return read(port, [](const GpsSensor &) { return 0.0; });
}

double gps_get_gyro_rate_z(uint8_t port) {
    return read(port, [](const GpsSensor &gps) { return gps.rate(); });
}
}
} // namespace pros::c
