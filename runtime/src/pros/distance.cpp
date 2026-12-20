// The distance sensor functions of pros/distance.h.
#include "pros/apix.h"

#include "registry.hpp"
#include "sim/sensors.hpp"
#include "sim/simulation.hpp"

#include <cerrno>

using namespace pros;
using namespace pros::c;

namespace {
template <class Result, class Read> Result read(std::uint8_t port, Result error, Read value) {
    if (!fire_sim::claim(port, E_DEVICE_DISTANCE)) {
        return error;
    }

    const fire_sim::DistanceSensor *sensor = fire_sim::Simulation::get().distance(port);
    if (!sensor->ready()) {
        errno = EAGAIN;
        return error;
    }

    return value(*sensor);
}
} // namespace

namespace pros::c {
extern "C" {

int32_t distance_get(uint8_t port) {
    return read<int32_t>(port, PROS_ERR, [](const auto &sensor) { return sensor.distance(); });
}

int32_t distance_get_confidence(uint8_t port) {
    return read<int32_t>(port, PROS_ERR, [](const auto &sensor) { return sensor.confidence(); });
}

int32_t distance_get_object_size(uint8_t port) {
    return read<int32_t>(port, PROS_ERR, [](const auto &sensor) { return sensor.size(); });
}

double distance_get_object_velocity(uint8_t port) {
    return read<double>(port, PROS_ERR_F, [](const auto &sensor) { return sensor.velocity(); });
}
}
} // namespace pros::c
