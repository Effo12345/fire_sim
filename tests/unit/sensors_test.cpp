#include "sim/sensors.hpp"

#include <doctest/doctest.h>

#include <cmath>
#include <vector>

using namespace fire_sim;
using doctest::Approx;

namespace {
const fire::World kField(fire::perimeter(3.5687, 3.5687));

fire::DistanceSensor mount() {
    fire::DistanceSensor sensor;
    sensor.port = 11;

    return sensor;
}

struct Spread {
    double mean = 0, deviation = 0;
};

Spread spreadOf(const std::vector<double> &values) {
    Spread s;
    for (const double v : values) {
        s.mean += v / double(values.size());
    }
    for (const double v : values) {
        s.deviation += (v - s.mean) * (v - s.mean) / double(values.size() - 1);
    }
    s.deviation = std::sqrt(s.deviation);

    return s;
}
} // namespace

TEST_CASE("distance errors split into a lasting part and noise") {
    // 1 m from the wall: a 50 mm band, so 25 mm overall and 17.7 mm for each half
    const fire::Pose pose{3.5687 / 2 - 1, 0, 0};
    std::vector<double> means, deviations;

    for (std::uint32_t seed = 0; seed < 400; ++seed) {
        fire::config::Sim sim;
        sim.seed = seed;
        DistanceSensor sensor(mount(), sim);
        std::vector<double> readings;
        for (int i = 0; i < 200; ++i) {
            sensor.sense(kField, pose, 0.1 + 0.033 * i);
            readings.push_back(sensor.distance());
        }

        const Spread run = spreadOf(readings);
        means.push_back(run.mean);
        deviations.push_back(run.deviation);
    }

    CHECK(spreadOf(deviations).mean == Approx(17.7).epsilon(0.03));
    CHECK(spreadOf(means).mean == Approx(1000).epsilon(0.005));
    CHECK(spreadOf(means).deviation == Approx(17.7).epsilon(0.12));
}

TEST_CASE("distance readings wait, hold, and stop at the range") {
    fire::config::Sim sim;
    sim.ideal = true;
    DistanceSensor sensor(mount(), sim);

    sensor.sense(kField, {0, 0, 0}, 0.05);
    CHECK_FALSE(sensor.ready());
    sensor.sense(kField, {0, 0, 0}, 0.1);
    CHECK(sensor.ready());
    CHECK(sensor.distance() == 1784);

    sensor.sense(kField, {1, 0, 0}, 0.12);
    CHECK(sensor.distance() == 1784);
    sensor.sense(kField, {1, 0, 0}, 0.134);
    CHECK(sensor.distance() == 784);

    // Across the field is too far, and so is an endless floor
    sensor.sense(kField, {-1, 0, 0}, 0.2);
    CHECK(sensor.distance() == DistanceSensor::kNothing);
    sensor.sense(fire::World(), {1, 0, 0}, 0.3);
    CHECK(sensor.distance() == DistanceSensor::kNothing);

    sensor.sense(kField, {1.7, 0, 0}, 0.4);
    CHECK(sensor.confidence() == 10);
}
