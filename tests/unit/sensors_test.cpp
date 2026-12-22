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

TEST_CASE("the gyro drifts and jitters unless it is ideal") {
    const auto turnedAfterMinute = [](bool ideal, std::uint32_t seed) {
        fire::config::Sim sim;
        sim.ideal = ideal;
        sim.seed = seed;
        fire::Imu mount;
        mount.port = 8;
        Inertial imu(mount, 1, sim);
        const fire::PlantState still{};

        for (std::uint64_t ms = 10; ms <= 60000; ms += 10) {
            imu.sense(still, 0);
            imu.publish(ms);
        }

        return imu.rotation();
    };

    CHECK(turnedAfterMinute(true, 1) == 0);

    std::vector<double> turned;
    for (std::uint32_t seed = 0; seed < 400; ++seed) {
        turned.push_back(turnedAfterMinute(false, seed));
    }

    // 0.005 deg/s of drift for 60 s, with noise that adds 0.05 * 0.01 * sqrt(6000) = 0.039
    CHECK(spreadOf(turned).deviation == Approx(std::hypot(0.3, 0.039)).epsilon(0.12));
    CHECK(turnedAfterMinute(false, 3) == turnedAfterMinute(false, 3));
}

TEST_CASE("a heading set to 360 reads 0 at any angle") {
    fire::config::Sim sim;
    sim.ideal = true;
    fire::Imu mount;
    mount.port = 8;
    const fire::PlantState still{};

    // turned - (turned - 360) rounds to just under 360 for about one angle in ten
    for (int i = 0; i < 200; ++i) {
        Inertial imu(mount, 1, sim);
        imu.sense(still, 0.037 * i);
        imu.publish(10);

        imu.setHeading(360);
        CHECK(imu.heading() == 0);
    }
}

TEST_CASE("the GPS reports the point the code's offset names") {
    fire::config::Sim sim;
    sim.ideal = true;
    fire::config::Device mount;
    mount.port = 13;
    mount.x = -0.1f; // Behind the middle
    mount.y = 0.05f; // Left of it
    GpsSensor gps(mount, sim);

    for (const double yaw : {0.0, 1.0, -2.5}) {
        fire::PlantState state{};
        state.pose = {0.4, -0.7, yaw};
        gps.sense(state, 1 + yaw);
        gps.sense(state, 10);

        gps.offset_x = gps.offset_y = 0;
        CHECK(gps.x() == Approx(0.4 - 0.1 * std::cos(yaw) - 0.05 * std::sin(yaw)));

        gps.offset_x = -0.05;
        gps.offset_y = -0.1;
        CHECK(gps.x() == Approx(0.4));
        CHECK(gps.y() == Approx(-0.7));
        CHECK(std::remainder(gps.heading() - (90 - yaw * 57.29577951), 360) == Approx(0).epsilon(1e-6));
    }
}
