// Plant properties required by docs/contract/model.md, plus the parts of its interface that other code leans on.
#include "fire/plant.hpp"

#include "robots.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <functional>
#include <utility>
#include <vector>

namespace fire {
namespace {
using testing::makeRobot;
using Volts = std::function<std::pair<double, double>(double)>;

std::vector<MotorInput> inputs(const RobotConfig &c, double left, double right,
                               MotorInput::Mode mode = MotorInput::Mode::Voltage) {
    std::vector<MotorInput> in(c.motor_count);
    for (int i = 0; i < c.motor_count; ++i) {
        in[i].mode = mode;
        in[i].voltage = c.motors[i].group == kLeftGroup ? left : right;
    }

    return in;
}

void drive(Plant &plant, const RobotConfig &c, double seconds, const Volts &volts, double dt = 1e-3) {
    const int ticks = static_cast<int>(std::lround(seconds / dt));
    for (int i = 0; i < ticks; ++i) {
        const auto [left, right] = volts(i * dt);
        plant.step(inputs(c, left, right), {}, dt);
    }
}

// Straight, arcs, spins, reversals and a stop
std::pair<double, double> mixed(double t) {
    if (t < 1)
        return {8, 8};
    if (t < 2)
        return {10, 5};
    if (t < 3)
        return {-6, 6};
    if (t < 4)
        return {-9, -7};
    if (t < 4.6)
        return {12, 12};
    return {0, 0};
}

TEST(Plant, EnergyNeverGrowsUndriven) {
    for (const bool traction : {false, true}) {
        const auto c = makeRobot({.traction_center = traction});
        Plant plant(c);

        PlantState s;
        s.vx = 1.2;
        s.vy = 0.4;
        s.w = 5;
        s.speed = {10, 50};
        plant.setState(s);

        const auto coast = inputs(c, 0, 0, MotorInput::Mode::Coast);
        double energy = plant.kineticEnergy();
        for (int i = 0; i < 5000; ++i) {
            plant.step(coast, {}, 1e-3);
            const double next = plant.kineticEnergy();
            ASSERT_LE(next, energy * (1 + 1e-9) + 1e-12) << "tick " << i;
            energy = next;
        }
        EXPECT_FALSE(plant.output().diverged);
        EXPECT_LT(energy, 0.05);
    }
}

TEST(Plant, MatchesIdealDifferentialDriveWithoutSlip) {
    auto c = makeRobot();
    c.parameters.tire_slip_stiffness = {700};
    c.parameters.omni_lateral_friction = {1e-6f};
    c.parameters.rolling_resistance.value = 0;

    const double radius = c.wheels[0].radius, track = c.wheels[0].y - c.wheels[3].y;
    for (const auto &[left, right] : {std::pair{6.0, 6.0}, {7.0, 5.0}, {-4.0, 4.0}}) {
        Plant plant(c);
        double yaw = 0, x = 0, y = 0, path = 0;
        std::array<double, 2> last{};
        for (int i = 0; i < 2000; ++i) {
            plant.step(inputs(c, left, right), {}, 1e-3);
            const auto &s = plant.state();
            const double dl = radius * (s.angle[0] - last[0]), dr = radius * (s.angle[1] - last[1]);
            last = s.angle;

            const double turn = (dr - dl) / track;
            x += 0.5 * (dl + dr) * std::cos(yaw + turn / 2);
            y += 0.5 * (dl + dr) * std::sin(yaw + turn / 2);
            yaw += turn;
            path += 0.5 * std::abs(dl + dr);
        }

        // Nothing stops it sliding sideways in a turn, so position is only ideal on a straight
        const auto &pose = plant.state().pose;
        EXPECT_NEAR(pose.yaw, yaw, 0.01 * std::abs(yaw) + 1e-9);
        if (left != -right) {
            EXPECT_NEAR(std::hypot(plant.state().vx, 0),
                        0.5 * radius * (plant.state().speed[0] + plant.state().speed[1]),
                        0.01 * std::abs(plant.state().vx));
        }
        if (left == right) {
            EXPECT_LT(std::hypot(pose.x - x, pose.y - y), 0.01 * path);
        }
    }
}

TEST(Plant, HalvingTheStepBarelyChangesARun) {
    for (const bool traction : {false, true}) {
        const auto c = makeRobot({.traction_center = traction});
        Plant coarse(c), fine(c, {.substep = 0.625e-4});
        drive(coarse, c, 5, mixed);
        drive(fine, c, 5, mixed);

        const auto &a = coarse.state().pose, &b = fine.state().pose;
        RecordProperty("change_mm", std::to_string(1000 * std::hypot(a.x - b.x, a.y - b.y)));
        EXPECT_LT(std::hypot(a.x - b.x, a.y - b.y), 0.5e-3);
    }
}

TEST(Plant, StaysPutWhenParked) {
    auto c = makeRobot();
    c.parameters.com_x = {0.03f};
    c.parameters.com_y = {-0.01f};
    Plant plant(c);
    plant.reset({0.5, -0.2, 0.7});
    drive(plant, c, 60, [](double) { return std::pair{0.0, 0.0}; });

    const auto &pose = plant.state().pose;
    EXPECT_LT(std::hypot(pose.x - 0.5, pose.y + 0.2), 1e-4);
    EXPECT_NEAR(pose.yaw, 0.7, 1e-5);
}

TEST(Plant, RepeatRunsAreBitIdentical) {
    const auto c = makeRobot();
    Plant a(c), b(c);
    drive(a, c, 5, mixed);
    drive(b, c, 3, mixed);
    b.reset({});
    drive(b, c, 5, mixed);

    EXPECT_EQ(std::memcmp(&a.state(), &b.state(), sizeof(PlantState)), 0);
}

TEST(Plant, LoadsCarryTheWeightAndShiftUnderAcceleration) {
    const auto c = makeRobot();
    Plant plant(c);
    drive(plant, c, 0.15, [](double) { return std::pair{9.0, 9.0}; });

    const auto &load = plant.output().wheel_load;
    double total = 0;
    for (int i = 0; i < c.wheel_count; ++i) {
        total += load[i];
    }

    EXPECT_NEAR(total, 6.8 * 9.80665, 1e-5);
    EXPECT_GT(load[2], load[0]); // Accelerating forward loads the rear
    EXPECT_NEAR(load[0], load[3], 1e-6);
}

TEST(Plant, OneAxleRobotWorks) {
    const auto c = makeRobot({.wheels_per_side = 1});
    Plant plant(c);
    drive(plant, c, 2, [](double) { return std::pair{6.0, 5.0}; });

    EXPECT_FALSE(plant.output().diverged);
    EXPECT_GT(plant.state().pose.yaw, -10);
    EXPECT_GT(plant.state().vx, 0.5);
}

TEST(Plant, DelayShiftsTheResponse) {
    auto now = makeRobot();
    now.parameters.motor_delay = {0};
    auto later = now;
    later.parameters.motor_delay = {0.0125f};

    Plant a(now), b(later);
    const auto step = [](double) { return std::pair{6.0, 6.0}; };
    drive(b, later, 0.012, step);
    EXPECT_EQ(b.state().vx, 0);
    drive(b, later, 0.0885, step);
    drive(a, now, 0.088, step);

    // 100.5 ms, rounded to 101 ticks, less a delay of 12.5
    EXPECT_NEAR(a.state().vx, b.state().vx, 0.01 * a.state().vx);
}

TEST(Plant, BatterySagsAndHotMotorsWeaken) {
    const auto c = makeRobot();
    Plant cold(c), hot(c);
    auto in = inputs(c, 12, 12);
    cold.step(in, {}, 1e-3);
    for (int i = 0; i < 100; ++i) {
        cold.step(in, {}, 1e-3);
    }
    for (auto &m : in) {
        m.temperature = 57;
    }
    for (int i = 0; i < 101; ++i) {
        hot.step(in, {}, 1e-3);
    }

    EXPECT_NEAR(cold.output().battery_voltage, 12.8 - 0.1 * cold.output().battery_current, 1e-6);
    EXPECT_GT(cold.output().battery_current, 10);
    EXPECT_LT(hot.output().motor_current[0], 1.3);
    EXPECT_LT(hot.state().vx, 0.6 * cold.state().vx);
}

TEST(Plant, ImpulseConservesMomentum) {
    auto c = makeRobot();
    c.parameters.com_x = {0.02f};
    Plant plant(c);
    plant.reset({1, 2, 0.5});
    plant.applyImpulse({1 + 0.02 * std::cos(0.5), 2 + 0.02 * std::sin(0.5)}, {0.68, 0});

    // Through the center of mass: no rotation
    const auto &s = plant.state();
    EXPECT_NEAR(s.w, 0, 1e-6);
    EXPECT_NEAR(std::hypot(s.vx, s.vy), 0.1, 1e-6);
    EXPECT_NEAR(std::atan2(s.vy, s.vx), -0.5, 1e-6);
}

TEST(Plant, ExternalForceIsInTheWorldFrame) {
    const auto c = makeRobot();
    Plant plant(c);
    plant.reset({0, 0, 1.5707963267948966});
    const auto coast = inputs(c, 0, 0, MotorInput::Mode::Coast);
    for (int i = 0; i < 500; ++i) {
        plant.step(coast, {0, 15, 0}, 1e-3);
    }

    EXPECT_GT(plant.state().pose.y, 0.05);
    EXPECT_NEAR(plant.state().pose.x, 0, 1e-6);
}

} // namespace
} // namespace fire
