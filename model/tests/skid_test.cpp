// The skid model against the plant, inside the prediction model's limits and in hard launches and reversals, its
// derivatives against finite differences, and float against double.
#include "fire/plant.hpp"
#include "fire/prediction.hpp"
#include "fire/skid.hpp"

#include "robots.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

namespace fire {
namespace {
using testing::kInch;
using testing::makeRobot;
using State = SkidState<double>;

std::vector<testing::RobotOptions> robots() {
    return {
        {},
        {.traction_center = true},
        {.motors_per_side = 2, .wheels_per_side = 2, .cartridge = 18, .ratio = 1, .diameter = 4 * kInch, .mass = 4.5f},
        {.motors_per_side = 4, .wheels_per_side = 4, .ratio = 60.0f / 36.0f, .mass = 9.0f}};
}

State fromPlant(const PlantState &s) {
    return {s.pose.x, s.pose.y, s.pose.yaw, s.vx, s.w, s.vy, s.speed[0], s.speed[1]};
}

struct Window {
    double position = 0; // Error over distance driven
    double heading = 0;  // Error, deg
    bool inside = true;  // Stayed inside the prediction model's limits
};

// One-second windows of random driving, as in prediction_test.cpp. Hard ones reverse at up to 11 V without warning.
// Distances under 0.3 m count as 0.3 m
template <class Model, class S>
std::vector<Window> windows(RobotConfig config, int count, bool hard, S (*start)(const PlantState &)) {
    config.parameters.motor_delay = {0};
    const Model model(config);
    const PredictionModel<double> light(config);
    Plant plant(config);

    std::mt19937 generator(hard ? 7 : 5);
    const auto uniform = [&](double low, double high) { return low + (high - low) * (generator() / 4294967296.0); };

    std::vector<Window> out;
    std::vector<MotorInput> in(config.motor_count);
    for (int k = 0; k < count; ++k) {
        double sum = uniform(-9, 9), difference = uniform(-4, 4);
        if (k % 4 == 0) {
            difference = sum;
            sum = 0;
        }

        std::array<double, 2> volts{sum - difference, sum + difference};
        const auto apply = [&] {
            for (int i = 0; i < config.motor_count; ++i) {
                in[i].mode = MotorInput::Mode::Voltage;
                in[i].voltage = volts[config.motors[i].group];
            }
        };

        apply();
        plant.reset({});
        for (int i = static_cast<int>(uniform(0, 600)); i > 0; --i) {
            plant.step(in, {}, 1e-3);
        }

        auto predicted = start(plant.state());
        double path = 0;
        bool inside = true;
        for (int i = 0; i < 1000; ++i) {
            if (i % 250 == 0 && (i > 0 || k % 2 == 1)) {
                for (auto &v : volts) {
                    v = hard ? (uniform(0, 1) < 0.5 ? -1 : 1) * uniform(6, 11)
                             : std::clamp(v + uniform(-3, 3), -11.0, 11.0);
                }
                apply();
            }

            const auto &now = plant.state();
            const auto limits = light.limits({now.pose.x, now.pose.y, now.pose.yaw, now.vx, now.w, now.vy});
            inside = inside && std::abs(now.vx * now.w) <= limits.lateral_accel;
            for (std::size_t g = 0; g < kGroups; ++g) {
                const auto &side = limits.side[g];
                const double speed = now.speed[g] * config.wheels[0].radius;
                inside = inside && volts[g] >= side.voltage_min && volts[g] <= side.voltage_max &&
                         std::abs(speed) <= 0.9 * side.speed;
            }

            if (i % 10 == 0) {
                predicted = model.step(predicted, volts[0], volts[1], 0.01);
            }
            plant.step(in, {}, 1e-3);
            path += 1e-3 * std::hypot(plant.state().vx, plant.state().vy);
        }

        const auto &pose = plant.state().pose;
        out.push_back({std::hypot(pose.x - predicted.x, pose.y - predicted.y) / std::max(path, 0.3),
                       std::abs(pose.yaw - predicted.yaw) * 57.29577951308232, inside});
    }

    return out;
}

PredictionState<double> lightStart(const PlantState &s) {
    return {s.pose.x, s.pose.y, s.pose.yaw, s.vx, s.w, s.vy};
}

// Share of windows within model.md's limits for the prediction model: 1% of distance and 0.5 deg
double share(const std::vector<Window> &all, bool inside_only, const char *label) {
    int good = 0, counted = 0;
    double position = 0, heading = 0;
    for (const auto &w : all) {
        if (inside_only && !w.inside) {
            continue;
        }

        ++counted;
        position = std::max(position, w.position);
        heading = std::max(heading, w.heading);
        good += w.position <= 0.01 && w.heading <= 0.5 ? 1 : 0;
    }

    std::printf("  %s: %d of %d windows pass, worst %.2f%% and %.2f deg\n", label, good, counted, 100 * position,
                heading);

    return counted > 0 ? double(good) / counted : 0;
}

class SkidAgainstPlant : public ::testing::TestWithParam<std::size_t> {};

// Inside the limits it must do at least as well as model.md asks of the prediction model
TEST_P(SkidAgainstPlant, MostWindowsMatchInsideTheLimits) {
    const auto config = makeRobot(robots()[GetParam()]);
    const auto all = windows<SkidModel<double>>(config, 400, false, fromPlant);
    EXPECT_GE(share(all, true, "skid, inside"), 0.98);
}

// Hard launches and reversals, where the prediction model can't hold the shafts. The skid model must beat it there and
// never run away. The runaway bounds are mine, well past the worst seen (12 deg)
TEST_P(SkidAgainstPlant, BeatsThePredictionModelInHardDriving) {
    const auto config = makeRobot(robots()[GetParam()]);
    const auto hard = windows<SkidModel<double>>(config, 200, true, fromPlant);
    const double skid = share(hard, false, "skid, hard");
    for (const auto &w : hard) {
        ASSERT_LT(w.position, 0.25);
        ASSERT_LT(w.heading, 25);
    }

    const double light =
        share(windows<PredictionModel<double>>(config, 200, true, lightStart), false, "prediction, hard");
    EXPECT_GT(skid, light);
}

INSTANTIATE_TEST_SUITE_P(Robots, SkidAgainstPlant, ::testing::Range(std::size_t{0}, std::size_t{4}));

template <class F> void forStates(F check) {
    std::mt19937 generator(11);
    const auto uniform = [&](double low, double high) { return low + (high - low) * (generator() / 4294967296.0); };
    for (int k = 0; k < 200; ++k) {
        State s{uniform(-2, 2), uniform(-2, 2), uniform(-3, 3), uniform(-1.8, 1.8), uniform(-8, 8), uniform(-1, 1)};
        s.left = (s.v + 0.15 * s.w) / 0.05 + uniform(-3, 3);
        s.right = (s.v - 0.15 * s.w) / 0.05 + uniform(-3, 3);
        check(s, uniform(-12, 12), uniform(-12, 12));
    }

    check(State{}, 0.0, 0.0);
    check(State{}, 6.0, -6.0);
}

// linearize() holds the step's own Jacobian fixed, so it differs from differencing step() by O(dt^2)
TEST(Skid, JacobiansMatchFiniteDifferences) {
    for (const auto &robot : robots()) {
        const SkidModel<double> model(makeRobot(robot));
        double worst = 0;
        forStates([&](const State &s, double left, double right) {
            SkidJacobians<double> j;
            model.linearize(s, left, right, 0.01, j);

            const auto values = [](const State &a) {
                return std::array{a.x, a.y, a.yaw, a.v, a.w, a.vy, a.left, a.right};
            };
            const auto exact = values(model.step(s, left, right, 0.01));
            const auto next = values(j.next);
            for (std::size_t i = 0; i < 8; ++i) {
                ASSERT_NEAR(next[i], exact[i], 1e-12);
            }

            for (std::size_t c = 0; c < 10; ++c) {
                const double h = c < 8 ? 1e-6 : 1e-5;
                const auto shifted = [&](double by) {
                    State t = s;
                    double l = left, r = right;
                    double *const targets[] = {&t.x, &t.y, &t.yaw, &t.v, &t.w, &t.vy, &t.left, &t.right, &l, &r};
                    *targets[c] += by;

                    return values(model.step(t, l, r, 0.01));
                };
                const auto a = shifted(-h), b = shifted(h);
                for (std::size_t i = 0; i < 8; ++i) {
                    const double numeric = (b[i] - a[i]) / (2 * h);
                    const double closed = c < 8 ? j.state(i, c) : j.input(i, c - 8);
                    const double scale = c < 8 ? 1 + std::abs(numeric) : 0.01 + std::abs(numeric);
                    worst = std::max(worst, std::abs(closed - numeric) / scale);
                }
            }
        });

        std::printf("  worst relative difference %.2e\n", worst);
        EXPECT_LT(worst, 0.05);
    }
}

TEST(Skid, FloatMatchesDoubleOverASecond) {
    for (const auto &robot : robots()) {
        const auto config = makeRobot(robot);
        const SkidModel<double> exact(config);
        const SkidModel<float> rough(config);

        for (const auto &[left, right] : {std::pair{6.0, 6.0}, {-5.0, 5.0}, {8.0, 5.0}, {-3.0, -7.0}}) {
            State a;
            SkidState<float> b;
            double path = 0;
            for (int i = 0; i < 100; ++i) {
                const double flip = i < 60 ? 1 : -0.5;
                a = exact.step(a, flip * left, flip * right, 0.01);
                b = rough.step(b, float(flip * left), float(flip * right), 0.01f);
                path += 0.01 * std::abs(a.v);
            }

            EXPECT_NEAR(b.yaw, a.yaw, 1e-3 * std::abs(a.yaw) + 1e-5);
            EXPECT_LT(std::hypot(b.x - a.x, b.y - a.y), 1e-3 * path + 1e-5);
            EXPECT_NEAR(b.v, a.v, 1e-3 * std::abs(a.v) + 1e-5);
            EXPECT_NEAR(b.w, a.w, 1e-3 * std::abs(a.w) + 1e-5);
        }
    }
}

TEST(Skid, StableAtLongStepsAndAtRest) {
    for (const auto &robot : robots()) {
        const SkidModel<double> model(makeRobot(robot));
        for (const double dt : {0.010, 0.025}) {
            State s{0, 0, 0, 1.5, 4, 0.8, 0, 0};
            model.roll(s);
            for (int i = 0; i < 400; ++i) {
                s = model.step(s, 0, 0, dt);
                ASSERT_LT(std::abs(s.v) + std::abs(s.vy), 3);
            }
            EXPECT_LT(std::abs(s.v) + std::abs(s.w) + std::abs(s.vy), 1e-6);

            State parked;
            for (int i = 0; i < static_cast<int>(60 / dt); ++i) {
                parked = model.step(parked, 0, 0, dt);
            }
            EXPECT_LT(std::hypot(parked.x, parked.y), 1e-4);
        }
    }
}

} // namespace
} // namespace fire
