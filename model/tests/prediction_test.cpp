// The prediction model against the plant, its derivatives against finite differences, and float against double.
#include "fire/plant.hpp"
#include "fire/prediction.hpp"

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
using State = PredictionState<double>;

std::vector<testing::RobotOptions> robots() {
    return {
        {},
        {.traction_center = true},
        {.motors_per_side = 2, .wheels_per_side = 2, .cartridge = 18, .ratio = 1, .diameter = 4 * kInch, .mass = 4.5f},
        {.motors_per_side = 4, .wheels_per_side = 4, .ratio = 60.0f / 36.0f, .mass = 9.0f}};
}

State fromPlant(const PlantState &s) {
    return {s.pose.x, s.pose.y, s.pose.yaw, s.vx, s.w, s.vy};
}

struct Window {
    double position = 0; // Error over distance driven
    double heading = 0;  // Error, deg
};

// One-second windows of random driving that stay inside Limits. Distances under 0.3 m count as 0.3 m, since a spin in
// place has none.
std::vector<Window> windows(RobotConfig config, int count) {
    config.parameters.motor_delay = {0};
    const PredictionModel<double> model(config);
    Plant plant(config);

    std::mt19937 generator(5);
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

        State predicted = fromPlant(plant.state());
        double path = 0;
        bool inside = true;
        for (int i = 0; i < 1000 && inside; ++i) {
            if (i % 250 == 0 && (i > 0 || k % 2 == 1)) {
                for (auto &v : volts) {
                    v = std::clamp(v + uniform(-3, 3), -11.0, 11.0);
                }
                apply();
            }

            const auto now = fromPlant(plant.state());
            const auto limits = model.limits(now);
            inside = std::abs(now.v * now.w) <= limits.lateral_accel;
            for (std::size_t g = 0; g < kGroups; ++g) {
                const auto &side = limits.side[g];
                const double speed = plant.state().speed[g] * config.wheels[0].radius;
                inside = inside && volts[g] >= side.voltage_min && volts[g] <= side.voltage_max &&
                         std::abs(speed) <= 0.9 * side.speed;
            }

            if (i % 10 == 0) {
                predicted = model.step(predicted, volts[0], volts[1], 0.01);
            }
            plant.step(in, {}, 1e-3);
            path += 1e-3 * std::hypot(plant.state().vx, plant.state().vy);
        }

        if (inside) {
            const auto &pose = plant.state().pose;
            out.push_back({std::hypot(pose.x - predicted.x, pose.y - predicted.y) / std::max(path, 0.3),
                           std::abs(pose.yaw - predicted.yaw) * 57.29577951308232});
        }
    }

    return out;
}

// One case per robot, so ctest can run them side by side
class AgainstPlant : public ::testing::TestWithParam<std::size_t> {
  protected:
    // Share of windows within model.md's limits
    static double passing() {
        double position = 0, heading = 0;
        int good = 0;
        const auto all = windows(makeRobot(robots()[GetParam()]), 400);
        for (const auto &w : all) {
            position = std::max(position, w.position);
            heading = std::max(heading, w.heading);
            good += w.position <= 0.01 && w.heading <= 0.5 ? 1 : 0;
        }

        std::printf("  robot %zu: %d of %zu windows pass, worst %.2f%% and %.2f deg\n", GetParam(), good, all.size(),
                    100 * position, heading);
        EXPECT_GT(all.size(), 100u);

        return double(good) / double(all.size());
    }
};

// The requirement in model.md, accepted by the user
TEST_P(AgainstPlant, MostWindowsMatch) {
    EXPECT_GE(passing(), 0.98);
}

// Known to fail, kept to show the misses. Six of the eight start during a hard launch, when the shafts already turn
// faster than the floor passes and this state can't hold that. The other two are 4 to 6 mm off, cause not found
TEST_P(AgainstPlant, DISABLED_EveryWindowMatches) {
    EXPECT_EQ(passing(), 1);
}

INSTANTIATE_TEST_SUITE_P(Robots, AgainstPlant, ::testing::Range(std::size_t{0}, std::size_t{4}));

template <class F> void forStates(F check) {
    std::mt19937 generator(11);
    const auto uniform = [&](double low, double high) { return low + (high - low) * (generator() / 4294967296.0); };
    for (int k = 0; k < 400; ++k) {
        const State s{uniform(-2, 2),     uniform(-2, 2), uniform(-3, 3),
                      uniform(-1.8, 1.8), uniform(-8, 8), uniform(-1, 1)};
        check(s, uniform(-12, 12), uniform(-12, 12));
    }

    check(State{}, 0.0, 0.0);
    check(State{}, 6.0, -6.0);
}

TEST(Prediction, JacobiansMatchFiniteDifferences) {
    for (const auto &robot : robots()) {
        const PredictionModel<double> model(makeRobot(robot));
        forStates([&](const State &s, double left, double right) {
            Jacobians<double> j;
            model.linearize(s, left, right, 0.01, j);

            const auto values = [](const State &a) { return std::array{a.x, a.y, a.yaw, a.v, a.w, a.vy}; };
            const auto exact = values(model.step(s, left, right, 0.01));
            const auto next = values(j.next);
            for (std::size_t i = 0; i < 6; ++i) {
                ASSERT_NEAR(next[i], exact[i], 1e-12);
            }

            for (std::size_t c = 0; c < 8; ++c) {
                // Fourth-order difference: the curvature near standstill is large
                const double h = c < 6 ? 2e-6 : 1e-4;
                const auto shifted = [&](double by) {
                    State t = s;
                    double l = left, r = right;
                    double *const targets[] = {&t.x, &t.y, &t.yaw, &t.v, &t.w, &t.vy, &l, &r};
                    *targets[c] += by;

                    return values(model.step(t, l, r, 0.01));
                };
                const auto a = shifted(-2 * h), b = shifted(-h), d = shifted(h), e = shifted(2 * h);
                for (std::size_t i = 0; i < 6; ++i) {
                    const double numeric = (a[i] - 8 * b[i] + 8 * d[i] - e[i]) / (12 * h);
                    const double closed = c < 6 ? j.state(i, c) : j.input(i, c - 6);
                    ASSERT_NEAR(closed, numeric, 2e-5 * (1 + std::abs(numeric))) << "row " << i << ", column " << c;
                }
            }
        });
    }
}

TEST(Prediction, LimitSlopesMatchFiniteDifferences) {
    int compared = 0, slopes = 0;
    for (const auto &robot : robots()) {
        const PredictionModel<double> model(makeRobot(robot));
        forStates([&](const State &s, double, double) {
            const auto at = model.limits(s);
            for (std::size_t c = 0; c < 2; ++c) {
                const double h = 1e-6;
                State up = s, down = s;
                (c == 0 ? up.v : up.w) += h;
                (c == 0 ? down.v : down.w) -= h;
                const auto a = model.limits(up), b = model.limits(down);

                for (std::size_t g = 0; g < kGroups; ++g) {
                    const auto &l = at.side[g];
                    const std::array<std::array<double, 3>, 3> rows{{
                        {l.voltage_min_slope[c], a.side[g].voltage_min, b.side[g].voltage_min},
                        {l.voltage_max_slope[c], a.side[g].voltage_max, b.side[g].voltage_max},
                        {l.force_slope[c], a.side[g].force, b.side[g].force},
                    }};
                    for (const auto &[closed, plus, minus] : rows) {
                        // A min() or max() switching inside the difference is a kink, not an error
                        const double numeric = (plus - minus) / (2 * h);
                        if (std::abs(plus - minus) < 1e-3) {
                            ASSERT_NEAR(closed, numeric, 1e-5 * (1 + std::abs(numeric))) << "side " << g;
                            ++compared;
                            slopes += closed != 0;
                        }
                    }
                }
            }
        });
    }
    std::printf("  %d slopes compared, %d of them not zero\n", compared, slopes);
    EXPECT_GT(slopes, compared / 4);
}

TEST(Prediction, FloatMatchesDoubleOverASecond) {
    for (const auto &robot : robots()) {
        const auto config = makeRobot(robot);
        const PredictionModel<double> exact(config);
        const PredictionModel<float> rough(config);

        for (const auto &[left, right] : {std::pair{6.0, 6.0}, {-5.0, 5.0}, {8.0, 5.0}, {-3.0, -7.0}}) {
            State a;
            PredictionState<float> b;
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

TEST(Prediction, StableAtLongStepsAndAtRest) {
    for (const auto &robot : robots()) {
        const PredictionModel<double> model(makeRobot(robot));
        for (const double dt : {0.010, 0.025}) {
            State s{0, 0, 0, 1.5, 4, 0.8};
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
