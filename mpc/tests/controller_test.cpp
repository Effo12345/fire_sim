// The controller in closed loop on fire::Plant with B's test robots (docs/handoff/mpc.md, M0 step 4).
#include "closed_loop.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>

namespace fire::mpc {
namespace {

using testing::EstimatorNoise;
using testing::Report;

constexpr float kPi = 3.14159265f;

struct Scenario {
    const char *name;
    Path<float> path;
    bool pose = false;
    float x = 0, y = 0, yaw = 0; // For poses
    double duration = 5;
};

std::vector<Scenario> scenarios() {
    std::vector<Scenario> out;

    Scenario straight{"straight", {}};
    straight.path.add(0, 0).add(2, 0);
    out.push_back(straight);

    // A quarter turn of 0.6 m radius between two straights
    Scenario turn{"turn", {}};
    turn.path.add(0, 0);
    for (int i = 0; i <= 6; ++i) {
        const float a = float(i) * kPi / 12;
        turn.path.add(0.4f + 0.6f * std::sin(a), 0.6f - 0.6f * std::cos(a));
    }
    turn.path.add(1.0f, 1.2f);
    out.push_back(turn);

    // Starts along x, so the robot starts on it
    Scenario s{"s curve", {}};
    for (int i = 0; i <= 12; ++i) {
        const float x = 0.2f * float(i);
        s.path.add(x, 0.3f * std::sin(2 * kPi * x / 2.4f));
    }
    s.path.startHeading(0);
    s.duration = 9;
    out.push_back(s);

    Scenario reverse{"reverse", {}};
    reverse.path.add(0, 0).add(-1.2f, 0).add(-1.8f, -0.4f);
    reverse.path.reverse = true;
    out.push_back(reverse);

    out.push_back({"pose", {}, true, 1.2f, 0.6f, kPi / 2});
    out.push_back({"pose back", {}, true, -0.8f, 0.3f, kPi});
    out.push_back({"spin", {}, true, 0, 0, kPi / 2, 3});

    return out;
}

Report runScenario(const RobotConfig &config, const Scenario &sc, const EstimatorNoise &noise) {
    if (sc.pose) {
        return testing::run<float>(
            config, [&](Controller<float> &c) { c.moveTo(sc.x, sc.y, sc.yaw); }, nullptr, sc.x, sc.y, sc.yaw,
            sc.duration, noise);
    }

    return testing::run<float>(
        config, [&](Controller<float> &c) { c.follow(sc.path); }, &sc.path, 0, 0, 0, sc.duration, noise);
}

class ClosedLoop : public ::testing::TestWithParam<std::size_t> {};

// Provisional gates, mine, for the user's review: every run ends within done()'s tolerances, without QP failures
TEST_P(ClosedLoop, EveryScenario) {
    const auto robot = GetParam();
    const auto config = fire::testing::makeRobot(testing::robots()[robot]);

    for (const bool noisy : {false, true}) {
        EstimatorNoise noise;
        noise.enabled = noisy;
        for (const auto &sc : scenarios()) {
            const auto r = runScenario(config, sc, noise);
            testing::print(testing::robotName(robot), sc.name, noisy ? "noisy" : "true", r);

            EXPECT_EQ(r.failures, 0) << sc.name;
            EXPECT_GE(r.finished, 0) << sc.name << (noisy ? " noisy" : "");
            EXPECT_LT(r.final_position, noisy ? 0.03 : 0.02) << sc.name << (noisy ? " noisy" : "");
            EXPECT_LT(r.final_heading, noisy ? 0.05 : 0.035) << sc.name << (noisy ? " noisy" : "");
        }
    }
}

INSTANTIATE_TEST_SUITE_P(Robots, ClosedLoop, ::testing::Range(std::size_t{0}, std::size_t{4}));

// The same runs in double: the two scalars agree within a millimeter of tracking and of the end pose
TEST(Controller, FloatMatchesDouble) {
    const auto config = fire::testing::makeRobot();
    for (const auto &sc : scenarios()) {
        Path<double> path;
        for (std::size_t i = 0; i < sc.path.size(); ++i) {
            path.add(sc.path[i].x, sc.path[i].y);
        }
        if (sc.path.hasStartHeading()) {
            path.startHeading(sc.path.startHeading());
        }
        path.reverse = sc.path.reverse;

        const auto single = runScenario(config, sc, {});
        const auto twin = sc.pose ? testing::run<double>(
                                        config, [&](Controller<double> &c) { c.moveTo(sc.x, sc.y, sc.yaw); },
                                        nullptr, sc.x, sc.y, sc.yaw, sc.duration)
                                  : testing::run<double>(
                                        config, [&](Controller<double> &c) { c.follow(path); }, &path, 0, 0, 0,
                                        sc.duration);
        testing::print("6 omni", sc.name, "double", twin);

        EXPECT_NEAR(single.max_cross, twin.max_cross, 1e-3) << sc.name;
        EXPECT_NEAR(single.final_position, twin.final_position, 1e-3) << sc.name;
        EXPECT_NEAR(single.final_heading, twin.final_heading, 0.01) << sc.name;
    }
}

} // namespace
} // namespace fire::mpc
