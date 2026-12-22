// Level 2: a robot unlike both models runs the routine (docs/handoff/sysid.md). Backlash, uneven and sticky wheel drag,
// tile seams, loop jitter and one weak motor act on the plant from outside, in fake_robot.hpp. The holdout over 1 s
// must stay within 2% of distance and 1.5 degrees. The flaws' sizes are assumed, not measured.
#include "../../model/tests/robots.hpp"
#include "fake_robot.hpp"

#include "fire/sysid/fit.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <cstdio>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

namespace fire {
namespace {
using sysid::Engine;

void runThreads(int n, const std::function<void(int)> &job) {
    std::atomic<int> next = 0;
    std::vector<std::thread> threads;
    for (unsigned i = 0; i < std::max(1u, std::thread::hardware_concurrency() - 2); ++i) {
        threads.emplace_back([&] {
            for (int k = next++; k < n; k = next++) {
                job(k);
            }
        });
    }
    for (auto &t : threads) {
        t.join();
    }
}

RobotConfig hidden(bool traction) {
    auto c = testing::makeRobot({.traction_center = traction});
    auto &p = c.parameters;
    p.torque_constant = {0.0218f};
    p.back_emf_constant = {0.0252f};
    p.resistance = {2.70f};
    p.yaw_inertia.value *= 1.15f;
    p.friction_torque_left = {0.065f};
    p.friction_torque_right = {0.045f};
    p.com_x = {0.015f};
    p.com_y = {-0.006f};
    p.gyro_scale = {0.992f};
    p.motor_delay = {0.012f};
    p.tracking_delay = {0.011f};
    p.imu_delay = {0.007f};
    c.tracking[0].diameter.value *= 0.995f;

    return c;
}

testing::Flaws flaws() {
    testing::Flaws f;
    f.backlash = 0.035;     // 2 degrees at the wheel shaft
    f.motor_inertia = 6e-4; // 30% of the drive_inertia prior
    f.bearing = {0.012, 0.004, 0.02, 0.008, 0.016, 0.006, 0.014, 0.01}; // 0.3 N, 0.1 N, ... at a 3.25 in wheel
    f.drag = {0.1, 0.05, 0.15, 0.08, 0.12, 0.06, 0.1, 0.07}; // About the model's rolling resistance in all
    f.stribeck = 0.5;
    f.seam_spacing = 0.6096; // 24 in tiles
    f.seam_impulse = 0.03;
    f.jitter = 2;
    f.weak_motor = 2;
    f.weak_share = 0.85;

    return f;
}

class Level2 : public ::testing::TestWithParam<std::tuple<bool, Engine>> {};

TEST_P(Level2, HoldoutStaysWithinTheLimits) {
    const auto [traction, engine] = GetParam();
    const auto truth = hidden(traction), prior = testing::makeRobot({.traction_center = traction});

    sysid::Plan plan;
    testing::FakeRobot robot(truth, plan.taped_distance, 3, flaws());
    std::vector<std::uint8_t> buffer(sysid::recordingSize(prior, "", 400));
    const auto outcome = sysid::runRoutine(robot, prior, plan, "", "sim", buffer);
    ASSERT_TRUE(outcome.complete) << outcome.problem;
    for (const auto &note : outcome.notes) {
        std::printf("  note: %s\n", note.c_str());
    }

    const auto data = sysid::convert(log::read(outcome.recording), prior);
    ASSERT_EQ(data.error, "");
    sysid::FitOptions options;
    options.engine = engine;
    options.quick = engine != Engine::Plant;
    options.parallel = runThreads;
    const auto r = sysid::fit(data, prior, options);
    ASSERT_EQ(r.error, "");

    std::printf("  %d windows, %d iterations, residual %.2f, holdout %.2f%% and %.2f deg over %d windows\n", r.windows,
                r.iterations, r.residual, 100 * r.holdout.position, r.holdout.heading * 57.2958, r.holdout.windows);
    EXPECT_GE(r.holdout.windows, 3);
    EXPECT_LT(r.holdout.position, 0.02);
    EXPECT_LT(r.holdout.heading * 57.2958, 1.5);
}

INSTANTIATE_TEST_SUITE_P(Robots, Level2,
                         ::testing::Combine(::testing::Bool(),
                                            ::testing::Values(Engine::Prediction, Engine::Skid, Engine::Plant)),
                         [](const auto &info) {
                             const auto engine = std::get<1>(info.param);
                             return std::string(std::get<0>(info.param) ? "Traction" : "Omni") +
                                    (engine == Engine::Skid ? "Skid" : engine == Engine::Plant ? "Plant" : "");
                         });

} // namespace
} // namespace fire
