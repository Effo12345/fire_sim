// The routine on a simulated robot: it stays inside the area, stops for trouble, and its recording identifies the
// robot.
#include "../../model/tests/robots.hpp"
#include "fake_robot.hpp"

#include "fire/sysid/fit.hpp"

#include <gtest/gtest.h>

#include <cstdio>
#include <string>
#include <tuple>
#include <vector>

namespace fire {
namespace {

RobotConfig hidden(bool traction) {
    auto c = testing::makeRobot({.traction_center = traction});
    auto &p = c.parameters;
    p.torque_constant = {0.0215f};
    p.back_emf_constant = {0.0250f};
    p.resistance = {2.75f};
    p.yaw_inertia.value *= 1.2f;
    p.friction_torque_left = {0.07f};
    p.com_x = {0.012f};
    p.gyro_scale = {1.01f};
    p.motor_delay = {0.013f};
    p.tracking_delay = {0.012f};
    p.imu_delay = {0.006f};
    c.tracking[0].diameter.value *= 1.006f;

    return c;
}

struct Drive {
    sysid::Plan plan;
    std::vector<std::uint8_t> buffer;
    sysid::Outcome outcome;

    void run(testing::FakeRobot &robot, const RobotConfig &config) {
        buffer.resize(sysid::recordingSize(config, "", 400));
        outcome = sysid::runRoutine(robot, config, plan, "", "sim", buffer);
        std::printf("  %s after %.0f s, %.1f MB. %s\n", outcome.complete ? "complete" : "stopped", robot.ticks * 0.01,
                    double(outcome.recording.size()) * 1e-6, outcome.problem.c_str());
    }
};

// The 6-state model misses the traction robot's holdout heading (1.56 deg), a known failure kept visible
class Routine : public ::testing::TestWithParam<std::tuple<bool, sysid::Engine>> {};

TEST_P(Routine, IdentifiesTheRobotInsideTheArea) {
    const auto [traction, engine] = GetParam();
    const auto truth = hidden(traction), prior = testing::makeRobot({.traction_center = traction});
    Drive drive;
    testing::FakeRobot robot(truth, drive.plan.taped_distance);
    drive.run(robot, prior);
    ASSERT_TRUE(drive.outcome.complete) << drive.outcome.problem;

    std::printf("  corners reached %.2f x %.2f m from the middle\n", robot.farthest_x, robot.farthest_y);
    EXPECT_TRUE(drive.outcome.notes.empty()) << drive.outcome.notes.front();
    EXPECT_LT(robot.farthest_x, 0.5 * drive.plan.area[0]);
    EXPECT_LT(robot.farthest_y, 0.5 * drive.plan.area[1]);

    const auto data = sysid::convert(log::read(drive.outcome.recording), prior);
    ASSERT_EQ(data.error, "");
    sysid::FitOptions options;
    options.quick = true;
    options.engine = engine;
    const auto r = sysid::fit(data, prior, options);
    ASSERT_EQ(r.error, "");

    std::printf("  %d windows, %d iterations, residual %.2f, holdout %.2f%% and %.2f deg over %d windows\n", r.windows,
                r.iterations, r.residual, 100 * r.holdout.position, r.holdout.heading * 57.2958, r.holdout.windows);
    std::printf("%s", sysid::identifiedToml(r, options, "run 1").c_str());
    EXPECT_GE(r.holdout.windows, 3);
    EXPECT_LT(r.holdout.position, 0.02);
    EXPECT_LT(r.holdout.heading * 57.2958, 1.5);
}

INSTANTIATE_TEST_SUITE_P(Robots, Routine,
                         ::testing::Combine(::testing::Bool(),
                                            ::testing::Values(sysid::Engine::Prediction, sysid::Engine::Skid)),
                         [](const auto &info) {
                             return std::string(std::get<0>(info.param) ? "Traction" : "Omni") +
                                    (std::get<1>(info.param) == sysid::Engine::Skid ? "Skid" : "");
                         });

TEST(RoutineTrouble, NamesAMotorThatTurnsBackward) {
    const auto config = testing::makeRobot();
    Drive drive;
    testing::FakeRobot robot(config, drive.plan.taped_distance);
    robot.backward_port = 2;
    drive.run(robot, config);

    EXPECT_FALSE(drive.outcome.complete);
    EXPECT_NE(drive.outcome.problem.find("port 2 turned backward"), std::string::npos) << drive.outcome.problem;
}

TEST(RoutineTrouble, StopsWhenASideFightsItself) {
    const auto config = testing::makeRobot();
    Drive drive;
    testing::FakeRobot robot(config, drive.plan.taped_distance);
    robot.backward_port = 2;
    robot.backward_from = 9000;
    drive.run(robot, config);

    EXPECT_FALSE(drive.outcome.complete);
    EXPECT_NE(drive.outcome.problem.find("don't turn together"), std::string::npos) << drive.outcome.problem;
    EXPECT_LT(robot.ticks, 9500);
}

TEST(RoutineTrouble, NamesAWeakMotor) {
    const auto config = testing::makeRobot();
    Drive drive;
    testing::FakeRobot robot(config, drive.plan.taped_distance);
    robot.weak_port = 2;
    drive.run(robot, config);

    ASSERT_EQ(drive.outcome.notes.size(), 1u);
    EXPECT_NE(drive.outcome.notes[0].find("port 2 drew"), std::string::npos) << drive.outcome.notes[0];
}

TEST(WarmRepeat, FindsTheTemperatureSlopes) {
    auto truth = hidden(false);
    truth.parameters.resistance_temp_slope = {0.0048f};
    truth.parameters.torque_temp_slope = {0.0028f};
    const auto prior = testing::makeRobot();
    Drive drive;
    drive.plan.warm_repeat = true;
    testing::FakeRobot robot(truth, drive.plan.taped_distance);
    robot.heats = true;
    drive.run(robot, prior);
    ASSERT_TRUE(drive.outcome.complete) << drive.outcome.problem;
    EXPECT_TRUE(drive.outcome.notes.empty()) << drive.outcome.notes.front();

    const auto data = sysid::convert(log::read(drive.outcome.recording), prior);
    sysid::FitOptions options;
    options.quick = true;
    const auto r = sysid::fit(data, prior, options);
    ASSERT_EQ(r.error, "");
    for (const auto &p : r.parameters) {
        const bool ohms = p.name == "resistance_temp_slope";
        if (!ohms && p.name != "torque_temp_slope") {
            continue;
        }
        const double expected = ohms ? 0.0048 : 0.0028;
        std::printf("  %s true %.4f fit %.5f se %.5f %s\n", p.name.c_str(), expected, double(p.result.value),
                    double(p.result.se), p.reason.c_str());
        EXPECT_EQ(p.reason, "");
        EXPECT_NEAR(p.result.value, expected, 3 * p.result.se);
    }
}

// The old values come with tiny error bars, which must not hold back a fit to a robot that changed since
TEST(Refit, MovesAwayFromAnEarlierResult) {
    const auto truth = hidden(false);
    auto prior = testing::makeRobot();
    for (const auto &info : kParameterInfo) {
        auto &p = prior.parameters.*info.member;
        p.se = 1e-5f * p.value;
        p.status = ParameterStatus::Identified;
    }
    Drive drive;
    testing::FakeRobot robot(truth, drive.plan.taped_distance);
    drive.run(robot, prior);
    const auto data = sysid::convert(log::read(drive.outcome.recording), prior);
    sysid::FitOptions options;
    options.quick = true;
    const auto r = sysid::fit(data, prior, options);

    ASSERT_EQ(r.error, "");
    EXPECT_NEAR(r.config.parameters.torque_constant.value, 0.0215, 0.0215 * 0.03);
    EXPECT_NEAR(r.config.parameters.yaw_inertia.value, truth.parameters.yaw_inertia.value,
                0.05 * truth.parameters.yaw_inertia.value);
}

TEST(RoutineTrouble, KeepsTheRecordingWhenASensorIsLost) {
    const auto config = testing::makeRobot();
    Drive drive;
    testing::FakeRobot robot(config, drive.plan.taped_distance);
    robot.unplug_imu_at = 9000;
    drive.run(robot, config);

    EXPECT_FALSE(drive.outcome.complete);
    EXPECT_NE(drive.outcome.problem.find("inertial"), std::string::npos) << drive.outcome.problem;
    EXPECT_LT(robot.ticks, 9020);

    const auto recording = log::read(drive.outcome.recording);
    EXPECT_EQ(recording.error, "");
    EXPECT_GT(recording.t_us.size(), 1000u);
}

TEST(RoutineTrouble, StopsWhenTheButtonIsLetGoThenGoesOn) {
    const auto config = testing::makeRobot();
    Drive drive;
    testing::FakeRobot robot(config, drive.plan.taped_distance);
    robot.let_go_at = 9000;
    drive.run(robot, config);

    EXPECT_TRUE(drive.outcome.complete) << drive.outcome.problem;
    EXPECT_LT(robot.speed_after_release, 0.02);
}

} // namespace
} // namespace fire
