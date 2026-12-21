// Level 1: the same model makes the data and fits it. Well-observed parameters must come back within 2% and 3 standard
// errors (docs/handoff/sysid.md). This grades the model against itself; level 2 is the real test.
#include "../../model/tests/robots.hpp"
#include "harness.hpp"

#include "fire/log.hpp"
#include "fire/prediction.hpp"
#include "fire/sysid/fit.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <cstdio>
#include <map>
#include <string>
#include <thread>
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

// The prior, and a robot that differs from it
RobotConfig prior(bool traction) {
    return testing::makeRobot({.traction_center = traction});
}

RobotConfig robot(bool traction, Engine engine) {
    auto c = prior(traction);
    auto &p = c.parameters;
    p.torque_constant = {0.0212f};
    p.back_emf_constant = {0.0247f};
    p.resistance = {2.85f};
    p.rotor_speed_limit = {388};
    p.yaw_inertia = {p.yaw_inertia.value * 1.25f};
    p.friction_torque_left = {0.075f};
    p.friction_torque_right = {0.055f};
    p.viscous_friction_left = {0.0030f};
    p.viscous_friction_right = {0.0024f};
    p.omni_lateral_friction = {0.075f};
    p.wheel_radius_scale_left = {0.990f};
    p.wheel_radius_scale_right = {1.006f};
    p.com_x = {0.018f};
    p.com_y = {-0.008f};
    p.battery_resistance = {0.13f};
    p.motor_delay = {0.014f};
    p.imu_delay = {0.006f};
    p.tracking_delay = {0.012f};
    p.motor_sensor_delay = {0.007f};
    p.gyro_scale = {1.012f};
    c.tracking[0].diameter.value *= 1.008f;
    c.tracking[0].offset.value += 0.004f;
    c.tracking[1].offset.value -= 0.005f;

    // The brain's fit leaves these at their priors, so its robot has them
    if (engine == Engine::Plant) {
        p.drive_inertia = {2.6e-3f};
        p.tire_friction = {0.82f};
        p.tire_slip_stiffness = {9};
        p.tire_cornering_stiffness = {8};
    }

    return c;
}

struct Case {
    Engine engine;
    bool traction;
    std::uint64_t seed;
    bool quick = false;
};

class Level1 : public ::testing::TestWithParam<Case> {};

double truthOf(const RobotConfig &c, const std::string &name) {
    for (const auto &info : kParameterInfo) {
        if (name == info.name) {
            return (c.parameters.*info.member).value;
        }
    }
    for (int i = 0; i < c.tracking_count; ++i) {
        if (name == "tracking_diameter_" + std::string(c.tracking[i].name.data())) {
            return c.tracking[i].diameter.value;
        }
        if (name == "tracking_offset_" + std::string(c.tracking[i].name.data())) {
            return c.tracking[i].offset.value;
        }
    }

    return NAN;
}

TEST_P(Level1, RecoversTheRobot) {
    const auto [engine, traction, seed, quick] = GetParam();
    const auto truth = robot(traction, engine);
    const auto bytes = testing::recordRoutine(truth, {.engine = engine, .seed = seed});
    const auto data = sysid::convert(log::read(bytes), prior(traction));
    ASSERT_EQ(data.error, "");

    sysid::FitOptions options;
    options.engine = engine;
    options.quick = quick;
    options.parallel = runThreads;
    const auto r = sysid::fit(data, prior(traction), options);
    ASSERT_EQ(r.error, "");

    std::printf("  %d windows, %d iterations, residual %.2f sigma, holdout %.2f%% and %.2f deg over %d windows\n",
                r.windows, r.iterations, r.residual, 100 * r.holdout.position, r.holdout.heading * 57.2958,
                r.holdout.windows);
    int identified = 0;
    for (const auto &p : r.parameters) {
        const double truth_value = truthOf(truth, p.name), value = p.result.value, se = p.result.se;
        const double error = value - truth_value;
        std::printf("  %-28s true %10.5f fit %10.5f se %8.5f  %6.2f%% %5.1f se  %s\n", p.name.c_str(), truth_value,
                    value, se, 100 * error / truth_value, se > 0 ? error / se : 0, p.reason.c_str());
        if (!p.reason.empty()) {
            continue;
        }

        ++identified;
        EXPECT_LT(std::abs(error), 3 * se) << p.name;

        // Well observed: the fit itself claims better than 1%
        if (se < 0.01 * std::abs(truth_value)) {
            EXPECT_LT(std::abs(error), 0.02 * std::abs(truth_value)) << p.name;
        }
    }
    EXPECT_GE(identified, 18);
    EXPECT_LT(r.residual, 1.2);
}

INSTANTIATE_TEST_SUITE_P(Robots, Level1,
                         ::testing::Values(Case{Engine::Prediction, false, 1}, Case{Engine::Prediction, true, 2},
                                           Case{Engine::Prediction, false, 1, true},
                                           Case{Engine::Prediction, true, 2, true}, Case{Engine::Plant, false, 3},
                                           Case{Engine::Plant, true, 4}),
                         [](const auto &info) {
                             return std::string(info.param.engine == Engine::Plant ? "Plant" : "Prediction") +
                                    (info.param.traction ? "Traction" : "Omni") + (info.param.quick ? "Quick" : "");
                         });

// One recording can pass by luck. Over many, a pull (error over standard error) should average 0 with a spread of 1
class Honesty : public ::testing::TestWithParam<bool> {};

TEST_P(Honesty, StandardErrorsAreHonest) {
    constexpr int kRuns = 20;
    sysid::FitOptions options;
    options.quick = GetParam();
    const auto truth = robot(false, Engine::Prediction);

    std::vector<sysid::FitResult> results(kRuns);
    runThreads(kRuns, [&](int i) {
        const auto bytes = testing::recordRoutine(truth, {.engine = Engine::Prediction, .seed = 100u + i});
        results[i] = sysid::fit(sysid::convert(log::read(bytes), prior(false)), prior(false), options);
    });

    std::map<std::string, std::vector<double>> pulls;
    for (const auto &r : results) {
        ASSERT_EQ(r.error, "");
        for (const auto &p : r.parameters) {
            if (p.reason.empty()) {
                pulls[p.name].push_back((p.result.value - truthOf(truth, p.name)) / p.result.se);
            }
        }
    }

    for (const auto &[name, each] : pulls) {
        double square = 0;
        for (const double z : each) {
            square += z * z / double(each.size());
        }

        // With 20 runs, the RMS of honest pulls stays under 1.6 in all but about 1 of 10,000 cases
        std::printf("  %-28s %.2f\n", name.c_str(), std::sqrt(square));
        EXPECT_LT(std::sqrt(square), 1.6) << name;
    }
}

INSTANTIATE_TEST_SUITE_P(Fits, Honesty, ::testing::Bool(),
                         [](const auto &info) { return std::string(info.param ? "Quick" : "Full"); });

// A symmetric robot driven straight never turns, so what only turning shows must go back to its prior and say why. (An
// uneven robot veers, and the fit does learn from that.)
TEST(Level1, UnexcitedParametersKeepTheirPriors) {
    auto truth = robot(false, Engine::Prediction);
    auto &t = truth.parameters;
    t.com_y = {0};
    t.friction_torque_right = t.friction_torque_left;
    t.viscous_friction_right = t.viscous_friction_left;
    t.wheel_radius_scale_right = t.wheel_radius_scale_left;

    const auto bytes = testing::recordRoutine(truth, {.engine = Engine::Prediction, .seed = 7});
    auto data = sysid::convert(log::read(bytes), prior(false));
    std::erase_if(data.segments, [](const sysid::Segment &s) {
        return s.stage == sysid::Stage::Ramps || s.stage == sysid::Stage::SpinSteps || s.stage == sysid::Stage::Arcs;
    });

    sysid::FitOptions options;
    options.parallel = runThreads;
    const auto r = sysid::fit(data, prior(false), options);
    ASSERT_EQ(r.error, "");

    for (const auto &p : r.parameters) {
        std::printf("  %-28s %10.5f  prior %10.5f  %s\n", p.name.c_str(), double(p.result.value), p.prior,
                    p.reason.c_str());
        if (p.name == "yaw_inertia" || p.name == "omni_lateral_friction") {
            EXPECT_NE(p.reason, "") << p.name;
        }
        if (!p.reason.empty()) {
            EXPECT_FLOAT_EQ(p.result.value, float(p.prior)) << p.name;
            EXPECT_NE(p.result.status, ParameterStatus::Identified) << p.name;
        }
    }
}

// The feedforward must hold and change speed in the model it came from, at speeds between the two it was read at
TEST(Report, FeedforwardDrivesTheModel) {
    for (const bool turning : {false, true}) {
        const auto config = robot(false, Engine::Prediction);
        const auto f = turning ? sysid::angularFeedforward(config) : sysid::linearFeedforward(config);
        const PredictionModel<double> model(config, config.motor_settings.reference_temperature,
                                            config.nominal_battery);
        const double top = 11 / f.v;
        std::printf("  %s kS %.3f kV %.3f kA %.3f\n", turning ? "angular" : "linear", f.s, f.v, f.a);
        EXPECT_GT(f.s, 0);

        for (const double share : {0.3, 0.45}) {
            for (const double volts_to_spare : {0.0, 1.0}) {
                const double speed = share * top, wanted = volts_to_spare / f.a;
                const double volts = f.s + f.v * speed + f.a * wanted;
                PredictionState<double> s{};
                (turning ? s.w : s.v) = speed;
                const auto next = model.step(s, turning ? -volts : volts, volts, 0.01);
                const double got = ((turning ? next.w : next.v) - speed) / 0.01;
                EXPECT_NEAR(got * f.a, volts_to_spare, 0.15) << turning << " " << share; // V
            }
        }
    }
}

// Stopped at once, a fit still returns values and says that it isn't complete
TEST(Report, StoppedFitSaysSo) {
    const auto truth = robot(false, Engine::Prediction);
    const auto bytes = testing::recordRoutine(truth, {.engine = Engine::Prediction, .seed = 5});
    sysid::FitOptions options;
    options.quick = true;
    options.parallel = runThreads;
    options.progress = [](double) { return false; };

    const auto r = sysid::fit(sysid::convert(log::read(bytes), prior(false)), prior(false), options);
    EXPECT_EQ(r.error, "");
    EXPECT_FALSE(r.complete);
    EXPECT_FALSE(r.parameters.empty());
    EXPECT_NE(sysid::identifiedToml(r, options, "1").find("ran out of time"), std::string::npos);
}

TEST(Report, WritesTheIdentifiedBlock) {
    sysid::FitResult r;
    r.config = prior(false);
    r.area = {2.4, 2.4};
    r.config.hash = 0x9c41d2;
    r.temperature = 34;
    r.parameters = {{"yaw_inertia", {0.118f, 0.004f, ParameterStatus::Identified}, 0.1, ""},
                    {"tire_slip_stiffness", {7}, 7, "not excited enough"}};

    const auto toml = sysid::identifiedToml(r, {}, "run 3");
    for (const char *line :
         {"# >>> fire_sysid begin", "robot_hash = \"9c41d2\"", "date = \"run 3\"", "motor_temperature = 34.0",
          "area = [2.4, 2.4]", "[identified.derived]\nlinear = { kS = ", "angular = { kS = ",
          "yaw_inertia = { value = 0.118, se = 0.004, status = \"identified\" }",
          "tire_slip_stiffness = { value = 7.0, status = \"prior\", reason = \"not excited enough\" }",
          "# <<< fire_sysid end"}) {
        EXPECT_NE(toml.find(line), std::string::npos) << line << "\n" << toml;
    }
}

} // namespace
} // namespace fire
