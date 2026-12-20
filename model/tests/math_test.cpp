// The fixed-size solver, dual numbers, and the motor's closed-form slope.
#include "fire/math.hpp"
#include "fire/motor.hpp"

#include "robots.hpp"

#include <gtest/gtest.h>

namespace fire {
namespace {

TEST(Lu, SolvesWithPivotingAndReportsSingular) {
    Matrix<double, 3, 3> a;
    a.data = {0, 2, 1, 1, 1, 0, 3, 0, 1};
    const Vector<double, 3> x{1, -2, 3};

    Vector<double, 3> b{};
    for (std::size_t r = 0; r < 3; ++r) {
        for (std::size_t c = 0; c < 3; ++c) {
            b[r] += a(r, c) * x[c];
        }
    }

    const auto solved = Lu<double, 3>(a).solve(b);
    for (std::size_t i = 0; i < 3; ++i) {
        EXPECT_NEAR(solved[i], x[i], 1e-12);
    }

    EXPECT_TRUE((Lu<double, 2>(Matrix<double, 2, 2>{{1, 2, 2, 4}}).singular()));
}

TEST(Dual, MatchesFiniteDifferences) {
    const auto f = [](const auto &x, const auto &y) {
        using std::sqrt, std::tanh, std::sin, std::cos;
        return tanh(x * y) / sqrt(x * x + y) - sin(x) * cos(y) + abs(x - y);
    };
    using D = Dual<double, 2>;

    const auto r = f(D::variable(0.7, 0), D::variable(1.3, 1));
    const double h = 1e-6;
    EXPECT_NEAR(r.d[0], (f(0.7 + h, 1.3) - f(0.7 - h, 1.3)) / (2 * h), 1e-8);
    EXPECT_NEAR(r.d[1], (f(0.7, 1.3 + h) - f(0.7, 1.3 - h)) / (2 * h), 1e-8);
}

TEST(Motor, SlopeMatchesFiniteDifferences) {
    const auto config = testing::makeRobot();
    const auto m = motorConstants<double>(config, config.motors[0], 25);

    for (double volts = -12; volts <= 12; volts += 1.5) {
        for (double speed = -60; speed <= 60; speed += 2.5) {
            const double h = 1e-5;
            const auto at = [&](double w) { return motorCurrent<double>(m, volts, w, 2.5); };
            const double numeric = (at(speed + h).current - at(speed - h).current) / (2 * h);

            EXPECT_NEAR(at(speed).slope, numeric, 1e-6 * (1 + std::abs(numeric))) << volts << " V, " << speed;
        }
    }
}

// The figures the priors were derived from, plus the two that were not used
TEST(Motor, PriorsReproduceVexFigures) {
    auto config = testing::makeRobot();
    config.motor_settings.current_limit_width = 0.001f;
    config.motor_settings.speed_limit_width = 0.0005f;

    const DriveMotor red{.port = 1, .cartridge = 36};
    const auto m = motorConstants<double>(config, red, 25);
    const double top = 377.0 / 36;

    double peak = 0, peak_speed = 0, above = 0;
    for (double speed = 0; speed < top; speed += top / 1000) {
        const double power = m.torque * motorCurrent<double>(m, 12.0, speed, 2.5).current * speed;
        if (power > peak) {
            peak = power;
            peak_speed = speed;
        }
        above += power > 11 ? 0.001 : 0;
    }

    EXPECT_NEAR(m.torque * motorCurrent<double>(m, 12.0, 0.0, 2.5).current, 2.1, 0.02);
    EXPECT_NEAR(peak, 12.75, 0.1);
    EXPECT_NEAR(peak_speed / top, 0.60, 0.03);
    EXPECT_NEAR(above, 0.30, 0.06);

    const DriveMotor small{.port = 1, .type = MotorType::W5_5};
    const auto s = motorConstants<double>(config, small, 25);
    EXPECT_NEAR(s.torque * motorCurrent<double>(s, 12.0, 0.0, 2.5).current, 0.5, 0.005);
}

TEST(Motor, DeratesInFourSteps) {
    const MotorSettings s;
    EXPECT_EQ(deratingLevel(s, 25), 1);
    EXPECT_EQ(deratingLevel(s, 55), 0.5);
    EXPECT_EQ(deratingLevel(s, 62), 0.25);
    EXPECT_EQ(deratingLevel(s, 65), 0.125);
    EXPECT_EQ(deratingLevel(s, 90), 0);
}

} // namespace
} // namespace fire
