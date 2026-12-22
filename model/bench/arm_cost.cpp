// Instructions per prediction step on an ARMv7 build, counted by QEMU (see bench/arm_cost.sh). Instructions, not
// cycles: QEMU has no pipeline or cache model.
#include "fire/prediction.hpp"
#include "fire/skid.hpp"

#include "../tests/robots.hpp"

#include <cstdint>
#include <cstdio>

namespace {
std::uint32_t instructions() {
    std::uint32_t count;
    asm volatile("isb\n mrc p15, 0, %0, c9, c13, 0" : "=r"(count));
    return count;
}

template <class T, class Model = fire::PredictionModel<T>, class State = fire::PredictionState<T>,
          class Jacobians = fire::Jacobians<T>>
void measure(const char *name, const fire::RobotConfig &config) {
    constexpr int kRuns = 200;
    const Model model(config);
    Jacobians j;
    State s{};

    std::uint32_t start = instructions();
    for (int i = 0; i < kRuns; ++i) {
        s = model.step(s, T(7), T(5), T(0.01));
    }
    const std::uint32_t step = (instructions() - start) / kRuns;

    start = instructions();
    for (int i = 0; i < kRuns; ++i) {
        model.linearize(s, T(7), T(5), T(0.01), j);
        s = j.next;
    }
    const std::uint32_t both = (instructions() - start) / kRuns;

    std::printf("%-22s step %6lu  with Jacobians %6lu  (v %.6f w %.6f)\n", name, static_cast<unsigned long>(step),
                static_cast<unsigned long>(both), double(s.v), double(s.w));
}

// limits() with its slopes, at a moving state
template <class T> void measureLimits(const char *name, const fire::RobotConfig &config) {
    constexpr int kRuns = 200;
    const fire::PredictionModel<T> model(config);
    fire::PredictionState<T> s{};
    s.v = T(1);
    s.w = T(0.5);

    T sink = 0;
    const std::uint32_t start = instructions();
    for (int i = 0; i < kRuns; ++i) {
        const auto l = model.limits(s);
        sink += l.side[0].voltage_max + l.side[1].voltage_max_slope[1];
        s.v += T(1e-3);
    }
    const std::uint32_t each = (instructions() - start) / kRuns;

    std::printf("%-22s limits() %6lu  (%.3f)\n", name, static_cast<unsigned long>(each), double(sink));
}
} // namespace

int main() {
    asm volatile("mcr p15, 0, %0, c9, c12, 0" : : "r"(1));          // PMCR: enable
    asm volatile("mcr p15, 0, %0, c9, c12, 1" : : "r"(0x80000000)); // Cycle counter on

    const auto six = fire::testing::makeRobot();
    const auto eight = fire::testing::makeRobot({.motors_per_side = 4, .wheels_per_side = 4});
    measure<float>("6 wheels, float", six);
    measure<double>("6 wheels, double", six);
    measure<float>("8 wheels, float", eight);
    measure<double>("8 wheels, double", eight);

    measureLimits<float>("6 wheels, float", six);
    measureLimits<float>("8 wheels, float", eight);

    using fire::SkidJacobians, fire::SkidModel, fire::SkidState;
    measure<float, SkidModel<float>, SkidState<float>, SkidJacobians<float>>("skid, 6 wheels, float", six);
    measure<float, SkidModel<float>, SkidState<float>, SkidJacobians<float>>("skid, 8 wheels, float", eight);

    return 0;
}
