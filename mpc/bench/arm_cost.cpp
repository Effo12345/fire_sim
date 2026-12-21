// Instructions per controller update on an ARMv7 build, counted by QEMU (see bench/arm_cost.sh). Instructions, not
// cycles: QEMU has no pipeline or cache model. The prediction model stands in for the plant.
#include "fire/mpc/controller.hpp"

#include "../../model/tests/robots.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>

namespace {
std::uint32_t instructions() {
    std::uint32_t count;
    asm volatile("isb\n mrc p15, 0, %0, c9, c13, 0" : "=r"(count));
    return count;
}

const fire::RobotConfig config = fire::testing::makeRobot();
fire::mpc::Controller<float> controller(config);
const fire::PredictionModel<float> plant(config);

// One run, controller and model stepping at the control period
void measure(const char *name, int cycles) {
    fire::PredictionState<float> s{};
    std::uint64_t total = 0, qp_iterations = 0;
    std::uint32_t worst = 0;
    int counted = 0;

    for (int i = 0; i < cycles && !controller.done(); ++i) {
        const float now = 0.02f * float(i);
        const std::uint32_t start = instructions();
        const auto command = controller.update({s, now}, now);
        const std::uint32_t spent = instructions() - start;

        // The first cycle of a plan solves several times
        if (i > 0) {
            total += spent;
            worst = spent > worst ? spent : worst;
            qp_iterations += std::uint64_t(controller.diagnostics().qp.iterations);
            ++counted;
        }
        s = plant.step(s, command.left, command.right, 0.02f);
    }

    std::printf("%-10s %3d cycles  mean %7lu  worst %7lu instructions  %.1f QP iterations\n", name, counted,
                static_cast<unsigned long>(total / std::uint64_t(counted)), static_cast<unsigned long>(worst),
                double(qp_iterations) / counted);
}

void linearizations() {
    fire::Jacobians<float> j;
    fire::PredictionState<float> s{};
    s.v = 1;
    s.w = 0.5f;

    const std::uint32_t start = instructions();
    for (int i = 0; i < 20; ++i) {
        plant.linearize(s, 7, 5, 0.02f, j);
    }
    std::printf("20 linearize() calls: %lu instructions\n", static_cast<unsigned long>(instructions() - start));

    // The controller reads limits() three times a stage
    float sink = 0;
    const std::uint32_t limits_start = instructions();
    for (int i = 0; i < 63; ++i) {
        s.v = 1 + 1e-3f * float(i);
        sink += plant.limits(s).side[0].voltage_max;
    }
    std::printf("63 limits() calls: %lu instructions (%.1f)\n",
                static_cast<unsigned long>(instructions() - limits_start), double(sink));
}
} // namespace

int main() {
    asm volatile("mcr p15, 0, %0, c9, c12, 0" : : "r"(1));          // PMCR: enable
    asm volatile("mcr p15, 0, %0, c9, c12, 1" : : "r"(0x80000000)); // Cycle counter on

    linearizations();

    constexpr float kPi = 3.14159265f;
    fire::mpc::Path<float> turn;
    turn.add(0, 0);
    for (int i = 0; i <= 6; ++i) {
        const float a = float(i) * kPi / 12;
        turn.add(0.4f + 0.6f * std::sin(a), 0.6f - 0.6f * std::cos(a));
    }
    turn.add(1.0f, 1.2f);
    controller.follow(turn);
    measure("turn", 250);

    controller.moveTo(0.3f, 1.6f, kPi);
    measure("pose", 250);

    return 0;
}
