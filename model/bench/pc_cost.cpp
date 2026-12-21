// Time per prediction step on this computer. Build with -O3 and run it alone.
#include "fire/prediction.hpp"

#include "../tests/robots.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>

namespace {
// Best of several batches, in nanoseconds per call
template <class F> double time(F &&call) {
    constexpr int kBatches = 50, kCalls = 20000;
    double best = 1e9;
    for (int batch = 0; batch < kBatches; ++batch) {
        const auto start = std::chrono::steady_clock::now();
        for (int i = 0; i < kCalls; ++i) {
            call();
        }
        const std::chrono::duration<double, std::nano> spent = std::chrono::steady_clock::now() - start;
        best = std::min(best, spent.count() / kCalls);
    }

    return best;
}

template <class T> void measure(const char *name, const fire::RobotConfig &config) {
    const fire::PredictionModel<T> model(config);
    fire::PredictionState<T> s{};
    fire::Jacobians<T> j;

    const double step = time([&] { s = model.step(s, T(7), T(5), T(0.01)); });
    const double both = time([&] {
        model.linearize(s, T(7), T(5), T(0.01), j);
        s = j.next;
    });
    std::printf("%-18s step %7.1f ns  with Jacobians %7.1f ns  (v %.6f)\n", name, step, both, double(s.v));
}
} // namespace

int main() {
    const auto six = fire::testing::makeRobot();
    measure<float>("6 wheels, float", six);
    measure<double>("6 wheels, double", six);

    return 0;
}
