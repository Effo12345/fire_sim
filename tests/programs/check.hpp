#pragma once
// Shared by the test programs. Each one runs in the simulator and exits with 1 if a check failed.
#include "main.h"

#include "fire_sim.hpp"

#include <cstdio>

inline int failures = 0;

#define CHECK(condition)                                                                                               \
    do {                                                                                                               \
        if (!(condition)) {                                                                                            \
            std::printf("%s:%d: failed: %s\n", __FILE_NAME__, __LINE__, #condition);                                   \
            ++failures;                                                                                                \
        }                                                                                                              \
    } while (0)

// Prints the values too
#define CHECK_NEAR(value, expected, tolerance)                                                                         \
    do {                                                                                                               \
        const double got = (value);                                                                                    \
        const double want = (expected);                                                                                \
        if (!(std::abs(got - want) <= (tolerance))) {                                                                  \
            std::printf("%s:%d: failed: %s is %g, expected %g\n", __FILE_NAME__, __LINE__, #value, got, want);         \
            ++failures;                                                                                                \
        }                                                                                                              \
    } while (0)

[[noreturn]] inline void finishTest() {
    std::printf("%d failed\n", failures);
    fire_sim::stop(failures ? 1 : 0);
}
