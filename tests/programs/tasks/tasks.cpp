// Tasks, priorities, time and suspension.
#include "check.hpp"

#include "pros/apix.h"

#include <stdexcept>
#include <string>
#include <vector>

namespace {
std::string order;

void appendTwice(void *letter) {
    order += *static_cast<const char *>(letter);
    pros::delay(5);
    order += *static_cast<const char *>(letter);
}

void testCreation() {
    const char a = 'a', b = 'b';
    pros::Task first(appendTwice, const_cast<char *>(&a), "first");
    pros::Task second(appendTwice, const_cast<char *>(&b), "second");
    CHECK(order.empty()); // Equal priority waits its turn

    pros::delay(20);
    CHECK(order == "abab");
    CHECK(first.get_state() == pros::E_TASK_STATE_DELETED);

    int value = 0;
    pros::Task lambda([&value] { value = 7; });
    lambda.join();
    CHECK(value == 7);

    CHECK(std::string(second.get_name()) == "second");
    CHECK(std::string(pros::Task::current().get_name()) == "User Operator Control (PROS)");
    CHECK(pros::c::task_get_by_name("nobody") == nullptr);
}

void testPriority() {
    order.clear();

    pros::Task low([] { order += 'l'; }, TASK_PRIORITY_DEFAULT - 1, TASK_STACK_DEPTH_DEFAULT, "low");
    pros::Task high([] { order += 'h'; }, TASK_PRIORITY_DEFAULT + 1, TASK_STACK_DEPTH_DEFAULT, "high");
    CHECK(order == "h"); // Runs inside the constructor

    low.set_priority(TASK_PRIORITY_DEFAULT + 2);
    CHECK(order == "hl");
}

// Busy tasks of equal priority share time by the tick, and a lower one starves
void testTimeSlicing() {
    int counts[3] = {};
    std::vector<pros::Task> tasks;

    for (int i = 0; i < 3; ++i) {
        const std::uint32_t priority = i < 2 ? 5 : 4;
        tasks.emplace_back(
            [&counts, i] {
                for (;;) {
                    pros::millis();
                    ++counts[i];
                }
            },
            priority, TASK_STACK_DEPTH_DEFAULT, "busy");
    }

    pros::delay(100);
    for (pros::Task &task : tasks) {
        task.remove();
    }

    CHECK(counts[0] > 1000);
    CHECK_NEAR(static_cast<double>(counts[0]) / counts[1], 1.0, 0.05);
    CHECK(counts[2] == 0);
}

void testTime() {
    const std::uint32_t start = pros::millis();
    pros::delay(25);
    CHECK(pros::millis() - start == 25);

    const std::uint64_t before = pros::micros();
    pros::delay(10);
    CHECK_NEAR(static_cast<double>(pros::micros() - before), 10000, 1000);

    const auto clock = pros::Clock::now();
    pros::delay(3);
    CHECK((pros::Clock::now() - clock).count() == 3);

    // A steady period, whatever the work in between
    std::uint32_t wake = pros::millis();
    const std::uint32_t first = wake;
    for (int i = 0; i < 5; ++i) {
        pros::delay(i);
        pros::Task::delay_until(&wake, 10);
    }
    CHECK(pros::millis() - first == 50);

    // Too late already, so it doesn't wait
    wake = pros::millis() - 30;
    const std::uint32_t late = pros::millis();
    pros::Task::delay_until(&wake, 10);
    CHECK(pros::millis() == late);

    // Polling without a delay still makes time pass
    const std::uint32_t poll = pros::millis();
    while (pros::millis() < poll + 5) {
    }
    CHECK(pros::millis() == poll + 5);
}

void testSuspend() {
    int count = 0;
    pros::Task task([&count] {
        for (;;) {
            ++count;
            pros::delay(10);
        }
    });

    pros::delay(35);
    CHECK(count == 4);

    task.suspend();
    CHECK(task.get_state() == pros::E_TASK_STATE_SUSPENDED);
    pros::delay(50);
    CHECK(count == 4);

    task.resume();
    pros::delay(5);
    CHECK(count == 5);

    CHECK(pros::c::task_abort_delay(static_cast<pros::task_t>(task)));
    pros::delay(1);
    CHECK(count == 6);

    task.remove();
    pros::delay(50);
    CHECK(count == 6);
}

struct Guard {
    bool &destroyed;
    ~Guard() {
        destroyed = true;
    }
};

// On FreeRTOS a deleted task just stops, so its destructors never run
void testDeletion() {
    bool destroyed = false;
    pros::Task task([&destroyed] {
        Guard guard{destroyed};
        for (;;) {
            pros::delay(1);
        }
    });

    pros::delay(5);
    task.remove();
    pros::delay(5);
    CHECK(!destroyed);

    // An exception ends only its own task
    pros::Task thrower([] { throw std::runtime_error("on purpose"); });
    pros::delay(5);
    CHECK(thrower.get_state() == pros::E_TASK_STATE_DELETED);

    const std::uint32_t before = pros::Task::get_count();
    pros::Task counted([] { pros::delay(10); });
    CHECK(pros::Task::get_count() == before + 1);
    counted.join();
    CHECK(pros::Task::get_count() == before);
}
} // namespace

void opcontrol() {
    testCreation();
    testPriority();
    testTimeSlicing();
    testTime();
    testSuspend();
    testDeletion();
    finishTest();
}
