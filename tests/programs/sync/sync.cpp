// Mutexes, semaphores, queues and notifications.
#include "check.hpp"

#include "pros/apix.h"

#include <mutex>
#include <string>

using namespace pros::c;

namespace {
void testMutex() {
    pros::Mutex mutex;
    CHECK(mutex.take(0));
    CHECK(!mutex.take(5)); // Not recursive

    std::string order;
    pros::Task waiter([&] {
        const std::lock_guard lock(mutex);
        order += 'w';
    });

    pros::delay(10);
    order += 'o';
    mutex.give();
    pros::delay(1);
    CHECK(order == "ow");
    CHECK(mutex.try_lock());
    mutex.unlock();

    pros::RecursiveMutex recursive;
    CHECK(recursive.take(0) && recursive.take(0));

    bool taken = true;
    pros::Task other([&] { taken = recursive.take(2); });
    recursive.give();
    pros::delay(5);
    CHECK(!taken);

    recursive.give();
    pros::Task again([&] {
        taken = recursive.take(2);
        recursive.give();
    });
    pros::delay(5);
    CHECK(taken);
}

// A low task holding a mutex a high one wants must not be starved by a busy middle one
void testPriorityInheritance() {
    pros::Mutex mutex;
    std::uint32_t got = 0;
    const std::uint32_t start = pros::millis();

    pros::Task low(
        [&] {
            mutex.take();
            for (const std::uint32_t until = pros::millis() + 5; pros::millis() < until;) {
            }
            mutex.give();
        },
        3, TASK_STACK_DEPTH_DEFAULT, "low");
    pros::delay(1);

    pros::Task high(
        [&] {
            mutex.take();
            got = pros::millis() - start;
            mutex.give();
        },
        7, TASK_STACK_DEPTH_DEFAULT, "high");

    pros::Task middle(
        [] {
            for (const std::uint32_t until = pros::millis() + 50; pros::millis() < until;) {
            }
        },
        5, TASK_STACK_DEPTH_DEFAULT, "middle");

    CHECK(low.get_priority() == 3);
    pros::delay(2);
    CHECK(low.get_priority() == 7);

    pros::delay(100);
    CHECK(got > 0 && got < 10);
    CHECK(low.get_state() == pros::E_TASK_STATE_DELETED);
}

void testSemaphore() {
    sem_t counting = sem_create(2, 1);
    CHECK(sem_get_count(counting) == 1);
    CHECK(sem_wait(counting, 0));
    CHECK(!sem_wait(counting, 5));
    CHECK(sem_post(counting) && sem_post(counting));
    CHECK(!sem_post(counting));
    sem_delete(counting);

    sem_t binary = sem_binary_create();
    pros::Task poster([&] {
        pros::delay(7);
        sem_post(binary);
    });

    const std::uint32_t start = pros::millis();
    CHECK(sem_wait(binary, TIMEOUT_MAX));
    CHECK(pros::millis() - start == 7);
    sem_delete(binary);
}

void testQueue() {
    queue_t queue = queue_create(3, sizeof(int));
    int value = 1;
    CHECK(queue_append(queue, &value, 0));
    value = 2;
    CHECK(queue_append(queue, &value, 0));
    value = 0;
    CHECK(queue_prepend(queue, &value, 0));
    CHECK(!queue_append(queue, &value, 3)); // Full
    CHECK(queue_get_waiting(queue) == 3 && queue_get_available(queue) == 0);

    int got = -1;
    CHECK(queue_peek(queue, &got, 0) && got == 0);
    for (int i = 0; i < 3; ++i) {
        CHECK(queue_recv(queue, &got, 0) && got == i);
    }
    CHECK(!queue_recv(queue, &got, 3));

    // A producer blocked on a full queue continues as it drains
    pros::Task producer([&] {
        for (int i = 0; i < 10; ++i) {
            queue_append(queue, &i, TIMEOUT_MAX);
        }
    });

    int sum = 0;
    for (int i = 0; i < 10; ++i) {
        CHECK(queue_recv(queue, &got, 20));
        sum += got;
    }
    CHECK(sum == 45);

    queue_append(queue, &value, 0);
    queue_reset(queue);
    CHECK(queue_get_waiting(queue) == 0);
    queue_delete(queue);
}

void testNotifications() {
    std::uint32_t taken = 0;
    pros::Task counter([&] {
        pros::delay(5);
        taken = pros::Task::notify_take(true, TIMEOUT_MAX);
    });
    counter.notify();
    counter.notify();
    counter.notify();
    counter.join();
    CHECK(taken == 3);

    pros::Task words([&] {
        pros::delay(5);
        taken = pros::Task::notify_take(true, 0);
    });
    std::uint32_t previous = 99;
    words.notify_ext(0b01, pros::E_NOTIFY_ACTION_BITS, &previous);
    CHECK(previous == 0);
    words.notify_ext(0b10, pros::E_NOTIFY_ACTION_BITS, &previous);
    CHECK(previous == 0b01);
    CHECK(words.notify_ext(8, pros::E_NOTIFY_ACTION_NO_OWRITE, nullptr) == 0);
    words.join();
    CHECK(taken == 0b11);

    const std::uint32_t start = pros::millis();
    CHECK(pros::Task::notify_take(true, 12) == 0);
    CHECK(pros::millis() - start == 12);

    // Told when another task ends
    pros::Task ending([] { pros::delay(9); });
    task_notify_when_deleting(static_cast<pros::task_t>(ending), nullptr, 4, pros::E_NOTIFY_ACTION_OWRITE);
    CHECK(pros::Task::notify_take(true, 100) == 4);
}
} // namespace

void opcontrol() {
    testMutex();
    testPriorityInheritance();
    testSemaphore();
    testQueue();
    testNotifications();
    finishTest();
}
