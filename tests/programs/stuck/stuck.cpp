// A loop without a delay or any other PROS call. The watchdog has to name the task.
#include "main.h"

void opcontrol() {
    pros::Task spinner(
        [] {
            volatile int count = 0;
            for (;;) {
                count = count + 1;
            }
        },
        "spinner");

    for (;;) {
        pros::delay(10);
    }
}
