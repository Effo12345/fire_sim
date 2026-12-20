// initialize() never returns, so the match would never start.
#include "main.h"

void initialize() {
    for (;;) {
        pros::delay(10);
    }
}
