// Leaves out most callbacks, and defines one without main.h, which gives it C++ linkage.
#include <cstdio>

void autonomous() {
    std::puts("autonomous ran");
}
