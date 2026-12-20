// The callback with C++ linkage, for code that defines it without including main.h.
#define JOIN_(a, b) a##b
#define JOIN(a, b) JOIN_(a, b)

void CALLBACK();

extern "C" void JOIN(fire_sim_cpp_, CALLBACK)() {
    CALLBACK();
}
