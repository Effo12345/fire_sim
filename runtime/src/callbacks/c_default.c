// Fills in a callback the team left out, as PROS does with weak symbols. Compiled once per callback with CALLBACK set,
// and linked from a library, so each one is only used if the team's code doesn't have it.
#define JOIN_(a, b) a##b
#define JOIN(a, b) JOIN_(a, b)

extern void JOIN(fire_sim_cpp_, CALLBACK)(void);

void CALLBACK(void) {
    JOIN(fire_sim_cpp_, CALLBACK)();
}
