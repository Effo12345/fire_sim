#include "competition.hpp"
#include "kernel/scheduler.hpp"
#include "sim/simulation.hpp"

#include <cstdio>

int main() {
    using namespace fire_sim;

    // A team's printf should show up right away, also when the output goes to a file
    std::setvbuf(stdout, nullptr, _IOLBF, BUFSIZ);

    Simulation &simulation = Simulation::get();
    Scheduler &scheduler = Scheduler::get();

    scheduler.on_tick = [&](std::uint64_t tick) { simulation.tick(tick); };
    scheduler.on_stuck = [&](const std::string &task) {
        simulation.finish(Exit::Stuck, "task \"" + task +
                                           "\" stopped calling PROS. A loop without pros::delay() is the usual cause");
    };

    startCompetition();
    scheduler.run();
}
