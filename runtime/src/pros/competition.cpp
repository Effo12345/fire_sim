// Runs the team's callbacks the way src/system/system_daemon.c in PROS does.
#include "pros/apix.h"

#include "competition.hpp"
#include "sim/simulation.hpp"

#include <string>

using namespace pros;
using namespace pros::c;

extern "C" {
void autonomous(void);
void initialize(void);
void disabled(void);
void competition_initialize(void);
void opcontrol(void);
}

namespace {
constexpr std::uint32_t kPeriod = 2; // ms

struct Callback {
    const char *task_name;
    const char *name;
    void (*function)();
};

constexpr Callback kInitialize{"User Initialization (PROS)", "initialize", initialize};
constexpr Callback kOpcontrol{"User Operator Control (PROS)", "opcontrol", opcontrol};
constexpr Callback kAutonomousMode{"User Autonomous (PROS)", "autonomous", autonomous};
constexpr Callback kDisabledMode{"User Disabled (PROS)", "disabled", disabled};
constexpr Callback kCompetitionInitialize{"User Comp. Init. (PROS)", "competition_initialize", competition_initialize};

task_t daemon_task = nullptr;

void runCallback(void *parameter) {
    const Callback &callback = *static_cast<const Callback *>(parameter);
    fire_sim::Simulation::get().event(std::string(callback.name) + " started");
    callback.function();

    if (&callback != &kInitialize) {
        fire_sim::Simulation::get().event(std::string(callback.name) + " returned");
    }

    task_notify(daemon_task);
}

task_t start(const Callback &callback) {
    return task_create(runCallback, const_cast<Callback *>(&callback), TASK_PRIORITY_DEFAULT, TASK_STACK_DEPTH_DEFAULT,
                       callback.task_name);
}

void runDaemon(void *) {
    task_delay(kPeriod);

    task_t mode_task = start(kInitialize);
    while (!task_notify_take(true, kPeriod)) {
    }

    fire_sim::Simulation::get().initialized();

    // Not a possible status, so that the first pass starts a mode
    std::uint32_t status = 1 << 8;
    std::uint32_t time = millis();

    for (;;) {
        const std::uint32_t old_status = status;
        status = competition_get_status();

        // Other bits may change while disabled without restarting the disabled task
        const bool still_disabled = (status & COMPETITION_DISABLED) && (old_status & COMPETITION_DISABLED);

        if (status != old_status && !still_disabled) {
            const bool newly_connected = ((status ^ old_status) & COMPETITION_CONNECTED) != 0;
            const bool off_and_connected =
                (status & COMPETITION_DISABLED) != 0 && (status & COMPETITION_CONNECTED) != 0;
            const Callback *mode = &kOpcontrol;

            if (newly_connected && off_and_connected) {
                mode = &kCompetitionInitialize;
            } else if (status & COMPETITION_DISABLED) {
                mode = &kDisabledMode;
            } else if (status & COMPETITION_AUTONOMOUS) {
                mode = &kAutonomousMode;
            }

            if (task_get_state(mode_task) != E_TASK_STATE_DELETED) {
                task_delete(mode_task);
            }

            mode_task = start(*mode);
        }

        task_delay_until(&time, kPeriod);
    }
}
} // namespace

namespace fire_sim {

void startCompetition() {
    daemon_task =
        task_create(runDaemon, nullptr, TASK_PRIORITY_MAX - 2, TASK_STACK_DEPTH_DEFAULT, "PROS System Daemon");
}

} // namespace fire_sim
