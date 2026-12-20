// The controller, competition, battery and SD card functions of pros/misc.h.
#include "pros/misc.h"

#include "pros/error.h"

#include "kernel/scheduler.hpp"
#include "sim/simulation.hpp"

#include <array>
#include <cerrno>
#include <cstdarg>
#include <cstdio>
#include <string>

using namespace pros;
using fire_sim::Simulation;

namespace {
constexpr std::size_t kMaxText = 31; // CONTROLLER_MAX_CHARS

struct ButtonEdges {
    std::array<bool, fire_sim::kButtonCount> pressed{};
    std::array<bool, fire_sim::kButtonCount> held{}; // For releases
};

std::array<ButtonEdges, 2> edges;

bool validController(controller_id_e_t id) {
    fire_sim::Scheduler::get().enter();

    if (id != E_CONTROLLER_MASTER && id != E_CONTROLLER_PARTNER) {
        errno = EINVAL;
        return false;
    }

    return true;
}

bool validButton(controller_digital_e_t button) {
    return button >= E_CONTROLLER_DIGITAL_L1 && button <= E_CONTROLLER_DIGITAL_POWER;
}

std::size_t index(controller_digital_e_t button) {
    return static_cast<std::size_t>(button - E_CONTROLLER_DIGITAL_L1);
}

// Outside driver control the brain reports the controller as untouched. Reported by the vexide project, not checked
// here
bool listening(controller_id_e_t id) {
    return id == E_CONTROLLER_MASTER && !(Simulation::get().status() & (fire_sim::kDisabled | fire_sim::kAutonomous));
}
} // namespace

namespace pros::c {
extern "C" {

//=============================== Competition ===============================//

std::uint8_t competition_get_status(void) {
    fire_sim::Scheduler::get().enter();

    return Simulation::get().status();
}

std::uint8_t competition_is_disabled(void) {
    return (competition_get_status() & COMPETITION_DISABLED) != 0;
}

std::uint8_t competition_is_connected(void) {
    return (competition_get_status() & COMPETITION_CONNECTED) != 0;
}

std::uint8_t competition_is_autonomous(void) {
    return (competition_get_status() & COMPETITION_AUTONOMOUS) != 0;
}

std::uint8_t competition_is_field(void) {
    return (competition_get_status() & COMPETITION_SYSTEM) != 0 && competition_is_connected();
}

std::uint8_t competition_is_switch(void) {
    return (competition_get_status() & COMPETITION_SYSTEM) == 0 && competition_is_connected();
}

//================================ Controller ===============================//

std::int32_t controller_is_connected(controller_id_e_t id) {
    return validController(id) ? id == E_CONTROLLER_MASTER : PROS_ERR;
}

std::int32_t controller_get_analog(controller_id_e_t id, controller_analog_e_t channel) {
    if (!validController(id)) {
        return PROS_ERR;
    }

    const bool valid = channel >= E_CONTROLLER_ANALOG_LEFT_X && channel <= E_CONTROLLER_ANALOG_RIGHT_Y;

    return valid && listening(id) ? Simulation::get().controller.analog[static_cast<std::size_t>(channel)] : 0;
}

std::int32_t controller_get_battery_capacity(controller_id_e_t id) {
    return validController(id) ? (id == E_CONTROLLER_MASTER ? 100 : 0) : PROS_ERR;
}

std::int32_t controller_get_battery_level(controller_id_e_t id) {
    return controller_get_battery_capacity(id);
}

std::int32_t controller_get_digital(controller_id_e_t id, controller_digital_e_t button) {
    if (!validController(id)) {
        return PROS_ERR;
    }

    return validButton(button) && listening(id) && Simulation::get().controller.buttons[index(button)];
}

std::int32_t controller_get_digital_new_press(controller_id_e_t id, controller_digital_e_t button) {
    const std::int32_t down = controller_get_digital(id, button);
    if (down == PROS_ERR || !validButton(button)) {
        return down == PROS_ERR ? PROS_ERR : 0;
    }

    bool &seen = edges[static_cast<std::size_t>(id)].pressed[index(button)];
    const bool press = down && !seen;
    seen = down;

    return press;
}

std::int32_t controller_get_digital_new_release(controller_id_e_t id, controller_digital_e_t button) {
    const std::int32_t down = controller_get_digital(id, button);
    if (down == PROS_ERR || !validButton(button)) {
        return down == PROS_ERR ? PROS_ERR : 0;
    }

    bool &held = edges[static_cast<std::size_t>(id)].held[index(button)];
    const bool release = !down && held;
    held = down;

    return release;
}

std::int32_t controller_set_text(controller_id_e_t id, std::uint8_t line, std::uint8_t, const char *text) {
    if (!validController(id)) {
        return PROS_ERR;
    }

    Simulation::get().event("controller line " + std::to_string(line) + ": " + std::string(text).substr(0, kMaxText));

    return 1;
}

std::int32_t controller_print(controller_id_e_t id, std::uint8_t line, std::uint8_t column, const char *format, ...) {
    char text[kMaxText + 1];
    va_list arguments;
    va_start(arguments, format);
    std::vsnprintf(text, sizeof text, format, arguments);
    va_end(arguments);

    return controller_set_text(id, line, column, text);
}

std::int32_t controller_clear_line(controller_id_e_t id, std::uint8_t line) {
    return controller_set_text(id, line, 0, "");
}

std::int32_t controller_clear(controller_id_e_t id) {
    return validController(id) ? 1 : PROS_ERR;
}

std::int32_t controller_rumble(controller_id_e_t id, const char *pattern) {
    return controller_set_text(id, 3, 0, pattern);
}

//================================= Battery =================================//

std::int32_t battery_get_voltage(void) {
    fire_sim::Scheduler::get().enter();

    return static_cast<std::int32_t>(Simulation::get().plant().output().battery_voltage * 1000);
}

std::int32_t battery_get_current(void) {
    fire_sim::Scheduler::get().enter();

    return static_cast<std::int32_t>(Simulation::get().plant().output().battery_current * 1000);
}

double battery_get_temperature(void) {
    fire_sim::Scheduler::get().enter();

    return 25;
}

double battery_get_capacity(void) {
    fire_sim::Scheduler::get().enter();

    return 100;
}

//================================= SD card =================================//

std::int32_t usd_is_installed(void) {
    fire_sim::Scheduler::get().enter();

    return 1;
}
}
} // namespace pros::c
