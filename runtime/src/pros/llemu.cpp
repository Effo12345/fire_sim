// The emulated LCD. Declared here instead of through pros/llemu.h, because that header marks these functions weak and
// gives lcd_print an empty weak body, which this has to override.
#include "kernel/scheduler.hpp"
#include "sim/simulation.hpp"

#include <array>
#include <cerrno>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <string>

namespace {
constexpr std::int16_t kLines = 8;

bool ready = false;

// Shows a line in the event list, but only when it changes
bool show(std::int16_t line, const std::string &text) {
    static auto *lines = new std::array<std::string, kLines>;
    fire_sim::Scheduler::get().enter();

    if (!ready) {
        errno = ENXIO;
        return false;
    }

    if (line < 0 || line >= kLines) {
        errno = EINVAL;
        return false;
    }

    std::string &shown = (*lines)[static_cast<std::size_t>(line)];
    if (shown != text) {
        shown = text;
        fire_sim::Simulation::get().lcd(line, text);
    }

    return true;
}

//=== Buttons ===//
constexpr std::uint8_t kButtonBits[] = {4, 2, 1}; // LCD_BTN_LEFT, CENTER, RIGHT
void (*callbacks[3])() = {};

// Presses come from the viewer. A task calls the team's functions, since they may use PROS
void watchButtons(void *) {
    std::uint8_t before = 0;

    for (;;) {
        fire_sim::Scheduler::get().delay(10);
        const std::uint8_t now = fire_sim::Simulation::get().lcdButtons();

        for (std::size_t i = 0; i < 3; ++i) {
            if ((now & ~before & kButtonBits[i]) && callbacks[i]) {
                callbacks[i]();
            }
        }

        before = now;
    }
}

void onPress(std::size_t button, void (*callback)()) {
    static bool watching = false;
    callbacks[button] = callback;

    // Without a viewer nobody can press them
    if (!watching && fire_sim::Simulation::get().live()) {
        watching = true;
        fire_sim::Scheduler::get().create(watchButtons, nullptr, 8, "fire_sim LCD buttons");
    }
}
} // namespace

namespace pros::c {
extern "C" bool lcd_print(std::int16_t line, const char *format, ...) {
    char text[256];
    va_list arguments;
    va_start(arguments, format);
    std::vsnprintf(text, sizeof text, format, arguments);
    va_end(arguments);

    return show(line, text);
}
} // namespace pros::c

namespace pros::lcd {
bool is_initialized() {
    return ready;
}

bool initialize() {
    const bool changed = !ready;
    ready = true;

    return changed;
}

bool shutdown() {
    const bool changed = ready;
    ready = false;

    return changed;
}

bool set_text(std::int16_t line, std::string text) {
    return show(line, text);
}

bool clear() {
    bool cleared = true;
    for (std::int16_t line = 0; line < kLines; ++line) {
        cleared = show(line, "") && cleared;
    }

    return cleared;
}

bool clear_line(std::int16_t line) {
    return show(line, "");
}

void register_btn0_cb(void (*callback)()) {
    onPress(0, callback);
}

void register_btn1_cb(void (*callback)()) {
    onPress(1, callback);
}

void register_btn2_cb(void (*callback)()) {
    onPress(2, callback);
}

std::uint8_t read_buttons() {
    fire_sim::Scheduler::get().enter();

    return fire_sim::Simulation::get().lcdButtons();
}
} // namespace pros::lcd
