// The brain screen's text, kept as lines for the viewer, the trace and fire_sim::screenText(). Drawing is in
// unsimulated.cpp. Assumed: every text size takes one 20 px line, as the kernel's source isn't in the template.
#include "pros/screen.h"

#include "kernel/scheduler.hpp"
#include "sim/simulation.hpp"

#include <cstdarg>
#include <cstdio>
#include <string>

using namespace pros;
using fire_sim::Simulation;

namespace {
constexpr int kLineHeight = 20; // px

std::uint32_t pen = 0xFFFFFF, eraser = 0x000000;

std::uint32_t print(text_format_e_t format, int line, const char *text, va_list arguments) {
    char buffer[256];
    std::vsnprintf(buffer, sizeof buffer, text, arguments);

    const bool large = format == E_TEXT_LARGE || format == E_TEXT_LARGE_CENTER;
    Simulation::get().screenPrint(line, large, buffer);

    return 1;
}
} // namespace

namespace pros::c {
extern "C" {

std::uint32_t screen_set_pen(std::uint32_t color) {
    fire_sim::Scheduler::get().enter();
    pen = color;

    return 1;
}

std::uint32_t screen_set_eraser(std::uint32_t color) {
    fire_sim::Scheduler::get().enter();
    eraser = color;

    return 1;
}

std::uint32_t screen_get_pen() {
    fire_sim::Scheduler::get().enter();

    return pen;
}

std::uint32_t screen_get_eraser() {
    fire_sim::Scheduler::get().enter();

    return eraser;
}

std::uint32_t screen_erase() {
    fire_sim::Scheduler::get().enter();
    Simulation::get().screenErase();

    return 1;
}

std::uint32_t screen_vprintf(text_format_e_t format, const std::int16_t line, const char *text, va_list arguments) {
    fire_sim::Scheduler::get().enter();

    return print(format, line, text, arguments);
}

std::uint32_t screen_vprintf_at(text_format_e_t format, const std::int16_t, const std::int16_t y, const char *text,
                                va_list arguments) {
    fire_sim::Scheduler::get().enter();

    return print(format, y / kLineHeight, text, arguments);
}

std::uint32_t screen_print(text_format_e_t format, const std::int16_t line, const char *text, ...) {
    va_list arguments;
    va_start(arguments, text);
    const std::uint32_t result = screen_vprintf(format, line, text, arguments);
    va_end(arguments);

    return result;
}

std::uint32_t screen_print_at(text_format_e_t format, const std::int16_t x, const std::int16_t y, const char *text,
                              ...) {
    va_list arguments;
    va_start(arguments, text);
    const std::uint32_t result = screen_vprintf_at(format, x, y, text, arguments);
    va_end(arguments);

    return result;
}
}
} // namespace pros::c
