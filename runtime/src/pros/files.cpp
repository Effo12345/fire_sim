// Replaces the C library's fopen for the whole program, so /usd paths land in the SD card folder. Zig links libc++
// statically, so std::fstream comes through here too.
//
// PROS sends every path that isn't /ser or /dev to the SD card, with or without the /usd prefix.
#include "sim/host_file.hpp"
#include "sim/simulation.hpp"

#include <cerrno>
#include <filesystem>
#include <string>

extern "C" FILE *fopen(const char *path, const char *mode) {
    std::string name = path;

    if (name.starts_with("/ser") || name.starts_with("/dev")) {
        fire_sim::Simulation::get().warnOnce("serial and device files aren't simulated: " + name);
        errno = ENOENT;
        return nullptr;
    }

    if (name.starts_with("/usd")) {
        name.erase(0, 4);
    }

    const std::string &folder = fire_sim::Simulation::get().options().sd;
    if (mode[0] != 'r') {
        std::error_code ignored;
        std::filesystem::create_directories(folder, ignored);
    }

    return fire_sim::openHostFile(folder + "/" + name, mode);
}
