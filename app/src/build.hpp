#pragma once
// Compiles a PROS project and the simulator runtime into one native program, driving Zig directly.
#include <filesystem>
#include <string>
#include <vector>

namespace fire_sim::app {

struct BuildSettings {
    std::filesystem::path project;
    std::filesystem::path home; // Where runtime/, model/, config/ and world/ are
    std::filesystem::path toml; // toml++ source
    std::string zig = "zig";
    std::string target;   // Zig target triple, empty for this computer
    bool checked = false; // Trap undefined behavior in the team's code
    bool verbose = false;
};

// Returns the program's path. Throws std::runtime_error with a message for the user if the build fails
std::filesystem::path buildProject(const BuildSettings &settings);

// Prerequisites from a Makefile-style dependency file
std::vector<std::string> parseDependencies(const std::string &text);

// The value a project's Makefile assigns to a variable, or the fallback
std::string makeVariable(const std::string &makefile, const std::string &name, const std::string &fallback);

} // namespace fire_sim::app
