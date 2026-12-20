#pragma once
// `fire_sim init`: starts a project off with a commented robot.toml and sim.toml.
#include <filesystem>
#include <string>

namespace fire_sim::app {

// A robot.toml with the ports and cartridges that `code` declares. Everything the code can't tell is marked CHECK
std::string robotTemplate(const std::string &code);

// A sim.toml with every key commented out at its default
std::string simTemplate();

// Writes both files where they don't exist yet. Throws std::runtime_error if it can't
void initProject(const std::filesystem::path &project);

} // namespace fire_sim::app
