#include "build.hpp"
#include "check.hpp"
#include "init.hpp"
#include "process.hpp"
#ifdef FIRE_SIM_VIEWER
#include "viewer/viewer.hpp"
#endif

#include <fire/config.hpp>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <vector>

using namespace fire_sim::app;

namespace {
constexpr const char *kUsage =
    "fire_sim runs a PROS 4 project on a simulated robot.\n"
    "\n"
    "  fire_sim init [options]              Write a robot.toml and sim.toml to fill in\n"
    "  fire_sim build [options]             Compile the project and print the program's path\n"
    "  fire_sim run [options]               Compile, run and watch\n"
    "  fire_sim run --headless [options]    Compile and run as fast as possible\n"
    "  fire_sim check [options]             Check robot.toml and print what it works out to\n"
    "  fire_sim robot-header [options]      Write include/fire_robot.hpp for fire_sysid\n"
    "\n"
    "Options:\n"
    "  --project DIR     The PROS project (default: the current folder)\n"
    "  --sim FILE        Field, start pose and sensor errors (default: sim.toml in the project, if there is one)\n"
    "  --auton           Run autonomous, as if connected to a competition switch\n"
    "  --match           Run a full match\n"
    "  --time SECONDS    Length of driver control, or of autonomous with --auton\n"
    "  --input FILE      Scripted controller input\n"
    "  --out DIR         Write trace.csv and result.json here\n"
    "  --snapshot FILE   Save a picture of the viewer (.bmp) after --time seconds, without opening a window\n"
    "  --sd DIR          Folder that stands in for the SD card (default: sdcard in the project)\n"
    "  --robot FILE      Robot description (default: robot.toml in the project)\n"
    "  --watchdog SECONDS  Real time a task may run without calling PROS (default 5)\n"
    "  --checked         Stop on undefined behavior in the team's code\n"
    "  --target TRIPLE   Build for another system, such as x86_64-windows-gnu\n"
    "  --verbose         Show every compiled file\n";

std::string readText(const std::filesystem::path &path) {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        throw std::runtime_error("can't read " + path.string());
    }

    return {std::istreambuf_iterator<char>(file), {}};
}

std::string environment(const char *name, const char *fallback) {
    const char *value = std::getenv(name);

    return value ? value : fallback;
}

void writeRobotHeader(const std::string &robot, const std::filesystem::path &project) {
    const std::string text = readText(robot);
    const std::string header = fire::config::robotHeader(fire::config::parseRobot(text, robot), text);

    const std::filesystem::path path = project / "include" / "fire_robot.hpp";
    std::ofstream out(path, std::ios::binary);
    out << header;
    if (!out.flush()) {
        throw std::runtime_error("can't write " + path.string());
    }
    std::printf("wrote %s\n", path.string().c_str());
}

int run(const std::vector<std::string> &arguments) {
    if (arguments.empty() || arguments[0] == "--help" || arguments[0] == "help") {
        std::fputs(kUsage, stdout);
        return arguments.empty() ? 2 : 0;
    }

    const std::string &action = arguments[0];
    const std::vector<std::string> actions{"init", "build", "run", "check", "robot-header"};
    if (std::find(actions.begin(), actions.end(), action) == actions.end()) {
        std::fprintf(stderr, "fire_sim: unknown command \"%s\"\n\n%s", action.c_str(), kUsage);
        return 2;
    }

    BuildSettings settings;
    settings.project = ".";
    settings.home = environment("FIRE_SIM_HOME", FIRE_SIM_SOURCE_DIR);
    settings.toml = environment("FIRE_SIM_TOML", FIRE_SIM_TOML_DIR);
    settings.zig = environment("FIRE_SIM_ZIG", "zig");

    std::vector<std::string> passed;
    std::string sd, robot, sim, snapshot;
    double time = 10;
    bool headless = false;

    for (std::size_t i = 1; i < arguments.size(); ++i) {
        const std::string &name = arguments[i];
        const auto value = [&] {
            if (i + 1 >= arguments.size()) {
                throw std::runtime_error(name + " needs a value");
            }

            return arguments[++i];
        };

        if (name == "--project") {
            settings.project = value();
        } else if (name == "--target") {
            settings.target = value();
        } else if (name == "--checked") {
            settings.checked = true;
        } else if (name == "--verbose") {
            settings.verbose = true;
        } else if (name == "--headless") {
            headless = true;
        } else if (name == "--auton" || name == "--match") {
            passed.insert(passed.end(), {"--mode", name.substr(2)});
        } else if (name == "--sd") {
            sd = value();
        } else if (name == "--robot") {
            robot = value();
        } else if (name == "--sim") {
            sim = value();
        } else if (name == "--snapshot") {
            snapshot = value();
        } else if (name == "--time" || name == "--input" || name == "--out" || name == "--watchdog") {
            passed.insert(passed.end(), {name, value()});
            time = name == "--time" ? std::atof(passed.back().c_str()) : time;
        } else {
            throw std::runtime_error("unknown option " + name);
        }
    }

    if (action == "run" && !settings.target.empty()) {
        throw std::runtime_error("--target only works with build");
    }

    if (action == "init") {
        initProject(settings.project);
        return 0;
    }

    if (robot.empty()) {
        robot = (settings.project / "robot.toml").string();
    }

    if (action != "build" && !std::filesystem::exists(robot)) {
        throw std::runtime_error("there is no " + robot + ". Describe the robot there, or pass --robot FILE");
    }

    if (action == "check") {
        checkRobot(robot);
        return 0;
    }

    if (action == "robot-header") {
        writeRobotHeader(robot, settings.project);
        return 0;
    }

    const std::string program = buildProject(settings).string();
    if (action == "build") {
        std::printf("%s\n", program.c_str());
        return 0;
    }

    if (sim.empty() && std::filesystem::exists(settings.project / "sim.toml")) {
        sim = (settings.project / "sim.toml").string();
    }

    const fire::config::Sim run = fire::config::parseSim(sim.empty() ? "schema_version = 1" : readText(sim), sim);
    if (sd.empty()) {
        sd = (settings.project / (run.sd_card.empty() ? "sdcard" : run.sd_card)).string();
    }

    std::vector<std::string> command{program, "--robot", robot, "--sd", sd};
    if (!sim.empty()) {
        command.insert(command.end(), {"--sim", sim});
    }
    command.insert(command.end(), passed.begin(), passed.end());

    if (headless) {
        return runProcess(command);
    }

#ifdef FIRE_SIM_VIEWER
    return runViewer({command, fire::config::parseRobot(readText(robot), robot), run,
                      [&] { buildProject(settings); }, snapshot, time});
#else
    throw std::runtime_error("this fire_sim was built without the viewer. Add --headless");
#endif
}
} // namespace

int main(int argc, char **argv) {
    try {
        return run({argv + 1, argv + argc});
    } catch (const std::exception &error) {
        std::fprintf(stderr, "fire_sim: %s\n", error.what());
        return 1;
    }
}
