#include "init.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <regex>
#include <set>
#include <stdexcept>
#include <vector>

namespace fire_sim::app {
namespace {
namespace fs = std::filesystem;

struct Group {
    std::string ports, cartridge;
};

std::string withoutComments(const std::string &code) {
    std::string out;

    for (std::size_t i = 0; i < code.size();) {
        if (code.compare(i, 2, "//") == 0) {
            i = std::min(code.find('\n', i), code.size());
        } else if (code.compare(i, 2, "/*") == 0) {
            const std::size_t end = code.find("*/", i + 2);
            i = end == std::string::npos ? code.size() : end + 2;
        } else {
            out += code[i++];
        }
    }

    return out;
}

// From the rest of a motor's declaration. PROS's default is green
std::string cartridgeIn(const std::string &text) {
    static const std::regex red("red|36|100"), blue("blue|_06|_6_|600");

    return std::regex_search(text, blue) ? "blue" : (std::regex_search(text, red) ? "red" : "green");
}

std::string lowered(std::string text) {
    std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return char(std::tolower(c)); });

    return text;
}

std::vector<std::smatch> matches(const std::string &code, const std::regex &pattern) {
    return {std::sregex_iterator(code.begin(), code.end(), pattern), std::sregex_iterator()};
}

std::string motorGroup(const std::string &side, const Group &group, bool found) {
    return "[[motor_group]]\nname = \"" + side + "_drive\"\nports = [" + group.ports + "]" +
           (found ? "" : "       # CHECK: signed so that a positive command drives forward") + "\ncartridge = \"" +
           group.cartridge + "\"         # red (100 rpm), green (200), blue (600)\nshaft = \"" + side +
           "_wheels\"\nteeth = [36, 48]           # CHECK: motor gear, gear on the wheels' shaft. Delete for direct "
           "drive\n\n";
}

std::string readFile(const fs::path &path) {
    std::ifstream file(path, std::ios::binary);

    return {std::istreambuf_iterator<char>(file), {}};
}
} // namespace

std::string robotTemplate(const std::string &source) {
    static const std::regex group_pattern(R"(\bMotorGroup\s+(\w+)\s*[({]\s*\{([-+\d\s,]+)\}([^;]*);)");
    static const std::regex motor_pattern(R"(\bMotor\s+(\w+)\s*[({]\s*([-+]?\d+)([^;]*);)");
    static const std::regex imu_pattern(R"(\b(?:Imu|IMU)\s+(\w+)\s*[({]\s*(\d+))");
    static const std::regex distance_pattern(R"(\bDistance\s+(\w+)\s*[({]\s*(\d+))");
    static const std::regex number(R"([-+]?\d+)");

    const std::string code = withoutComments(source);
    std::set<int> used;

    // Keeps the ports that nothing else has
    const auto claim = [&](const std::string &text) {
        std::string ports;
        for (const std::smatch &m : matches(text, number)) {
            const int port = std::atoi(m.str().c_str());
            if (std::abs(port) >= 1 && std::abs(port) <= 21 && used.insert(std::abs(port)).second) {
                ports += (ports.empty() ? "" : ", ") + std::to_string(port);
            }
        }

        return ports;
    };

    Group left, right;
    for (const std::smatch &m : matches(code, group_pattern)) {
        const std::string name = lowered(m[1]);
        Group &side = name.find("left") != std::string::npos ? left : right;
        if (side.ports.empty() && (&side == &left || name.find("right") != std::string::npos)) {
            side = {claim(m[2].str()), cartridgeIn(m[3])};
        }
    }

    const bool found = !left.ports.empty() && !right.ports.empty();
    if (!found) {
        used = {1, 2, 3, 4, 5, 6};
        left = {"-1, -2, -3", "blue"};
        right = {"4, 5, 6", "blue"};
    }

    std::string text =
        "# Your robot. Lines marked CHECK hold made-up values. Measure those, then run `fire_sim check`\n"
        "# Positions are [forward, left] from any point you pick, angles counterclockwise degrees\n"
        "schema_version = 1\n\n"
        "[robot]\n"
        "name = \"my robot\"\n"
        "weight = 15.0              # CHECK: with battery and everything it drives with\n"
        "length = 17.0              # CHECK\n"
        "width = 15.0               # CHECK\n"
        "center = [0.0, 0.0]        # center of the footprint, from your point\n"
        "# front_weight = 7.2       # optional: scale reading under the front wheels alone\n\n"
        "[units]\n"
        "length = \"in\"              # in, mm, cm, m\n"
        "mass = \"lb\"                # lb, kg\n\n"
        "[[shaft]]\nname = \"left_wheels\"\n\n"
        "[[shaft]]\nname = \"right_wheels\"\n\n";
    text += found ? "# Ports and cartridges are from your code\n" : "";
    text += motorGroup("left", left, found) + motorGroup("right", right, found);

    for (const std::smatch &m : matches(code, motor_pattern)) {
        const std::string port = claim(m[2]);
        if (!port.empty()) {
            text += "# No shaft, so it spins freely\n[[motor]]\nname = \"" + m[1].str() + "\"\nport = " + port +
                    "\ncartridge = \"" + cartridgeIn(m[3]) + "\"\n\n";
        }
    }

    for (const char *side : {"left", "right"}) {
        const std::string y = side[0] == 'l' ? "6.0" : "-6.0";
        text += std::string("[[wheel]]\nshaft = \"") + side +
                "_wheels\"\ntype = \"omni\"              # CHECK: omni, traction\ndiameter = 3.25            # CHECK\n"
                "positions = [[6.0, " + y + "], [0.0, " + y + "], [-6.0, " + y + "]] # CHECK\n\n";
    }

    for (const std::smatch &m : matches(code, imu_pattern)) {
        const std::string port = claim(m[2]);
        if (!port.empty()) {
            text += "[[imu]]\nport = " + port + "\nposition = [0.0, 0.0]      # CHECK\n\n";
        }
    }

    for (const std::smatch &m : matches(code, distance_pattern)) {
        const std::string port = claim(m[2]);
        if (!port.empty()) {
            text += "[[distance]]               # " + m[1].str() + "\nport = " + port +
                    "\nposition = [0.0, 0.0]      # CHECK\nheading = 0                # CHECK: where it points\n\n";
        }
    }

    return text + "# An unpowered wheel that measures motion. Repeat for each one\n"
                  "# [[tracking_wheel]]\n"
                  "# name = \"forward\"\n"
                  "# sensor = { rotation = 9 }  # negative if reversed. Or { adi = [\"E\", \"F\"] }\n"
                  "# position = [0.0, 0.5]\n"
                  "# direction = 0              # robot motion that rolls it forward: 0 forward, 90 left\n"
                  "# diameter = 2.75\n";
}

std::string simTemplate() {
    return R"(# The run. Every key is optional, and the commented values are the defaults
schema_version = 1

[units]
# length = "in"              # in, mm, cm, m

[field]
# type = "field"             # field, or plane for an endless floor
# size = [140.5, 140.5]      # inside the walls
# wall_height = 11.5

# From the middle of the field. Heading 0 faces +x, counterclockwise degrees
[start]
# position = [0.0, 0.0]
# heading = 0

[run]
# seed = 1                   # another seed gives other sensor errors
# realism = "realistic"      # realistic, or ideal for sensors without errors
# speed = 1.0                # of real time, in the viewer
# sd_card = "sdcard"         # folder in the project that stands in for the SD card

[defaults]
# unlisted_motors = "free"   # motors that robot.toml doesn't list spin freely, or are missing

[power]
# battery_voltage = 12.8     # V with no load. Default: nominal_battery in robot.toml [model]
# motor_temperature = 25.0   # C, at the start

[match]
# autonomous = 15.0          # s
# driver = 105.0

# The viewer's controls. Keys are A to Z, 0 to 9, Up, Down, Left and Right
[gamepad]
# deadband = 0.05            # of a stick's travel

[keyboard]
# left_stick_up = "W"
# left_stick_down = "S"
# left_stick_left = "A"
# left_stick_right = "D"
# right_stick_up = "Up"
# right_stick_down = "Down"
# right_stick_left = "Left"
# right_stick_right = "Right"
# l1 = "Q"
# l2 = "Z"
# r1 = "E"
# r2 = "C"
# up = "I"
# down = "K"
# left = "J"
# right = "L"
# x = "1"
# b = "2"
# y = "3"
# a = "4"

# The errors below are assumptions, except where they name VEX
[distance]
# near_error = 0.590551      # VEX: 15 mm up close
# relative_error = 0.05      # VEX: 5% farther away
# fixed_share = 0.5          # of the error's variance, the part that lasts all run
# period = 0.033             # s between readings
# startup = 0.1              # s until the first one
# cone = 2.00535             # degrees across

[inertial]
# drift = 0.005              # deg/s
# rate_noise = 0.05          # deg/s
# accel_noise = 0.005        # g

[gps]
# position_noise = 0.787402
# heading_noise = 1.0        # degrees
# period = 0.02              # s between readings
)";
}

void initProject(const fs::path &project) {
    if (!fs::is_directory(project / "src")) {
        throw std::runtime_error(project.string() + " is not a PROS project: it has no src/");
    }

    std::vector<fs::path> files;
    for (const char *folder : {"src", "include"}) {
        // The headers of PROS and other libraries are in folders of their own
        for (const auto &entry : fs::directory_iterator(project / folder)) {
            if (entry.is_regular_file()) {
                files.push_back(entry.path());
            }
        }
    }
    std::sort(files.begin(), files.end());

    std::string code;
    for (const fs::path &file : files) {
        code += readFile(file) + "\n";
    }

    bool wrote = false;
    const auto write = [&](const char *name, const std::string &text) {
        const fs::path path = project / name;
        if (fs::exists(path)) {
            std::printf("kept the %s that was there\n", name);
            return;
        }

        std::ofstream file(path, std::ios::binary);
        file << text;
        if (!file.flush()) {
            throw std::runtime_error("can't write " + path.string());
        }
        std::printf("wrote %s\n", name);
        wrote = true;
    };

    write("robot.toml", robotTemplate(code));
    write("sim.toml", simTemplate());
    if (wrote) {
        std::printf("Fill in the lines marked CHECK in robot.toml, then run `fire_sim check`\n");
    }
}

} // namespace fire_sim::app
