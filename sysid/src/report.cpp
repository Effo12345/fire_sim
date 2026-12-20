// The [identified] block of robot.toml.
#include "fire/sysid/fit.hpp"

#include <cmath>
#include <cstdio>

namespace fire::sysid {
namespace {
std::string number(double value, int digits) {
    char text[40];
    std::snprintf(text, sizeof(text), "%.*g", digits, value);

    // TOML floats need a point or an exponent
    std::string out = text;
    return out.find_first_of(".en") == std::string::npos ? out + ".0" : out;
}
} // namespace

std::string identifiedToml(const FitResult &r, const FitOptions &options, const std::string &run) {
    char hash[12];
    std::snprintf(hash, sizeof(hash), "%06lx", static_cast<unsigned long>(r.config.hash));

    std::string out = "# >>> fire_sysid begin (replace this whole block when you run it again)\n";
    out += "[identified]\nschema_version = 1\nstatus = \"identified\"\nrobot_hash = \"" + std::string(hash) + "\"\n";

    out += "\n[identified.provenance]\n";
    out += "date = \"" + run + "\"\n";
    out += "fire_sysid = \"0.1.0\"\n";
    out += "source = \"" + std::string(options.engine == Engine::Prediction ? "brain" : "pc") + "\"\n";
    out += "motor_temperature = " + number(r.temperature, 3) + "\n";
    out += "battery_voltage = " + number(r.battery_voltage, 4) + "\n";
    out += "holdout_position_error = " + number(r.holdout.position, 3) + "\n";
    out += "holdout_heading_error = " + number(r.holdout.heading, 3) + "\n";

    out += "\n[identified.parameters]\n";
    for (const auto &p : r.parameters) {
        out += p.name + " = { value = " + number(p.result.value, 5);
        if (p.reason.empty()) {
            out += ", se = " + number(p.result.se, 2) + ", status = \"identified\" }\n";
        } else {
            out += ", status = \"prior\", reason = \"" + p.reason + "\" }\n";
        }
    }

    return out + "# <<< fire_sysid end\n";
}

} // namespace fire::sysid
