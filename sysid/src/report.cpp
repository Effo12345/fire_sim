// The [identified] block of robot.toml.
#include "fire/sysid/fit.hpp"

#include "fire/prediction.hpp"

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

Feedforward feedforward(const RobotConfig &config, bool turning) {
    const PredictionModel<double> model(config, config.motor_settings.reference_temperature, config.nominal_battery);
    constexpr double dt = 0.01;

    const auto accel = [&](double speed, double volts) {
        PredictionState<double> s{};
        (turning ? s.w : s.v) = speed;
        const auto next = model.step(s, turning ? -volts : volts, volts, dt);

        return ((turning ? next.w : next.v) - speed) / dt;
    };

    // Acceleration rises with voltage, so halving finds the voltage that holds a speed
    const auto holding = [&](double speed) {
        double low = -12, high = 12;
        for (int i = 0; i < 40; ++i) {
            const double middle = 0.5 * (low + high);
            (accel(speed, middle) < 0 ? low : high) = middle;
        }

        return 0.5 * (low + high);
    };

    // The speed that 11 V would hold if it were all back-EMF: the scale to measure on
    double top = 1e9, y = 0;
    for (int i = 0; i < config.wheel_count; ++i) {
        const auto &wheel = config.wheels[i];
        y += std::abs(wheel.y) / config.wheel_count;
        for (int j = 0; j < config.motor_count; ++j) {
            const auto &motor = config.motors[j];
            const double gearing = double(motor.cartridge) * motor.ratio;
            top = std::min(top, 11 / config.parameters.back_emf_constant.value / gearing * wheel.ratio * wheel.radius);
        }
    }
    top = turning ? top / y : top;

    const double slow = 0.2 * top, fast = 0.6 * top;
    const double at_slow = holding(slow), at_fast = holding(fast);

    Feedforward out;
    out.v = (at_fast - at_slow) / (fast - slow);
    out.s = at_slow - out.v * slow;

    // Half a volt each way keeps clear of the current limit
    out.a = 1 / (accel(slow, at_slow + 0.5) - accel(slow, at_slow - 0.5));

    return out;
}

std::string gains(const Feedforward &f) {
    return "{ kS = " + number(f.s, 4) + ", kV = " + number(f.v, 4) + ", kA = " + number(f.a, 4) + " }\n";
}
} // namespace

Feedforward linearFeedforward(const RobotConfig &config) {
    return feedforward(config, false);
}

Feedforward angularFeedforward(const RobotConfig &config) {
    return feedforward(config, true);
}

std::string identifiedToml(const FitResult &r, const FitOptions &options, const std::string &run) {
    char hash[12];
    std::snprintf(hash, sizeof(hash), "%06lx", static_cast<unsigned long>(r.config.hash));

    std::string out = "# >>> fire_sysid begin (replace this whole block when you run it again)\n";
    if (!r.complete) {
        out += "# The fit ran out of time. Refit the recording on a PC for better values\n";
    }
    out += "[identified]\nschema_version = 1\nstatus = \"identified\"\nrobot_hash = \"" + std::string(hash) + "\"\n";

    out += "\n[identified.provenance]\n";
    out += "date = \"" + run + "\"\n";
    out += "fire_sysid = \"0.1.0\"\n";
    out += "source = \"" + std::string(options.engine == Engine::Prediction ? "brain" : "pc") + "\"\n";
    out += "motor_temperature = " + number(r.temperature, 3) + "\n";
    out += "battery_voltage = " + number(r.battery_voltage, 4) + "\n";
    if (r.area[0] > 0 && r.area[1] > 0) {
        out += "area = [" + number(r.area[0], 3) + ", " + number(r.area[1], 3) + "]\n";
    }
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

    if (r.config.motor_count > 0 && r.config.wheel_count > 0) {
        out += "\n[identified.derived]\n";
        out += "linear = " + gains(linearFeedforward(r.config));
        out += "angular = " + gains(angularFeedforward(r.config));
    }

    return out + "# <<< fire_sysid end\n";
}

} // namespace fire::sysid
