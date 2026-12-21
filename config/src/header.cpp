#include <fire/config.hpp>

#include <cstdio>

namespace fire::config {
namespace {
// Writes every field, so a new one has to be added here too
static_assert(sizeof(RobotConfig) == 1592, "RobotConfig changed. Update robotHeader, then this size");

std::string literal(float value) {
    char text[32];
    std::snprintf(text, sizeof text, "%.9g", double(value));
    std::string number = text;
    if (number.find_first_of(".e") == std::string::npos) {
        number += ".0";
    }

    return number + "f";
}

std::string literal(bool value) {
    return value ? "true" : "false";
}

std::string literal(char value) {
    return value ? std::string("'") + value + "'" : "0";
}

std::string literal(std::uint8_t value) {
    return std::to_string(int(value));
}

std::string literal(std::int8_t value) {
    return std::to_string(int(value));
}

std::string literal(const Parameter &p) {
    constexpr const char *kStatus[] = {"Prior", "Identified", "Validated"};

    return "{" + literal(p.value) + ", " + literal(p.se) + ", fire::ParameterStatus::" + kStatus[int(p.status)] + "}";
}

class Writer {
  public:
    std::string text;

    template <class Value> void set(const std::string &field, const Value &value) {
        raw(field, literal(value));
    }
    void raw(const std::string &field, const std::string &value) {
        text += "    c." + field + " = " + value + ";\n";
    }
};

std::string hand(std::string_view toml) {
    for (const char *marker : {"# >>> fire_sysid begin", "[identified]"}) {
        const std::size_t at = toml.find(marker);
        if (at != std::string_view::npos && (at == 0 || toml[at - 1] == '\n')) {
            toml = toml.substr(0, at);
        }
    }

    return std::string(toml);
}
} // namespace

std::string robotHeader(const Robot &robot, std::string_view toml) {
    const RobotConfig &c = robot.config;
    Writer w;

    w.raw("schema", std::to_string(c.schema));
    w.raw("hash", std::to_string(c.hash));
    w.set("length", c.length);
    w.set("width", c.width);
    w.set("center_x", c.center_x);
    w.set("center_y", c.center_y);
    w.set("idle_current", c.idle_current);
    w.set("nominal_battery", c.nominal_battery);
    w.set("gravity", c.gravity);
    w.set("load_filter_time", c.load_filter_time);

    w.set("motor_count", c.motor_count);
    for (std::size_t i = 0; i < c.motor_count; ++i) {
        const DriveMotor &m = c.motors[i];
        w.raw("motors[" + std::to_string(i) + "]",
              "{" + literal(m.port) + ", fire::MotorType::" + (m.type == MotorType::W11 ? "W11" : "W5_5") + ", " +
                  literal(m.cartridge) + ", " + literal(m.ratio) + ", " + literal(m.group) + "}");
    }

    w.set("wheel_count", c.wheel_count);
    for (std::size_t i = 0; i < c.wheel_count; ++i) {
        const DriveWheel &d = c.wheels[i];
        w.raw("wheels[" + std::to_string(i) + "]",
              "{" + literal(d.x) + ", " + literal(d.y) + ", " + literal(d.radius) + ", " + literal(d.ratio) +
                  ", fire::WheelType::" + (d.type == WheelType::Omni ? "Omni" : "Traction") + ", " + literal(d.group) +
                  "}");
    }

    constexpr const char *kSensors[] = {"Rotation", "AdiEncoder", "Motor"};
    w.set("tracking_count", c.tracking_count);
    for (std::size_t i = 0; i < c.tracking_count; ++i) {
        const TrackingWheel &t = c.tracking[i];
        const std::string at = "tracking[" + std::to_string(i) + "].";

        std::string letters;
        for (const char letter : t.name) {
            if (letter) {
                letters += (letters.empty() ? "" : ", ") + literal(letter);
            }
        }
        w.raw(at + "name", "{" + letters + "}");
        w.raw(at + "sensor", std::string("fire::TrackingSensor::") + kSensors[int(t.sensor)]);
        w.set(at + "port", t.port);
        w.set(at + "adi_top", t.adi_top);
        w.set(at + "adi_bottom", t.adi_bottom);
        w.set(at + "reversed", t.reversed);
        w.set(at + "x", t.x);
        w.set(at + "y", t.y);
        w.set(at + "direction", t.direction);
        w.set(at + "ratio", t.ratio);
        w.set(at + "diameter", t.diameter);
        w.set(at + "offset", t.offset);
    }

    w.set("imu_count", c.imu_count);
    for (std::size_t i = 0; i < c.imu_count; ++i) {
        const Imu &s = c.imus[i];
        w.raw("imus[" + std::to_string(i) + "]",
              "{" + literal(s.port) + ", " + literal(s.x) + ", " + literal(s.y) + ", " + literal(s.heading) + "}");
    }

    w.set("distance_count", c.distance_count);
    for (std::size_t i = 0; i < c.distance_count; ++i) {
        const DistanceSensor &s = c.distances[i];
        w.raw("distances[" + std::to_string(i) + "]", "{" + literal(s.port) + ", " + literal(s.x) + ", " +
                                                          literal(s.y) + ", " + literal(s.heading) + ", " +
                                                          literal(s.height) + "}");
    }

    const MotorSettings &m = c.motor_settings;
    w.set("motor_settings.reference_temperature", m.reference_temperature);
    w.set("motor_settings.small_torque_scale", m.small_torque_scale);
    w.set("motor_settings.small_back_emf_scale", m.small_back_emf_scale);
    w.set("motor_settings.small_resistance_scale", m.small_resistance_scale);
    for (std::size_t i = 0; i < m.derating_temperature.size(); ++i) {
        w.set("motor_settings.derating_temperature[" + std::to_string(i) + "]", m.derating_temperature[i]);
    }
    for (std::size_t i = 0; i < m.derating_share.size(); ++i) {
        w.set("motor_settings.derating_share[" + std::to_string(i) + "]", m.derating_share[i]);
    }
    w.set("motor_settings.max_voltage", m.max_voltage);
    w.set("motor_settings.speed_limit_width", m.speed_limit_width);
    w.set("motor_settings.current_limit_width", m.current_limit_width);

    const SmoothingSettings &s = c.smoothing;
    w.set("smoothing.slip_speed", s.slip_speed);
    w.set("smoothing.friction_speed", s.friction_speed);
    w.set("smoothing.voltage", s.voltage);
    w.set("smoothing.load", s.load);
    w.set("smoothing.friction_limit", s.friction_limit);
    w.set("smoothing.friction_most", s.friction_most);
    w.set("smoothing.friction_corner", s.friction_corner);
    w.set("smoothing.traction_limit", s.traction_limit);
    w.set("smoothing.creep", s.creep);

    for (const ParameterInfo &info : kParameterInfo) {
        w.set(std::string("parameters.") + info.name, c.parameters.*info.member);
    }

    return "#pragma once\n// Written by `fire_sim robot-header` from robot.toml. Run it again instead of editing this\n"
           "#include \"fire/robot_config.hpp\"\n\ninline constexpr fire::RobotConfig robot = [] {\n"
           "    fire::RobotConfig c;\n" +
           w.text + "\n    return c;\n}();\n\ninline constexpr char robot_toml[] = R\"fire_toml(" + hand(toml) +
           ")fire_toml\";\n";
}

} // namespace fire::config
