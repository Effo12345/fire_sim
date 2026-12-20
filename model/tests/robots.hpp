#pragma once
// Robots for the tests. The default is the fire_docs robot of docs/contract/robot_toml.md, with placeholder weight.
#include <fire/robot_config.hpp>

#include <cmath>

namespace fire::testing {

constexpr float kInch = 0.0254f;

struct RobotOptions {
    int motors_per_side = 3;
    int wheels_per_side = 3;
    float cartridge = 6;
    float ratio = 48.0f / 36.0f;
    float diameter = 3.25f * kInch;
    float wheelbase = 12 * kInch;
    float track = 12 * kInch;
    float mass = 6.8f;
    bool traction_center = false;
};

inline RobotConfig makeRobot(const RobotOptions &o = {}) {
    RobotConfig c;
    c.length = 17 * kInch;
    c.width = 15 * kInch;

    for (int side = 0; side < 2; ++side) {
        for (int i = 0; i < o.motors_per_side; ++i) {
            auto &m = c.motors[c.motor_count++];
            m.port = static_cast<std::int8_t>(c.motor_count);
            m.cartridge = o.cartridge;
            m.ratio = o.ratio;
            m.group = static_cast<std::uint8_t>(side);
        }

        for (int i = 0; i < o.wheels_per_side; ++i) {
            auto &w = c.wheels[c.wheel_count++];
            w.x = o.wheels_per_side > 1 ? o.wheelbase * (0.5f - float(i) / float(o.wheels_per_side - 1)) : 0;
            w.y = side == 0 ? o.track / 2 : -o.track / 2;
            w.radius = o.diameter / 2;
            w.group = static_cast<std::uint8_t>(side);

            const bool center = 2 * i + 1 == o.wheels_per_side;
            w.type = o.traction_center && center ? WheelType::Traction : WheelType::Omni;
        }
    }

    c.tracking_count = 2;
    c.tracking[0].name = {"forward"};
    c.tracking[0].port = 9;
    c.tracking[0].y = 0.5f * kInch;
    c.tracking[0].diameter = {2.75f * kInch};
    c.tracking[0].offset = {-0.5f * kInch};
    c.tracking[1].name = {"sideways"};
    c.tracking[1].port = 10;
    c.tracking[1].x = -3 * kInch;
    c.tracking[1].direction = 1.5707963f;
    c.tracking[1].diameter = {2.75f * kInch};
    c.tracking[1].offset = {-3 * kInch};
    c.imu_count = 1;
    c.imus[0].port = 8;

    c.parameters.mass = {o.mass};
    c.parameters.yaw_inertia = {o.mass * (c.length * c.length + c.width * c.width) / 12};

    return c;
}

} // namespace fire::testing
