#pragma once
// The maneuvers of docs/handoff/sysid.md, stage by stage. Everything outside goes through Io, so the same code runs on
// a brain, in fire_sim and in the tests.
#include "fire/log.hpp"
#include "fire/robot_config.hpp"
#include "fire/sysid/dataset.hpp"

#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace fire::sysid {

// Straight from PROS: its units, and signs as for a positive port
struct MotorReading {
    bool ok = false;
    std::int32_t position = 0;   // Encoder ticks
    std::uint32_t timestamp = 0; // ms
    std::int32_t voltage = 0;    // mV
    std::int32_t current = 0;    // mA
    std::uint32_t flags = 0;
    double velocity = 0;    // rpm
    double torque = 0;      // N m
    double temperature = 0; // C
};

struct TrackingReading {
    bool ok = false;
    std::int32_t position = 0, velocity = 0; // Hundredths of a degree, or whole degrees for a three-wire encoder
};

struct Reading {
    std::uint32_t t_us = 0;
    std::array<MotorReading, kMaxDriveMotors> motors{};
    std::array<TrackingReading, kMaxTrackingWheels> tracking{};

    bool imu_ok = false;
    double rotation = 0, gyro_z = 0; // deg clockwise, deg/s
    std::array<double, 3> accel{};   // g
    double pitch = 0, roll = 0;      // deg

    std::int32_t battery_voltage = 0, battery_current = 0; // mV, mA
};

class Io {
  public:
    virtual ~Io() = default;

    virtual void tick() = 0; // Waits for the next 10 ms
    virtual void read(Reading &out) = 0;
    virtual void drive(double left, double right) = 0; // V, forward-positive. NaN coasts, 0 brakes

    virtual bool held() = 0;    // The button that allows motion
    virtual bool confirm() = 0; // True once per press of the button that answers a prompt
    virtual void show(const char *title, const char *text) = 0;
};

struct Plan {
    std::array<double, 2> area{2.4, 2.4}; // m of clear floor, along and across the robot's first heading
    double margin = 0.1;                  // m kept between the robot and the edge
    double taped_distance = 1.8;          // m
    int turns = 5;                        // Between the two times it is squared to the wall
    bool warm_repeat = false;

    double hottest = 55;         // C. Above this VEX motors may lose current, so runs stop. Assumed
    double least_battery = 11.5; // V at rest
    double steepest = 12;        // deg of pitch or roll
};

struct Outcome {
    bool complete = false;
    std::string problem;            // Why it ended early, and what to do
    std::vector<std::string> notes; // What to look at, such as one weak motor
    std::span<const std::uint8_t> recording;
};

// Bytes to reserve for a recording this long
std::size_t recordingSize(const RobotConfig &config, std::string_view robot_toml, double seconds);

Outcome runRoutine(Io &io, const RobotConfig &config, const Plan &plan, std::string_view robot_toml, const char *source,
                   std::span<std::uint8_t> buffer);

} // namespace fire::sysid
