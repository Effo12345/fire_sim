#pragma once
// Reads robot.toml (docs/contract/robot_toml.md) into the RobotConfig that the model, simulator and fire_sysid share.
#include <fire/robot_config.hpp>

#include <array>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace fire::config {

// Reads "robot.toml:12: motor.port: what is wrong and what to do"
struct Error : std::runtime_error {
    using std::runtime_error::runtime_error;
};

// A motor that drives no wheel. It spins freely
struct FreeMotor {
    std::int8_t port = 0;
    MotorType type = MotorType::W11;
    float cartridge = 18;
};

// Values match v5_device_e_t
enum class DeviceType : std::uint8_t {
    Rotation = 4,
    Radio = 8,
    Vision = 11,
    Expander = 12,
    Optical = 16,
    Gps = 20,
    AiVision = 29,
    Serial = 129
};

// A smart device that isn't in RobotConfig
struct Device {
    std::uint8_t port = 0;
    DeviceType type = DeviceType::Optical;
    float x = 0, y = 0, heading = 0; // GPS only

    // Rotation sensor on a drive shaft: turns per turn of the group's shaft, negative if reversed. 0 if on nothing
    float ratio = 0;
    std::uint8_t group = kLeftGroup;
};

struct AdiDevice {
    std::uint8_t expander = 0; // Smart port, 0 for the brain
    char port = 'A';
    std::string type;
};

struct Robot {
    std::string name;
    RobotConfig config;
    std::vector<FreeMotor> free_motors;
    std::vector<Device> devices;
    std::vector<AdiDevice> adi;
    std::vector<std::string> warnings;
    std::vector<std::string> hand_priors; // Parameters whose prior [model.parameters] set
};

// VEX gives limits, not noise, so how these divide and everything marked assumed is a prior
struct DistanceModel {
    double near_error = 0.015;    // m, VEX: about 15 mm below 200 mm
    double relative_error = 0.05; // VEX: about 5% above
    double fixed_share = 0.5;     // Of the variance, the part that stays the same all run. Assumed
    double period = 0.033;        // s between measurements. A VEX Forum post, unverified
    double startup = 0.1;         // s until the first one. Assumed
    double cone = 0.035;          // rad across. VEX only says very narrow. Assumed
};

// All assumed: VEX publishes no figures for these, and nobody measured them
struct InertialModel {
    double drift = 0.005 * 0.017453292519943295;     // rad/s, typical for a run and steady during it
    double rate_noise = 0.05 * 0.017453292519943295; // rad/s, on every 10 ms reading
    double accel_noise = 0.005;                      // g
};

struct GpsModel {
    double position_noise = 0.02;                // m
    double heading_noise = 0.017453292519943295; // rad
    double period = 0.02;                        // s between readings
};

// What the viewer's keyboard can press, in this order: the sticks' directions, then the buttons as PROS numbers them
inline constexpr std::array<const char *, 20> kControls{
    "left_stick_up",  "left_stick_down",  "left_stick_left",  "left_stick_right",  "right_stick_up",
    "right_stick_down", "right_stick_left", "right_stick_right", "l1", "l2", "r1", "r2", "up", "down", "left", "right",
    "x", "b", "y", "a"};

// The run, from sim.toml. Every key has a default
struct Sim {
    bool walls = true;
    double size_x = 140.5 * 0.0254, size_y = 140.5 * 0.0254; // m, inside. Override manual 2.1, Appendix A
    double wall_height = 11.5 * 0.0254;                      // m

    double start_x = 0, start_y = 0, start_heading = 0; // From the middle of the field, rad

    std::uint32_t seed = 1;
    bool ideal = false; // Sensors without errors
    double speed = 1;   // Of real time, in the viewer

    std::optional<double> battery_voltage; // V with no load. Unset: the robot's nominal_battery
    double motor_temperature = 25; // C
    bool unlisted_motors_spin = true;

    double autonomous_time = 15, driver_time = 105; // s

    std::string sd_card; // Folder that stands in for /usd, from the project. Empty for its sdcard folder

    // Viewer. Keys are A to Z, 0 to 9, Up, Down, Left or Right
    std::array<std::string, kControls.size()> keys{"W", "S", "A", "D", "Up", "Down", "Left", "Right", "Q", "Z",
                                                   "E", "C", "I", "K", "J",  "L",    "1",    "2",     "3", "4"};
    double deadband = 0.05; // Of a gamepad stick's travel

    DistanceModel distance;
    InertialModel inertial;
    GpsModel gps;
};

// `file` only names the text in errors
Robot parseRobot(std::string_view text, std::string_view file);
Sim parseSim(std::string_view text, std::string_view file);

// fire_robot.hpp: the description as a constexpr global for the brain, with the hand-written part of its TOML
std::string robotHeader(const Robot &robot, std::string_view toml);

} // namespace fire::config
