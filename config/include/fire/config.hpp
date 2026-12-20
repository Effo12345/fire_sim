#pragma once
// Reads robot.toml (docs/contract/robot_toml.md) into the RobotConfig that the model, simulator and fire_sysid share.
#include <fire/robot_config.hpp>

#include <cstdint>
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
};

// `file` only names the text in errors
Robot parseRobot(std::string_view text, std::string_view file);

} // namespace fire::config
