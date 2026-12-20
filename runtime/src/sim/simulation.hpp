#pragma once
// The robot and the match, advanced one tick at a time by the scheduler.
#include "fire/config.hpp"
#include "fire/plant.hpp"
#include "sim/motor.hpp"
#include "sim/script.hpp"

#include <array>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <set>
#include <string>
#include <vector>

namespace fire_sim {

inline constexpr int kPortCount = 21;

// competition_status bits
inline constexpr std::uint8_t kDisabled = 1 << 0;
inline constexpr std::uint8_t kAutonomous = 1 << 1;
inline constexpr std::uint8_t kConnected = 1 << 2;

// Process exit codes
enum class Exit : int { Success = 0, BadArguments = 2, Stuck = 3, InitializeTimeout = 4 };

struct Options {
    std::string robot;            // Path of robot.toml
    std::string mode = "driver";  // driver, auton, match
    double time = 0;              // s of driver control or autonomous. 0 for the mode's own length
    std::string input;            // Controller script
    std::string out;              // Folder for trace.csv and result.json
    std::string sd = "sdcard";    // Folder standing in for /usd
    double initialize_limit = 30; // s of virtual time
};

struct Phase {
    std::uint8_t status = 0;
    std::uint32_t length = 0; // ms
};

class Simulation {
  public:
    // Built on first use from the command line, because global constructors already talk to devices
    static Simulation &get();

    const Options &options() const {
        return options_;
    }

    //=== Devices ===//
    // Type plugged into a port from 1 to 21, as v5_device_e_t
    std::uint8_t pluggedType(int port) const;

    // A motor on any port. Unlisted ports get one that spins freely
    Motor *motor(int port);

    void commanded(int port); // Checks a motor's setup once, on its first command

    ControllerState controller;
    const fire::Plant &plant() const {
        return plant_;
    }

    //=== Match ===//
    std::uint8_t status() const;
    void initialized(); // initialize() returned, so the match clock starts

    //=== Time ===//
    void tick(std::uint64_t ms);

    //=== Output ===//
    void event(const std::string &text);
    void warnOnce(const std::string &text);
    void reportPose(double x, double y, double yaw); // Contract frame: m, rad
    void plot(const std::string &name, double value);

    // Writes the results and ends the process without unwinding the parked tasks
    [[noreturn]] void finish(Exit code, const std::string &reason);

  private:
    struct Slot {
        std::unique_ptr<Motor> motor;
        int drive_index = -1; // Into RobotConfig::motors
        bool checked = false;
    };

    explicit Simulation(const Options &options, const fire::config::Robot &setup);

    void stepMotors(double dt);
    void checkFighting(const std::array<fire::MotorInput, fire::kMaxDriveMotors> &inputs);
    void sample(std::uint64_t ms);

    Options options_;
    fire::config::Robot setup_;
    MotorTuning tuning_;
    fire::Plant plant_;
    std::array<Slot, kPortCount + 1> motors_; // By port
    Script script_;

    std::vector<Phase> phases_;
    std::size_t phase_ = 0;
    bool initialized_ = false;
    std::uint64_t ms_ = 0;
    std::uint64_t match_start_ = 0;
    std::uint64_t phase_start_ = 0;

    std::array<int, fire::kGroups> fighting_{}; // ms
    double distance_ = 0;                       // Driven, m
    std::set<std::string> warnings_;
    FILE *trace_ = nullptr;
};

} // namespace fire_sim
