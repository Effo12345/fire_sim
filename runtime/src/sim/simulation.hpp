#pragma once
// The robot and the match, advanced one tick at a time by the scheduler.
#include "fire/config.hpp"
#include "fire/plant.hpp"
#include "fire/world.hpp"
#include "sim/link.hpp"
#include "sim/motor.hpp"
#include "sim/script.hpp"
#include "sim/sensors.hpp"

#include <array>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <optional>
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
    std::string sim;              // Path of sim.toml, empty for the defaults
    std::string mode = "driver";  // driver, auton, match
    double time = 0;              // s of driver control or autonomous. 0 for the mode's own length
    std::string input;            // Controller script
    std::string out;              // Folder for trace.csv and result.json
    std::string sd = "sdcard";    // Folder standing in for /usd
    double initialize_limit = 30; // s of virtual time
    int viewer = 0;               // Port the viewer listens on, 0 to run without one
    std::uint64_t token = 0;      // For the viewer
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
    // unless sim.toml says they are missing, which returns null
    Motor *motor(int port);

    void commanded(int port); // Checks a motor's setup once, on its first command

    // Null if the robot description has none there
    Inertial *imu(int port);
    Encoder *rotation(int port);
    DistanceSensor *distance(int port);
    GpsSensor *gps(int port);
    Encoder *adiEncoder(int expander, int top); // Smart port, 0 for the brain, and the upper port from 0

    ControllerState controller;
    bool button(std::size_t index) const; // From the controller, or held by the code through fire_sim.hpp

    const fire::Plant &plant() const {
        return plant_;
    }

    //=== Match ===//
    std::uint8_t status() const;
    void initialized(); // initialize() returned, so the match clock starts

    //=== Time ===//
    void tick(std::uint64_t ms);
    std::uint64_t now() const {
        return ms_;
    }

    //=== Viewer ===//
    // Runs at the viewer's speed and until it closes
    bool live() const {
        return link_ != nullptr;
    }
    std::uint8_t lcdButtons() const {
        return lcd_buttons_;
    }

    //=== Operator, through fire_sim.hpp ===//
    void hold(std::size_t button, bool down);
    void press(std::size_t button, std::uint32_t ms);
    void push(const fire::Pose &target); // Contract frame
    void pushBy(double forward, double left, double turn);
    bool pushing() const {
        return push_.has_value();
    }

    //=== Brain screen and controller display ===//
    void screenPrint(int line, bool large, const std::string &text);
    void screenErase();
    std::string screenText() const;
    std::uint32_t screenRevision() const {
        return screen_revision_;
    }
    void controllerText(int line, const std::string &text); // Line 3 is the rumble pattern

    //=== Output ===//
    void lcd(int line, const std::string &text);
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

    // A hand pushing the robot along a smooth path to a pose, through the plant
    struct Push {
        fire::Pose from, to;
        std::uint64_t start = 0;   // ms
        double duration = 0;       // s
        double integral[3] = {};   // Of the error, to beat friction
        std::uint32_t settled = 0; // ms spent at the target
    };

    struct ScreenLine {
        std::string text;
        bool large = false;

        bool operator==(const ScreenLine &) const = default;
    };

    explicit Simulation(const Options &options, const fire::config::Robot &setup, const fire::config::Sim &sim);

    void followViewer();
    void takeMessages();
    void sendState();
    void place(const fire::Pose &pose);
    void pace();
    void stepMotors(double dt);
    void stepSensors(const fire::PlantState &before, double dt);
    Encoder *trackingEncoder(const fire::TrackingWheel &wheel);
    void checkFighting(const std::array<fire::MotorInput, fire::kMaxDriveMotors> &inputs);
    void sample(std::uint64_t ms);
    void startPush(const fire::Pose &to);
    fire::Wrench pushWrench();
    void showScreen();

    Options options_;
    fire::config::Robot setup_;
    fire::config::Sim sim_;
    MotorTuning tuning_;
    fire::Plant plant_;
    fire::World world_;
    std::array<Slot, kPortCount + 1> motors_; // By port
    std::array<std::optional<Inertial>, kPortCount + 1> imus_;     // By port
    std::array<std::optional<Encoder>, kPortCount + 1> rotations_; // By port
    std::array<std::optional<DistanceSensor>, kPortCount + 1> distances_; // By port
    std::array<std::optional<GpsSensor>, kPortCount + 1> gps_; // By port
    std::array<std::array<std::optional<Encoder>, 8>, kPortCount + 1> adi_encoders_; // By expander and upper port
    Script script_;

    std::vector<Phase> phases_;
    std::size_t phase_ = 0;
    bool initialized_ = false;
    std::uint64_t ms_ = 0;
    std::uint64_t match_start_ = 0;
    std::uint64_t phase_start_ = 0;

    std::unique_ptr<link::Connection> link_;
    link::Run run_;
    std::uint8_t lcd_buttons_ = 0;
    std::optional<fire::Pose> code_pose_;
    std::chrono::steady_clock::time_point pace_start_;
    std::uint64_t pace_ms_ = 0;

    // What the plant forgets when the viewer picks the robot up
    std::array<double, fire::kGroups> shaft_before_{}; // rad
    double turned_by_hand_ = 0;                        // rad

    std::array<bool, kButtonCount> held_{};                   // By the code
    std::array<std::uint64_t, kButtonCount> pressed_until_{}; // ms
    std::optional<Push> push_;

    std::array<ScreenLine, link::kScreenLines> screen_, screen_shown_;
    std::uint32_t screen_revision_ = 0;

    std::array<int, fire::kGroups> fighting_{}; // ms
    double distance_ = 0;                       // Driven, m
    std::set<std::string> warnings_;
    FILE *trace_ = nullptr;
};

} // namespace fire_sim
