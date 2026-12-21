#pragma once
// Messages between the viewer and the robot program, over a loopback connection. Both sides are built from the same
// source on the same computer, so a message is its struct's bytes after an 8 byte header.
#include <array>
#include <cstdint>
#include <cstring>
#include <string>
#include <type_traits>

namespace fire_sim::link {

inline constexpr std::uint32_t kVersion = 2;
inline constexpr std::size_t kPorts = 22; // By port, 0 unused
inline constexpr std::size_t kScreenLines = 12; // Of text on the brain's 240 px tall screen, 20 px each

enum class Kind : std::uint32_t {
    // From the program
    Hello,
    State, // Every 10 ms of simulated time
    Lcd,   // Line, then its text
    Event, // Time, then the text
    Plot,
    Finished, // Exit code, then the reason
    Screen,         // ScreenLine, then its text
    ControllerText, // Line, then its text. Line 3 is the rumble pattern

    // From the viewer
    Controller,
    Run,
    Place,
    LcdButtons, // pros::lcd::read_buttons() bits
    SetMode
};

enum class Mode : std::uint32_t { Driver, Autonomous, Match, Disabled };

struct Hello {
    std::uint32_t version = kVersion;
    std::uint32_t unused = 0;
    std::uint64_t token = 0; // Shows that the viewer started this program
};

struct Motor {
    std::int32_t used = 0;
    std::int32_t voltage = 0; // mV
    std::int32_t current = 0; // mA
    float temperature = 0;    // C
    double velocity = 0;      // rpm, as the code reads it
    double position = 0;
};

struct Pose {
    double x = 0, y = 0, yaw = 0; // m, rad
};

struct State {
    std::uint64_t ms = 0;
    Pose pose, code_pose; // True, and as the code reported it
    double forward = 0;   // m/s
    double yaw_rate = 0;  // rad/s
    double battery = 0;   // V
    double phase_time = 0, phase_length = 0; // s. No length means until told otherwise
    std::uint32_t status = 0;                // competition_status bits
    std::uint32_t initialized = 0;
    std::uint32_t has_code_pose = 0;
    std::uint32_t unused = 0;
    std::array<std::int32_t, kPorts> distance{}; // mm, -1 without a ready sensor
    std::array<Motor, kPorts> motors{};
};

struct ScreenLine {
    std::uint32_t line = 0;
    std::uint32_t large = 0;
};

struct Controller {
    std::array<std::int8_t, 4> analog{};
    std::array<std::uint8_t, 13> buttons{};
};

struct Run {
    double speed = 1; // Of real time
    std::uint32_t paused = 0;
    std::uint32_t steps = 0; // ms to run while paused
};

struct PlotValue {
    std::uint64_t ms = 0;
    double value = 0; // The name follows
};

struct Message {
    Kind kind = Kind::Hello;
    std::string bytes;

    // The struct at the start, or false if the message is too short for it
    template <class Value> bool read(Value &value) const {
        static_assert(std::is_trivially_copyable_v<Value>);
        if (bytes.size() < sizeof value) {
            return false;
        }

        std::memcpy(&value, bytes.data(), sizeof value);

        return true;
    }

    // What follows it
    template <class Value> std::string text() const {
        return bytes.size() > sizeof(Value) ? bytes.substr(sizeof(Value)) : "";
    }
};

// One end of a connection. Nothing here waits
class Connection {
  public:
    Connection() = default;
    explicit Connection(std::intptr_t handle);
    ~Connection();
    Connection(const Connection &) = delete;
    Connection &operator=(const Connection &) = delete;

    // On this computer only. Check open() afterwards
    static std::intptr_t connect(std::uint16_t port);

    bool open() const {
        return handle_ != -1;
    }

    template <class Value> void send(Kind kind, const Value &value, const std::string &text = "") {
        static_assert(std::is_trivially_copyable_v<Value>);
        std::string bytes(sizeof value, '\0');
        std::memcpy(bytes.data(), &value, sizeof value);
        queue(kind, bytes + text);
    }

    void flush(); // Sends what fits
    std::size_t waiting() const {
        return out_.size();
    }

    bool receive(Message &message); // False when there is none

  private:
    void queue(Kind kind, const std::string &bytes);
    void close();

    std::intptr_t handle_ = -1;
    std::string in_, out_;
};

class Listener {
  public:
    Listener(); // On a free port of the loopback interface. Throws std::runtime_error
    ~Listener();
    Listener(const Listener &) = delete;
    Listener &operator=(const Listener &) = delete;

    std::uint16_t port() const {
        return port_;
    }
    std::intptr_t accept(); // -1 if nobody is there

  private:
    std::intptr_t handle_ = -1;
    std::uint16_t port_ = 0;
};

} // namespace fire_sim::link
