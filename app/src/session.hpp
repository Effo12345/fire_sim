#pragma once
// The viewer's side of a running robot program: starts it, follows it and steers it. No window needed.
#include "process.hpp"
#include "sim/link.hpp"

#include <array>
#include <deque>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace fire_sim::app {

// Values over time, forgetting the oldest
struct Series {
    std::vector<double> time, value; // s

    void add(double t, double v);
};

struct ScreenLine {
    std::string text;
    bool large = false;
};

struct EventLine {
    double time = 0; // s
    std::string text;
};

class Session {
  public:
    // The program and its options. Throws std::runtime_error if it can't start
    explicit Session(std::vector<std::string> command);

    void restart(); // A new process, so globals start over too
    void stop(const std::string &why);
    void poll();    // Takes in what the program sent. Call often

    //=== Steering ===//
    void control(const link::Controller &controller); // Sends changes only
    void run(double speed, bool paused);
    void step(std::uint32_t ms); // While paused
    void place(const link::Pose &pose);
    void pressLcd(std::uint8_t buttons);
    void setMode(link::Mode mode);

    //=== What the program said ===//
    bool connected() const {
        return connection_ && connection_->open();
    }
    bool paused() const {
        return run_.paused != 0;
    }
    double speed() const {
        return run_.speed;
    }

    link::State now;
    std::array<std::string, 8> lcd;
    std::array<ScreenLine, link::kScreenLines> screen;
    bool shows_screen = false; // The brain screen shows what was written last: LLEMU or pros::screen
    std::array<std::string, 3> controller_lines;
    std::string rumble;     // Its last pattern
    double rumble_time = 0; // s
    std::deque<EventLine> events;
    std::deque<link::Pose> trail, code_trail;
    Series forward, yaw_rate, battery, current, position_error, heading_error; // SI, with the heading in degrees
    std::map<std::string, Series> plots;
    std::string ended; // Why the program stopped, empty while it runs

  private:
    void start();
    void forget();
    void take(const link::Message &message);
    void takeState(const link::State &state);

    std::vector<std::string> command_;
    link::Listener listener_;
    std::uint64_t token_ = 0;
    std::unique_ptr<Child> child_;
    std::unique_ptr<link::Connection> connection_;
    bool greeted_ = false;
    link::Controller controller_;
    link::Run run_;
};

} // namespace fire_sim::app
