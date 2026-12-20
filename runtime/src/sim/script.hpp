#pragma once
// Scripted controller input for headless runs. One event per line:
//
//     # ms after initialize() returns, control, value
//     500  left_y  127
//     900  r1      1
//
// Controls: left_x, left_y, right_x, right_y (-127 to 127), and l1, l2, r1, r2, up, down, left, right, x, b, y, a,
// power (0 or 1). A value holds until the next event for that control.
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace fire_sim {

inline constexpr std::size_t kAnalogCount = 4;
inline constexpr std::size_t kButtonCount = 13;

struct ControllerState {
    std::array<std::int8_t, kAnalogCount> analog{}; // controller_analog_e_t order
    std::array<bool, kButtonCount> buttons{};       // controller_digital_e_t order, from L1
};

class Script {
  public:
    // Returns an empty string, or what is wrong and on which line
    std::string parse(const std::string &text);

    // Applies every event up to this time
    void advance(std::uint64_t ms, ControllerState &state);

  private:
    struct Event {
        std::uint64_t ms = 0;
        std::size_t control = 0; // Analog first, then buttons
        int value = 0;
    };

    std::vector<Event> events_;
    std::size_t next_ = 0;
};

} // namespace fire_sim
