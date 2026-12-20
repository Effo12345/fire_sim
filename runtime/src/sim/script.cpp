#include "sim/script.hpp"

#include <algorithm>
#include <iterator>
#include <sstream>

namespace fire_sim {
namespace {
constexpr const char *kControls[] = {"left_x", "left_y", "right_x", "right_y", "l1", "l2", "r1", "r2",   "up",
                                     "down",   "left",   "right",   "x",       "b",  "y",  "a",  "power"};
static_assert(std::size(kControls) == kAnalogCount + kButtonCount);
} // namespace

std::string Script::parse(const std::string &text) {
    events_.clear();
    next_ = 0;

    std::istringstream lines(text);
    std::string line;

    for (int number = 1; std::getline(lines, line); ++number) {
        line = line.substr(0, line.find('#'));
        std::istringstream fields(line);
        std::int64_t ms = 0;
        std::string control, extra;
        int value = 0;

        if (line.find_first_not_of(" \t\r") == std::string::npos) {
            continue;
        }

        const std::string where = "line " + std::to_string(number) + ": ";
        if (!(fields >> ms >> control >> value) || (fields >> extra) || ms < 0) {
            return where + "expected a time in ms, a control and a value";
        }

        const auto it = std::find(std::begin(kControls), std::end(kControls), control);
        if (it == std::end(kControls)) {
            return where + "unknown control \"" + control + "\"";
        }

        const auto index = static_cast<std::size_t>(it - std::begin(kControls));
        const int low = index < kAnalogCount ? -127 : 0;
        const int high = index < kAnalogCount ? 127 : 1;
        if (value < low || value > high) {
            return where + control + " must be from " + std::to_string(low) + " to " + std::to_string(high);
        }

        events_.push_back({static_cast<std::uint64_t>(ms), index, value});
    }

    std::stable_sort(events_.begin(), events_.end(), [](const Event &a, const Event &b) { return a.ms < b.ms; });

    return "";
}

void Script::advance(std::uint64_t ms, ControllerState &state) {
    for (; next_ < events_.size() && events_[next_].ms <= ms; ++next_) {
        const Event &event = events_[next_];

        if (event.control < kAnalogCount) {
            state.analog[event.control] = static_cast<std::int8_t>(event.value);
        } else {
            state.buttons[event.control - kAnalogCount] = event.value != 0;
        }
    }
}

} // namespace fire_sim
