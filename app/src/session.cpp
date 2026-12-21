#include "session.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <random>

namespace fire_sim::app {
namespace {
constexpr std::size_t kMaxSamples = 30000; // 5 minutes of 10 ms samples
constexpr std::size_t kMaxEvents = 1000;
constexpr std::size_t kMaxTrail = 6000;
constexpr double kTrailStep = 0.005; // m

void extend(std::deque<link::Pose> &trail, const link::Pose &pose) {
    if (!trail.empty() && std::hypot(pose.x - trail.back().x, pose.y - trail.back().y) < kTrailStep) {
        return;
    }

    trail.push_back(pose);
    if (trail.size() > kMaxTrail) {
        trail.pop_front();
    }
}
} // namespace

void Series::add(double t, double v) {
    if (time.size() >= kMaxSamples) {
        const auto half = static_cast<std::ptrdiff_t>(kMaxSamples / 2);
        time.erase(time.begin(), time.begin() + half);
        value.erase(value.begin(), value.begin() + half);
    }

    time.push_back(t);
    value.push_back(v);
}

Session::Session(std::vector<std::string> command) : command_(std::move(command)) {
    start();
}

void Session::start() {
    std::random_device random;
    token_ = std::uint64_t(random()) << 32 | random();

    std::vector<std::string> command = command_;
    command.insert(command.end(), {"--viewer", std::to_string(listener_.port()), "--token", std::to_string(token_)});
    child_ = std::make_unique<Child>(command);
}

void Session::restart() {
    connection_.reset();
    child_.reset();
    forget();
    start();
}

void Session::stop(const std::string &why) {
    connection_.reset();
    child_.reset();
    ended = why;
}

void Session::forget() {
    now = {};
    lcd = {};
    screen = {};
    shows_screen = false;
    controller_lines = {};
    rumble.clear();
    rumble_time = 0;
    events.clear();
    trail.clear();
    code_trail.clear();
    forward = yaw_rate = battery = current = position_error = heading_error = {};
    plots.clear();
    ended.clear();
    greeted_ = false;
    controller_ = {};
    run_.steps = 0;
}

void Session::poll() {
    if (!connected() && ended.empty()) {
        const std::intptr_t handle = listener_.accept();
        if (handle != -1) {
            connection_ = std::make_unique<link::Connection>(handle);
            greeted_ = false;
        }
    }

    if (connection_) {
        for (link::Message message; connection_->receive(message);) {
            take(message);
        }
        connection_->flush();
    }

    if (ended.empty() && !child_->running()) {
        ended = greeted_ ? "The program ended by itself" : "The program stopped before it connected";
    }
}

void Session::take(const link::Message &message) {
    // Anything on this computer can connect, but only our program knows the token
    if (!greeted_) {
        link::Hello hello;
        if (message.kind != link::Kind::Hello || !message.read(hello) || hello.token != token_ ||
            hello.version != link::kVersion) {
            connection_ = std::make_unique<link::Connection>();
            return;
        }

        greeted_ = true;
        connection_->send(link::Kind::Run, run_);
        return;
    }

    std::uint32_t number = 0;
    switch (message.kind) {
    case link::Kind::State: {
        link::State state;
        if (message.read(state)) {
            takeState(state);
        }
        break;
    }
    case link::Kind::Lcd:
        if (message.read(number) && number < lcd.size()) {
            lcd[number] = message.text<std::uint32_t>();
            shows_screen = false;
        }
        break;
    case link::Kind::Screen: {
        link::ScreenLine line;
        if (message.read(line) && line.line < screen.size()) {
            screen[line.line] = {message.text<link::ScreenLine>(), line.large != 0};
            shows_screen = true;
        }
        break;
    }
    case link::Kind::ControllerText:
        if (!message.read(number)) {
            break;
        }

        if (number < controller_lines.size()) {
            controller_lines[number] = message.text<std::uint32_t>();
        } else if (number == controller_lines.size()) {
            rumble = message.text<std::uint32_t>();
            rumble_time = double(now.ms) / 1000;
        }
        break;
    case link::Kind::Event: {
        std::uint64_t ms = 0;
        if (message.read(ms)) {
            events.push_back({double(ms) / 1000, message.text<std::uint64_t>()});
        }
        if (events.size() > kMaxEvents) {
            events.pop_front();
        }
        break;
    }
    case link::Kind::Plot: {
        link::PlotValue plot;
        if (message.read(plot)) {
            plots[message.text<link::PlotValue>()].add(double(plot.ms) / 1000, plot.value);
        }
        break;
    }
    case link::Kind::Finished:
        ended = message.text<std::uint32_t>();
        break;
    default:
        break;
    }
}

void Session::takeState(const link::State &state) {
    now = state;
    const double t = double(state.ms) / 1000;

    double amps = 0;
    for (const link::Motor &motor : state.motors) {
        amps += std::abs(motor.current) / 1000.0;
    }

    forward.add(t, state.forward);
    yaw_rate.add(t, state.yaw_rate);
    battery.add(t, state.battery);
    current.add(t, amps);
    extend(trail, state.pose);

    if (state.has_code_pose) {
        const double turn = std::remainder(state.code_pose.yaw - state.pose.yaw, 2 * std::numbers::pi);
        position_error.add(t, std::hypot(state.code_pose.x - state.pose.x, state.code_pose.y - state.pose.y));
        heading_error.add(t, turn * 180 / std::numbers::pi);
        extend(code_trail, state.code_pose);
    }
}

void Session::control(const link::Controller &controller) {
    if (!connected() || !greeted_ ||
        (controller.analog == controller_.analog && controller.buttons == controller_.buttons)) {
        return;
    }

    controller_ = controller;
    connection_->send(link::Kind::Controller, controller);
    connection_->flush();
}

void Session::run(double speed, bool paused) {
    run_ = {speed, paused ? 1u : 0u, 0};

    if (connected() && greeted_) {
        connection_->send(link::Kind::Run, run_);
        connection_->flush();
    }
}

void Session::step(std::uint32_t ms) {
    if (connected() && greeted_ && paused()) {
        connection_->send(link::Kind::Run, link::Run{run_.speed, 1, ms});
        connection_->flush();
    }
}

void Session::place(const link::Pose &pose) {
    if (connected() && greeted_) {
        connection_->send(link::Kind::Place, pose);
        connection_->flush();
        trail.clear();
    }
}

void Session::pressLcd(std::uint8_t buttons) {
    if (connected() && greeted_) {
        connection_->send(link::Kind::LcdButtons, buttons);
        connection_->flush();
    }
}

void Session::setMode(link::Mode mode) {
    if (connected() && greeted_) {
        connection_->send(link::Kind::SetMode, mode);
        connection_->flush();
    }
}

} // namespace fire_sim::app
