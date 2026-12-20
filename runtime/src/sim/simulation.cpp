#include "sim/simulation.hpp"

#include "kernel/scheduler.hpp"
#include "sim/host_file.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iostream>

#ifdef _WIN32
#include <windows.h>

#include <shellapi.h>
#elif defined(__APPLE__)
#include <crt_externs.h>
#endif

namespace fire_sim {
namespace {
constexpr double kTickSeconds = 0.001;
constexpr int kTelemetryPeriod = 10; // ms. VEX runs the motor firmware loop at 10 ms
constexpr int kTracePeriod = 10;     // ms

// Motors on one side pushing against each other for this long isn't a passing transient
constexpr double kFightingVoltage = 1.0; // V
constexpr int kFightingTime = 50;        // ms

// v5_device_e_t
constexpr std::uint8_t kMotorType = 2;
constexpr std::uint8_t kImuType = 6;
constexpr std::uint8_t kDistanceType = 7;

// argv, without waiting for main
std::vector<std::string> programArguments() {
    std::vector<std::string> arguments;

#ifdef _WIN32
    int count = 0;
    wchar_t **wide = CommandLineToArgvW(GetCommandLineW(), &count);

    for (int i = 0; i < count; ++i) {
        const int size = WideCharToMultiByte(CP_UTF8, 0, wide[i], -1, nullptr, 0, nullptr, nullptr);
        std::string text(static_cast<std::size_t>(size), '\0');
        WideCharToMultiByte(CP_UTF8, 0, wide[i], -1, text.data(), size, nullptr, nullptr);
        text.pop_back();
        arguments.push_back(text);
    }

    LocalFree(wide);
#elif defined(__APPLE__)
    arguments.assign(*_NSGetArgv(), *_NSGetArgv() + *_NSGetArgc());
#else
    std::string text;
    readHostFile("/proc/self/cmdline", text);

    for (std::size_t start = 0; start < text.size();) {
        const std::size_t end = std::min(text.find('\0', start), text.size());
        arguments.push_back(text.substr(start, end - start));
        start = end + 1;
    }
#endif

    return arguments;
}

[[noreturn]] void reject(const std::string &message) {
    std::fprintf(stderr, "fire_sim: %s\n", message.c_str());
    std::fflush(stderr);
    std::_Exit(static_cast<int>(Exit::BadArguments));
}

double number(const std::string &name, const std::string &text) {
    char *end = nullptr;
    const double value = std::strtod(text.c_str(), &end);

    if (text.empty() || *end != '\0' || !(value > 0) || !std::isfinite(value)) {
        reject(name + " needs a number above zero, not \"" + text + "\"");
    }

    return value;
}

Options parseOptions() {
    const std::vector<std::string> arguments = programArguments();
    Options options;

    for (std::size_t i = 1; i < arguments.size(); i += 2) {
        const std::string &name = arguments[i];
        if (i + 1 >= arguments.size()) {
            reject(name + " needs a value");
        }

        const std::string &value = arguments[i + 1];
        if (name == "--robot") {
            options.robot = value;
        } else if (name == "--sim") {
            options.sim = value;
        } else if (name == "--mode") {
            options.mode = value;
        } else if (name == "--time") {
            options.time = number(name, value);
        } else if (name == "--input") {
            options.input = value;
        } else if (name == "--out") {
            options.out = value;
        } else if (name == "--sd") {
            options.sd = value;
        } else if (name == "--watchdog") {
            Scheduler::get().settings.watchdog = number(name, value);
        } else {
            reject("unknown option " + name);
        }
    }

    return options;
}

std::vector<Phase> phasesFor(const Options &options, const fire::config::Sim &sim) {
    const auto ms = [&](double standard) {
        return static_cast<std::uint32_t>(std::lround((options.time > 0 ? options.time : standard) * 1000));
    };

    if (options.mode == "driver") {
        return {{0, ms(10)}};
    }

    if (options.mode == "auton") {
        return {{kConnected | kDisabled, 500}, {kConnected | kAutonomous, ms(sim.autonomous_time)}};
    }

    if (options.mode == "match") {
        return {{kConnected | kDisabled, 1000},
                {kConnected | kAutonomous, static_cast<std::uint32_t>(std::lround(sim.autonomous_time * 1000))},
                {kConnected | kDisabled, 1000},
                {kConnected, ms(sim.driver_time)}};
    }

    reject("--mode must be driver, auton or match, not \"" + options.mode + "\"");
}

std::string jsonText(const std::string &text) {
    std::string out = "\"";

    for (const char c : text) {
        if (c == '"' || c == '\\') {
            out += '\\';
            out += c;
        } else if (c < ' ') {
            out += ' ';
        } else {
            out += c;
        }
    }

    return out + "\"";
}
} // namespace

//================================== Setup ==================================//

Simulation &Simulation::get() {
    static Simulation *simulation = [] {
        const Options options = parseOptions();
        if (options.robot.empty()) {
            reject("--robot needs a robot.toml");
        }

        std::string text;
        if (!readHostFile(options.robot, text)) {
            reject("can't read " + options.robot);
        }

        std::string run = "schema_version = 1";
        if (!options.sim.empty() && !readHostFile(options.sim, run)) {
            reject("can't read " + options.sim);
        }

        try {
            return new Simulation(options, fire::config::parseRobot(text, options.robot),
                                  fire::config::parseSim(run, options.sim));
        } catch (const fire::config::Error &error) {
            reject(error.what());
        }
    }();

    return *simulation;
}

Simulation::Simulation(const Options &options, const fire::config::Robot &setup, const fire::config::Sim &sim)
    : options_(options), setup_(setup), sim_(sim), plant_(setup.config), phases_(phasesFor(options, sim)) {
    tuning_.start = sim.motor_temperature;
    plant_.setBatteryVoltage(sim.battery_voltage);
    plant_.reset({sim.start_x, sim.start_y, sim.start_heading});
    if (sim.walls) {
        world_ = fire::World(fire::perimeter(sim.size_x, sim.size_y));
    }

    for (std::size_t i = 0; i < setup_.config.motor_count; ++i) {
        const fire::DriveMotor &drive = setup_.config.motors[i];
        Slot &slot = motors_[static_cast<std::size_t>(std::abs(drive.port))];
        slot.motor = std::make_unique<Motor>(drive.cartridge, true, tuning_, setup_.config);
        slot.drive_index = static_cast<int>(i);
    }

    for (const fire::config::FreeMotor &free : setup_.free_motors) {
        motors_[static_cast<std::size_t>(std::abs(free.port))].motor =
            std::make_unique<Motor>(free.cartridge, true, tuning_, setup_.config);
    }

    const fire::RobotConfig &c = setup_.config;
    for (std::size_t i = 0; i < c.imu_count; ++i) {
        imus_[c.imus[i].port].emplace(c.imus[i], c.parameters.gyro_scale.value, sim_);
    }

    for (std::size_t i = 0; i < c.distance_count; ++i) {
        distances_[c.distances[i].port].emplace(c.distances[i], sim_);
    }

    for (std::size_t i = 0; i < c.tracking_count; ++i) {
        const fire::TrackingWheel &wheel = c.tracking[i];
        const auto port = static_cast<std::size_t>(std::abs(wheel.port));

        if (wheel.sensor == fire::TrackingSensor::Rotation) {
            rotations_[port].emplace();
        } else if (wheel.sensor == fire::TrackingSensor::AdiEncoder) {
            adi_encoders_[port][static_cast<std::size_t>(wheel.adi_top - 'A')].emplace();
        }
    }

    for (const fire::config::Device &device : setup_.devices) {
        if (device.type == fire::config::DeviceType::Rotation) {
            rotations_[device.port].emplace();
        } else if (device.type == fire::config::DeviceType::Gps) {
            gps_[device.port].emplace(device, sim_);
        }
    }

    if (!options_.input.empty()) {
        std::string text;
        if (!readHostFile(options_.input, text)) {
            reject("can't read " + options_.input);
        }

        const std::string error = script_.parse(text);
        if (!error.empty()) {
            reject(options_.input + ", " + error);
        }
    }

    if (!options_.out.empty()) {
        std::error_code ignored;
        std::filesystem::create_directories(options_.out, ignored);

        trace_ = openHostFile(options_.out + "/trace.csv", "w");
        if (!trace_) {
            reject("can't write to " + options_.out);
        }

        std::fprintf(trace_,
                     "# fire_sim trace, robot %s, mode %s. SI units, x forward, yaw counterclockwise\n"
                     "# state,ms,x,y,yaw,v,yaw_rate,left_speed,right_speed,battery\n"
                     "# motor,ms,port,commanded_mV,position,rpm,mA\n"
                     "# pose,ms,x,y,yaw\n# plot,ms,name,value\n# event,ms,text\n",
                     setup_.name.c_str(), options_.mode.c_str());
    }

    for (const std::string &warning : setup_.warnings) {
        warnOnce(warning);
    }
}

//================================= Devices =================================//

std::uint8_t Simulation::pluggedType(int port) const {
    if (motors_[static_cast<std::size_t>(port)].motor) {
        return kMotorType;
    }

    const fire::RobotConfig &c = setup_.config;
    const auto here = [&](const auto &device) { return std::abs(int(device.port)) == port; };

    if (std::any_of(c.imus.begin(), c.imus.begin() + c.imu_count, here)) {
        return kImuType;
    }

    if (std::any_of(c.distances.begin(), c.distances.begin() + c.distance_count, here)) {
        return kDistanceType;
    }

    if (std::any_of(c.tracking.begin(), c.tracking.begin() + c.tracking_count, [&](const fire::TrackingWheel &wheel) {
            return wheel.sensor == fire::TrackingSensor::Rotation && here(wheel);
        })) {
        return static_cast<std::uint8_t>(fire::config::DeviceType::Rotation);
    }

    const auto it = std::find_if(setup_.devices.begin(), setup_.devices.end(), here);

    return it == setup_.devices.end() ? 0 : static_cast<std::uint8_t>(it->type);
}

Motor *Simulation::motor(int port) {
    Slot &slot = motors_[static_cast<std::size_t>(port)];

    if (!slot.motor && pluggedType(port) == 0 && sim_.unlisted_motors_spin) {
        slot.motor = std::make_unique<Motor>(18.0f, false, tuning_, setup_.config);
        warnOnce("the code uses a motor on port " + std::to_string(port) +
                 ", which isn't in the robot description. It spins freely");
    }

    return slot.motor.get();
}

void Simulation::commanded(int port) {
    Slot &slot = motors_[static_cast<std::size_t>(port)];
    if (slot.checked) {
        return;
    }

    slot.checked = true;

    constexpr const char *kNames[] = {"red", "green", "blue"};
    const float cartridge = slot.motor->cartridge();
    const int actual = cartridge > 30 ? 0 : (cartridge > 10 ? 1 : 2);
    const int code = slot.motor->gearset();

    if (code != actual) {
        warnOnce("the motor on port " + std::to_string(port) + " has a " + kNames[actual] +
                 " cartridge, but the code treats it as " + kNames[std::clamp(code, 0, 2)] +
                 ", so its rpm and position readings are scaled wrong");
    }
}

Inertial *Simulation::imu(int port) {
    auto &slot = imus_[static_cast<std::size_t>(port)];

    return slot ? &*slot : nullptr;
}

Encoder *Simulation::rotation(int port) {
    auto &slot = rotations_[static_cast<std::size_t>(port)];

    return slot ? &*slot : nullptr;
}

DistanceSensor *Simulation::distance(int port) {
    auto &slot = distances_[static_cast<std::size_t>(port)];

    return slot ? &*slot : nullptr;
}

GpsSensor *Simulation::gps(int port) {
    auto &slot = gps_[static_cast<std::size_t>(port)];

    return slot ? &*slot : nullptr;
}

Encoder *Simulation::adiEncoder(int expander, int top) {
    if (expander < 0 || expander > kPortCount || top < 0 || top >= 8) {
        return nullptr;
    }

    auto &slot = adi_encoders_[static_cast<std::size_t>(expander)][static_cast<std::size_t>(top)];

    return slot ? &*slot : nullptr;
}

Encoder *Simulation::trackingEncoder(const fire::TrackingWheel &wheel) {
    switch (wheel.sensor) {
    case fire::TrackingSensor::Rotation:
        return rotation(std::abs(wheel.port));
    case fire::TrackingSensor::AdiEncoder:
        return adiEncoder(wheel.port, wheel.adi_top - 'A');
    case fire::TrackingSensor::Motor:
        break;
    }

    return nullptr;
}

//================================== Match ==================================//

std::uint8_t Simulation::status() const {
    return phases_[phase_].status;
}

void Simulation::initialized() {
    initialized_ = true;
    match_start_ = ms_;
    phase_start_ = ms_;
    event("initialize returned");
}

//=================================== Time ==================================//

void Simulation::tick(std::uint64_t ms) {
    ms_ = ms;

    if (initialized_) {
        script_.advance(ms_ - match_start_, controller);

        if (ms_ - phase_start_ >= phases_[phase_].length) {
            if (phase_ + 1 == phases_.size()) {
                sample(ms_);
                finish(Exit::Success, "finished");
            }

            ++phase_;
            phase_start_ = ms_;
            event("competition status " + std::to_string(status()));
        }
    } else if (static_cast<double>(ms_) >= options_.initialize_limit * 1000) {
        finish(Exit::InitializeTimeout,
               "initialize() didn't return within " + std::to_string(std::lround(options_.initialize_limit)) + " s");
    }

    const fire::PlantState before = plant_.state();
    stepMotors(kTickSeconds);
    stepSensors(before, kTickSeconds);

    if (ms_ % kTelemetryPeriod == 0) {
        for (Slot &slot : motors_) {
            if (slot.motor) {
                slot.motor->publish(static_cast<std::uint32_t>(ms_));
            }
        }

        for (auto &imu : imus_) {
            if (imu) {
                imu->publish(ms_);
            }
        }

        for (auto &encoder : rotations_) {
            if (encoder) {
                encoder->publish();
            }
        }

        for (auto &ports : adi_encoders_) {
            for (auto &encoder : ports) {
                if (encoder) {
                    encoder->publish();
                }
            }
        }
    }

    if (ms_ % kTracePeriod == 0) {
        sample(ms_);
    }
}

void Simulation::stepMotors(double dt) {
    std::array<fire::MotorInput, fire::kMaxDriveMotors> inputs{};
    const bool disabled = (status() & kDisabled) != 0;

    for (Slot &slot : motors_) {
        if (!slot.motor) {
            continue;
        }

        // The brain cuts motor power while disabled, whatever the code asks
        fire::MotorInput input = slot.motor->control(dt);
        if (disabled) {
            input.mode = fire::MotorInput::Mode::Coast;
        }

        if (slot.drive_index < 0) {
            slot.motor->spinFree(input, dt);
            continue;
        }

        const auto i = static_cast<std::size_t>(slot.drive_index);
        input.voltage *= setup_.config.motors[i].port < 0 ? -1 : 1;
        inputs[i] = input;
    }

    checkFighting(inputs);
    plant_.step({inputs.data(), setup_.config.motor_count}, {}, dt);
    world_.collide(plant_, setup_.config, dt);
    distance_ += std::abs(plant_.state().vx) * dt;

    for (Slot &slot : motors_) {
        if (!slot.motor || slot.drive_index < 0) {
            continue;
        }

        const auto i = static_cast<std::size_t>(slot.drive_index);
        const fire::DriveMotor &drive = setup_.config.motors[i];
        const double sign = drive.port < 0 ? -1 : 1;
        const auto &state = plant_.state();
        const auto &output = plant_.output();

        slot.motor->sense(sign * state.angle[drive.group] * drive.ratio,
                          sign * state.speed[drive.group] * drive.ratio, sign * output.motor_current[i],
                          sign * output.motor_torque[i], dt);
    }
}

void Simulation::stepSensors(const fire::PlantState &before, double dt) {
    const fire::PlantState &after = plant_.state();
    const fire::RobotConfig &c = setup_.config;

    for (auto &imu : imus_) {
        if (imu) {
            imu->sense(after, after.pose.yaw - before.pose.yaw);
        }
    }

    for (auto &sensor : distances_) {
        if (sensor) {
            sensor->sense(world_, after.pose, static_cast<double>(ms_) * dt);
        }
    }

    for (auto &sensor : gps_) {
        if (sensor) {
            sensor->sense(after, static_cast<double>(ms_) * dt);
        }
    }

    // A tracking wheel rolls with the floor under it and never slips along its own direction
    for (std::size_t i = 0; i < c.tracking_count; ++i) {
        const fire::TrackingWheel &wheel = c.tracking[i];
        Encoder *encoder = trackingEncoder(wheel);
        if (!encoder) {
            continue;
        }

        const double along = std::cos(wheel.direction), across = std::sin(wheel.direction);
        const auto speed = [&](const fire::PlantState &s) { return s.vx * along + s.vy * across + s.w * wheel.offset.value; };

        const bool backward = wheel.sensor == fire::TrackingSensor::Rotation ? wheel.port < 0 : wheel.reversed;
        const double turns = (backward ? -1 : 1) * wheel.ratio * 2 / wheel.diameter.value;
        encoder->turn(turns * (speed(before) + speed(after)) / 2 * dt, turns * speed(after));
    }

    for (const fire::config::Device &device : setup_.devices) {
        if (device.type == fire::config::DeviceType::Rotation) {
            rotation(device.port)->turn(device.ratio * (after.angle[device.group] - before.angle[device.group]),
                                        device.ratio * after.speed[device.group]);
        }
    }
}

void Simulation::checkFighting(const std::array<fire::MotorInput, fire::kMaxDriveMotors> &inputs) {
    for (std::size_t g = 0; g < fire::kGroups; ++g) {
        std::string forward, backward;

        for (std::size_t i = 0; i < setup_.config.motor_count; ++i) {
            const fire::DriveMotor &motor = setup_.config.motors[i];
            if (motor.group != g || inputs[i].mode != fire::MotorInput::Mode::Voltage ||
                std::abs(inputs[i].voltage) < kFightingVoltage) {
                continue;
            }

            std::string &side = inputs[i].voltage > 0 ? forward : backward;
            side += (side.empty() ? "" : ", ") + std::to_string(std::abs(motor.port));
        }

        fighting_[g] = forward.empty() || backward.empty() ? 0 : fighting_[g] + 1;
        if (fighting_[g] == kFightingTime) {
            warnOnce("motors on the same side push against each other: port " + forward + " forward, port " + backward +
                     " backward. Check the signs in the code");
        }
    }
}

//================================== Output =================================//

void Simulation::sample(std::uint64_t ms) {
    if (!trace_) {
        return;
    }

    const auto time = static_cast<unsigned long long>(ms);
    const fire::PlantState &s = plant_.state();
    std::fprintf(trace_, "state,%llu,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.6g\n", time, s.pose.x, s.pose.y, s.pose.yaw,
                 s.vx, s.w, s.speed[fire::kLeftGroup], s.speed[fire::kRightGroup],
                 plant_.output().battery_voltage);

    for (int port = 1; port <= kPortCount; ++port) {
        if (const Motor *m = motors_[static_cast<std::size_t>(port)].motor.get()) {
            std::fprintf(trace_, "motor,%llu,%d,%d,%.9g,%.9g,%d\n", time, port, static_cast<int>(m->voltage()),
                         m->position(), m->velocity(), static_cast<int>(m->current()));
        }
    }
}

void Simulation::event(const std::string &text) {
    if (trace_) {
        std::fprintf(trace_, "event,%llu,%s\n", static_cast<unsigned long long>(ms_), text.c_str());
    }
}

void Simulation::warnOnce(const std::string &text) {
    if (warnings_.insert(text).second) {
        std::fprintf(stderr, "fire_sim: %s\n", text.c_str());
        event("warning: " + text);
    }
}

void Simulation::reportPose(double x, double y, double yaw) {
    if (trace_) {
        std::fprintf(trace_, "pose,%llu,%.9g,%.9g,%.9g\n", static_cast<unsigned long long>(ms_), x, y, yaw);
    }
}

void Simulation::plot(const std::string &name, double value) {
    if (trace_) {
        std::fprintf(trace_, "plot,%llu,%s,%.9g\n", static_cast<unsigned long long>(ms_), name.c_str(), value);
    }
}

void Simulation::finish(Exit code, const std::string &reason) {
    event(reason);

    if (trace_) {
        std::fclose(trace_);
        trace_ = nullptr;

        if (FILE *result = openHostFile(options_.out + "/result.json", "w")) {
            const fire::Pose &pose = plant_.state().pose;
            std::fprintf(result,
                         "{\n  \"exit_code\": %d,\n  \"reason\": %s,\n  \"robot\": %s,\n  \"mode\": %s,\n"
                         "  \"time\": %.3f,\n  \"pose\": { \"x\": %.6f, \"y\": %.6f, \"yaw\": %.6f },\n"
                         "  \"distance_driven\": %.6f,\n  \"warnings\": [",
                         static_cast<int>(code), jsonText(reason).c_str(), jsonText(setup_.name).c_str(),
                         jsonText(options_.mode).c_str(), static_cast<double>(ms_) / 1000, pose.x, pose.y, pose.yaw,
                         distance_);

            const char *separator = "\n    ";
            for (const std::string &warning : warnings_) {
                std::fprintf(result, "%s%s", separator, jsonText(warning).c_str());
                separator = ",\n    ";
            }

            std::fprintf(result, "%s]\n}\n", warnings_.empty() ? "" : "\n  ");
            std::fclose(result);
        }
    }

    if (code != Exit::Success) {
        std::fprintf(stderr, "fire_sim: %s\n", reason.c_str());
    }

    std::cout.flush();
    std::fflush(nullptr);
    std::_Exit(static_cast<int>(code));
}

} // namespace fire_sim
