// The brain's side of fire_sysid: devices, buttons, screen, SD card and the task that fits.
#include "fire_sysid.hpp"

#include "../src/routine.hpp"
#include "fire/log.hpp"
#include "fire/sysid/fit.hpp"
#include "fire/validate.hpp"

#include "pros/adi.h"
#include "pros/error.h"
#include "pros/ext_adi.h"
#include "pros/imu.h"
#include "pros/motors.h"
#include "pros/rotation.h"
#include "pros/rtos.h"
#include "pros/screen.h"

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <new>
#include <span>
#include <string>

namespace fire::sysid {
namespace {
using namespace pros;
using namespace pros::c;

constexpr std::int32_t kFullCurrent = 2500;     // mA, so a team's own limit doesn't shape the data
constexpr std::uint16_t kFitStack = 0x8000;     // Words. The fit needs about 50 kB
constexpr std::uint32_t kControllerPeriod = 60; // ms between controller updates, which it needs to keep up

void showOnBrain(const char *title, const char *text) {
    screen_set_eraser(0x000000);
    screen_erase();
    screen_set_pen(0xFFFFFF);
    screen_print(E_TEXT_LARGE, 0, "%s", title);

    std::string line;
    int row = 3;
    for (const char *c = text;; ++c) {
        if (*c != '\n' && *c != '\0') {
            line += *c;
            continue;
        }
        screen_print(E_TEXT_MEDIUM, static_cast<std::int16_t>(row++), "%s", line.c_str());
        line.clear();
        if (*c == '\0') {
            break;
        }
    }
}

class BrainIo : public Io {
  public:
    BrainIo(const RobotConfig &config, const Options &options) : config_(config), options_(options) {
        for (int i = 0; i < config.motor_count; ++i) {
            const auto port = motorPort(i);
            saved_[i] = {motor_get_brake_mode(port), motor_get_current_limit(port), motor_get_voltage_limit(port),
                         motor_get_gearing(port)};
            motor_set_current_limit(port, kFullCurrent);
            motor_set_voltage_limit(port, 0);
            motor_set_brake_mode(port, E_MOTOR_BRAKE_BRAKE);

            // Velocity is reported for the gearset the code set, which the team's code may never have set
            const float cartridge = config.motors[i].cartridge;
            motor_set_gearing(port, cartridge > 30   ? E_MOTOR_GEAR_RED
                                    : cartridge > 10 ? E_MOTOR_GEAR_GREEN
                                                     : E_MOTOR_GEAR_BLUE);
        }

        for (int i = 0; i < config.tracking_count; ++i) {
            const auto &wheel = config.tracking[i];
            if (wheel.sensor != TrackingSensor::AdiEncoder) {
                continue;
            }
            encoders_[i] = wheel.port == 0
                               ? adi_encoder_init(wheel.adi_top, wheel.adi_bottom, false)
                               : ext_adi_encoder_init(std::abs(wheel.port), wheel.adi_top, wheel.adi_bottom, false);
        }

        imu_reset(config.imus[0].port);
        time_ = millis();
    }

    ~BrainIo() override {
        for (int i = 0; i < config_.motor_count; ++i) {
            const auto port = motorPort(i);
            motor_move_voltage(port, 0);
            motor_set_brake_mode(port, saved_[i].brake);
            motor_set_current_limit(port, saved_[i].current);
            motor_set_voltage_limit(port, saved_[i].voltage);
            motor_set_gearing(port, saved_[i].gearing);
        }
    }

    BrainIo(const BrainIo &) = delete;
    BrainIo &operator=(const BrainIo &) = delete;

    void tick() override {
        updateController();
        task_delay_until(&time_, 10);
    }

    // Always by positive port, so every value has the sign of the motor itself
    void read(Reading &out) override {
        out.t_us = static_cast<std::uint32_t>(micros());
        for (int i = 0; i < config_.motor_count; ++i) {
            const auto port = motorPort(i);
            auto &m = out.motors[i];
            m.position = motor_get_raw_position(port, &m.timestamp);
            m.velocity = motor_get_actual_velocity(port);
            m.voltage = motor_get_voltage(port);
            m.current = motor_get_current_draw(port);
            m.torque = motor_get_torque(port);
            m.temperature = motor_get_temperature(port);
            m.flags = motor_get_flags(port);
            m.ok = m.position != PROS_ERR && m.current != PROS_ERR && std::isfinite(m.velocity);
        }

        for (int i = 0; i < config_.tracking_count; ++i) {
            const auto &wheel = config_.tracking[i];
            auto &t = out.tracking[i];
            if (wheel.sensor == TrackingSensor::AdiEncoder) {
                t.position = wheel.port == 0 ? adi_encoder_get(encoders_[i]) : ext_adi_encoder_get(encoders_[i]);
                t.velocity = 0;
            } else if (wheel.sensor == TrackingSensor::Rotation) {
                // The team's code may have reversed the sensor. Undo it
                const auto port = static_cast<std::uint8_t>(std::abs(wheel.port));
                const int sign = rotation_get_reversed(port) == 1 ? -1 : 1;
                t.position = rotation_get_position(port);
                t.ok = t.position != PROS_ERR;
                t.position *= t.ok ? sign : 1;
                t.velocity = sign * rotation_get_velocity(port);
                continue;
            }
            t.ok = wheel.sensor == TrackingSensor::AdiEncoder && t.position != PROS_ERR;
        }

        const auto imu = config_.imus[0].port;
        out.rotation = imu_get_rotation(imu);
        out.imu_ok = imu_get_status(imu) == E_IMU_STATUS_READY && std::isfinite(out.rotation);
        if (out.imu_ok) {
            const auto accel = imu_get_accel(imu);
            out.gyro_z = imu_get_gyro_rate(imu).z;
            out.accel = {accel.x, accel.y, accel.z};
            out.pitch = imu_get_pitch(imu);
            out.roll = imu_get_roll(imu);
        } else {
            out.rotation = last_rotation_;
        }
        last_rotation_ = out.rotation;

        out.battery_voltage = battery_get_voltage();
        out.battery_current = battery_get_current();
    }

    void drive(double left, double right) override {
        const std::array<double, kGroups> volts{left, right};
        for (int i = 0; i < config_.motor_count; ++i) {
            const auto &motor = config_.motors[i];
            const double u = volts[motor.group];

            // Zero volts follows the brake mode
            const bool coast = std::isnan(u);
            if (coast != coasting_[i]) {
                motor_set_brake_mode(motorPort(i), coast ? E_MOTOR_BRAKE_COAST : E_MOTOR_BRAKE_BRAKE);
                coasting_[i] = coast;
            }
            const double forward = motor.port < 0 ? -1000 : 1000;
            motor_move_voltage(motorPort(i), coast ? 0 : static_cast<std::int32_t>(std::lround(forward * u)));
        }
    }

    bool held() override {
        return controller_get_digital(E_CONTROLLER_MASTER, options_.drive_button) == 1;
    }

    // Edges are found here, because controller_get_digital_new_press is shared with the team's code
    bool confirm() override {
        const bool down = controller_get_digital(E_CONTROLLER_MASTER, options_.confirm_button) == 1;
        const bool pressed = down && !was_down_;
        was_down_ = down;

        return pressed;
    }

    void show(const char *title, const char *text) override {
        showOnBrain(title, text);
        title_ = title;
        controller_step_ = 0;
    }

  private:
    struct Saved {
        motor_brake_mode_e_t brake;
        std::int32_t current, voltage;
        motor_gearset_e_t gearing;
    };

    std::int8_t motorPort(int i) const {
        return static_cast<std::int8_t>(std::abs(config_.motors[i].port));
    }

    // One short message at a time, so nothing waits for the radio
    void updateController() {
        if (controller_step_ > 2 || millis() - controller_time_ < kControllerPeriod) {
            return;
        }
        controller_time_ = millis();

        char line[20];
        std::snprintf(line, sizeof line, "%-15.15s", controller_step_ == 0 ? title_.c_str() : "See brain screen");
        if (controller_step_ == 2) {
            controller_rumble(E_CONTROLLER_MASTER, ".");
        } else {
            controller_set_text(E_CONTROLLER_MASTER, static_cast<std::uint8_t>(controller_step_), 0, line);
        }
        ++controller_step_;
    }

    const RobotConfig &config_;
    const Options &options_;
    std::array<Saved, kMaxDriveMotors> saved_{};
    std::array<bool, kMaxDriveMotors> coasting_{};
    std::array<std::int32_t, kMaxTrackingWheels> encoders_{};
    double last_rotation_ = 0;
    std::uint32_t time_ = 0;
    bool was_down_ = true;

    std::string title_;
    int controller_step_ = 3;
    std::uint32_t controller_time_ = 0;
};

// The brain has no clock, so files are numbered
int nextRun() {
    for (int run = 1; run < 1000; ++run) {
        char path[40];
        std::snprintf(path, sizeof path, "/usd/sysid_%03d.firelog", run);
        std::FILE *file = std::fopen(path, "rb");
        if (file == nullptr) {
            return run;
        }
        std::fclose(file);
    }

    return 999;
}

bool save(int run, const char *extension, const void *data, std::size_t size) {
    char path[40];
    std::snprintf(path, sizeof path, "/usd/sysid_%03d.%s", run, extension);
    std::FILE *file = std::fopen(path, "wb");
    if (file == nullptr) {
        return false;
    }

    const bool written = std::fwrite(data, 1, size, file) == size;

    return std::fclose(file) == 0 && written;
}

struct FitJob {
    const RobotConfig *robot;
    std::span<const std::uint8_t> recording;
    double seconds;
    int run;

    FitResult result;
    std::string toml;
    std::atomic<int> percent{0};
    std::atomic<bool> done{false};
};

void fitTask(void *argument) {
    auto &job = *static_cast<FitJob *>(argument);
    {
        // The decoded recording is large, so it goes before the fit starts
        const Dataset data = convert(log::read(job.recording), *job.robot);

        const std::uint32_t start = millis();
        FitOptions options;
        options.quick = true;
        options.progress = [&](double share) {
            job.percent = static_cast<int>(100 * share);
            return (millis() - start) * 1e-3 < job.seconds;
        };
        job.result = fit(data, *job.robot, options);
        if (job.result.error.empty()) {
            job.toml = identifiedToml(job.result, options, "run " + std::to_string(job.run));
        }
    }
    job.done = true;

    // A PROS task must not return while others use its stack's data; the job lives in run()
    task_delete(nullptr);
}
} // namespace

void run(const RobotConfig &robot, const Options &options) {
    if (const auto problem = validate(robot)) {
        char text[120];
        std::snprintf(text, sizeof text, "robot.toml: %s\n%s", problem.field, problem.problem);
        showOnBrain("Can't start", text);
        std::printf("fire_sysid: %s\n", text);
        return;
    }

    const std::size_t size = recordingSize(robot, options.robot_toml, options.recording_seconds);
    const std::unique_ptr<std::uint8_t[]> buffer(new (std::nothrow) std::uint8_t[size]);
    if (!buffer) {
        showOnBrain("Can't start", "Not enough memory. Lower\nrecording_seconds");
        std::printf("fire_sysid: no room for a %u byte recording\n", static_cast<unsigned>(size));
        return;
    }

    Plan plan;
    plan.area = options.area;
    plan.taped_distance = options.taped_distance;
    plan.turns = options.turns;
    plan.warm_repeat = options.warm_repeat;

#ifdef FIRE_SIM
    constexpr const char *source = "sim";
#else
    constexpr const char *source = "robot";
#endif

    Outcome outcome;
    {
        BrainIo io(robot, options);
        outcome = runRoutine(io, robot, plan, options.robot_toml, source, {buffer.get(), size});
    }
    for (const auto &note : outcome.notes) {
        std::printf("fire_sysid: %s\n", note.c_str());
    }
    if (!outcome.complete) {
        std::printf("fire_sysid: stopped: %s\n", outcome.problem.c_str());
    }

    const bool card = usd_is_installed() == 1;
    const int number = card ? nextRun() : 0;
    const bool saved = card && save(number, "firelog", outcome.recording.data(), outcome.recording.size());
    if (card && !saved) {
        std::printf("fire_sysid: could not write the recording to the SD card\n");
    }

    // Whatever was recorded is still worth fitting
    auto job = std::make_unique<FitJob>();
    job->robot = &robot;
    job->recording = outcome.recording;
    job->seconds = options.fit_seconds;
    job->run = number;
    if (task_create(fitTask, job.get(), TASK_PRIORITY_MIN + 1, kFitStack, "fire_sysid fit") == nullptr) {
        showOnBrain("Can't fit", "Not enough memory.\nUse the recording on a PC");
        return;
    }
    for (int shown = -1; !job->done;) {
        if (job->percent != shown) {
            shown = job->percent;
            const std::string text = "About " + std::to_string(shown) + "% done";
            showOnBrain("Fitting", text.c_str());
        }
        task_delay(100);
    }

    const auto &fitted = job->result;
    if (!fitted.error.empty()) {
        showOnBrain("No result", (outcome.problem.empty() ? fitted.error : outcome.problem).c_str());
        std::printf("fire_sysid: no result: %s\n", fitted.error.c_str());
        return;
    }

    std::printf("\n%s\n", job->toml.c_str());
    const bool kept = card && save(number, "toml", job->toml.data(), job->toml.size());

    char text[200];
    std::snprintf(text, sizeof text, "Predicts 1 s to %.1f%% of distance\nand %.1f degrees.\n%s",
                  100 * fitted.holdout.position, fitted.holdout.heading * 57.29578,
                  kept ? "Saved to the SD card" : "Copy the TOML from the terminal");
    showOnBrain(outcome.complete ? "Done" : "Stopped early", text);
}

} // namespace fire::sysid
