#include "routine.hpp"

#include "fire/prediction.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace fire::sysid {
namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kPeriod = 0.01; // s
constexpr double kCoasting = std::numeric_limits<double>::quiet_NaN();

double wrap(double angle) {
    return std::remainder(angle, 2 * kPi);
}

// What every recording holds, in PROS units
class Recorder {
  public:
    Recorder(const RobotConfig &config, std::span<std::uint8_t> buffer) : config_(config), writer_(buffer) {
        for (int i = 0; i < config.motor_count; ++i) {
            const std::string name = "motor_" + std::to_string(std::abs(config.motors[i].port)) + ".";
            add(name + "command", log::ChannelType::I16, "mV");
            add(name + "voltage", log::ChannelType::I16, "mV");
            add(name + "position", log::ChannelType::I32, "ticks");
            add(name + "timestamp", log::ChannelType::I32, "ms");
            add(name + "velocity", log::ChannelType::F32, "rpm");
            add(name + "current", log::ChannelType::I16, "mA");
            add(name + "torque", log::ChannelType::F32, "N m");
            add(name + "temperature", log::ChannelType::F32, "C");
            add(name + "flags", log::ChannelType::U16, "bits");
        }
        for (int i = 0; i < config.tracking_count; ++i) {
            const std::string name = "tracking_" + std::string(config.tracking[i].name.data()) + ".";
            const bool adi = config.tracking[i].sensor == TrackingSensor::AdiEncoder;
            add(name + "position", log::ChannelType::I32, adi ? "deg" : "cdeg");
            add(name + "velocity", log::ChannelType::I32, adi ? "deg/s" : "cdeg/s");
        }
        for (const char *name : {"imu.rotation", "imu.pitch", "imu.roll"}) {
            add(name, log::ChannelType::F32, "deg");
        }
        add("imu.gyro_z", log::ChannelType::F32, "deg/s");
        for (const char *name : {"imu.accel_x", "imu.accel_y", "imu.accel_z"}) {
            add(name, log::ChannelType::F32, "g");
        }
        add("battery.voltage", log::ChannelType::I32, "mV");
        add("battery.current", log::ChannelType::I32, "mA");

        for (std::size_t i = 0; i < names_.size(); ++i) {
            channels_.push_back({names_[i], types_[i], units_[i]});
        }
        row_.reserve(channels_.size());
    }

    bool begin(std::string_view robot_toml, const char *source, const std::string &extra) {
        return writer_.begin({"fire_sysid 0.1.0", source, robot_toml, extra}, channels_);
    }

    bool sample(const Reading &r, const std::array<double, kGroups> &volts) {
        row_.clear();
        for (int i = 0; i < config_.motor_count; ++i) {
            const auto &m = r.motors[i];
            const double command = volts[config_.motors[i].group] * (config_.motors[i].port < 0 ? -1000 : 1000);
            row_.insert(row_.end(),
                        {std::isnan(command) ? kCoast : std::round(command), double(m.voltage), double(m.position),
                         double(m.timestamp), m.velocity, double(m.current), m.torque, m.temperature, double(m.flags)});
        }
        for (int i = 0; i < config_.tracking_count; ++i) {
            row_.insert(row_.end(), {double(r.tracking[i].position), double(r.tracking[i].velocity)});
        }
        row_.insert(row_.end(), {r.rotation, r.pitch, r.roll, r.gyro_z, r.accel[0], r.accel[1], r.accel[2],
                                 double(r.battery_voltage), double(r.battery_current)});

        return writer_.sample(r.t_us, row_);
    }

    void event(std::uint32_t t_us, std::uint16_t kind, double value, std::string_view text = {}) {
        writer_.event(t_us, kind, static_cast<float>(value), text);
    }

    // Known before begin(), to reserve the buffer
    std::size_t sampleSize() const {
        std::size_t size = 4 + 5; // Time, then type, size and CRC
        for (const auto type : types_) {
            size += type == log::ChannelType::F32 || type == log::ChannelType::I32 ? 4
                    : type == log::ChannelType::U8                                 ? 1
                                                                                   : 2;
        }

        return size;
    }
    std::span<const std::uint8_t> bytes() const {
        return writer_.bytes();
    }

  private:
    void add(std::string name, log::ChannelType type, const char *unit) {
        names_.push_back(std::move(name));
        types_.push_back(type);
        units_.push_back(unit);
    }

    const RobotConfig &config_;
    log::Writer writer_;
    std::vector<std::string> names_;
    std::vector<log::ChannelType> types_;
    std::vector<const char *> units_;
    std::vector<log::Channel> channels_;
    std::vector<double> row_;
};

// Voltage on both sides for a while, changing steadily from the first pair to the second
struct Leg {
    double seconds = 0;
    double left = 0, right = 0;
    double left_end = 0, right_end = 0;
    bool limited = false; // Kept inside the prior model's limits, as the MPC drives
};

Leg hold(double seconds, double left, double right) {
    return {seconds, left, right, left, right};
}

Leg limited(double seconds, double left, double right) {
    return {seconds, left, right, left, right, true};
}

struct Place {
    double x = 0, y = 0, yaw = 0;
};

class Routine {
  public:
    Routine(Io &io, const RobotConfig &config, const Plan &plan, std::span<std::uint8_t> buffer)
        : io_(io), config_(config), plan_(plan), recorder_(config, buffer), model_(config) {}

    Outcome run(std::string_view robot_toml, const char *source) {
        if (ready() && begin(robot_toml, source)) {
            out_.complete = preflight() && still() && distance() && turns() && place() && ramps() && steps() &&
                            spinSteps() && arcs() && holdout() && warm();
        }

        io_.drive(0, 0);
        noteWeakMotors();
        if (!out_.problem.empty()) {
            recorder_.event(now_.t_us, kAbort, 0, out_.problem);
        }
        out_.recording = recorder_.bytes();

        return std::move(out_);
    }

  private:
    static constexpr std::uint16_t kAbort = 3, kButton = 4;

    bool stop(std::string problem) {
        io_.drive(0, 0);
        if (out_.problem.empty()) {
            out_.problem = std::move(problem);
        }

        return false;
    }

    //================================= Setup ==================================//

    bool ready() {
        for (int i = 0; i < config_.tracking_count; ++i) {
            const double along = std::abs(std::cos(config_.tracking[i].direction));
            if (config_.tracking[i].sensor == TrackingSensor::Motor) {
                continue;
            }
            forward_ = along > 0.9 && forward_ < 0 ? i : forward_;
            sideways_ = along < 0.1 && sideways_ < 0 ? i : sideways_;
        }
        if (forward_ < 0 || sideways_ < 0) {
            return stop("robot.toml needs one forward and one sideways tracking wheel");
        }
        if (config_.motor_count == 0 || config_.wheel_count == 0 || config_.imu_count == 0) {
            return stop("robot.toml needs drive motors, wheels and an inertial sensor");
        }

        // Where the robot's center may go. It turns around at the ends, so its corners need the room
        const double corner = 0.5 * std::hypot(config_.length, config_.width);
        reach_ = {0.5 * plan_.area[0] - corner - plan_.margin, 0.5 * plan_.area[1] - corner - plan_.margin};
        if (reach_[0] < 0.4 || reach_[1] < 0.2) {
            return stop("the area is too small. Use at least 4 x 4 tiles");
        }

        return true;
    }

    bool begin(std::string_view robot_toml, const char *source) {
        char text[160];
        std::snprintf(text, sizeof text, "[operator]\ntaped_distance = %.6f\nturn_angle = %.6f\narea = [%.3f, %.3f]\n",
                      plan_.taped_distance, 360.0 * plan_.turns, plan_.area[0], plan_.area[1]);
        if (!recorder_.begin(robot_toml, source, text)) {
            return stop("not enough memory for the recording");
        }

        // Sensors may still be starting
        for (int i = 0; i < 300; ++i) {
            io_.tick();
            io_.read(now_);
            if (missing().empty()) {
                last_ = now_;
                return true;
            }
        }

        return stop(missing() + " doesn't answer. Check its port and cable");
    }

    std::string missing() const {
        for (int i = 0; i < config_.motor_count; ++i) {
            if (!now_.motors[i].ok) {
                return "the motor on port " + std::to_string(std::abs(config_.motors[i].port));
            }
        }
        for (const int i : {forward_, sideways_}) {
            if (!now_.tracking[i].ok) {
                return "the tracking wheel \"" + std::string(config_.tracking[i].name.data()) + "\"";
            }
        }

        return now_.imu_ok ? "" : "the inertial sensor";
    }

    //================================ Each tick ===============================//

    // Commands, waits, reads, follows the pose, records and checks. False: the routine must end
    bool step(double left, double right) {
        // Whole millivolts, as PROS takes them
        volts_ = {std::round(left * 1000) / 1000, std::round(right * 1000) / 1000};
        io_.drive(volts_[0], volts_[1]);

        // A row holds what was measured before its command acts
        if (recording_ && !recorder_.sample(now_, volts_)) {
            return stop("the recording is full");
        }

        io_.tick();
        ++ticks_;
        last_ = now_;
        io_.read(now_);
        follow();
        weigh();

        return safe();
    }

    void follow() {
        const double turn = -(now_.rotation - last_.rotation) * kPi / 180;
        const auto rolled = [&](int i) {
            const auto &wheel = config_.tracking[i];
            const bool adi = wheel.sensor == TrackingSensor::AdiEncoder;
            const double sign = (adi ? wheel.reversed : wheel.port < 0) ? -1 : 1;
            const double counts = double(now_.tracking[i].position) - last_.tracking[i].position;

            return sign * counts * (adi ? 1 : 0.01) * kPi / 180 / wheel.ratio * 0.5 * wheel.diameter.value -
                   wheel.offset.value * turn;
        };

        const auto &f = config_.tracking[forward_], &s = config_.tracking[sideways_];
        const double a = rolled(forward_), b = rolled(sideways_);
        const double fc = std::cos(f.direction), fs = std::sin(f.direction);
        const double sc = std::cos(s.direction), ss = std::sin(s.direction);
        const double det = fc * ss - fs * sc;
        const double along = (a * ss - b * fs) / det, across = (b * fc - a * sc) / det;

        const double middle = pose_.yaw + 0.5 * turn;
        pose_.x += std::cos(middle) * along - std::sin(middle) * across;
        pose_.y += std::sin(middle) * along + std::cos(middle) * across;
        pose_.yaw += turn;
        turned_ += turn;

        // About 50 ms of smoothing, only for deciding when to stop
        speed_ += 0.2 * (along / kPeriod - speed_);
        slide_ += 0.2 * (across / kPeriod - slide_);
        spin_ += 0.2 * (turn / kPeriod - spin_);
    }

    bool safe() {
        const std::string lost = missing();
        silent_ = lost.empty() ? 0 : silent_ + 1;
        if (silent_ >= 10) {
            return stop(lost + " stopped answering");
        }
        if (std::max(std::abs(now_.pitch), std::abs(now_.roll)) > plan_.steepest) {
            return stop("the robot is tipping");
        }

        for (int i = 0; i < config_.motor_count; ++i) {
            if (now_.motors[i].ok && now_.motors[i].temperature >= plan_.hottest) {
                return stop("the motor on port " + std::to_string(std::abs(config_.motors[i].port)) +
                            " is hot. Let the motors cool and start again");
            }
        }

        if (checked_ && !together()) {
            return false;
        }

        // Far past where runs end by themselves
        if (placed_ && (std::abs(pose_.x) > reach_[0] + plan_.margin || std::abs(pose_.y) > reach_[1] + plan_.margin)) {
            return stop("the robot left the area");
        }

        return true;
    }

    // Motors on one side are geared together, so lasting disagreement means they fight or something came loose
    bool together() {
        for (std::size_t side = 0; side < kGroups; ++side) {
            int slow = -1, fast = -1;
            std::array<double, kMaxDriveMotors> speed{};
            for (int i = 0; i < config_.motor_count; ++i) {
                const auto &m = config_.motors[i];
                if (m.group != side || !now_.motors[i].ok) {
                    continue;
                }
                speed[i] = (m.port < 0 ? -1 : 1) * now_.motors[i].velocity / m.ratio;
                slow = slow < 0 || speed[i] < speed[slow] ? i : slow;
                fast = fast < 0 || speed[i] > speed[fast] ? i : fast;
            }
            if (slow < 0) {
                continue;
            }

            const double most = std::max(std::abs(speed[slow]), std::abs(speed[fast]));
            apart_[side] = speed[fast] - speed[slow] > 30 + 0.3 * most ? apart_[side] + 1 : 0;
            if (apart_[side] >= 30) {
                return stop("the motors on ports " + std::to_string(std::abs(config_.motors[slow].port)) + " and " +
                            std::to_string(std::abs(config_.motors[fast].port)) +
                            " don't turn together. Check their gears, shafts and cables");
            }
        }

        return true;
    }

    // Equal motors on a side get equal voltage, so they should draw equal current
    void weigh() {
        if (!recording_ || std::isnan(volts_[0]) || std::isnan(volts_[1])) {
            return;
        }
        for (int i = 0; i < config_.motor_count; ++i) {
            if (std::abs(volts_[config_.motors[i].group]) > 1 && now_.motors[i].ok) {
                drawn_[i] += std::abs(now_.motors[i].current) * 1e-3 * kPeriod;
            }
        }
    }

    void noteWeakMotors() {
        for (int i = 0; i < config_.motor_count; ++i) {
            const auto &m = config_.motors[i];
            std::vector<double> peers;
            for (int j = 0; j < config_.motor_count; ++j) {
                const auto &o = config_.motors[j];
                if (j != i && o.group == m.group && o.type == m.type && o.cartridge == m.cartridge &&
                    o.ratio == m.ratio) {
                    peers.push_back(drawn_[j]);
                }
            }
            if (peers.empty()) {
                continue;
            }
            std::sort(peers.begin(), peers.end());
            const double usual = peers[peers.size() / 2];

            // At least 10 A s, so a run that ended early says nothing
            if (usual > 10 && drawn_[i] < 0.7 * usual) {
                out_.notes.push_back("the motor on port " + std::to_string(std::abs(m.port)) + " drew " +
                                     std::to_string(std::lround(100 * drawn_[i] / usual)) +
                                     "% of the current its neighbors did. It may be weak");
            }
        }
    }

    // Stopping now would end about here. False when that is past the edge and it's heading further out
    bool roomAhead() const {
        // m/s^2, assumed. Sideways only the rollers slow an all-omni robot, and a turn swings its speed that way
        constexpr double braking = 1.6, sliding = 0.8;
        const double heading = pose_.yaw + 0.1 * spin_;
        const double ahead = speed_ * std::abs(speed_) / (2 * braking) + 0.08 * speed_;
        const double aside = slide_ * std::abs(slide_) / (2 * sliding) + 0.08 * slide_;
        const double dx = ahead * std::cos(heading) - aside * std::sin(heading);
        const double dy = ahead * std::sin(heading) + aside * std::cos(heading);

        // Runs start at the edge, where standing a hair outside must not count
        const auto fine = [](double at, double move, double reach) {
            return std::abs(at + move) < reach || at * move <= 0 || std::abs(move) < 0.01;
        };

        return fine(pose_.x, dx, reach_[0]) && fine(pose_.y, dy, reach_[1]);
    }

    //============================== Building blocks ===========================//

    bool ask(const char *title, const char *text) {
        io_.show(title, text);
        (void)io_.confirm();
        while (!io_.confirm()) {
            if (!step(kCoasting, kCoasting)) {
                return false;
            }
        }

        return true;
    }

    // Waits for the button that allows motion
    bool allowed() {
        if (io_.held()) {
            return true;
        }

        io_.show("Paused", "Hold the drive button\nto go on");
        while (!io_.held()) {
            if (!step(0, 0)) {
                return false;
            }
        }
        io_.show(title_, text_);

        return true;
    }

    void announce(const char *title, const char *text) {
        title_ = title;
        text_ = text;
        io_.show(title, text);
    }

    bool settle() {
        for (int still = 0, i = 0; still < 15 && i < 200; ++i) {
            if (!step(0, 0)) {
                return false;
            }
            still = std::abs(speed_) < 0.01 && std::abs(spin_) < 0.03 ? still + 1 : 0;
        }

        return true;
    }

    // Turns on the spot, or drives along the current heading, to a target. Not recorded
    template <class Error> bool approach(Error error, double close, double gain, double most, bool turning) {
        for (int i = 0, there = 0; i < 1500 && there < 5; ++i) {
            if (!allowed()) {
                return false;
            }

            const double e = error();
            there = std::abs(e) < close ? there + 1 : 0;
            const double rate = turning ? spin_ : speed_;
            const double push = std::abs(e) < close ? 0 : std::copysign(1.0, e); // V, about what friction takes
            const double volts = std::clamp(push + gain * e - 0.12 * gain * rate, -most, most);
            if (!step(turning ? -volts : volts, volts)) {
                return false;
            }
        }

        return settle();
    }

    bool face(double yaw) {
        return approach([&] { return wrap(yaw - pose_.yaw); }, 0.03, 4, 4, true);
    }

    bool goTo(const Place &to) {
        if (!settle()) {
            return false;
        }

        const double dx = to.x - pose_.x, dy = to.y - pose_.y;
        if (std::hypot(dx, dy) > 0.05) {
            // Backward if that needs less turning
            const double there = std::atan2(dy, dx);
            const bool backward = std::abs(wrap(there - pose_.yaw)) > kPi / 2;
            const double heading = backward ? there + kPi : there;
            const double c = std::cos(heading), s = std::sin(heading);
            if (!face(heading) ||
                !approach([&] { return (to.x - pose_.x) * c + (to.y - pose_.y) * s; }, 0.03, 8, 5, false)) {
                return false;
            }
        }

        return face(to.yaw);
    }

    // Records one run. It ends early at the edge, and starts again if the operator lets go
    bool record(Stage stage, const Place &from, std::initializer_list<Leg> legs) {
        for (int attempt = 0; attempt < 5; ++attempt) {
            if (!goTo(from) || !charged()) {
                return false;
            }

            recording_ = true;
            recorder_.event(now_.t_us, kStageBegin, static_cast<int>(stage));
            bool let_go = false, room = true;

            // Stand first, so the start of the run is known
            for (int i = 0; i < 12; ++i) {
                if (!step(0, 0)) {
                    recording_ = false;
                    return false;
                }
            }

            double driven = 0;
            for (const auto &leg : legs) {
                const int ticks = static_cast<int>(std::lround(leg.seconds / kPeriod));
                const bool driving = std::abs(leg.left) + std::abs(leg.right) + std::abs(leg.left_end) > 0;
                for (int i = 0; i < ticks && !let_go; ++i) {
                    let_go = !io_.held();
                    room = room && roomAhead();
                    if (!room && (driving || std::isnan(leg.left))) {
                        break; // Later legs that stand still or brake still run
                    }
                    driven += driving ? kPeriod : 0;

                    const double share = double(i) / ticks;
                    double left = leg.left + share * (leg.left_end - leg.left);
                    double right = leg.right + share * (leg.right_end - leg.right);
                    if (leg.limited) {
                        const auto l = model_.limits({0, 0, 0, speed_, spin_, slide_});
                        left = std::clamp(left, l.side[0].voltage_min, l.side[0].voltage_max);
                        right = std::clamp(right, l.side[1].voltage_min, l.side[1].voltage_max);
                    }

                    if (!step(left, right)) {
                        recording_ = false;
                        return false;
                    }
                }
            }
            recorder_.event(now_.t_us, kStageEnd, static_cast<int>(stage));
            recording_ = false;

            if (!let_go) {
                if (driven < 0.25) {
                    out_.notes.push_back("a run in stage " + std::to_string(static_cast<int>(stage)) +
                                         " had no room to drive");
                }
                return true;
            }
            recorder_.event(now_.t_us, kButton, 0, "released");
            if (!allowed()) {
                return false;
            }
        }

        return stop("the drive button was let go too often");
    }

    bool charged() {
        if (now_.battery_voltage * 1e-3 < plan_.least_battery) {
            return stop("the battery is low. Charge it and start again");
        }

        return true;
    }

    //================================= Stages =================================//

    // Short pulses on each side: wrong signs, dead motors and gearing that doesn't match
    bool preflight() {
        if (!ask("Preflight",
                 "Put the robot on the floor\nwith space around it.\nPress confirm, then hold\nthe drive button")) {
            return false;
        }
        announce("Preflight", "Two short pulses");

        for (std::size_t side = 0; side < kGroups; ++side) {
            if (!settle() || !allowed()) {
                return false;
            }

            const Reading before = now_;
            const double yaw = turned_;
            recording_ = true;
            recorder_.event(now_.t_us, kStageBegin, static_cast<int>(Stage::Preflight));
            // 5 V still turns a robot with 0.5 N m of shaft friction a side well past the threshold; 3.5 V barely did
            for (int i = 0; i < 35; ++i) {
                if (!step(side == kLeftGroup ? 5 : 0, side == kRightGroup ? 5 : 0)) {
                    recording_ = false;
                    return false;
                }
            }
            recorder_.event(now_.t_us, kStageEnd, static_cast<int>(Stage::Preflight));
            recording_ = false;

            if (!checkSide(side, before, turned_ - yaw)) {
                return false;
            }
        }
        checked_ = true;

        return settle();
    }

    bool checkSide(std::size_t side, const Reading &before, double turned) {
        // Shaft angle by each motor, which must agree
        std::array<double, kMaxDriveMotors> angle{};
        std::vector<double> sorted;
        for (int i = 0; i < config_.motor_count; ++i) {
            const auto &m = config_.motors[i];
            if (m.group != side) {
                continue;
            }
            const double ticks = double(now_.motors[i].position) - before.motors[i].position;
            angle[i] = (m.port < 0 ? -1 : 1) * ticks * 2 * kPi / (50 * double(m.cartridge) * m.ratio);
            sorted.push_back(angle[i]);
        }
        std::sort(sorted.begin(), sorted.end());
        const double middle = sorted[sorted.size() / 2];

        for (int i = 0; i < config_.motor_count; ++i) {
            if (config_.motors[i].group != side) {
                continue;
            }
            const std::string name = "the motor on port " + std::to_string(std::abs(config_.motors[i].port));
            if (std::abs(angle[i]) < 0.05) {
                return stop(name + " didn't turn. Check its cable and gears");
            }
            if (angle[i] < 0) {
                return stop(name + " turned backward. Change the sign of its port in robot.toml");
            }
            if (std::abs(angle[i] / middle - 1) > 0.2) {
                return stop(name + " turns at a different speed than its side. Check its cartridge and teeth");
            }
        }

        // Left side forward turns the robot clockwise
        const double expected = side == kLeftGroup ? -1 : 1;
        if (turned * expected < 0.02) {
            return stop(std::abs(turned) < 0.02 ? "the robot didn't turn. Is it on the floor?"
                                                : "the robot turned the wrong way. Are left and right swapped?");
        }

        return true;
    }

    bool still() {
        announce("Standing still", "Don't touch the robot\nfor 10 seconds");

        return settle() && segment(Stage::Still, 1000);
    }

    // Records without driving: pushed by hand, or standing
    bool segment(Stage stage, int ticks) {
        recording_ = true;
        recorder_.event(now_.t_us, kStageBegin, static_cast<int>(stage));
        bool good = true;
        const double drive = stage == Stage::Still ? 0 : kCoasting;
        if (ticks == 0) {
            (void)io_.confirm();
        }
        for (int i = 0; good && (ticks == 0 ? !io_.confirm() : i < ticks); ++i) {
            good = step(drive, drive);
        }
        recorder_.event(now_.t_us, kStageEnd, static_cast<int>(stage));
        recording_ = false;

        return good;
    }

    bool distance() {
        if (!ask("Distance", "Line the robot up with the\nstart of the tape, pointing\nalong it. Press confirm")) {
            return false;
        }
        const Place from = pose_;
        io_.show("Distance", "Push it straight to the\nend mark by hand.\nPress confirm");
        if (!segment(Stage::Distance, 0)) {
            return false;
        }

        // A nominal diameter is never this far off
        const double seen = std::hypot(pose_.x - from.x, pose_.y - from.y);
        if (std::abs(seen / plan_.taped_distance - 1) > 0.1) {
            char text[160];
            std::snprintf(text, sizeof text,
                          "the tracking wheels saw %.2f m, not %.2f m. Check taped_distance, their diameter and sign",
                          seen, plan_.taped_distance);
            return stop(text);
        }

        return true;
    }

    // One way only, since turning back would cancel the gyro's scale error
    bool turns() {
        if (!ask("Turns", "Push the robot's back flat\nagainst a wall. Press\nconfirm, then hold the\ndrive button")) {
            return false;
        }
        announce("Turns", "It drives away from the\nwall and turns in place");

        recording_ = true;
        recorder_.event(now_.t_us, kStageBegin, static_cast<int>(Stage::Turns));
        const double square = turned_;
        const Place wall = pose_;
        const double away = 0.5 * std::hypot(config_.length, config_.width) - 0.5 * config_.length + 0.15;
        const double c = std::cos(wall.yaw), s = std::sin(wall.yaw);
        bool good = approach([&] { return away - (pose_.x - wall.x) * c - (pose_.y - wall.y) * s; }, 0.03, 8, 4, false);

        const double target = 2 * kPi * plan_.turns;
        while (good && turned_ - square < target - 0.5) {
            good = allowed() && step(-3, 3);
        }
        good = good && approach([&] { return target - (turned_ - square); }, 0.03, 4, 3, true);
        if (good) {
            io_.show("Turns", "Push its back flat against\nthe same wall again.\nPress confirm");
            (void)io_.confirm();
            while (good && !io_.confirm()) {
                good = step(kCoasting, kCoasting);
            }
        }
        recorder_.event(now_.t_us, kStageEnd, static_cast<int>(Stage::Turns));
        recording_ = false;

        if (good && std::abs((turned_ - square) / target - 1) > 0.05) {
            return stop("the gyro disagrees with the turns by over 5%. Was it squared to the same wall?");
        }

        return good;
    }

    // The middle of the area becomes the origin
    bool place() {
        if (!ask("Main runs", "Put the robot in the middle\nof the clear area, facing\nalong it. Press confirm,\nthen "
                              "hold the drive button")) {
            return false;
        }
        pose_ = {};
        speed_ = spin_ = slide_ = 0;
        placed_ = true;
        announce("Main runs", "Keep holding.\nLet go to stop it");

        return true;
    }

    Place back() const {
        return {-reach_[0], 0, 0};
    }
    Place front() const {
        return {reach_[0], 0, 0};
    }

    // Straight both ways and spinning both ways, at 2 V/s
    bool ramps(Stage stage = Stage::Ramps, int repeats = 2) {
        for (int i = 0; i < repeats; ++i) {
            if (!record(stage, back(), {{3.5, 0, 0, 7, 7}, hold(0.6, 0, 0)}) ||
                !record(stage, front(), {{3.5, 0, 0, -7, -7}, hold(0.6, 0, 0)}) ||
                !record(stage, {}, {{3.5, 0, 0, -7, 7}, hold(0.6, 0, 0)}) ||
                !record(stage, {}, {{3.5, 0, 0, 7, -7}, hold(0.6, 0, 0)})) {
                return false;
            }
        }

        return true;
    }

    bool steps(Stage stage = Stage::Steps) {
        for (const double volts : {4.0, 7.0, 10.0, 12.0}) {
            for (const double sign : {1.0, -1.0}) {
                const double u = sign * volts;

                // The run brakes from full speed, then one more that coasts
                if (!record(stage, sign > 0 ? back() : front(), {hold(1.3, u, u), hold(0.8, 0, 0)}) ||
                    !record(stage, sign > 0 ? back() : front(),
                            {hold(0.35, u, u), hold(0.7, kCoasting, kCoasting), hold(0.6, 0, 0)})) {
                    return false;
                }
            }
        }

        return true;
    }

    bool spinSteps() {
        for (const double volts : {3.0, 5.0, 8.0}) {
            for (const double sign : {1.0, -1.0}) {
                const double u = sign * volts;
                if (!record(
                        Stage::SpinSteps, {},
                        {hold(0.8, -u, u), hold(0.6, 0, 0), hold(0.25, -u, u), hold(0.25, u, -u), hold(0.4, 0, 0)})) {
                    return false;
                }
            }
        }

        return true;
    }

    bool arcs() {
        for (const double volts : {4.0, 7.0}) {
            for (const double sign : {1.0, -1.0}) {
                for (const double share : {0.75, 0.4}) {
                    const double u = sign * volts;
                    const double x = -0.8 * sign * reach_[0];

                    // From the side it curves away from. Backing up with the right side slower also curves left
                    const double y = 0.5 * reach_[1];
                    if (!record(Stage::Arcs, {x, y, 0}, {hold(1.4, u, u * share), hold(0.5, 0, 0)}) ||
                        !record(Stage::Arcs, {x, -y, 0}, {hold(1.4, u * share, u), hold(0.5, 0, 0)})) {
                        return false;
                    }
                }
            }
        }

        return true;
    }

    // Never used in the fit, so nothing here repeats an earlier run. Kept inside the traction limits like the MPC,
    // since that's where the model gets used
    bool holdout() {
        return record(Stage::Holdout, back(),
                      {limited(0.7, 6, 6), limited(0.6, 8, 5), limited(0.8, -5, -3), limited(0.7, -3, -6),
                       limited(0.5, 0, 0)}) &&
               record(Stage::Holdout, front(),
                      {limited(0.7, -5, -7), limited(0.5, -4, 4), limited(0.7, 5, 2), limited(0.7, 2, 5),
                       limited(0.5, 0, 0)}) &&
               record(Stage::Holdout, {},
                      {limited(0.6, 4, -4), limited(0.8, 3, 7), limited(0.8, -6, -5), limited(0.6, -2, 5),
                       limited(0.5, 0, 0)});
    }

    // Works the motors until they are warm, then the ramps and steps again under their own stage
    bool warm() {
        if (!plan_.warm_repeat) {
            return true;
        }
        announce("Warming up", "It twists back and forth until\nits motors are warm. This can\ntake several minutes");

        // Enough to tell from rounding, and well short of where runs stop
        const double cold = temperature(), enough = cold + 15;
        const long limit = ticks_ + 60000;
        while (temperature() < enough && hottest() < plan_.hottest - 7 && ticks_ < limit) {
            if (!shake()) {
                return false;
            }
        }
        if (temperature() < cold + 10) {
            out_.notes.push_back("the motors barely warmed up, so the warm repeat was skipped");
            return true;
        }
        announce("Warm runs", "Keep holding.\nLet go to stop it");

        return ramps(Stage::Warm, 1) && steps(Stage::Warm);
    }

    // Hard reversals in place, which heat the motors most and need the least room
    bool shake() {
        if (!goTo({}) || !charged() || !allowed()) {
            return false;
        }
        for (int i = 0; i < 800 && io_.held(); ++i) {
            const double volts = i / 40 % 2 == 0 ? 12 : -12;
            if (!step(-volts, volts)) {
                return false;
            }
        }

        return settle();
    }

    double temperature() const {
        double sum = 0;
        for (int i = 0; i < config_.motor_count; ++i) {
            sum += now_.motors[i].temperature / config_.motor_count;
        }

        return sum;
    }
    double hottest() const {
        double most = 0;
        for (int i = 0; i < config_.motor_count; ++i) {
            most = std::max(most, now_.motors[i].temperature);
        }

        return most;
    }

    Io &io_;
    const RobotConfig &config_;
    const Plan &plan_;
    Recorder recorder_;
    const PredictionModel<double> model_; // For limits(), from the prior
    Outcome out_;

    int forward_ = -1, sideways_ = -1; // Which tracking wheels
    std::array<double, 2> reach_{};    // m the robot's center may move each way from the middle

    Reading now_, last_;
    std::array<double, kGroups> volts_{};
    Place pose_;
    double turned_ = 0;                       // rad since the start, never reset
    double speed_ = 0, spin_ = 0, slide_ = 0; // m/s, rad/s, m/s to the left, smoothed
    long ticks_ = 0;
    int silent_ = 0;                              // Ticks without some sensor
    std::array<int, kGroups> apart_{};            // Ticks the motors of a side disagreed
    std::array<double, kMaxDriveMotors> drawn_{}; // A s while driving in recorded runs
    bool checked_ = false;                        // Preflight passed
    bool recording_ = false, placed_ = false;
    const char *title_ = "", *text_ = "";
};
} // namespace

std::size_t recordingSize(const RobotConfig &config, std::string_view robot_toml, double seconds) {
    const Recorder recorder(config, {});

    // The channel table takes about 60 bytes a channel
    return robot_toml.size() + 16384 + static_cast<std::size_t>(seconds / kPeriod) * recorder.sampleSize();
}

Outcome runRoutine(Io &io, const RobotConfig &config, const Plan &plan, std::string_view robot_toml, const char *source,
                   std::span<std::uint8_t> buffer) {
    return Routine(io, config, plan, buffer).run(robot_toml, source);
}

} // namespace fire::sysid
