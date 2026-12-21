// The staged fit. Each window's starting velocities and sensor offsets are unknowns of their own, eliminated window by
// window, so noisy velocity is never differentiated.
#include "fire/sysid/fit.hpp"

#include "simulate.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

namespace fire::sysid {
namespace {
constexpr std::size_t kMost = 30;                      // Fitted parameters at once
constexpr std::size_t kStarts = 4;                     // Per window: its Motion
constexpr std::size_t kLocal = kStarts + kCurrentLeft; // and one offset per counting sensor

// How far a window may start from the velocities measured there (m/s, rad/s, m/s). Loose along v and w, since sensors
// lag. Sideways motion dies out within milliseconds, so little else says what it was. Assumed
constexpr std::array<double, 3> kStartSigma{0.1, 0.4, 0.03};

constexpr std::array kStart{&Motion::v, &Motion::w, &Motion::vy, &Motion::volts};
constexpr std::array<double, kStarts> kStartStep{1e-3, 1e-3, 1e-3, 1e-2};

constexpr std::size_t kSkip = 4; // Rows at the start of a window that delayed sensors can't explain yet

// Where a searched value lives: in Parameters, or with a tracking wheel
enum class Slot : std::uint8_t { Shared, ForwardOffset, SidewaysOffset, ForwardDiameter, SidewaysDiameter };

// How a parameter is searched. Positive ones move by ratio, the others by difference
struct Search {
    Parameter Parameters::*member; // Null unless shared
    bool ratio;
    double sigma;     // Of the prior, as a ratio or in the parameter's unit. Assumed
    double low, high; // Limits, likewise relative to the prior or absolute
    bool plant_only;
    bool early; // Fitted with the delays, before inertia can absorb them
    Slot slot = Slot::Shared;
    bool warm = false; // Needs runs with warm motors
};

using P = Parameters;
constexpr std::array kSearch{
    Search{&P::motor_delay, false, 0.008, 0, 0.06, false, true},
    Search{&P::imu_delay, false, 0.008, 0, 0.06, false, true},
    Search{&P::tracking_delay, false, 0.008, 0, 0.06, false, true},
    Search{&P::torque_constant, true, 0.2, 0.4, 2, false, true},
    Search{&P::back_emf_constant, true, 0.1, 0.6, 1.6, false, true},
    Search{&P::resistance, true, 0.25, 0.4, 2.5, false, true},
    Search{&P::friction_torque_left, true, 1, 0.02, 20, false, true},
    Search{&P::friction_torque_right, true, 1, 0.02, 20, false, true},
    Search{&P::viscous_friction_left, true, 1, 0.02, 20, false, true},
    Search{&P::viscous_friction_right, true, 1, 0.02, 20, false, true},
    Search{&P::wheel_radius_scale_left, true, 0.02, 0.9, 1.1, false, true},
    Search{&P::wheel_radius_scale_right, true, 0.02, 0.9, 1.1, false, true},
    Search{&P::rotor_speed_limit, true, 0.05, 0.8, 1.25, false, false},
    Search{&P::yaw_inertia, true, 0.4, 0.3, 3, false, false},
    Search{&P::omni_lateral_friction, true, 1, 0.05, 8, false, false},
    Search{&P::com_x, false, 0.03, -0.15, 0.15, false, false},
    Search{&P::com_y, false, 0.03, -0.15, 0.15, false, false},
    Search{nullptr, false, 0.03, -0.6, 0.6, false, true, Slot::ForwardOffset},
    Search{nullptr, false, 0.03, -0.6, 0.6, false, true, Slot::SidewaysOffset},

    // Measured by tape, wall and timestamps. They join the fit with that uncertainty, so everything that leans on them
    // inherits it
    Search{nullptr, true, 0.01, 0.9, 1.1, false, true, Slot::ForwardDiameter},
    Search{nullptr, true, 0.01, 0.9, 1.1, false, true, Slot::SidewaysDiameter},
    Search{&P::battery_resistance, true, 0.5, 0.2, 5, false, true},
    Search{&P::gyro_scale, true, 0.01, 0.9, 1.1, false, true},
    Search{&P::motor_sensor_delay, false, 0.008, 0, 0.06, false, true},
    Search{&P::drive_inertia, true, 0.5, 0.1, 6, true, false},
    Search{&P::tire_friction, true, 0.3, 0.3, 2, true, false},
    Search{&P::tire_slip_stiffness, true, 0.5, 0.2, 6, true, false},
    Search{&P::tire_cornering_stiffness, true, 0.5, 0.2, 6, true, false},
    Search{&P::resistance_temp_slope, true, 0.5, 0.1, 5, false, false, Slot::Shared, true},
    Search{&P::torque_temp_slope, true, 0.5, 0.1, 5, false, false, Slot::Shared, true},
};
static_assert(kSearch.size() <= kMost);

// What only a turning robot shows
bool needsTurning(std::size_t search) {
    const auto member = kSearch[search].member;
    return member == &P::yaw_inertia || member == &P::omni_lateral_friction || member == &P::tire_cornering_stiffness;
}

// Only changes how the sensors read a replay
bool sensorOnly(std::size_t search) {
    const auto &s = kSearch[search];
    return s.slot != Slot::Shared || s.member == &P::imu_delay || s.member == &P::tracking_delay ||
           s.member == &P::motor_sensor_delay || s.member == &P::gyro_scale;
}

// Heading change within a window, in sigmas of the gyro, below which it doesn't count as turning. Each window fits its
// own start, so gyro noise looks like a small turn that dies out, and friction would be read from that. Assumed
constexpr double kTurning = 20;

// Warmer than this, in C, before the temperature slopes are worth fitting. Motors seem to report steps of 5 C. Assumed
constexpr double kWarmer = 8, kTemperatureStep = 5;

// Symmetric positive definite systems up to a fixed size
template <std::size_t N> struct Normal {
    std::array<double, N * N> h{};
    std::array<double, N> g{};
    std::size_t n = N;

    double &at(std::size_t r, std::size_t c) {
        return h[r * N + c];
    }
    double at(std::size_t r, std::size_t c) const {
        return h[r * N + c];
    }

    // Cholesky in place. False if not positive definite
    bool factor() {
        for (std::size_t c = 0; c < n; ++c) {
            double d = at(c, c);
            for (std::size_t k = 0; k < c; ++k) {
                d -= at(c, k) * at(c, k);
            }
            if (!(d > 0)) {
                return false;
            }

            at(c, c) = std::sqrt(d);
            for (std::size_t r = c + 1; r < n; ++r) {
                double v = at(r, c);
                for (std::size_t k = 0; k < c; ++k) {
                    v -= at(r, k) * at(c, k);
                }
                at(r, c) = v / at(c, c);
            }
        }

        return true;
    }

    template <class V> void solve(V &x) {
        for (std::size_t r = 0; r < n; ++r) {
            for (std::size_t k = 0; k < r; ++k) {
                x[r] -= at(r, k) * x[k];
            }
            x[r] /= at(r, r);
        }
        for (std::size_t r = n; r-- > 0;) {
            for (std::size_t k = r + 1; k < n; ++k) {
                x[r] -= at(k, r) * x[k];
            }
            x[r] /= at(r, r);
        }
    }
};

Parameter &searched(RobotConfig &config, const Dataset &d, std::size_t i) {
    auto &forward = config.tracking[d.forward], &sideways = config.tracking[d.sideways];
    switch (kSearch[i].slot) {
    case Slot::Shared:
        break;
    case Slot::ForwardOffset:
        return forward.offset;
    case Slot::SidewaysOffset:
        return sideways.offset;
    case Slot::ForwardDiameter:
        return forward.diameter;
    case Slot::SidewaysDiameter:
        return sideways.diameter;
    }

    return config.parameters.*kSearch[i].member;
}

const Parameter &searched(const RobotConfig &config, const Dataset &d, std::size_t i) {
    return searched(const_cast<RobotConfig &>(config), d, i);
}

struct WindowFit {
    Normal<kMost> normal; // With this window's own unknowns eliminated
    Motion start;         // Where those unknowns would go
    double cost = 0;
    double squares = 0;
    int residuals = 0;

    // Quick fits keep these to solve the window's start again: its factored equations, and the slopes of every residual
    Normal<kLocal> local;
    std::vector<std::array<double, kStarts>> slopes;
};

// Slope of a least-squares line through rows [from, to]
double slope(const std::vector<double> &t, const std::vector<double> &y, std::size_t from, std::size_t to) {
    const double n = double(to - from + 1);
    double mt = 0, my = 0;
    for (std::size_t k = from; k <= to; ++k) {
        mt += t[k] / n;
        my += y[k] / n;
    }

    double ty = 0, tt = 0;
    for (std::size_t k = from; k <= to; ++k) {
        ty += (t[k] - mt) * (y[k] - my);
        tt += (t[k] - mt) * (t[k] - mt);
    }

    return tt > 0 ? ty / tt : 0;
}

// Between rows, in a straight line
double valueAt(const std::vector<double> &t, const std::vector<double> &y, std::size_t near, double when) {
    std::size_t k = std::clamp<std::size_t>(near, 1, t.size() - 1);
    while (k > 1 && t[k - 1] > when) {
        --k;
    }
    while (k + 1 < t.size() && t[k] < when) {
        ++k;
    }

    return y[k - 1] + (y[k] - y[k - 1]) * (when - t[k - 1]) / (t[k] - t[k - 1]);
}

// Slope at a moment, from a parabola through the rows 50 ms either side, so steady acceleration doesn't bias it
double rateAt(const std::vector<double> &t, const std::vector<double> &y, std::size_t near, double when) {
    std::size_t middle = near;
    while (middle + 1 < t.size() && std::abs(t[middle + 1] - when) < std::abs(t[middle] - when)) {
        ++middle;
    }

    Normal<3> fit;
    std::array<double, 3> x{};
    const std::size_t from = middle >= 5 ? middle - 5 : 0, to = std::min(middle + 5, t.size() - 1);
    for (std::size_t k = from; k <= to; ++k) {
        const double u = (t[k] - when) / 0.05;
        const std::array<double, 3> a{1, u, u * u};
        for (std::size_t i = 0; i < 3; ++i) {
            x[i] += a[i] * (y[k] - y[middle]);
            for (std::size_t j = 0; j < 3; ++j) {
                fit.at(i, j) += a[i] * a[j];
            }
        }
    }
    if (!fit.factor()) {
        return 0;
    }
    fit.solve(x);

    return x[1] / 0.05;
}

// Velocities near a row from the tracking wheels and gyro, with the gyro's bias taken out
Motion measuredMotion(const Dataset &d, const RobotConfig &c, std::size_t row, double bias) {
    const std::size_t from = row >= 4 ? row - 4 : 0, to = std::min(row + 6, d.t.size() - 1);
    const auto &f = c.tracking[d.forward], &s = c.tracking[d.sideways];

    Motion m;
    m.w = (slope(d.t, d.gyro, from, to) - bias) / c.parameters.gyro_scale.value;
    const double a = slope(d.t, d.tracking[d.forward], from, to) * 0.5 * f.diameter.value - f.offset.value * m.w;
    const double b = slope(d.t, d.tracking[d.sideways], from, to) * 0.5 * s.diameter.value - s.offset.value * m.w;

    // The two wheels needn't be exactly square to each other
    const double fc = std::cos(f.direction), fs = std::sin(f.direction);
    const double sc = std::cos(s.direction), ss = std::sin(s.direction);
    const double det = fc * ss - fs * sc;
    m.v = (a * ss - b * fs) / det;
    m.vy = (b * fc - a * sc) / det;

    return m;
}

bool coasts(const Dataset &d, const Window &w) {
    for (std::size_t k = w.begin >= 6 ? w.begin - 6 : 0; k <= w.end; ++k) {
        if (std::isnan(d.volts[kLeftGroup][k]) || std::isnan(d.volts[kRightGroup][k])) {
            return true;
        }
    }

    return false;
}

std::vector<Window> windowsOf(const Dataset &d, double length, Engine engine, bool holdout) {
    std::vector<Window> out;
    for (const auto &s : d.segments) {
        const bool used = holdout ? s.stage == Stage::Holdout
                                  : (s.stage >= Stage::Ramps && s.stage <= Stage::Arcs) || s.stage == Stage::Warm;
        if (!used) {
            continue;
        }

        std::size_t begin = s.begin + 6;
        while (begin < s.end) {
            std::size_t end = begin;
            while (end + 1 < s.end && d.t[end] - d.t[begin] < length - 1e-6) {
                ++end;
            }
            if (d.t[end] - d.t[begin] < length - 1e-6) {
                break;
            }

            // The prediction model takes voltages only
            const Window w{begin, end};
            if (engine == Engine::Plant || !coasts(d, w)) {
                out.push_back(w);
            }
            begin = end;
        }
    }

    return out;
}

const Segment *find(const Dataset &d, Stage stage) {
    for (const auto &s : d.segments) {
        if (s.stage == stage && s.end > s.begin + 10) {
            return &s;
        }
    }

    return nullptr;
}

class Fitter {
  public:
    Fitter(const Dataset &data, const RobotConfig &prior, const FitOptions &options)
        : data_(data), options_(options), prior_(unfitted(data, prior)), config_(prior_) {}

    FitResult run() {
        result_.parameters.clear();
        conditions();
        direct();
        direct_ = config_;
        start();

        windows_ = windowsOf(data_, options_.window, options_.engine, false);
        result_.windows = static_cast<int>(windows_.size());
        if (windows_.size() < 10) {
            result_.error = "too little driving to fit";
            return result_;
        }
        for (const auto &w : windows_) {
            starts_.push_back(measuredMotion(data_, config_, w.begin, bias_));
        }
        measured_ = starts_;
        for (const auto &w : windows_) {
            turning_.push_back(turns(w));
        }

        std::vector<std::size_t> early, all;
        for (std::size_t i = 0; i < kSearch.size(); ++i) {
            if (kSearch[i].plant_only && options_.engine != Engine::Plant) {
                continue;
            }
            if (kSearch[i].warm && warmer_ < kWarmer) {
                continue;
            }
            all.push_back(i);
            if (kSearch[i].early) {
                early.push_back(i);
            }
        }

        solve(early, true);
        joint(all);
        result_.area = data_.measured.area;
        result_.holdout = scoreHoldout(data_, config_, options_);
        result_.config = config_;

        return result_;
    }

  private:
    // An earlier run's values are a good start, but its error bars say nothing about this recording
    static RobotConfig unfitted(const Dataset &data, RobotConfig config) {
        for (std::size_t i = 0; i < kSearch.size(); ++i) {
            searched(config, data, i).status = ParameterStatus::Prior;
        }

        return config;
    }

    Parameter &value(std::size_t search) {
        return searched(config_, data_, search);
    }
    // Where the fit is drawn to: the prior, or what was measured directly
    double centerOf(std::size_t search) const {
        return measuredDirectly(search) ? searched(direct_, data_, search).value : priorOf(search);
    }
    double sigmaOf(std::size_t search) const {
        const auto &p = searched(direct_, data_, search);
        return !measuredDirectly(search) ? kSearch[search].sigma : kSearch[search].ratio ? p.se / p.value : p.se;
    }
    bool measuredDirectly(std::size_t search) const {
        return searched(direct_, data_, search).status == ParameterStatus::Identified;
    }
    double priorOf(std::size_t search) const {
        return searched(prior_, data_, search).value;
    }

    void report(const char *name, const Parameter &p, double prior, std::string reason = {}) {
        result_.parameters.push_back({name, p, prior, std::move(reason)});
    }

    // T0 and the mean battery state
    void conditions() {
        double temperature = 0, n = 0;
        for (const auto &s : data_.segments) {
            for (std::size_t k = s.begin; k < s.end && s.stage >= Stage::Ramps && s.stage <= Stage::Arcs; ++k) {
                temperature += data_.temperature[k];
                ++n;
            }
        }
        result_.temperature = n > 0 ? temperature / n : prior_.motor_settings.reference_temperature;
        config_.motor_settings.reference_temperature = static_cast<float>(result_.temperature);

        double warm = 0, rows = 0;
        for (const auto &s : data_.segments) {
            for (std::size_t k = s.begin; k < s.end && s.stage == Stage::Warm; ++k) {
                warm += data_.temperature[k];
                ++rows;
            }
        }
        warmer_ = n > 0 && rows > 0 ? warm / rows - result_.temperature : 0;
    }

    // Values that tape, wall and standing still give without a model
    void direct() {
        const auto &noise = options_.noise;
        auto &p = config_.parameters;
        const auto identified = [](double value, double se) {
            return Parameter{static_cast<float>(value), static_cast<float>(se), ParameterStatus::Identified};
        };

        if (const auto *still = find(data_, Stage::Still)) {
            bias_ = slope(data_.t, data_.gyro, still->begin, still->end - 1);
        }

        const auto change = [&](const std::vector<double> &y, const Segment &s) { return y[s.end - 1] - y[s.begin]; };
        auto &forward = config_.tracking[data_.forward];
        auto &sideways = config_.tracking[data_.sideways];

        const auto *turns = find(data_, Stage::Turns);
        const double angle = data_.measured.turn_angle;
        if (turns != nullptr && std::abs(angle) > 6) {
            const double seen = change(data_.gyro, *turns) - bias_ * (data_.t[turns->end - 1] - data_.t[turns->begin]);
            p.gyro_scale = identified(seen / angle, noise.square / std::abs(angle));
        }

        // The offsets and the taped distance correct each other, so settle them together
        const auto *distance = find(data_, Stage::Distance);
        const double taped = data_.measured.taped_distance;
        for (int pass = 0; pass < 3; ++pass) {
            if (distance != nullptr && taped > 0.3) {
                const double yaw =
                    (change(data_.gyro, *distance) - bias_ * (data_.t[distance->end - 1] - data_.t[distance->begin])) /
                    p.gyro_scale.value;
                const double rolled = change(data_.tracking[data_.forward], *distance);
                const double travel = taped * std::cos(forward.direction) + forward.offset.value * yaw;
                forward.diameter = identified(2 * travel / rolled, 2 * noise.tape / std::abs(rolled));
            }

            if (turns != nullptr && std::abs(angle) > 6) {
                for (auto *wheel : {&forward, &sideways}) {
                    const int index = wheel == &forward ? data_.forward : data_.sideways;
                    const double rolled = change(data_.tracking[index], *turns) * 0.5 * wheel->diameter.value;

                    // Only a start for the joint fit: a robot that drifts while it spins looks like offset
                    wheel->offset.value = static_cast<float>(rolled / angle);
                }
            }
        }

        battery();
        sensorDelay();
    }

    // Sag against current, with the charge draining steadily
    void battery() {
        Normal<3> fit;
        std::vector<std::size_t> rows;
        for (const auto &s : data_.segments) {
            for (std::size_t k = s.begin; k < s.end && s.stage >= Stage::Ramps && s.stage <= Stage::Arcs; ++k) {
                rows.push_back(k);
            }
        }

        auto &r = config_.parameters.battery_resistance;
        std::array<double, 3> x{};
        double squares = 0;
        for (const auto k : rows) {
            const std::array<double, 3> a{1, data_.t[k] - data_.t[rows.front()], -data_.battery_current[k]};
            for (std::size_t i = 0; i < 3; ++i) {
                x[i] += a[i] * data_.battery_voltage[k];
                for (std::size_t j = 0; j < 3; ++j) {
                    fit.at(i, j) += a[i] * a[j];
                }
            }
        }

        if (rows.size() < 100 || !fit.factor()) {
            return;
        }
        fit.solve(x);

        for (const auto k : rows) {
            const double e = data_.battery_voltage[k] - x[0] - x[1] * (data_.t[k] - data_.t[rows.front()]) +
                             x[2] * data_.battery_current[k];
            squares += e * e;
        }
        std::array<double, 3> unit{0, 0, 1};
        fit.solve(unit);
        const double se = std::sqrt(unit[2] * squares / double(rows.size()));

        result_.battery_voltage = x[0];
        if (x[2] > 0 && x[2] < 1 && se < 0.3 * x[2]) {
            r = {static_cast<float>(x[2]), static_cast<float>(se), ParameterStatus::Identified};
        }
    }

    // Motors stamp their own readings, which dates the rest of what they report
    void sensorDelay() {
        double sum = 0, squares = 0, n = 0;
        for (std::size_t k = 0; k < data_.t.size(); ++k) {
            const double age = data_.t[k] - 0.5 * (data_.shaft_time[0][k] + data_.shaft_time[1][k]);
            sum += age;
            squares += age * age;
            ++n;
        }

        auto &p = config_.parameters.motor_sensor_delay;
        const double mean = sum / n;
        if (mean >= 0 && mean < 0.06) {
            const double spread = std::sqrt(std::max(0.0, squares / n - mean * mean));
            p = {static_cast<float>(mean), static_cast<float>(std::max(spread / std::sqrt(n), 2.5e-4)),
                 ParameterStatus::Identified};
        }
    }

    // Motor constants from Ohm's law while the motors are neither limited nor reversing: V = ke q + R I
    void start() {
        Normal<2> fit;
        std::array<double, 2> x{};
        const auto &motor = config_.motors[0];
        const double gearing = double(motor.cartridge) * motor.ratio;
        double fastest = 0;

        for (const auto &s : data_.segments) {
            if (s.stage < Stage::Ramps || s.stage > Stage::Arcs) {
                continue;
            }
            for (std::size_t k = s.begin + 8; k + 8 < s.end; k += 3) {
                for (std::size_t g = 0; g < kGroups; ++g) {
                    const auto &volts = data_.volts[g];
                    const double q = gearing * slope(data_.shaft_time[g], data_.shaft[g], k - 4, k + 4);
                    fastest = std::max(fastest, std::abs(q));

                    bool steady = std::abs(volts[k]) > 1 && volts[k] * q > 0;
                    for (std::size_t j = k - 8; j <= k + 8 && steady; ++j) {
                        steady = std::abs(volts[j] - volts[k]) < 0.3;
                    }
                    const double amps = data_.current[g][k];
                    if (!steady || amps > 2.1 || std::abs(q) > 0.93 * prior_.parameters.rotor_speed_limit.value) {
                        continue;
                    }

                    const std::array<double, 2> a{std::abs(q), amps};
                    for (std::size_t i = 0; i < 2; ++i) {
                        x[i] += a[i] * std::abs(volts[k]);
                        for (std::size_t j = 0; j < 2; ++j) {
                            fit.at(i, j) += a[i] * a[j];
                        }
                    }
                }
            }
        }

        if (fit.at(1, 1) < 10 || !fit.factor()) {
            return;
        }
        fit.solve(x);

        auto &p = config_.parameters;
        const auto near = [](double value, double prior) { return value > 0.6 * prior && value < 1.6 * prior; };
        if (motor.type == MotorType::W11 && near(x[0], p.back_emf_constant.value) && near(x[1], p.resistance.value)) {
            p.back_emf_constant.value = static_cast<float>(x[0]);
            p.resistance.value = static_cast<float>(x[1]);
        }
    }

    RobotConfig shifted(std::size_t search, double by) const {
        auto c = config_;
        auto &v = searched(c, data_, search).value;
        v = static_cast<float>(kSearch[search].ratio ? v * std::exp(by) : v + by);

        return c;
    }

    // From the current value, in search units
    double moved(std::size_t search, const RobotConfig &to) const {
        const double a = searched(config_, data_, search).value;
        const double b = searched(to, data_, search).value;

        return kSearch[search].ratio ? std::log(b / a) : b - a;
    }

    double costOf(double z, double *weight = nullptr) const {
        const double k = options_.robust, size = std::abs(z);
        if (weight != nullptr) {
            *weight = size <= k ? 1 : k / size;
        }

        return size <= k ? 0.5 * z * z : k * (size - 0.5 * k);
    }

    std::array<double, kOutputs> sigmas() const {
        const auto &n = options_.noise;
        return {n.tracking, n.tracking, n.gyro, n.shaft, n.shaft, n.current, n.current};
    }

    // Residuals of a window with its sensor offsets still free, in sigmas
    void residuals(const RobotConfig &config, std::size_t w, const Motion &start, std::vector<Row> &out) const {
        Path path;
        replay(data_, config, options_.engine, windows_[w], start, path);
        compare(config, w, path, out);
    }

    void compare(const RobotConfig &config, std::size_t w, const Path &path, std::vector<Row> &out) const {
        const auto &window = windows_[w];
        sense(data_, config, window, path, out);

        const auto sigma = sigmas();
        for (std::size_t i = 0; i < out.size(); ++i) {
            // Motors report the size of the current, so noise near zero always reads high
            for (const std::size_t c : {kCurrentLeft, kCurrentRight}) {
                const double z = out[i][c] / sigma[c];
                out[i][c] = sigma[c] * (z * std::erf(z / std::sqrt(2.0)) + 0.7978845608028654 * std::exp(-0.5 * z * z));
            }

            const Row seen = logged(data_, window.begin + i);
            const double drift = bias_ * (data_.t[window.begin + i] - data_.t[window.begin]);
            for (std::size_t c = 0; c < kOutputs; ++c) {
                out[i][c] = (seen[c] - (c == kYaw ? drift : 0) - out[i][c]) / sigma[c];
            }
        }
    }

    // Best offsets for given residuals, then the robust cost
    double settle(std::vector<Row> &r, double *squares = nullptr, int *count = nullptr) const {
        double cost = 0;
        for (std::size_t c = 0; c < kOutputs; ++c) {
            double offset = 0;
            for (int pass = 0; pass < (c < kCurrentLeft ? 4 : 0); ++pass) {
                double sum = 0, total = 0;
                for (std::size_t i = kSkip; i < r.size(); ++i) {
                    double weight = 1;
                    if (pass > 0) {
                        costOf(r[i][c] - offset, &weight);
                    }
                    sum += weight * r[i][c];
                    total += weight;
                }
                offset = sum / total;
            }

            for (std::size_t i = 0; i < r.size(); ++i) {
                r[i][c] -= offset;
                if (i >= kSkip) {
                    cost += costOf(r[i][c]);
                    if (squares != nullptr) {
                        *squares += std::min(r[i][c] * r[i][c], options_.robust * options_.robust);
                        ++*count;
                    }
                }
            }
        }

        return cost;
    }

    bool turns(const Window &w) const {
        double low = 0, high = 0;
        for (std::size_t k = w.begin; k <= w.end; ++k) {
            const double yaw = data_.gyro[k] - data_.gyro[w.begin] - bias_ * (data_.t[k] - data_.t[w.begin]);
            low = std::min(low, yaw);
            high = std::max(high, yaw);
        }

        return high - low > kTurning * options_.noise.gyro;
    }

    double startSigma(std::size_t w, std::size_t j) const {
        const double rows = double(windows_[w].end - windows_[w].begin + 1);
        return j < kStartSigma.size() ? kStartSigma[j] : options_.noise.battery / std::sqrt(rows);
    }

    double startCost(std::size_t w, const Motion &m) const {
        double cost = 0;
        for (std::size_t j = 0; j < kStarts; ++j) {
            const double z = (m.*kStart[j] - measured_[w].*kStart[j]) / startSigma(w, j);
            cost += 0.5 * z * z;
        }

        return cost;
    }

    // The measured start as evidence
    void addStart(std::size_t w, const Motion &m, Normal<kLocal> &local) const {
        for (std::size_t j = 0; j < kStarts; ++j) {
            const double weight = 1 / (startSigma(w, j) * startSigma(w, j));
            local.at(j, j) += weight;
            local.g[j] -= weight * (m.*kStart[j] - measured_[w].*kStart[j]);
        }
    }

    // One window's normal equations, with its own unknowns eliminated
    void linearize(std::size_t w, const std::vector<std::size_t> &active, const std::vector<RobotConfig> &bumped,
                   WindowFit &out) const {
        out = {};
        const std::size_t n = active.size();
        std::vector<Row> base;
        std::array<std::vector<Row>, kMost + kStarts> moved_rows;
        std::array<std::vector<Row>, kMost> lowered_rows;

        const Motion &start = starts_[w];
        Path path;
        replay(data_, config_, options_.engine, windows_[w], start, path);
        compare(config_, w, path, base);

        std::array<bool, kMost> one_sided{};
        for (std::size_t j = 0; j < n; ++j) {
            if (sensorOnly(active[j])) {
                compare(bumped[2 * j], w, path, moved_rows[j]);
                compare(bumped[2 * j + 1], w, path, lowered_rows[j]);
                continue;
            }

            residuals(bumped[2 * j], w, start, moved_rows[j]);
            one_sided[j] = quick_;
            if (!one_sided[j]) {
                residuals(bumped[2 * j + 1], w, start, lowered_rows[j]);
            }
        }

        for (std::size_t j = 0; j < kStarts; ++j) {
            Motion m = start;
            m.*kStart[j] += kStartStep[j];
            residuals(config_, w, m, moved_rows[kMost + j]);
        }

        // The steps actually taken, after rounding to float
        std::array<double, kMost> width{};
        for (std::size_t j = 0; j < n; ++j) {
            width[j] = moved(active[j], bumped[2 * j]) - (one_sided[j] ? 0 : moved(active[j], bumped[2 * j + 1]));
        }

        // Derivatives of the residuals, taken before the offsets change `base`
        for (std::size_t i = 0; i < base.size(); ++i) {
            for (std::size_t c = 0; c < kOutputs; ++c) {
                for (std::size_t j = 0; j < n; ++j) {
                    const bool silent = needsTurning(active[j]) && !turning_[w];
                    const double low = one_sided[j] ? base[i][c] : lowered_rows[j][i][c];
                    moved_rows[j][i][c] = silent ? 0 : (moved_rows[j][i][c] - low) / width[j];
                }
                for (std::size_t j = 0; j < kStarts; ++j) {
                    auto &slope = moved_rows[kMost + j][i][c];
                    slope = (slope - base[i][c]) / kStartStep[j];
                }
            }
        }
        out.cost = settle(base, &out.squares, &out.residuals) + startCost(w, start);

        Normal<kLocal> local;
        std::array<std::array<double, kLocal>, kMost> cross{};
        out.normal.n = n;
        addStart(w, start, local);

        for (std::size_t i = kSkip; i < base.size(); ++i) {
            for (std::size_t c = 0; c < kOutputs; ++c) {
                double weight;
                costOf(base[i][c], &weight);

                // Residual slopes: [parameters | start | this channel's offset]
                std::array<double, kLocal> l{};
                for (std::size_t j = 0; j < kStarts; ++j) {
                    l[j] = moved_rows[kMost + j][i][c];
                }
                if (c < kCurrentLeft) {
                    l[kStarts + c] = -1;
                }

                for (std::size_t a = 0; a < n; ++a) {
                    const double ja = weight * moved_rows[a][i][c];
                    out.normal.g[a] -= ja * base[i][c];
                    for (std::size_t b = 0; b <= a; ++b) {
                        out.normal.at(a, b) += ja * moved_rows[b][i][c];
                    }
                    for (std::size_t b = 0; b < kLocal; ++b) {
                        cross[a][b] += ja * l[b];
                    }
                }
                for (std::size_t a = 0; a < kLocal; ++a) {
                    local.g[a] -= weight * l[a] * base[i][c];
                    for (std::size_t b = 0; b <= a; ++b) {
                        local.at(a, b) += weight * l[a] * l[b];
                    }
                }
            }
        }

        // Schur complement
        if (!local.factor()) {
            return;
        }
        if (quick_) {
            out.local = local;
            out.slopes.resize(base.size() * kOutputs);
            for (std::size_t i = 0; i < base.size(); ++i) {
                for (std::size_t c = 0; c < kOutputs; ++c) {
                    for (std::size_t j = 0; j < kStarts; ++j) {
                        out.slopes[i * kOutputs + c][j] = moved_rows[kMost + j][i][c];
                    }
                }
            }
        }

        auto best = local.g;
        local.solve(best);
        out.start = start;
        for (std::size_t j = 0; j < kStarts; ++j) {
            out.start.*kStart[j] += best[j];
        }
        for (std::size_t a = 0; a < n; ++a) {
            auto x = cross[a];
            local.solve(x);
            for (std::size_t b = 0; b < kLocal; ++b) {
                out.normal.g[a] -= x[b] * local.g[b];
            }
            for (std::size_t c = 0; c <= a; ++c) {
                for (std::size_t b = 0; b < kLocal; ++b) {
                    out.normal.at(a, c) -= x[b] * cross[c][b];
                }
            }
        }
    }

    void each(std::size_t n, const std::function<void(int)> &job) const {
        if (options_.parallel) {
            options_.parallel(static_cast<int>(n), job);
            return;
        }
        for (std::size_t i = 0; i < n; ++i) {
            job(static_cast<int>(i));
        }
    }

    double priorCost(const std::vector<std::size_t> &active, const RobotConfig &config) const {
        double cost = 0;
        for (const auto i : active) {
            const double z = distance(i, config) / sigmaOf(i);
            cost += 0.5 * z * z;
        }

        return cost;
    }

    // From the prior, in search units
    double distance(std::size_t i, const RobotConfig &config) const {
        const double v = searched(config, data_, i).value;
        return kSearch[i].ratio ? std::log(v / centerOf(i)) : v - centerOf(i);
    }

    // Reports progress. False once the fit should end
    bool proceed() {
        constexpr double expected = 30; // Iterations a fit usually takes
        if (result_.complete && options_.progress) {
            result_.complete = options_.progress(std::min(1.0, result_.iterations / expected));
        }

        return result_.complete;
    }

    // Levenberg-Marquardt over the active parameters. Leaves their covariance in covariance_
    void solve(const std::vector<std::size_t> &active, bool rough = false) {
        const std::size_t n = active.size();
        std::vector<WindowFit> parts(windows_.size());
        double damping = 1e-3;
        quick_ = options_.quick;

        for (int iteration = 0; iteration < options_.max_iterations; ++iteration) {
            // The first pass always runs, since the uncertainties come from it
            if (iteration > 0 && !proceed()) {
                break;
            }
            ++result_.iterations;
            std::vector<RobotConfig> bumped;
            for (const auto i : active) {
                // Wide enough that the models' flicker near standstill doesn't pass for information
                const double step = 0.01 * kSearch[i].sigma;
                bumped.push_back(shifted(i, step));
                bumped.push_back(shifted(i, -step));
            }
            each(windows_.size(), [&](int w) { linearize(w, active, bumped, parts[w]); });

            Normal<kMost> total;
            total.n = n;
            double cost = priorCost(active, config_), squares = 0;
            int residual_count = 0;
            for (const auto &part : parts) {
                cost += part.cost;
                squares += part.squares;
                residual_count += part.residuals;
                for (std::size_t a = 0; a < n; ++a) {
                    total.g[a] += part.normal.g[a];
                    for (std::size_t b = 0; b <= a; ++b) {
                        total.at(a, b) += part.normal.at(a, b);
                    }
                }
            }
            for (std::size_t a = 0; a < n; ++a) {
                const double weight = 1 / (sigmaOf(active[a]) * sigmaOf(active[a]));
                total.at(a, a) += weight;
                total.g[a] -= weight * distance(active[a], config_);
            }
            result_.residual = std::sqrt(squares / std::max(1, residual_count));
            covariance_ = total;

            // Try steps until one helps
            bool done = true;
            for (int attempt = 0; attempt < 8; ++attempt) {
                auto damped = total;
                for (std::size_t a = 0; a < n; ++a) {
                    damped.at(a, a) *= 1 + damping;
                }
                auto x = total.g;
                if (!damped.factor()) {
                    damping *= 10;
                    continue;
                }
                damped.solve(x);

                // What the step should gain. 0.005 is a tenth of a standard error; a rough solve only needs a start
                double gain = 0;
                for (std::size_t a = 0; a < n; ++a) {
                    gain += 0.5 * x[a] * total.g[a];
                }
                if (gain < (rough ? 1e-3 * cost : quick_ ? 0.05 : 0.005)) {
                    break;
                }

                auto trial = config_;
                double largest = 0;
                for (std::size_t a = 0; a < n; ++a) {
                    const auto &s = kSearch[active[a]];
                    auto &v = searched(trial, data_, active[a]).value;
                    const double prior = priorOf(active[a]);
                    const double next = s.ratio ? v * std::exp(std::clamp(x[a], -0.5, 0.5)) : v + x[a];
                    v = static_cast<float>(s.ratio ? std::clamp(next, s.low * prior, s.high * prior)
                                                   : std::clamp(next, s.low, s.high));
                    largest = std::max(largest, std::abs(x[a]) / sigmaOf(active[a]));
                }

                // The windows' own unknowns follow at the trial point
                std::vector<double> costs(windows_.size());
                std::vector<Motion> starts(windows_.size());
                each(windows_.size(), [&](int w) {
                    costs[w] = quick_ ? followQuick(trial, w, parts[w], starts[w])
                                      : follow(trial, w, parts[w].start, starts[w]);
                });
                double next = priorCost(active, trial);
                for (const double c : costs) {
                    next += c;
                }

                if (next < cost) {
                    config_ = trial;
                    starts_ = starts;
                    damping = std::max(1e-7, damping * 0.2);
                    done = false;
                    break;
                }
                damping *= 6;
                if (largest < 1e-4) {
                    break;
                }
            }

            if (!done) {
                continue;
            }
            if (!quick_ || rough) {
                break;
            }

            // Quick steps can be refused for their own errors, so only the careful method may call it finished
            unstick(parts);
            quick_ = false;
            damping = 1e-3;
        }
    }

    // Cost of a window at trial parameters, with its start solved again. It must be solved properly: a leftover error
    // here looks like a bad parameter step and stalls the fit
    double follow(const RobotConfig &trial, std::size_t w, const Motion &guess, Motion &best) const {
        // From the last good start or the linear guess, whichever is better
        std::vector<Row> rows;
        best = starts_[w];
        residuals(trial, w, best, rows);
        double cost = settle(rows) + startCost(w, best);
        residuals(trial, w, guess, rows);
        const double guessed = settle(rows) + startCost(w, guess);
        if (guessed < cost) {
            best = guess;
            cost = guessed;
        }
        cost = solveStart(trial, w, best, cost);

        // Worse than noise explains: it may be stuck on a wrong start, so try the measured one too
        const double expected = 0.5 * double((rows.size() - kSkip) * kOutputs);
        if (cost > 1.5 * expected) {
            Motion other = measured_[w];
            residuals(trial, w, other, rows);
            const double from = solveStart(trial, w, other, settle(rows) + startCost(w, other));
            if (from < cost) {
                best = other;
                cost = from;
            }
        }

        return cost;
    }

    // The same from slopes at the last parameters, so each pass costs one replay instead of six
    double followQuick(const RobotConfig &trial, std::size_t w, const WindowFit &part, Motion &best) const {
        std::vector<Row> rows, next_rows;
        best = part.start;
        residuals(trial, w, best, rows);
        double cost = settle(rows) + startCost(w, best);

        for (int pass = 0; pass < 3 && !part.slopes.empty(); ++pass) {
            Normal<kLocal> evidence;
            addStart(w, best, evidence);
            auto x = evidence.g;
            for (std::size_t i = kSkip; i < rows.size(); ++i) {
                for (std::size_t c = 0; c < kOutputs; ++c) {
                    double weight;
                    costOf(rows[i][c], &weight);
                    for (std::size_t j = 0; j < kStarts; ++j) {
                        x[j] -= weight * part.slopes[i * kOutputs + c][j] * rows[i][c];
                    }
                }
            }

            const auto pull = x;
            auto local = part.local;
            local.solve(x);

            Motion m = best;
            double gain = 0;
            for (std::size_t j = 0; j < kStarts; ++j) {
                m.*kStart[j] += x[j];
                gain += 0.5 * x[j] * pull[j];
            }
            if (gain < 1e-3) {
                break;
            }

            residuals(trial, w, m, next_rows);
            const double next = settle(next_rows) + startCost(w, m);
            if (next >= cost) {
                break;
            }
            best = m;
            cost = next;
            rows.swap(next_rows);
        }

        // Worse than noise explains, and than before the step: the old slopes no longer fit
        const double expected = 0.5 * double((rows.size() - kSkip) * kOutputs);
        if (cost > std::max(1.5 * expected, part.cost)) {
            cost = solveStart(trial, w, best, cost, 1);
        }

        return cost;
    }

    // Solves every window's start properly, since quick steps can leave some stuck where they bias the fit
    void unstick(const std::vector<WindowFit> &parts) {
        std::vector<double> gains(windows_.size());
        std::vector<Motion> starts(windows_.size());
        each(windows_.size(), [&](int w) { gains[w] = parts[w].cost - follow(config_, w, parts[w].start, starts[w]); });

        for (std::size_t w = 0; w < windows_.size(); ++w) {
            if (gains[w] > 0) {
                starts_[w] = starts[w];
            }
        }
    }

    // Gauss-Newton on a window's start. Returns its cost there
    double solveStart(const RobotConfig &trial, std::size_t w, Motion &best, double cost, int passes = 8) const {
        std::vector<Row> base, next_rows;
        std::array<std::vector<Row>, kStarts> bumped;

        for (int pass = 0; pass < passes; ++pass) {
            residuals(trial, w, best, base);
            for (std::size_t j = 0; j < kStarts; ++j) {
                Motion m = best;
                m.*kStart[j] += kStartStep[j];
                residuals(trial, w, m, bumped[j]);
                for (std::size_t i = 0; i < base.size(); ++i) {
                    for (std::size_t c = 0; c < kOutputs; ++c) {
                        bumped[j][i][c] = (bumped[j][i][c] - base[i][c]) / kStartStep[j];
                    }
                }
            }
            settle(base);

            Normal<kLocal> local;
            addStart(w, best, local);
            for (std::size_t i = kSkip; i < base.size(); ++i) {
                for (std::size_t c = 0; c < kOutputs; ++c) {
                    double weight;
                    costOf(base[i][c], &weight);

                    std::array<double, kLocal> l{};
                    for (std::size_t j = 0; j < kStarts; ++j) {
                        l[j] = bumped[j][i][c];
                    }
                    if (c < kCurrentLeft) {
                        l[kStarts + c] = -1;
                    }

                    for (std::size_t a = 0; a < kLocal; ++a) {
                        local.g[a] -= weight * l[a] * base[i][c];
                        for (std::size_t b = 0; b <= a; ++b) {
                            local.at(a, b) += weight * l[a] * l[b];
                        }
                    }
                }
            }
            if (!local.factor()) {
                break;
            }
            auto x = local.g;
            local.solve(x);

            // Halve the step until it helps
            double gain = 0;
            for (double share = 1; share > 0.02; share *= 0.5) {
                Motion m = best;
                for (std::size_t j = 0; j < kStarts; ++j) {
                    m.*kStart[j] += share * x[j];
                }

                residuals(trial, w, m, next_rows);
                const double next = settle(next_rows) + startCost(w, m);
                if (next < cost) {
                    gain = cost - next;
                    best = m;
                    cost = next;
                    break;
                }
            }
            if (gain < 1e-4) {
                break;
            }
        }

        return cost;
    }

    // The joint fit, dropping parameters that the data says too little about
    void joint(std::vector<std::size_t> active) {
        std::vector<std::pair<std::size_t, std::string>> dropped;
        std::array<double, kMost> se{};

        for (;;) {
            solve(active);

            // Uncertainty grows with whatever the model leaves unexplained
            auto inverse = covariance_;
            const double inflate = std::max(1.0, result_.residual);
            if (!inverse.factor()) {
                result_.error = "the fit has no unique answer";
                return;
            }
            for (std::size_t a = 0; a < active.size(); ++a) {
                std::array<double, kMost> unit{};
                unit[a] = 1;
                inverse.solve(unit);
                se[a] = std::sqrt(unit[a]) * inflate;
            }

            // Return the worst offender to its prior and refit the rest
            std::optional<std::size_t> worst;
            double worst_share = options_.keep;
            std::string reason;
            for (std::size_t a = 0; a < active.size(); ++a) {
                const auto &s = kSearch[active[a]];
                const double v = value(active[a]).value, prior = priorOf(active[a]);
                const double low = s.ratio ? s.low * prior : s.low, high = s.ratio ? s.high * prior : s.high;
                const double margin = 1e-4 * (high - low);
                const bool limit = v <= low + margin || v >= high - margin;
                const double share = limit ? 10 : measuredDirectly(active[a]) ? 0 : se[a] / s.sigma;
                if (share > worst_share) {
                    worst_share = share;
                    worst = a;
                    reason = limit ? "ran into its limit" : "not excited enough";
                }
            }
            if (!worst) {
                break;
            }

            const std::size_t index = active[*worst];
            value(index) = searched(prior_, data_, index);
            dropped.emplace_back(index, reason);
            active.erase(active.begin() + static_cast<std::ptrdiff_t>(*worst));
        }

        for (std::size_t a = 0; a < active.size(); ++a) {
            auto &p = value(active[a]);
            p.se = static_cast<float>(kSearch[active[a]].ratio ? se[a] * p.value : se[a]);
            if (kSearch[active[a]].warm) {
                // Both temperatures are rounded, which no amount of driving averages out
                p.se = static_cast<float>(std::hypot(p.se, p.value * kTemperatureStep / std::sqrt(6.0) / warmer_));
            }
            p.status = ParameterStatus::Identified;
        }

        const auto why = [&](std::size_t i) {
            for (const auto &[index, reason] : dropped) {
                if (index == i) {
                    return reason;
                }
            }

            if (kSearch[i].warm && warmer_ < kWarmer) {
                return std::string(warmer_ == 0 ? "no warm repeat" : "the motors barely warmed up");
            }

            return std::string(kSearch[i].plant_only && options_.engine != Engine::Plant ? "needs the PC fit" : "");
        };

        for (std::size_t i = 0; i < kSearch.size(); ++i) {
            if (kSearch[i].member == nullptr) {
                const auto slot = kSearch[i].slot;
                const bool forward = slot == Slot::ForwardOffset || slot == Slot::ForwardDiameter;
                const bool offset = slot == Slot::ForwardOffset || slot == Slot::SidewaysOffset;
                const auto &wheel = config_.tracking[forward ? data_.forward : data_.sideways];
                const std::string name =
                    (offset ? "tracking_offset_" : "tracking_diameter_") + std::string(wheel.name.data());
                report(name.c_str(), value(i), priorOf(i), why(i));
            }
        }

        // In the contract's order, with a reason for everything left alone
        for (const auto &info : kParameterInfo) {
            const auto is = [&](std::size_t i) {
                return kSearch[i].member != nullptr && kSearch[i].member == info.member;
            };
            for (std::size_t i = 0; i < kSearch.size(); ++i) {
                if (!is(i)) {
                    continue;
                }

                report(info.name, value(i), priorOf(i), why(i));
            }
        }
    }

    const Dataset &data_;
    const FitOptions &options_;
    const RobotConfig prior_;
    RobotConfig config_;
    RobotConfig direct_; // After direct(), before any fit
    FitResult result_;

    bool quick_ = false; // Taking shortcuts now
    double bias_ = 0;    // rad/s, of the gyro
    double warmer_ = 0;  // C, the warm repeat above the other runs
    std::vector<Window> windows_;
    std::vector<char> turning_;             // Per window
    std::vector<Motion> starts_, measured_; // Per window: fitted, and from the sensors
    Normal<kMost> covariance_;
};
} // namespace

FitResult fit(const Dataset &data, const RobotConfig &prior, const FitOptions &options) {
    if (!data.error.empty()) {
        FitResult failed;
        failed.error = data.error;
        failed.config = prior;
        return failed;
    }

    return Fitter(data, prior, options).run();
}

Holdout scoreHoldout(const Dataset &d, const RobotConfig &config, const FitOptions &options) {
    double bias = 0;
    if (const auto *still = find(d, Stage::Still)) {
        bias = slope(d.t, d.gyro, still->begin, still->end - 1);
    }

    const auto &f = config.tracking[d.forward], &s = config.tracking[d.sideways];
    const double fc = std::cos(f.direction), fs = std::sin(f.direction);
    const double sc = std::cos(s.direction), ss = std::sin(s.direction);
    const double det = fc * ss - fs * sc;

    // Each sensor is read as late as it lags, between rows, so the reading matches the moment it is compared with
    const double rolled_late = config.parameters.tracking_delay.value, turned_late = config.parameters.imu_delay.value;

    Holdout out;
    std::vector<Row> rows;
    std::vector<std::array<double, 3>> path;
    for (const auto &w : windowsOf(d, 1.0, options.engine, true)) {
        if (w.end + 12 >= d.t.size()) {
            continue;
        }

        const double scale = config.parameters.gyro_scale.value;
        const auto along = [&](double a, double b) { return (a * ss - b * fs) / det; };
        const auto across = [&](double a, double b) { return (b * fc - a * sc) / det; };

        Motion start;
        start.w = (rateAt(d.t, d.gyro, w.begin, d.t[w.begin] + turned_late) - bias) / scale;
        const double a0 =
            rateAt(d.t, d.tracking[d.forward], w.begin, d.t[w.begin] + rolled_late) * 0.5 * f.diameter.value -
            f.offset.value * start.w;
        const double b0 =
            rateAt(d.t, d.tracking[d.sideways], w.begin, d.t[w.begin] + rolled_late) * 0.5 * s.diameter.value -
            s.offset.value * start.w;
        start.v = along(a0, b0);
        start.vy = across(a0, b0);
        simulate(d, config, options.engine, w, start, rows, &path);

        double x = 0, y = 0, yaw = 0, driven = 0;
        for (std::size_t k = w.begin; k < w.end; ++k) {
            const double from = d.t[k], to = d.t[k + 1];
            const auto change = [&](const std::vector<double> &v, double late) {
                return valueAt(d.t, v, k + 1, to + late) - valueAt(d.t, v, k, from + late);
            };
            const double turn = (change(d.gyro, turned_late) - bias * (to - from)) / scale;
            const double a =
                change(d.tracking[d.forward], rolled_late) * 0.5 * f.diameter.value - f.offset.value * turn;
            const double b =
                change(d.tracking[d.sideways], rolled_late) * 0.5 * s.diameter.value - s.offset.value * turn;

            const double middle = yaw + 0.5 * turn;
            x += std::cos(middle) * along(a, b) - std::sin(middle) * across(a, b);
            y += std::sin(middle) * along(a, b) + std::cos(middle) * across(a, b);
            yaw += turn;
            driven += std::hypot(along(a, b), across(a, b));
        }

        const auto &end = path.back();
        const double position = std::hypot(end[0] - x, end[1] - y) / std::max(driven, 0.3);
        out.position += position * position;
        out.heading += (end[2] - yaw) * (end[2] - yaw);
        ++out.windows;
    }

    if (out.windows > 0) {
        out.position = std::sqrt(out.position / out.windows);
        out.heading = std::sqrt(out.heading / out.windows);
    }

    return out;
}

} // namespace fire::sysid
