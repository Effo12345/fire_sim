// Plant: Fossen-form 3-DOF rigid body driven by slip-based wheel forces, with two geared shaft groups.
//
// Wheel slip is very stiff (about 10 us), so each substep advances the five velocities [vx, vy, w, W_left, W_right]
// with a two-stage Rosenbrock step, halving the substep (deterministically, up to max_refinement times) while the
// embedded error estimate is too large. Positions follow by the trapezoid rule. Load transfer uses low-passed
// accelerations, and battery sag uses the current, of the previous substep.
#include "fire/plant.hpp"

#include <algorithm>
#include <cmath>

namespace fire {
namespace {
using Vec5 = Vector<double, 5>;
using Dual5 = Dual<double, 5>;

constexpr double kGamma = 1.7071067811865475; // 1 + 1/sqrt(2)

// Error weights per velocity: m/s for the body, rad/s for yaw and the shafts
constexpr Vec5 kAbsolute{1e-5, 1e-5, 1e-4, 1e-3, 1e-3};
constexpr double kRelative = 1e-4;

template <class T> T larger(const T &a, const T &b) {
    return a < b ? b : a;
}

Matrix<double, 3, 3> inverse(const Matrix<double, 3, 3> &a) {
    const Lu<double, 3> lu(a);

    Matrix<double, 3, 3> out;
    for (std::size_t c = 0; c < 3; ++c) {
        Vector<double, 3> unit{};
        unit[c] = 1;

        const auto column = lu.solve(unit);
        for (std::size_t r = 0; r < 3; ++r) {
            out(r, c) = column[r];
        }
    }

    return out;
}

Vec5 velocities(const PlantState &s) {
    return {s.vx, s.vy, s.w, s.speed[kLeftGroup], s.speed[kRightGroup]};
}
} // namespace

template <class T> struct Plant::Forces {
    std::array<T, kMaxDriveWheels> slip{};
};

Plant::Plant(const RobotConfig &config, const PlantSettings &settings) : config_(config), settings_(settings) {
    const auto &p = config_.parameters;
    open_circuit_ = config_.nominal_battery;

    friction_ = {p.friction_torque_left.value, p.friction_torque_right.value};
    viscous_ = {p.viscous_friction_left.value, p.viscous_friction_right.value};
    radius_scale_ = {p.wheel_radius_scale_left.value, p.wheel_radius_scale_right.value};

    // The body's mass matrix at the origin, with the center of mass at (cx, cy)
    const double m = p.mass.value, cx = p.com_x.value, cy = p.com_y.value;
    Matrix<double, 3, 3> mass;
    mass.data = {m, 0, -m * cy, 0, m, m * cx, -m * cy, m * cx, p.yaw_inertia.value + m * (cx * cx + cy * cy)};
    mass_inverse_ = inverse(mass);

    // Loads N = a + b x + c y. A tiny ridge keeps this solvable when the wheels share one axle
    Matrix<double, 3, 3> moments;
    for (int i = 0; i < config_.wheel_count; ++i) {
        const Vector<double, 3> basis{1, config_.wheels[i].x, config_.wheels[i].y};
        for (std::size_t r = 0; r < 3; ++r) {
            for (std::size_t c = 0; c < 3; ++c) {
                moments(r, c) += basis[r] * basis[c];
            }
        }
    }
    moments(1, 1) += 1e-9;
    moments(2, 2) += 1e-9;
    load_inverse_ = inverse(moments);

    reset({});
}

void Plant::reset(const Pose &pose) {
    history_ = {};
    newest_ = 0;
    output_ = {};
    com_ax_ = com_ay_ = 0;
    external_ = {};
    supply_ = open_circuit_ - config_.parameters.battery_resistance.value * config_.idle_current;

    state_ = {};
    state_.pose = pose;
    updateLoads();
    output_.battery_voltage = supply_;
    output_.battery_current = config_.idle_current;
}

void Plant::setState(const PlantState &state) {
    state_ = state;
    output_.diverged = false;
    com_ax_ = com_ay_ = 0;
    updateLoads();
}

void Plant::setBatteryVoltage(double open_circuit) {
    open_circuit_ = open_circuit;
}

// Static weight plus transfer from the center of mass's acceleration, on a plane across the wheels
void Plant::updateLoads() {
    const auto &p = config_.parameters;
    const double m = p.mass.value, g = config_.gravity, height = p.com_height.value;
    const Vector<double, 3> target{m * g, m * (g * p.com_x.value - com_ax_ * height),
                                   m * (g * p.com_y.value - com_ay_ * height)};

    Vector<double, 3> plane{};
    for (std::size_t r = 0; r < 3; ++r) {
        for (std::size_t c = 0; c < 3; ++c) {
            plane[r] += load_inverse_(r, c) * target[c];
        }
    }

    double total = 0;
    for (int i = 0; i < config_.wheel_count; ++i) {
        const auto &w = config_.wheels[i];
        load_[i] = std::max(0.0, plane[0] + plane[1] * w.x + plane[2] * w.y);
        total += load_[i];
    }

    // A lifted wheel's share goes to the others
    for (int i = 0; i < config_.wheel_count; ++i) {
        load_[i] *= m * g / total;
    }
}

void Plant::prepareDrives(std::span<const MotorInput> motors, double dt) {
    newest_ = (newest_ + 1) % kHistory;
    auto &latest = history_[newest_];
    latest = {};
    for (std::size_t i = 0; i < std::min<std::size_t>(motors.size(), config_.motor_count); ++i) {
        latest[i] = motors[i];
    }

    // A delay between two whole ticks mixes the commands on either side
    const double ticks = std::min(config_.parameters.motor_delay.value / dt, double(kHistory - 2));
    const auto whole = static_cast<std::size_t>(ticks);
    const auto &newer = history_[(newest_ + kHistory - whole) % kHistory];
    const auto &older = history_[(newest_ + kHistory - whole - 1) % kHistory];

    for (int i = 0; i < config_.motor_count; ++i) {
        auto &d = drives_[i];
        const double temperature = latest[i].temperature;

        d.constants = motorConstants<double>(config_, config_.motors[i], temperature);
        d.input = {newer[i], older[i]};
        d.mix = ticks - double(whole);
        d.limit = std::min(d.constants.current_limit, std::max(0.0, latest[i].current_limit)) *
                  deratingLevel(config_.motor_settings, temperature);
    }
}

template <class T> T Plant::current(const Drive &drive, const T &speed) const {
    const auto at = [&](const MotorInput &input) {
        if (input.mode == MotorInput::Mode::Coast) {
            return T(0);
        }

        const double available = std::min(double(config_.motor_settings.max_voltage), std::max(0.0, supply_));
        const double volts =
            input.mode == MotorInput::Mode::Brake ? 0 : std::clamp(input.voltage, -available, available);

        return motorCurrent<T>(drive.constants, T(volts), speed, drive.limit).current;
    };

    const auto &[newer, older] = drive.input;
    if (drive.mix <= 0 || (newer.mode == older.mode && newer.voltage == older.voltage)) {
        return at(newer);
    }

    return T(1 - drive.mix) * at(newer) + T(drive.mix) * at(older);
}

// Generalized accelerations [vx', vy', w', W_left', W_right'] at velocities u.
template <class T> Vector<T, 5> Plant::accel(const Vector<T, 5> &u, Forces<T> *out) const {
    using std::abs, std::sqrt, std::tanh;

    const auto &p = config_.parameters;
    const double slip_speed = config_.smoothing.slip_speed;
    const T &vx = u[0], &vy = u[1], &w = u[2];

    // External force, turned into the body frame
    const double c = std::cos(state_.pose.yaw), s = std::sin(state_.pose.yaw);
    T fx(external_.fx * c + external_.fy * s);
    T fy(external_.fy * c - external_.fx * s);
    T mz(external_.mz);

    // Motors and shaft friction
    std::array<T, kGroups> torque{};
    for (int i = 0; i < config_.motor_count; ++i) {
        const auto group = config_.motors[i].group;
        torque[group] += T(drives_[i].constants.torque) * current(drives_[i], u[3 + group]);
    }

    for (std::size_t g = 0; g < kGroups; ++g) {
        const T &speed = u[3 + g];
        torque[g] += -(T(friction_[g]) * tanh(speed / T(config_.smoothing.friction_speed)) + T(viscous_[g]) * speed);
    }

    for (int i = 0; i < config_.wheel_count; ++i) {
        const auto &wheel = config_.wheels[i];
        if (load_[i] <= 0) {
            continue;
        }

        // Contact velocity, then slip ratio and slip angle
        const double lever = wheel.radius * radius_scale_[wheel.group] * wheel.ratio;
        const T cvx = vx - T(wheel.y) * w;
        const T cvy = vy + T(wheel.x) * w;
        const T rolling = T(lever) * u[3 + wheel.group];
        const T slip = (rolling - cvx) / larger(larger(abs(rolling), abs(cvx)), T(slip_speed));
        const T alpha = cvy / larger(abs(cvx), T(slip_speed));

        const double mu = p.tire_friction.value;
        const double mu_y = wheel.type == WheelType::Omni ? std::min(double(p.omni_lateral_friction.value), mu) : mu;
        T along = tanh(T(p.tire_slip_stiffness.value / mu) * slip);
        T across = -tanh(T(p.tire_cornering_stiffness.value / mu_y) * alpha);

        // Together they stay inside the friction ellipse
        const T used = along * along + across * across;
        if (used > T(1)) {
            const T scale = T(1) / sqrt(used);
            along = along * scale;
            across = across * scale;
        }

        const T drive = T(mu * load_[i]) * along;
        const T lateral = T(mu_y * load_[i]) * across;
        const T forward = drive - T(config_.parameters.rolling_resistance.value * load_[i]) * tanh(cvx / T(slip_speed));

        fx += forward;
        fy += lateral;
        mz += T(wheel.x) * lateral - T(wheel.y) * forward;
        torque[wheel.group] += -(T(lever) * drive);

        if (out != nullptr) {
            out->slip[i] = slip;
        }
    }

    // M nu' = tau - C(nu) nu
    const double m = p.mass.value, cx = p.com_x.value, cy = p.com_y.value;
    const T carried_x = vx - T(cy) * w; // Center of mass velocity
    const T carried_y = vy + T(cx) * w;
    const T rx = fx + T(m) * w * carried_y;
    const T ry = fy - T(m) * w * carried_x;
    const T rz = mz - T(m) * w * (T(cx) * vx + T(cy) * vy);

    Vector<T, 5> rate;
    for (std::size_t r = 0; r < 3; ++r) {
        rate[r] = T(mass_inverse_(r, 0)) * rx + T(mass_inverse_(r, 1)) * ry + T(mass_inverse_(r, 2)) * rz;
    }

    for (std::size_t g = 0; g < kGroups; ++g) {
        rate[3 + g] = torque[g] / T(p.drive_inertia.value);
    }

    return rate;
}

void Plant::step(std::span<const MotorInput> motors, const Wrench &external, double dt) {
    prepareDrives(motors, dt);
    external_ = external;

    const int substeps = std::max(1, static_cast<int>(std::ceil(dt / settings_.substep - 1e-9)));
    for (int i = 0; i < substeps && !output_.diverged; ++i) {
        substep(dt / substeps, 0);
    }

    updateOutput();
}

// One substep of length h; splits itself in half while the embedded error estimate is too large
void Plant::substep(double h, int depth) {
    if (output_.diverged) {
        return;
    }

    const Vec5 u = velocities(state_);
    Vector<Dual5, 5> seeded;
    for (std::size_t i = 0; i < 5; ++i) {
        seeded[i] = Dual5::variable(u[i], i);
    }
    const auto linear = accel<Dual5>(seeded, nullptr);

    // ROS2 Rosenbrock (Verwer et al.): second order, L-stable; u + h k1 is the embedded first-order solution
    Vec5 f;
    Matrix<double, 5, 5> system;
    for (std::size_t r = 0; r < 5; ++r) {
        f[r] = linear[r].v;
        for (std::size_t c = 0; c < 5; ++c) {
            system(r, c) = (r == c ? 1.0 : 0.0) - kGamma * h * linear[r].d[c];
        }
    }

    const Lu<double, 5> lu(system);
    const Vec5 k1 = lu.solve(f);

    Vec5 probe;
    for (std::size_t i = 0; i < 5; ++i) {
        probe[i] = u[i] + h * k1[i];
    }

    Vec5 second = accel<double>(probe, nullptr);
    for (std::size_t i = 0; i < 5; ++i) {
        second[i] -= 2 * k1[i];
    }
    const Vec5 k2 = lu.solve(second);

    Vec5 next, delta;
    double error = 0;
    bool finite = !lu.singular();
    for (std::size_t i = 0; i < 5; ++i) {
        delta[i] = h * (1.5 * k1[i] + 0.5 * k2[i]);
        next[i] = u[i] + delta[i];
        finite = finite && std::isfinite(next[i]);
        error = std::max(error, std::abs(0.5 * h * (k1[i] + k2[i])) / (kAbsolute[i] + kRelative * std::abs(next[i])));
    }

    if ((!finite || error > 1) && depth < settings_.max_refinement) {
        ++output_.refinements;
        substep(h / 2, depth + 1);
        substep(h / 2, depth + 1);
        return;
    }

    // Out of refinements: hold the last finite pose rather than commit NaN
    if (!finite) {
        const auto pose = state_.pose;
        const auto angle = state_.angle;
        state_ = {};
        state_.pose = pose;
        state_.angle = angle;
        output_.diverged = true;
        return;
    }

    // Positions by the trapezoid rule over the substep
    const double vx = 0.5 * (u[0] + next[0]), vy = 0.5 * (u[1] + next[1]), w = 0.5 * (u[2] + next[2]);
    const double yaw = state_.pose.yaw + 0.5 * h * w;
    state_.pose.x += h * (std::cos(yaw) * vx - std::sin(yaw) * vy);
    state_.pose.y += h * (std::sin(yaw) * vx + std::cos(yaw) * vy);
    state_.pose.yaw += h * w;

    state_.vx = next[0];
    state_.vy = next[1];
    state_.w = next[2];
    for (std::size_t g = 0; g < kGroups; ++g) {
        state_.angle[g] += 0.5 * h * (u[3 + g] + next[3 + g]);
        state_.speed[g] = next[3 + g];
    }

    state_.ax = delta[0] / h - w * vy;
    state_.ay = delta[1] / h + w * vx;
    state_.yaw_accel = delta[2] / h;

    // The center of mass's acceleration feeds the next substep's loads
    const auto &p = config_.parameters;
    const double ax = state_.ax - state_.yaw_accel * p.com_y.value - w * w * p.com_x.value;
    const double ay = state_.ay + state_.yaw_accel * p.com_x.value - w * w * p.com_y.value;
    const double lag = config_.load_filter_time;
    const double filter = lag > 0 ? -std::expm1(-h / lag) : 1.0;
    com_ax_ += filter * (ax - com_ax_);
    com_ay_ += filter * (ay - com_ay_);
    updateLoads();

    // So does the battery's sag
    double total = config_.idle_current;
    for (int i = 0; i < config_.motor_count; ++i) {
        total += std::abs(current<double>(drives_[i], state_.speed[config_.motors[i].group]));
    }
    supply_ = open_circuit_ - p.battery_resistance.value * total;
    output_.battery_current = total;
}

void Plant::updateOutput() {
    for (int i = 0; i < config_.motor_count; ++i) {
        const auto &motor = config_.motors[i];
        output_.motor_current[i] = current<double>(drives_[i], state_.speed[motor.group]);
        output_.motor_torque[i] = output_.motor_current[i] * drives_[i].constants.torque / motor.ratio;
    }

    Forces<double> forces;
    accel<double>(velocities(state_), &forces);
    output_.wheel_slip = forces.slip;
    output_.wheel_load = load_;
    output_.battery_voltage = supply_;
}

void Plant::applyImpulse(Vec2 point, Vec2 impulse) {
    const double c = std::cos(state_.pose.yaw), s = std::sin(state_.pose.yaw);
    const double jx = c * impulse.x + s * impulse.y;
    const double jy = c * impulse.y - s * impulse.x;
    const double jz = (point.x - state_.pose.x) * impulse.y - (point.y - state_.pose.y) * impulse.x;

    const auto change = [&](std::size_t r) {
        return mass_inverse_(r, 0) * jx + mass_inverse_(r, 1) * jy + mass_inverse_(r, 2) * jz;
    };
    state_.vx += change(0);
    state_.vy += change(1);
    state_.w += change(2);
}

double Plant::kineticEnergy() const {
    const auto &p = config_.parameters;
    const double com_vx = state_.vx - p.com_y.value * state_.w;
    const double com_vy = state_.vy + p.com_x.value * state_.w;

    double energy =
        0.5 * p.mass.value * (com_vx * com_vx + com_vy * com_vy) + 0.5 * p.yaw_inertia.value * state_.w * state_.w;
    for (const double speed : state_.speed) {
        energy += 0.5 * p.drive_inertia.value * speed * speed;
    }

    return energy;
}

} // namespace fire
