#pragma once
// The prediction model: what the brain fits with and an MPC will solve over (docs/contract/model.md). Derived from the
// plant by solving wheel slip away, so it is smooth and takes 10 to 25 ms steps. Every coefficient comes from the
// shared parameters.
//
// - Shaft inertia folds into the body's mass matrix.
// - The slip that carries each side's force becomes a creep speed between the shaft and the floor.
// - Scrub is summed wheel by wheel, with load shifted by the acceleration the motors and the turn ask for.
//
// Motor delay is not in here: pass the voltages that act during the step, i.e. the commands from motor_delay ago.
#include "fire/math.hpp"
#include "fire/motor.hpp"
#include "fire/robot_config.hpp"

#include <algorithm>
#include <array>

namespace fire {

template <class T> struct PredictionState {
    T x{}, y{}, yaw{}; // World frame; yaw is not wrapped
    T v{}, w{}, vy{};  // Body frame, at the origin
};

// One step and its derivatives. States are ordered as in PredictionState, inputs left then right.
template <class T> struct Jacobians {
    PredictionState<T> next;
    Matrix<T, 6, 6> state;
    Matrix<T, 6, 2> input;
};

// What the hardware allows at a state. step() rounds these off smoothly; an MPC should stay inside them.
// Each `*_slope` is that limit's exact derivative in [v, w] at the state, so the limit is about
// value + slope[0] (v' - v) + slope[1] (w' - w) nearby. The rest depend on neither.
template <class T> struct SideLimits {
    T voltage_min{}, voltage_max{}; // Supply, current and traction together
    T speed{};                      // m/s at the wheels, the firmware's speed limit
    T force{};                      // N at the floor before the wheels break loose
    std::array<T, 2> voltage_min_slope{}, voltage_max_slope{}, force_slope{};
};

template <class T> struct Limits {
    std::array<SideLimits<T>, kGroups> side{};
    T lateral_accel{}; // m/s^2. Turning with |v w| above this slides the robot sideways
};

// What the two sides do to the floor during a step, for diagnostics and the fit's current channel.
template <class T> struct SideLoad {
    T shaft_speed{}; // rad/s
    T force{};       // N, before shaft inertia
    T supply{};      // V, after sag
    T current{};     // A per motor, averaged over the side by torque
};

template <class T> class PredictionModel {
  public:
    // Check the config with validate() first.
    explicit PredictionModel(const RobotConfig &config)
        : PredictionModel(config, config.motor_settings.reference_temperature, config.nominal_battery) {}

    // Motor temperature in C, and the battery's no-load voltage.
    PredictionModel(const RobotConfig &config, double temperature, double battery_voltage);

    // `now`, if given, gets what sides() returns at `s`, which the step works out anyway
    PredictionState<T> step(const PredictionState<T> &s, T left, T right, T dt,
                            std::array<SideLoad<T>, kGroups> *now = nullptr) const {
        return advance<T>(s, left, right, dt, now);
    }

    void linearize(const PredictionState<T> &s, T left, T right, T dt, Jacobians<T> &out) const;
    Limits<T> limits(const PredictionState<T> &s) const;

    // Shaft speeds and forces at a state
    std::array<SideLoad<T>, kGroups> sides(const PredictionState<T> &s, T left, T right) const {
        std::array<SideLoad<T>, kGroups> out;
        forces<T>({s.v, s.w, s.vy}, {left, right}, T(0), &out);

        return out;
    }

  private:
    // Motors that share gearing, type and side act as one
    struct MotorClass {
        MotorConstants<T> constants;
        T count{};
    };

    struct Side {
        std::array<MotorClass, kMaxDriveMotors> motors{};
        int motor_count = 0;

        T radius{}, inverse_radius{}; // Wheel travel per rad of the shaft
        T y{};                        // Load-weighted
        T friction{}, viscous{};
        T force_per_amp{}; // N at the floor with 1 A in every motor
        T folded_mass{};   // Shaft inertia as mass at the floor, kg
    };

    struct Wheel {
        T x{}, y{};
        T load{};             // N, standing still
        T load_x{}, load_y{}; // N per m/s^2 of acceleration
        T lateral_friction{}, lateral_stiffness{};
        std::uint8_t group = 0;
    };

    template <class S> struct Pull {
        S force{}, slope{}, current{};
    };

    // tanh(a) for friction, with a slope for the implicit solve
    template <class S> struct Friction {
        S value{}, slope{};
    };

    // Forces [fx, mz, fy], and the stiff part of minus their slope in [v, w, vy]: symmetric, never negative
    template <class S> struct Forces {
        Vector<S, 3> force{};
        S vv{}, vw{}, ww{}, wy{}, yy{};
    };

    template <class S> static Friction<S> friction(const S &a, const S &change, const S &stop);
    template <class S> Pull<S> pull(const Side &side, const S &voltage, const S &speed) const;
    template <class S> Vector<S, 3> accelerate(const Vector<S, 3> &force) const;
    template <class S>
    Forces<S> forces(const Vector<S, 3> &u, const Vector<S, kGroups> &volts, const T &dt,
                     std::array<SideLoad<S>, kGroups> *out = nullptr) const;
    template <class S>
    PredictionState<S> advance(const PredictionState<S> &s, const S &left, const S &right, const T &dt,
                               std::array<SideLoad<S>, kGroups> *now = nullptr) const;
    template <class S> Limits<S> limitsAt(const S &v, const S &w) const;

    std::array<Side, kGroups> sides_{};
    std::array<Wheel, kMaxDriveWheels> wheels_{};
    int wheel_count_ = 0;

    static constexpr T square(T x) {
        return x * x;
    }

    T mass_{}, gravity_{}, com_x_{}, com_y_{};
    Matrix<T, 3, 3> mass_matrix_; // On [v, w, vy], shaft inertia included
    Matrix<T, 3, 3> mass_inverse_;
    T friction_{}, slip_compliance_{};
    T rolling_resistance_{};
    T max_voltage_{};
    T supply_{}, battery_resistance_{};
    SmoothingSettings smoothing_;
};

//============================= Implementation =============================//

template <class T>
PredictionModel<T>::PredictionModel(const RobotConfig &config, double temperature, double battery_voltage)
    : smoothing_(config.smoothing) {
    const double gravity = config.gravity;
    const auto &p = config.parameters;
    const double m = p.mass.value, cx = p.com_x.value, cy = p.com_y.value;

    // Static loads, and how acceleration shifts them, on a plane across the wheels
    Matrix<double, 3, 3> moments;
    for (int i = 0; i < config.wheel_count; ++i) {
        const Vector<double, 3> basis{1, config.wheels[i].x, config.wheels[i].y};
        for (std::size_t r = 0; r < 3; ++r) {
            for (std::size_t c = 0; c < 3; ++c) {
                moments(r, c) += basis[r] * basis[c];
            }
        }
    }
    moments(1, 1) += 1e-9;
    moments(2, 2) += 1e-9;

    const Lu<double, 3> plane(moments);
    const double height = p.com_height.value;
    const auto still = plane.solve(Vector<double, 3>{m * gravity, m * gravity * cx, m * gravity * cy});
    const auto along = plane.solve(Vector<double, 3>{0, -m * height, 0});
    const auto across = plane.solve(Vector<double, 3>{0, 0, -m * height});

    const std::array<double, kGroups> scale{p.wheel_radius_scale_left.value, p.wheel_radius_scale_right.value};
    std::array<double, kGroups> load{}, radius{}, y{};
    const double mu = p.tire_friction.value;

    wheel_count_ = config.wheel_count;
    for (int i = 0; i < wheel_count_; ++i) {
        const auto &from = config.wheels[i];
        const auto at = [&](const Vector<double, 3> &c) { return c[0] + c[1] * from.x + c[2] * from.y; };
        const double mu_y = from.type == WheelType::Omni ? std::min(double(p.omni_lateral_friction.value), mu) : mu;

        auto &w = wheels_[i];
        w.x = T(from.x);
        w.y = T(from.y);
        w.load = T(at(still));
        w.load_x = T(at(along));
        w.load_y = T(at(across));
        w.lateral_friction = T(mu_y);
        w.lateral_stiffness = T(p.tire_cornering_stiffness.value / mu_y);
        w.group = from.group;

        const double weight = std::max(1e-3, at(still));
        load[from.group] += weight;
        radius[from.group] += weight * from.radius * from.ratio * scale[from.group];
        y[from.group] += weight * from.y;
    }

    // Mass on [v, w, vy]: the body's, plus each side's shaft inertia at its contact line
    Matrix<double, 3, 3> mass;
    mass.data = {m, -m * cy, 0, -m * cy, p.yaw_inertia.value + m * (cx * cx + cy * cy), m * cx, 0, m * cx, m};

    const std::array<float, kGroups> friction{p.friction_torque_left.value, p.friction_torque_right.value};
    const std::array<float, kGroups> viscous{p.viscous_friction_left.value, p.viscous_friction_right.value};
    for (std::size_t g = 0; g < kGroups; ++g) {
        auto &side = sides_[g];
        radius[g] /= load[g];
        y[g] /= load[g];

        side.radius = T(radius[g]);
        side.inverse_radius = T(1 / radius[g]);
        side.y = T(y[g]);
        side.friction = T(friction[g]);
        side.viscous = T(viscous[g]);

        const double folded = p.drive_inertia.value / (radius[g] * radius[g]);
        side.folded_mass = T(folded);
        mass(0, 0) += folded;
        mass(0, 1) -= folded * y[g];
        mass(1, 0) -= folded * y[g];
        mass(1, 1) += folded * y[g] * y[g];
    }

    for (std::size_t i = 0; i < mass.data.size(); ++i) {
        mass_matrix_.data[i] = T(mass.data[i]);
    }

    const Lu<double, 3> lu(mass);
    for (std::size_t c = 0; c < 3; ++c) {
        Vector<double, 3> unit{};
        unit[c] = 1;

        const auto column = lu.solve(unit);
        for (std::size_t r = 0; r < 3; ++r) {
            mass_inverse_(r, c) = T(column[r]);
        }
    }

    for (int i = 0; i < config.motor_count; ++i) {
        const auto &motor = config.motors[i];
        auto &side = sides_[motor.group];

        int match = 0;
        for (; match < side.motor_count; ++match) {
            const auto &other = side.motors[match].constants;
            const auto c = motorConstants<T>(config, motor, temperature);
            if (other.torque == c.torque && other.back_emf == c.back_emf) {
                break;
            }
        }

        if (match == side.motor_count) {
            side.motors[side.motor_count++].constants = motorConstants<T>(config, motor, temperature);
            side.motors[match].constants.current_limit *= T(deratingLevel(config.motor_settings, temperature));
        }
        side.motors[match].count += T(1);
        side.force_per_amp += side.motors[match].constants.torque * side.inverse_radius;
    }

    mass_ = T(m);
    gravity_ = T(gravity);
    com_x_ = T(cx);
    com_y_ = T(cy);
    friction_ = T(mu);
    slip_compliance_ = T(mu / p.tire_slip_stiffness.value);
    rolling_resistance_ = T(p.rolling_resistance.value);
    max_voltage_ = T(config.motor_settings.max_voltage);
    battery_resistance_ = T(p.battery_resistance.value);
    supply_ = T(battery_voltage - p.battery_resistance.value * config.idle_current);
}

// The slope for the solve is the tangent with two corrections. `change` is how far the motors are about to move `a`: it
// flattens the slope, since friction that breaks loose within a step would otherwise look like a wall. `stop` is how
// far friction alone can move `a`: inside twice that, the chord to the origin joins in, so friction can bring the robot
// to rest but never past it.
template <class T>
template <class S>
typename PredictionModel<T>::template Friction<S> PredictionModel<T>::friction(const S &a, const S &change,
                                                                               const S &stop) {
    using std::sqrt, std::tanh;

    const S one = S(T(1));
    const S t = tanh(a), a2 = a * a;
    const S reach = a2 / (one + T(4) * stop * stop);
    const S chord = one / (sqrt(one + a2) * (one + reach * reach)); // tanh(a) / a, rounded

    return {t, (one - t * t + t * t * chord) / sqrt(one + change * change)};
}

// Force of one side's motors at the floor, at a shaft speed.
template <class T>
template <class S>
typename PredictionModel<T>::template Pull<S> PredictionModel<T>::pull(const Side &side, const S &voltage,
                                                                       const S &speed) const {
    Pull<S> out;
    for (int i = 0; i < side.motor_count; ++i) {
        const auto &m = side.motors[i];
        const auto at = motorCurrent<S>(m.constants, voltage, speed, m.constants.current_limit);
        const T per_amp = m.count * m.constants.torque * side.inverse_radius;

        out.force += per_amp * at.current;
        out.slope += per_amp * at.slope;
        out.current += m.count * smoothAbs<S>(at.current, S(m.constants.current_width));
    }

    return out;
}

// Accelerations [v', w', vy'] from forces [fx, mz, fy].
template <class T> template <class S> Vector<S, 3> PredictionModel<T>::accelerate(const Vector<S, 3> &force) const {
    Vector<S, 3> rate;
    for (std::size_t r = 0; r < 3; ++r) {
        rate[r] = mass_inverse_(r, 0) * force[0] + mass_inverse_(r, 1) * force[1] + mass_inverse_(r, 2) * force[2];
    }

    return rate;
}

// Forces at velocities u = [v, w, vy], for a step of dt.
template <class T>
template <class S>
typename PredictionModel<T>::template Forces<S>
PredictionModel<T>::forces(const Vector<S, 3> &u, const Vector<S, kGroups> &volts, const T &dt,
                           std::array<SideLoad<S>, kGroups> *out) const {
    using std::sqrt, std::tanh;

    const S &v = u[0], &w = u[1], &vy = u[2];
    const S one = S(T(1)), slip_speed = S(T(smoothing_.slip_speed));
    const S most = S(T(smoothing_.friction_most)), corner = S(T(smoothing_.friction_corner));
    const T half = T(0.5);
    const T inverse_slip_speed = T(1) / T(smoothing_.slip_speed);
    const T inverse_friction_speed = T(1) / T(smoothing_.friction_speed);

    const auto limited = [&](const S &volt, const S &supply) {
        // The lesser of the firmware's limit and the supply
        const S width = S(T(smoothing_.voltage));
        const S available = half * (S(max_voltage_) + supply - smoothAbs<S>(S(max_voltage_) - supply, width));

        return smoothClamp<S>(volt, available, width);
    };

    // Coriolis and centripetal terms of the body
    const S spin = mass_ * w;
    const Vector<S, 3> carried{spin * (vy + com_x_ * w), -(spin * (com_x_ * v + com_y_ * vy)),
                               -(spin * (v - com_y_ * w))};

    // First guess: no creep, no sag and no scrub
    std::array<S, kGroups> ground, free_speed, shaft_drag;
    std::array<Pull<S>, kGroups> guess;
    Vector<S, 3> force = carried;
    S drawn(T(0));
    for (std::size_t g = 0; g < kGroups; ++g) {
        const auto &side = sides_[g];
        ground[g] = v - side.y * w;
        free_speed[g] = side.inverse_radius * ground[g];
        guess[g] = pull<S>(side, limited(volts[g], S(supply_)), free_speed[g]);
        shaft_drag[g] = (side.friction * side.inverse_radius) * tanh(inverse_friction_speed * free_speed[g]) +
                        (side.viscous * side.inverse_radius) * free_speed[g];

        const S net = guess[g].force - shaft_drag[g];
        force[0] += net;
        force[1] += -(side.y * net);
        drawn += guess[g].current;
    }
    const S supply = S(supply_) - battery_resistance_ * drawn;

    auto rate = accelerate<S>(force);
    const Vector<S, 3> coming{dt * rate[0], dt * rate[1], dt * rate[2]};

    // Wheel loads and how hard each wheel is dragged sideways
    const S ax = rate[0] - w * vy;
    const S ay = v * w;
    std::array<S, kMaxDriveWheels> load, stiffness;
    std::array<Friction<S>, kMaxDriveWheels> sideways;
    std::array<S, kGroups> side_load{};
    for (int i = 0; i < wheel_count_; ++i) {
        const auto &wheel = wheels_[i];
        const S raw = S(wheel.load) + wheel.load_x * ax + wheel.load_y * ay;
        load[i] = half * (raw + smoothAbs<S>(raw, S(T(smoothing_.load))));
        side_load[wheel.group] += load[i];

        const S cvx = v - wheel.y * w;
        const S cvy = vy + wheel.x * w;
        stiffness[i] = S(wheel.lateral_stiffness) / smoothAbs<S>(cvx, slip_speed);
        sideways[i] = friction<S>(stiffness[i] * cvy, stiffness[i] * (coming[2] + wheel.x * coming[1]),
                                  (wheel.lateral_friction * gravity_ * dt) * stiffness[i]);

        const S lateral = wheel.lateral_friction * load[i] * sideways[i].value;
        force[2] += -lateral;
        force[1] += -(wheel.x * lateral);
    }

    // What reaches the floor is the motors' force less what spins up the shafts. `used` is its share of the friction
    rate = accelerate<S>(force);
    std::array<S, kGroups> floor_accel, used, stretch{};
    for (std::size_t g = 0; g < kGroups; ++g) {
        const auto &side = sides_[g];
        floor_accel[g] = rate[0] - side.y * rate[1];

        const S floor = guess[g].force - shaft_drag[g] - side.folded_mass * floor_accel[g];
        used[g] = smoothClamp<S>(floor / (friction_ * side_load[g]), most, corner);
    }

    // Driving hard leaves less of the friction ellipse for scrub, and the reverse
    Forces<S> total;
    total.force = carried;
    for (int i = 0; i < wheel_count_; ++i) {
        const auto &wheel = wheels_[i];
        const S &share = used[wheel.group];
        const S over = sideways[i].value * sideways[i].value / (one - share * share);
        const S squeeze = sqrt(half * (over + one + smoothAbs<S>(over - one, S(T(smoothing_.friction_limit)))));
        stretch[wheel.group] += load[i] * squeeze;

        const S grip = wheel.lateral_friction * load[i] / squeeze;
        const S lateral = grip * sideways[i].value;
        total.force[2] += -lateral;
        total.force[1] += -(wheel.x * lateral);

        const S slope = grip * sideways[i].slope * stiffness[i];
        total.yy += slope;
        total.wy += wheel.x * slope;
        total.ww += (wheel.x * wheel.x) * slope;
    }

    // The shaft runs ahead of the floor by the creep that carries the force. One Newton step, since more creep means
    // less force
    for (std::size_t g = 0; g < kGroups; ++g) {
        const auto &side = sides_[g];
        const S inverse_load = one / side_load[g];
        const S t = smoothClamp<S>(used[g] * stretch[g] * inverse_load, most, corner);
        const S t2 = t * t;
        const S slip = slip_compliance_ * t * (one + t2 * (S(T(1.0 / 3)) + T(0.2) * t2)); // atanh
        const S pace = smoothAbs<S>(ground[g], slip_speed);

        // Slip is relative to the faster of shaft and floor, which is the shaft when driving
        const S driving = half * (slip * ground[g] / pace + smoothAbs<S>(slip, S(T(smoothing_.creep))));
        const S gain = (slip_compliance_ * side.inverse_radius / friction_) * pace * guess[g].slope * inverse_load;
        const S settle = one / (one - gain);
        const S speed = free_speed[g] + side.inverse_radius * slip * pace * settle / (one - driving);

        const auto actual = pull<S>(side, limited(volts[g], supply), speed);
        const S ahead = side.inverse_radius * (coming[0] - side.y * coming[1]);
        const auto dry = friction<S>(
            inverse_friction_speed * speed, inverse_friction_speed * ahead,
            S(inverse_friction_speed * dt * side.friction * square(side.inverse_radius) / mass_matrix_(0, 0)));
        const S net = actual.force - (side.friction * side.inverse_radius) * dry.value -
                      (side.viscous * side.inverse_radius) * speed;

        const S grip = friction_ * side_load[g] + side.folded_mass * smoothAbs<S>(floor_accel[g], one);
        const auto roll = friction<S>(inverse_slip_speed * ground[g], (inverse_slip_speed * side.radius) * ahead,
                                      S(inverse_slip_speed * dt * rolling_resistance_ * gravity_));
        const S along = smoothClamp<S>(net, grip, T(smoothing_.traction_limit) * grip) -
                        rolling_resistance_ * side_load[g] * roll.value;

        total.force[0] += along;
        total.force[1] += -(side.y * along);

        // Motor damping counts in full even past the traction limit, which only makes the solve more cautious
        const S shaft = (side.friction * side.inverse_radius * inverse_friction_speed) * dry.slope +
                        S(side.viscous * side.inverse_radius) + smoothAbs<S>(actual.slope, S(T(1e-3)));
        const S slope = side.inverse_radius * shaft * settle +
                        (rolling_resistance_ * inverse_slip_speed) * side_load[g] * roll.slope;
        total.vv += slope;
        total.vw += -(side.y * slope);
        total.ww += (side.y * side.y) * slope;

        if (out != nullptr) {
            (*out)[g] = {speed, net, supply, actual.force / S(side.force_per_amp)};
        }
    }

    return total;
}

// ROS2 Rosenbrock: second order whatever matrix the solve uses, and L-stable for the stiff slopes in it. Positions
// follow by the trapezoid rule.
template <class T>
template <class S>
PredictionState<S> PredictionModel<T>::advance(const PredictionState<S> &s, const S &left, const S &right, const T &dt,
                                               std::array<SideLoad<S>, kGroups> *now) const {
    using std::cos, std::sin;
    const T one = T(1);

    const Vector<S, 3> u{s.v, s.w, s.vy};
    const auto first = forces<S>(u, {left, right}, dt, now);

    // L D L^T factors of mass + gamma dt slope, which is positive definite
    const T reach = T(1.7071067811865475) * dt; // gamma = 1 + 1/sqrt(2)
    const auto &m = mass_matrix_;
    const S inverse_0 = one / (S(m(0, 0)) + reach * first.vv);
    const S a10 = S(m(1, 0)) + reach * first.vw;
    const S l10 = a10 * inverse_0;
    const S l20 = m(2, 0) * inverse_0;
    const S inverse_1 = one / (S(m(1, 1)) + reach * first.ww - l10 * a10);
    const S a21 = S(m(2, 1)) + reach * first.wy - l20 * a10;
    const S l21 = a21 * inverse_1;
    const S inverse_2 = one / (S(m(2, 2)) + reach * first.yy - m(2, 0) * l20 - l21 * a21);

    const auto solve = [&](const Vector<S, 3> &b) {
        const S y1 = b[1] - l10 * b[0];
        const S y2 = b[2] - l20 * b[0] - l21 * y1;

        Vector<S, 3> x;
        x[2] = y2 * inverse_2;
        x[1] = y1 * inverse_1 - l21 * x[2];
        x[0] = b[0] * inverse_0 - l10 * x[1] - l20 * x[2];

        return x;
    };
    const auto k1 = solve(first.force);

    auto second = forces<S>({u[0] + dt * k1[0], u[1] + dt * k1[1], u[2] + dt * k1[2]}, {left, right}, dt).force;
    for (std::size_t r = 0; r < 3; ++r) {
        second[r] = second[r] - T(2) * (m(r, 0) * k1[0] + m(r, 1) * k1[1] + m(r, 2) * k1[2]);
    }
    const auto k2 = solve(second);

    Vector<S, 3> next;
    for (std::size_t i = 0; i < 3; ++i) {
        next[i] = u[i] + dt * (T(1.5) * k1[i] + T(0.5) * k2[i]);
    }

    const T half = T(0.5) * dt;
    const S along = half * (u[0] + next[0]);
    const S turn = half * (u[1] + next[1]);
    const S across = half * (u[2] + next[2]);
    const S yaw = s.yaw + T(0.5) * turn;
    const S c = cos(yaw), sn = sin(yaw);

    PredictionState<S> out;
    out.x = s.x + c * along - sn * across;
    out.y = s.y + sn * along + c * across;
    out.yaw = s.yaw + turn;
    out.v = next[0];
    out.w = next[1];
    out.vy = next[2];

    return out;
}

template <class T>
void PredictionModel<T>::linearize(const PredictionState<T> &s, T left, T right, T dt, Jacobians<T> &out) const {
    // Position and yaw only shift and rotate the step, so dual numbers are needed for the velocities and inputs alone
    using D = Dual<T, 5>;
    PredictionState<D> seeded;
    seeded.v = D::variable(s.v, 0);
    seeded.w = D::variable(s.w, 1);
    seeded.vy = D::variable(s.vy, 2);
    seeded.yaw = D(s.yaw);

    const auto r = advance<D>(seeded, D::variable(left, 3), D::variable(right, 4), dt);
    const std::array<const D *, 6> rows{&r.x, &r.y, &r.yaw, &r.v, &r.w, &r.vy};

    out.state = {};
    for (std::size_t i = 0; i < 6; ++i) {
        for (std::size_t j = 0; j < 3; ++j) {
            out.state(i, 3 + j) = rows[i]->d[j];
        }
        out.input(i, 0) = rows[i]->d[3];
        out.input(i, 1) = rows[i]->d[4];
    }

    out.state(0, 0) = out.state(1, 1) = out.state(2, 2) = T(1);
    out.state(0, 2) = -r.y.v;
    out.state(1, 2) = r.x.v;

    out.next = {s.x + r.x.v, s.y + r.y.v, r.yaw.v, r.v.v, r.w.v, r.vy.v};
}

template <class T> Limits<T> PredictionModel<T>::limits(const PredictionState<T> &s) const {
    using D = Dual<T, 2>;
    const auto at = limitsAt<D>(D::variable(s.v, 0), D::variable(s.w, 1));

    Limits<T> out;
    out.lateral_accel = at.lateral_accel.v;
    for (std::size_t g = 0; g < kGroups; ++g) {
        const auto &from = at.side[g];
        auto &to = out.side[g];
        to.voltage_min = from.voltage_min.v;
        to.voltage_max = from.voltage_max.v;
        to.speed = from.speed.v;
        to.force = from.force.v;
        to.voltage_min_slope = from.voltage_min.d;
        to.voltage_max_slope = from.voltage_max.d;
        to.force_slope = from.force.d;
    }

    return out;
}

template <class T> template <class S> Limits<S> PredictionModel<T>::limitsAt(const S &v, const S &w) const {
    Limits<S> out;
    std::array<S, kGroups> load{};
    for (int i = 0; i < wheel_count_; ++i) {
        out.lateral_accel += S(wheels_[i].lateral_friction * wheels_[i].load / mass_);
        load[wheels_[i].group] += std::max(S(T(0)), S(wheels_[i].load) + wheels_[i].load_y * v * w);
    }

    // Sag at full current on both sides, the worst case
    T full = 0;
    for (const auto &each : sides_) {
        for (int i = 0; i < each.motor_count; ++i) {
            full += each.motors[i].count * each.motors[i].constants.current_limit;
        }
    }
    const S available = S(std::min(T(12), supply_ - battery_resistance_ * full));

    for (std::size_t g = 0; g < kGroups; ++g) {
        const auto &side = sides_[g];
        const S speed = (v - side.y * w) * side.inverse_radius;

        auto &limit = out.side[g];
        limit.voltage_min = -available;
        limit.voltage_max = available;
        limit.speed = S(side.motor_count > 0 ? T(1e9) : T(0));
        limit.force = friction_ * load[g];

        for (int i = 0; i < side.motor_count; ++i) {
            const auto &m = side.motors[i].constants;
            // Traction ignores what the shafts' inertia takes, so it errs low
            const S drop = std::min(S(m.current_limit), limit.force / side.force_per_amp) / m.conductance;
            limit.voltage_min = std::max(limit.voltage_min, m.back_emf * speed - drop);
            limit.voltage_max = std::min(limit.voltage_max, m.back_emf * speed + drop);
            limit.speed = std::min(limit.speed, S(m.speed_limit * side.radius));
        }
    }

    return out;
}

} // namespace fire
