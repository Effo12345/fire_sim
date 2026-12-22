#pragma once
// The skid model: the prediction model's state plus both shaft speeds, so wheels can spin up or lock against the floor
// in hard launches and reversals. Its forces are the plant's, wheel by wheel, with every sharp corner rounded. It takes
// the prediction model's 10 to 25 ms steps, in a few fixed substeps that split only when they run away.
//
// Experimental (B3). It lives in this header and in sysid's Engine::Skid only, so deleting both removes it.
//
// Motor delay is not in here: pass the voltages that act during the step.
#include "fire/math.hpp"
#include "fire/motor.hpp"
#include "fire/prediction.hpp"
#include "fire/robot_config.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <type_traits>

namespace fire {

template <class T> struct SkidState {
    T x{}, y{}, yaw{}; // World frame; yaw is not wrapped
    T v{}, w{}, vy{};  // Body frame, at the origin
    T left{}, right{}; // Shaft group speeds, rad/s
};

// Solver settings, kept out of robot.toml like the plant's.
struct SkidSettings {
    int substeps = 2;       // Per step. One 10 ms step misses the plant in some windows; two 5 ms ones don't
    int max_refinement = 3; // Times a substep may halve itself when its error estimate is too large
    // Error allowed in one substep's velocities, as for the plant: absolute in [v, w, vy, left, right] plus relative.
    // Looser than the plant's. Sideways speed is tight, or omni robots can stall in a slide at 25 ms steps
    std::array<double, 5> absolute{0.002, 0.005, 0.0005, 0.5, 0.5};
    double relative = 0.02;
};

// One step and its derivatives. States are ordered as in SkidState, inputs left then right.
template <class T> struct SkidJacobians {
    SkidState<T> next;
    Matrix<T, 8, 8> state;
    Matrix<T, 8, 2> input;
};

template <class T> class SkidModel {
  public:
    // Check the config with validate() first.
    explicit SkidModel(const RobotConfig &config, const SkidSettings &settings = {})
        : SkidModel(config, config.motor_settings.reference_temperature, config.nominal_battery, settings) {}

    // Motor temperature in C, and the battery's no-load voltage.
    SkidModel(const RobotConfig &config, double temperature, double battery_voltage,
              const SkidSettings &settings = {});

    // `now`, if given, gets what sides() returns at `s`
    SkidState<T> step(const SkidState<T> &s, T left, T right, T dt,
                      std::array<SideLoad<T>, kGroups> *now = nullptr) const {
        return advance<T>(s, left, right, dt, now);
    }

    // Exact, except where a substep splits itself, which moves the step a little
    void linearize(const SkidState<T> &s, T left, T right, T dt, SkidJacobians<T> &out) const;

    // The prediction model's limits, which ignore the shafts
    Limits<T> limits(const SkidState<T> &s) const {
        return light_.limits({s.x, s.y, s.yaw, s.v, s.w, s.vy});
    }

    std::array<SideLoad<T>, kGroups> sides(const SkidState<T> &s, T left, T right) const;

    // Shaft speeds that roll with the floor
    void roll(SkidState<T> &s) const {
        s.left = (s.v - sides_[0].y * s.w) * sides_[0].inverse_radius;
        s.right = (s.v - sides_[1].y * s.w) * sides_[1].inverse_radius;
    }

  private:
    using Velocities = Vector<T, 5>; // [v, w, vy, left, right]

    struct MotorClass {
        MotorConstants<T> constants;
        T count{};
    };

    struct Side {
        std::array<MotorClass, kMaxDriveMotors> motors{};
        int motor_count = 0;
        T inverse_radius{}, y{}; // Load-weighted, for roll()
        T friction{}, viscous{};
        T torque_per_amp{}; // Group torque with 1 A in every motor
    };

    struct Wheel {
        T x{}, y{}, lever{};
        T load{}, load_x{}, load_y{}; // N standing still, and per m/s^2 of acceleration
        T mu_y{};
        std::uint8_t group = 0;
    };

    template <class S> using Loads = std::array<S, kMaxDriveWheels>;

    template <class S> static T value(const S &x) {
        if constexpr (std::is_same_v<S, T>) {
            return x;
        } else {
            return x.v;
        }
    }

    // `Solve`: for the step's matrix only, see the wheels
    template <class S, bool Solve = false, class L>
    Vector<S, 5> rates(const Vector<S, 5> &u, const Vector<S, kGroups> &volts, const Loads<L> &load,
                       std::array<SideLoad<S>, kGroups> *out = nullptr) const;
    template <class S> Loads<S> loads(const Vector<S, 5> &u, const Vector<S, kGroups> &volts) const;
    template <class S>
    void substep(Vector<S, 5> &u, S &x, S &y, S &yaw, const Vector<S, kGroups> &volts, const T &h, int depth) const;
    template <class S>
    SkidState<S> advance(const SkidState<S> &s, const S &left, const S &right, const T &dt,
                         std::array<SideLoad<S>, kGroups> *now = nullptr) const;

    PredictionModel<T> light_;
    SkidSettings settings_;
    std::array<Side, kGroups> sides_{};
    std::array<Wheel, kMaxDriveWheels> wheels_{};
    int wheel_count_ = 0;

    Matrix<T, 3, 3> mass_inverse_; // On [v, w, vy], body only
    T mass_{}, com_x_{}, com_y_{}, weight_{};
    T mu_{}, slip_gain_{}, corner_gain_{};
    T inverse_shaft_inertia_{};
    T rolling_resistance_{}, max_voltage_{}, supply_{}, battery_resistance_{};
    SmoothingSettings smoothing_;
};

//============================= Implementation =============================//

template <class T>
SkidModel<T>::SkidModel(const RobotConfig &config, double temperature, double battery_voltage,
                        const SkidSettings &settings)
    : light_(config, temperature, battery_voltage), settings_(settings), smoothing_(config.smoothing) {
    const auto &p = config.parameters;
    const double m = p.mass.value, cx = p.com_x.value, cy = p.com_y.value;

    // Static loads, and how acceleration shifts them, on a plane across the wheels, as in the prediction model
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
    const double height = p.com_height.value, gravity = config.gravity;
    const auto still = plane.solve(Vector<double, 3>{m * gravity, m * gravity * cx, m * gravity * cy});
    const auto along = plane.solve(Vector<double, 3>{0, -m * height, 0});
    const auto across = plane.solve(Vector<double, 3>{0, 0, -m * height});

    const std::array<double, kGroups> scale{p.wheel_radius_scale_left.value, p.wheel_radius_scale_right.value};
    const double mu = p.tire_friction.value;
    std::array<double, kGroups> load{}, radius{}, y{};

    wheel_count_ = config.wheel_count;
    for (int i = 0; i < wheel_count_; ++i) {
        const auto &from = config.wheels[i];
        const auto at = [&](const Vector<double, 3> &c) { return c[0] + c[1] * from.x + c[2] * from.y; };
        const double lever = from.radius * from.ratio * scale[from.group];

        auto &w = wheels_[i];
        w.x = T(from.x);
        w.y = T(from.y);
        w.lever = T(lever);
        w.load = T(at(still));
        w.load_x = T(at(along));
        w.load_y = T(at(across));
        w.mu_y = T(from.type == WheelType::Omni ? std::min(double(p.omni_lateral_friction.value), mu) : mu);
        w.group = from.group;

        const double weight = std::max(1e-3, at(still));
        load[from.group] += weight;
        radius[from.group] += weight * lever;
        y[from.group] += weight * from.y;
    }

    Matrix<double, 3, 3> mass;
    mass.data = {m, -m * cy, 0, -m * cy, p.yaw_inertia.value + m * (cx * cx + cy * cy), m * cx, 0, m * cx, m};
    const Lu<double, 3> lu(mass);
    for (std::size_t c = 0; c < 3; ++c) {
        Vector<double, 3> unit{};
        unit[c] = 1;

        const auto column = lu.solve(unit);
        for (std::size_t r = 0; r < 3; ++r) {
            mass_inverse_(r, c) = T(column[r]);
        }
    }

    const std::array<float, kGroups> friction{p.friction_torque_left.value, p.friction_torque_right.value};
    const std::array<float, kGroups> viscous{p.viscous_friction_left.value, p.viscous_friction_right.value};
    for (std::size_t g = 0; g < kGroups; ++g) {
        sides_[g].inverse_radius = T(load[g] / radius[g]);
        sides_[g].y = T(y[g] / load[g]);
        sides_[g].friction = T(friction[g]);
        sides_[g].viscous = T(viscous[g]);
    }

    for (int i = 0; i < config.motor_count; ++i) {
        const auto &motor = config.motors[i];
        auto &side = sides_[motor.group];
        const auto c = motorConstants<T>(config, motor, temperature);

        int match = 0;
        for (; match < side.motor_count; ++match) {
            const auto &other = side.motors[match].constants;
            if (other.torque == c.torque && other.back_emf == c.back_emf) {
                break;
            }
        }

        if (match == side.motor_count) {
            side.motors[side.motor_count++].constants = c;
            side.motors[match].constants.current_limit *= T(deratingLevel(config.motor_settings, temperature));
        }
        side.motors[match].count += T(1);
        side.torque_per_amp += c.torque;
    }

    mass_ = T(m);
    com_x_ = T(cx);
    com_y_ = T(cy);
    weight_ = T(m * gravity);
    mu_ = T(mu);
    slip_gain_ = T(p.tire_slip_stiffness.value / mu);
    corner_gain_ = T(p.tire_cornering_stiffness.value);
    inverse_shaft_inertia_ = T(1 / p.drive_inertia.value);
    rolling_resistance_ = T(p.rolling_resistance.value);
    max_voltage_ = T(config.motor_settings.max_voltage);
    battery_resistance_ = T(p.battery_resistance.value);
    supply_ = T(battery_voltage - p.battery_resistance.value * config.idle_current);
}

// Accelerations [v', w', vy', left', right'] at velocities u, with wheel loads held.
template <class T>
template <class S, bool Solve, class L>
Vector<S, 5> SkidModel<T>::rates(const Vector<S, 5> &u, const Vector<S, kGroups> &volts, const Loads<L> &load,
                                 std::array<SideLoad<S>, kGroups> *out) const {
    using std::sqrt, std::tanh;

    const S &v = u[0], &w = u[1], &vy = u[2];
    const T half = T(0.5);
    const S slip_speed = S(T(smoothing_.slip_speed));
    const T inverse_slip_speed = T(1) / T(smoothing_.slip_speed);
    const T inverse_friction_speed = T(1) / T(smoothing_.friction_speed);

    // The plant's max(a, b), rounded over the slip speed
    const auto larger = [&](const S &a, const S &b) { return half * (a + b + smoothAbs<S>(a - b, slip_speed)); };
    const auto limited = [&](const S &volt, const S &supply) {
        const S width = S(T(smoothing_.voltage));
        const S available = half * (S(max_voltage_) + supply - smoothAbs<S>(S(max_voltage_) - supply, width));

        return smoothClamp<S>(volt, available, width);
    };

    // Motor currents, then again after the sag they cause
    const auto currents = [&](const S &supply, std::array<S, kGroups> &torque) {
        S drawn(T(0));
        for (std::size_t g = 0; g < kGroups; ++g) {
            const auto &side = sides_[g];
            torque[g] = S(T(0));
            for (int i = 0; i < side.motor_count; ++i) {
                const auto &m = side.motors[i];
                const auto at = motorCurrent<S>(m.constants, limited(volts[g], supply), u[3 + g],
                                                m.constants.current_limit);
                torque[g] += (m.count * m.constants.torque) * at.current;
                drawn += m.count * smoothAbs<S>(at.current, S(m.constants.current_width));
            }
        }

        return drawn;
    };

    std::array<S, kGroups> torque;
    const S supply = S(supply_) - battery_resistance_ * currents(S(supply_), torque);
    currents(supply, torque);

    std::array<S, kGroups> shaft = torque;
    for (std::size_t g = 0; g < kGroups; ++g) {
        const auto &side = sides_[g];
        shaft[g] += -(side.friction * tanh(inverse_friction_speed * u[3 + g]) + side.viscous * u[3 + g]);

        if (out != nullptr) {
            (*out)[g] = {u[3 + g], S(T(0)), supply, torque[g] / S(side.torque_per_amp)};
        }
    }

    // Coriolis and centripetal terms, forces [fx, mz, fy] as in the prediction model
    const S spin = mass_ * w;
    Vector<S, 3> force{spin * (vy + com_x_ * w), -(spin * (com_x_ * v + com_y_ * vy)), -(spin * (v - com_y_ * w))};

    // Each wheel's slip ratio and angle, inside the friction ellipse
    for (int i = 0; i < wheel_count_; ++i) {
        const auto &wheel = wheels_[i];
        const S cvx = v - wheel.y * w;
        const S cvy = vy + wheel.x * w;
        const S rolling = wheel.lever * u[3 + wheel.group];

        S slip_scale = larger(larger(smoothAbs<S>(rolling, slip_speed), smoothAbs<S>(cvx, slip_speed)), slip_speed);
        S angle_scale = larger(smoothAbs<S>(cvx, slip_speed), slip_speed);

        // The solve sees each wheel's force oppose its sliding only. Through these scales it would also see slopes
        // that feed energy in, which near a standstill can make the step's matrix singular
        if constexpr (Solve) {
            slip_scale = S(slip_scale.v);
            angle_scale = S(angle_scale.v);
        }

        const S slip = (rolling - cvx) / slip_scale;
        const S angle = cvy / angle_scale;

        const S along = tanh(slip_gain_ * slip);
        const S across = -tanh((corner_gain_ / wheel.mu_y) * angle);
        const S used = along * along + across * across;
        const S one = S(T(1));
        const S squeeze = sqrt(half * (used + one + smoothAbs<S>(used - one, S(T(smoothing_.friction_limit)))));

        const S drive = (mu_ * load[i]) * along / squeeze;
        const S lateral = (wheel.mu_y * load[i]) * across / squeeze;
        const S forward = drive - (rolling_resistance_ * load[i]) * tanh(inverse_slip_speed * cvx);

        force[0] += forward;
        force[2] += lateral;
        force[1] += wheel.x * lateral - wheel.y * forward;
        shaft[wheel.group] += -(wheel.lever * drive);

        if (out != nullptr) {
            (*out)[wheel.group].force += drive;
        }
    }

    Vector<S, 5> rate;
    for (std::size_t r = 0; r < 3; ++r) {
        rate[r] = mass_inverse_(r, 0) * force[0] + mass_inverse_(r, 1) * force[1] + mass_inverse_(r, 2) * force[2];
    }

    rate[3] = inverse_shaft_inertia_ * shaft[0];
    rate[4] = inverse_shaft_inertia_ * shaft[1];

    return rate;
}

// Loads from the acceleration the motors cause at u, with static loads as the first guess
template <class T>
template <class S>
typename SkidModel<T>::template Loads<S> SkidModel<T>::loads(const Vector<S, 5> &u,
                                                               const Vector<S, kGroups> &volts) const {
    Loads<S> still{}, out{};
    for (int i = 0; i < wheel_count_; ++i) {
        still[i] = S(wheels_[i].load);
    }

    const auto rate = rates<S>(u, volts, still);
    const S ax = rate[0] - u[1] * u[2], ay = rate[2] + u[0] * u[1];
    S total(T(0));
    for (int i = 0; i < wheel_count_; ++i) {
        const auto &wheel = wheels_[i];
        const S raw = wheel.load + wheel.load_x * ax + wheel.load_y * ay;
        out[i] = T(0.5) * (raw + smoothAbs<S>(raw, S(T(smoothing_.load))));
        total += out[i];
    }

    // A lifted wheel's share goes to the others
    for (int i = 0; i < wheel_count_; ++i) {
        out[i] = out[i] * (weight_ / total);
    }

    return out;
}

// One ROS2 Rosenbrock substep, as the plant takes them: the exact Jacobian of the velocities at its start, wheel loads
// held, and the embedded first-order solution to judge it. Positions follow by the trapezoid rule
template <class T>
template <class S>
void SkidModel<T>::substep(Vector<S, 5> &u, S &x, S &y, S &yaw, const Vector<S, kGroups> &volts, const T &h,
                           int depth) const {
    using std::abs, std::cos, std::isfinite, std::sin;
    using W = Dual<S, 5>;

    const auto load = loads<S>(u, volts);
    Vector<W, 5> seeded;
    for (std::size_t i = 0; i < 5; ++i) {
        seeded[i] = W::variable(u[i], i);
    }
    const auto linear = rates<W, true>(seeded, {W(volts[0]), W(volts[1])}, load);

    const T reach = T(1.7071067811865475) * h; // gamma = 1 + 1/sqrt(2)
    Matrix<S, 5, 5> system;
    Vector<S, 5> first;
    for (std::size_t r = 0; r < 5; ++r) {
        first[r] = linear[r].v;
        for (std::size_t c = 0; c < 5; ++c) {
            system(r, c) = S(T(r == c ? 1 : 0)) - reach * linear[r].d[c];
        }
    }
    const Lu<S, 5> lu(system);
    const auto k1 = lu.solve(first);

    Vector<S, 5> probe;
    for (std::size_t i = 0; i < 5; ++i) {
        probe[i] = u[i] + h * k1[i];
    }
    auto second = rates<S>(probe, volts, load);
    for (std::size_t i = 0; i < 5; ++i) {
        second[i] = second[i] - T(2) * k1[i];
    }
    const auto k2 = lu.solve(second);

    Vector<S, 5> next;
    T error = 0;
    bool finite = !lu.singular();
    for (std::size_t i = 0; i < 5; ++i) {
        next[i] = u[i] + h * (T(1.5) * k1[i] + T(0.5) * k2[i]);

        const T estimate = abs(value(T(0.5) * h * (k1[i] + k2[i])));
        const T allowed = T(settings_.absolute[i]) + T(settings_.relative) * abs(value(next[i]));
        finite = finite && isfinite(value(next[i]));
        error = std::max(error, estimate / allowed);
    }

    if (!finite || error > T(1)) {
        if (depth < settings_.max_refinement) {
            substep<S>(u, x, y, yaw, volts, T(0.5) * h, depth + 1);
            substep<S>(u, x, y, yaw, volts, T(0.5) * h, depth + 1);
            return;
        }

        // Out of refinements: the embedded solution, linearly implicit Euler, is only first order but can't overshoot
        for (std::size_t i = 0; i < 5; ++i) {
            next[i] = u[i] + h * k1[i];
        }
    }

    const T half = T(0.5) * h;
    const S along = half * (u[0] + next[0]);
    const S turn = half * (u[1] + next[1]);
    const S across = half * (u[2] + next[2]);
    const S middle = yaw + T(0.5) * turn;
    const S c = cos(middle), sn = sin(middle);

    x = x + c * along - sn * across;
    y = y + sn * along + c * across;
    yaw = yaw + turn;
    u = next;
}

template <class T>
template <class S>
SkidState<S> SkidModel<T>::advance(const SkidState<S> &s, const S &left, const S &right, const T &dt,
                                   std::array<SideLoad<S>, kGroups> *now) const {
    Vector<S, 5> u{s.v, s.w, s.vy, s.left, s.right};
    const Vector<S, kGroups> volts{left, right};
    if (now != nullptr) {
        rates<S>(u, volts, loads<S>(u, volts), now);
    }

    SkidState<S> out = s;
    const int count = std::max(1, settings_.substeps);
    for (int i = 0; i < count; ++i) {
        substep<S>(u, out.x, out.y, out.yaw, volts, dt / T(count), 0);
    }

    out.v = u[0];
    out.w = u[1];
    out.vy = u[2];
    out.left = u[3];
    out.right = u[4];

    return out;
}

template <class T>
std::array<SideLoad<T>, kGroups> SkidModel<T>::sides(const SkidState<T> &s, T left, T right) const {
    const Velocities u{s.v, s.w, s.vy, s.left, s.right};
    std::array<SideLoad<T>, kGroups> out;
    const Vector<T, kGroups> volts{left, right};
    rates<T>(u, volts, loads<T>(u, volts), &out);

    return out;
}

template <class T>
void SkidModel<T>::linearize(const SkidState<T> &s, T left, T right, T dt, SkidJacobians<T> &out) const {
    // Position and yaw only shift and rotate the step, so dual numbers are needed for the velocities and inputs alone
    using D = Dual<T, 7>;
    SkidState<D> seeded;
    seeded.v = D::variable(s.v, 0);
    seeded.w = D::variable(s.w, 1);
    seeded.vy = D::variable(s.vy, 2);
    seeded.left = D::variable(s.left, 3);
    seeded.right = D::variable(s.right, 4);
    seeded.yaw = D(s.yaw);

    const auto r = advance<D>(seeded, D::variable(left, 5), D::variable(right, 6), dt);
    const std::array<const D *, 8> rows{&r.x, &r.y, &r.yaw, &r.v, &r.w, &r.vy, &r.left, &r.right};

    out.state = {};
    for (std::size_t i = 0; i < 8; ++i) {
        for (std::size_t j = 0; j < 5; ++j) {
            out.state(i, 3 + j) = rows[i]->d[j];
        }
        out.input(i, 0) = rows[i]->d[5];
        out.input(i, 1) = rows[i]->d[6];
    }

    out.state(0, 0) = out.state(1, 1) = out.state(2, 2) = T(1);
    out.state(0, 2) = -r.y.v;
    out.state(1, 2) = r.x.v;

    out.next = {s.x + r.x.v, s.y + r.y.v, r.yaw.v, r.v.v, r.w.v, r.vy.v, r.left.v, r.right.v};
}

} // namespace fire
