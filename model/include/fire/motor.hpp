#pragma once
// The V5 motor as the model sees it: voltage in, current out, with the firmware's current and speed limits rounded so
// they can be differentiated (docs/contract/model.md, "Motor").
#include <fire/math.hpp>
#include <fire/robot_config.hpp>

#include <algorithm>

namespace fire {

// One motor's constants at its present temperature, seen from its shaft group.
template <class T> struct MotorConstants {
    T torque{};      // Group torque per amp, N m/A
    T back_emf{};    // Volts per rad/s of the group
    T conductance{}; // 1/ohm
    T speed_limit{}; // rad/s of the group
    T speed_width{}; // rad/s, how sharply the firmware holds that limit
    T current_limit{};
    T current_width{}; // A, rounding of the current limit
    T blend_width{};   // A, how fast the speed limit swaps sides as the current changes sign
};

// The firmware's share of full current at a temperature: 1, 0.5, 0.25, 0.125, 0.
inline double deratingLevel(const MotorSettings &settings, double temperature) {
    constexpr std::array<double, 5> levels{1, 0.5, 0.25, 0.125, 0};

    std::size_t level = 0;
    while (level < settings.derating_temperature.size() && temperature >= settings.derating_temperature[level]) {
        ++level;
    }

    return levels[level];
}

template <class T>
MotorConstants<T> motorConstants(const RobotConfig &config, const DriveMotor &motor, double temperature) {
    const auto &p = config.parameters;
    const auto &s = config.motor_settings;
    const bool small = motor.type == MotorType::W5_5;

    const double rise = temperature - s.reference_temperature;
    const double weakening = std::max(0.1, 1 - p.torque_temp_slope.value * rise);
    const double heating = std::max(0.1, 1 + p.resistance_temp_slope.value * rise);

    const double kt = p.torque_constant.value * (small ? s.small_torque_scale : 1.0f) * weakening;
    const double ke = p.back_emf_constant.value * (small ? s.small_back_emf_scale : 1.0f) * weakening;
    const double r = p.resistance.value * (small ? s.small_resistance_scale : 1.0f) * heating;
    const double gearing = double(motor.cartridge) * motor.ratio; // Rotor turns per group turn

    MotorConstants<T> m;
    m.torque = T(gearing * kt);
    m.back_emf = T(gearing * ke);
    m.conductance = T(1 / r);
    m.speed_limit = T(p.rotor_speed_limit.value / gearing);
    m.speed_width = T(p.rotor_speed_limit.value * s.speed_limit_width / gearing);
    m.current_limit = T(p.current_limit.value);
    m.current_width = T(p.current_limit.value * s.current_limit_width);
    m.blend_width = m.current_width;

    return m;
}

template <class T> struct MotorCurrent {
    T current{};
    T slope{}; // d current / d group speed
};

// Current at group speed `speed` with `voltage` applied, and its slope in speed.
template <class T, class C>
MotorCurrent<T> motorCurrent(const MotorConstants<C> &m, const T &voltage, const T &speed, const C &limit) {
    using std::tanh;
    const T one = T(C(1)), width = T(m.current_width);
    const C half = C(0.5), quarter = C(0.25);

    // Ohm's law, then the current limit
    const T ohmic = m.conductance * (voltage - m.back_emf * speed);
    const T above = smoothAbs<T>(ohmic + T(limit), width);
    const T below = smoothAbs<T>(ohmic - T(limit), width);
    const T limited = half * (above - below);
    const T limited_slope =
        (-half * m.back_emf * m.conductance) * ((ohmic + T(limit)) / above - (ohmic - T(limit)) / below);

    // The firmware takes away current that would push past the speed limit, in either direction
    const C inverse_width = C(1) / m.speed_width, inverse_blend = C(1) / m.blend_width;
    const T forward = tanh(inverse_width * (T(m.speed_limit) - speed));
    const T backward = tanh(inverse_width * (T(m.speed_limit) + speed));
    const T side = tanh(inverse_blend * limited);
    const T share = quarter * ((one + side) * (one + forward) + (one - side) * (one + backward));

    const T side_slope = inverse_blend * (one - side * side) * limited_slope;
    const T share_slope =
        quarter * (side_slope * (forward - backward) + inverse_width * ((one - side) * (one - backward * backward) -
                                                                        (one + side) * (one - forward * forward)));

    return {limited * share, limited_slope * share + limited * share_slope};
}

} // namespace fire
