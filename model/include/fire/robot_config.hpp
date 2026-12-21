#pragma once
// One robot as fixed-size data: geometry, drivetrain, sensors and model parameters. The config loader fills it on a PC,
// and `fire_sim robot-header` writes it as a constexpr global for the brain.
//
// SI units and radians. Body frame: origin where the user put it, x forward, y left, yaw counterclockwise.
#include <array>
#include <cstddef>
#include <cstdint>

namespace fire {

inline constexpr std::size_t kMaxDriveMotors = 16; // 88 W of 5.5 W motors
inline constexpr std::size_t kMaxDriveWheels = 16;
inline constexpr std::size_t kMaxTrackingWheels = 4;
inline constexpr std::size_t kMaxImus = 4;
inline constexpr std::size_t kMaxDistanceSensors = 8;

// Shafts that turn together, as seen by the drivetrain
inline constexpr std::uint8_t kLeftGroup = 0;
inline constexpr std::uint8_t kRightGroup = 1;
inline constexpr std::size_t kGroups = 2;

enum class WheelType : std::uint8_t { Omni, Traction };
enum class MotorType : std::uint8_t { W11, W5_5 };

//=============================== Parameters ===============================//

// Prior: nobody measured it on this robot. Identified: fitted on this robot. Validated: passed a holdout run on it.
enum class ParameterStatus : std::uint8_t { Prior, Identified, Validated };

struct Parameter {
    float value = 0;
    float se = 0; // Standard error; 0 means unknown, not exact
    ParameterStatus status = ParameterStatus::Prior;
};

// Shared by the plant and the prediction model (docs/contract/model.md). Motor constants are at the rotor, before the
// cartridge, for the 11 W motor at MotorSettings::reference_temperature.
struct Parameters {
    // No usable default: the loader computes these from the robot's weight and footprint
    Parameter mass{};
    Parameter com_x{};
    Parameter com_y{};
    Parameter yaw_inertia{}; // About the center of mass

    Parameter com_height{0.10f};

    Parameter torque_constant{0.0233f};
    Parameter back_emf_constant{0.0259f};
    Parameter resistance{2.54f};
    Parameter rotor_speed_limit{377.0f};
    Parameter current_limit{2.5f};
    Parameter resistance_temp_slope{0.0039f};
    Parameter torque_temp_slope{0.002f};
    Parameter motor_delay{0.010f};

    Parameter friction_torque_left{0.05f};
    Parameter friction_torque_right{0.05f};
    Parameter viscous_friction_left{0.002f};
    Parameter viscous_friction_right{0.002f};
    Parameter drive_inertia{2.0e-3f}; // Per side at the group shaft, wheels and reflected rotors included

    Parameter wheel_radius_scale_left{1.0f};
    Parameter wheel_radius_scale_right{1.0f};
    Parameter tire_friction{0.9f};
    Parameter omni_lateral_friction{0.1f};
    Parameter tire_slip_stiffness{7.0f};
    Parameter tire_cornering_stiffness{7.0f};
    Parameter rolling_resistance{0.01f}; // c_rr, of each wheel's load

    Parameter battery_resistance{0.1f};

    Parameter gyro_scale{1.0f}; // Reported rotation over true rotation
    Parameter imu_delay{0.010f};
    Parameter tracking_delay{0.010f};
    Parameter motor_sensor_delay{0.010f};
};

// What can fit a parameter. Anything the brain fits, the PC fits too.
enum class FittedBy : std::uint8_t { Nothing, Brain, WarmRepeat, Pc };

struct ParameterInfo {
    const char *name; // The key in [identified.parameters]
    const char *unit;
    FittedBy fitted_by;
    const char *source; // Where the prior comes from
    Parameter Parameters::*member;
};

// Every entry of Parameters. Per-wheel values (tracking_diameter_<name>, tracking_offset_<name>) are in TrackingWheel.
inline constexpr std::array kParameterInfo{
    ParameterInfo{"mass", "kg", FittedBy::Nothing, "robot.toml", &Parameters::mass},
    ParameterInfo{"com_x", "m", FittedBy::Brain, "weight split, else wheel center", &Parameters::com_x},
    ParameterInfo{"com_y", "m", FittedBy::Brain, "wheel center", &Parameters::com_y},
    ParameterInfo{"yaw_inertia", "kg m^2", FittedBy::Brain, "uniform rectangle", &Parameters::yaw_inertia},
    ParameterInfo{"com_height", "m", FittedBy::Nothing, "assumed", &Parameters::com_height},
    ParameterInfo{"torque_constant", "N m/A", FittedBy::Brain, "derived from VEX", &Parameters::torque_constant},
    ParameterInfo{"back_emf_constant", "V s/rad", FittedBy::Brain, "derived from VEX", &Parameters::back_emf_constant},
    ParameterInfo{"resistance", "ohm", FittedBy::Brain, "derived from VEX", &Parameters::resistance},
    ParameterInfo{"rotor_speed_limit", "rad/s", FittedBy::Brain, "VEX, 3600 rpm", &Parameters::rotor_speed_limit},
    ParameterInfo{"current_limit", "A", FittedBy::Nothing, "VEX", &Parameters::current_limit},
    ParameterInfo{"resistance_temp_slope", "1/K", FittedBy::WarmRepeat, "copper", &Parameters::resistance_temp_slope},
    ParameterInfo{"torque_temp_slope", "1/K", FittedBy::WarmRepeat, "typical ferrite", &Parameters::torque_temp_slope},
    ParameterInfo{"motor_delay", "s", FittedBy::Brain, "assumed", &Parameters::motor_delay},
    ParameterInfo{"friction_torque_left", "N m", FittedBy::Brain, "assumed", &Parameters::friction_torque_left},
    ParameterInfo{"friction_torque_right", "N m", FittedBy::Brain, "assumed", &Parameters::friction_torque_right},
    ParameterInfo{"viscous_friction_left", "N m s/rad", FittedBy::Brain, "assumed", &Parameters::viscous_friction_left},
    ParameterInfo{"viscous_friction_right", "N m s/rad", FittedBy::Brain, "assumed",
                  &Parameters::viscous_friction_right},
    ParameterInfo{"drive_inertia", "kg m^2", FittedBy::Pc, "assumed", &Parameters::drive_inertia},
    ParameterInfo{"wheel_radius_scale_left", "1", FittedBy::Brain, "nominal", &Parameters::wheel_radius_scale_left},
    ParameterInfo{"wheel_radius_scale_right", "1", FittedBy::Brain, "nominal", &Parameters::wheel_radius_scale_right},
    ParameterInfo{"tire_friction", "1", FittedBy::Pc, "VEX Forum tilt test", &Parameters::tire_friction},
    ParameterInfo{"omni_lateral_friction", "1", FittedBy::Brain, "assumed", &Parameters::omni_lateral_friction},
    ParameterInfo{"tire_slip_stiffness", "1", FittedBy::Pc, "amr_sim", &Parameters::tire_slip_stiffness},
    ParameterInfo{"tire_cornering_stiffness", "1/rad", FittedBy::Pc, "amr_sim", &Parameters::tire_cornering_stiffness},
    ParameterInfo{"rolling_resistance", "1", FittedBy::Nothing, "assumed; not separable from shaft friction",
                  &Parameters::rolling_resistance},
    ParameterInfo{"battery_resistance", "ohm", FittedBy::Brain, "assumed", &Parameters::battery_resistance},
    ParameterInfo{"gyro_scale", "1", FittedBy::Brain, "nominal", &Parameters::gyro_scale},
    ParameterInfo{"imu_delay", "s", FittedBy::Brain, "assumed", &Parameters::imu_delay},
    ParameterInfo{"tracking_delay", "s", FittedBy::Brain, "assumed", &Parameters::tracking_delay},
    ParameterInfo{"motor_sensor_delay", "s", FittedBy::Brain, "assumed", &Parameters::motor_sensor_delay},
};

static_assert(sizeof(Parameters) == kParameterInfo.size() * sizeof(Parameter), "kParameterInfo misses a parameter");

//=============================== Drivetrain ===============================//

struct DriveMotor {
    std::int8_t port = 0; // Signed: a positive command drives the robot forward
    MotorType type = MotorType::W11;
    float cartridge = 18; // Rotor turns per output turn: 36, 18 or 6. Always 18 for the 5.5 W motor
    float ratio = 1;      // Motor output speed over group speed: teeth[1] / teeth[0] for one gear stage
    std::uint8_t group = kLeftGroup;
};

struct DriveWheel {
    float x = 0, y = 0;
    float radius = 0; // Nominal; the model multiplies it by wheel_radius_scale
    float ratio = 1;  // Wheel speed over group speed
    WheelType type = WheelType::Omni;
    std::uint8_t group = kLeftGroup;
};

//================================ Sensors =================================//

enum class TrackingSensor : std::uint8_t { Rotation, AdiEncoder, Motor };

struct TrackingWheel {
    std::array<char, 24> name{}; // Null-terminated; ends the identified parameter names
    TrackingSensor sensor = TrackingSensor::Rotation;
    std::int8_t port = 0; // Rotation sensor or motor port, negative if reversed. ADI: the expander, 0 for the brain
    char adi_top = 0;     // 'A' to 'H'
    char adi_bottom = 0;
    bool reversed = false; // ADI only

    float x = 0, y = 0;
    float direction = 0; // Robot motion that rolls it forward, rad from body x
    float ratio = 1;     // Sensor turns per wheel turn: teeth[0] / teeth[1]

    Parameter diameter{};

    // Speed along `direction` per rad/s of yaw: x sin(direction) - y cos(direction) until identified
    Parameter offset{};
};

struct Imu {
    std::uint8_t port = 0;
    float x = 0, y = 0;
    float heading = 0;
};

struct DistanceSensor {
    std::uint8_t port = 0;
    float x = 0, y = 0;
    float heading = 0;
    float height = 0;
};

//============================= Model settings =============================//

// Fixed inputs of the model that no fit touches. All are priors, and robot.toml can set every one under [model].
struct MotorSettings {
    float reference_temperature = 25; // C, T0 of the motor constants: the mean during the fit once identified

    // 5.5 W motor constants over the 11 W ones. Derived from VEX's 0.5 N m stall at 2.5 A and 5.5 W peak, assuming
    // that power peaks where its graph turns down (120 rpm): kt 0.0111, ke 0.0265, R 2.74 at an 18:1 rotor
    float small_torque_scale = 0.477f;
    float small_back_emf_scale = 1.024f;
    float small_resistance_scale = 1.079f;

    // Assumed: VEX publishes the current levels (50, 25, 12.5, 0%) but not their temperatures, C
    std::array<float, 4> derating_temperature{55, 60, 65, 70};
    std::array<float, 4> derating_share{0.5f, 0.25f, 0.125f, 0}; // Of full current, above each of those. VEX

    float max_voltage = 12; // V, the most the firmware commands

    // Assumed: how sharply the firmware's limits bite, as a fraction of the limit. Zero would be a hard corner
    float speed_limit_width = 0.02f;
    float current_limit_width = 0.05f;
};

struct SmoothingSettings {
    float slip_speed = 0.005f;   // m/s, v_eps: floor of the slip denominators. From amr_sim
    float friction_speed = 0.5f; // rad/s at the group shaft, w_eps: width of the dry friction tanh. Assumed

    // Prediction model only, assumed: rounding of limits that the plant keeps sharp
    float voltage = 0.1f;          // V, the supply limit
    float load = 1.0f;             // N, a wheel lifting off
    float friction_limit = 0.02f;  // Fraction of the friction ellipse
    float friction_most = 0.95f;   // Share of the friction ellipse a side may use, where creep would run away
    float friction_corner = 0.05f; // How sharply that share is reached
    float traction_limit = 0.02f;  // Rounding of a side's traction limit, as a fraction of it
    float creep = 0.01f;           // Rounding of the creep ratio near zero
};

//================================= Robot ==================================//

struct RobotConfig {
    std::uint32_t schema = 1;
    std::uint32_t hash = 0; // Of the hand-written TOML's parsed values

    float length = 0, width = 0;      // Footprint
    float center_x = 0, center_y = 0; // Of the footprint
    float idle_current = 0.5f;        // A, everything on the battery except motors. Assumed
    float nominal_battery = 12.8f;    // V with no load, when nothing measured it
    float gravity = 9.80665f;         // m/s^2
    float load_filter_time = 0.002f;  // s, plant only: lag on the accelerations that shift load

    std::uint8_t motor_count = 0;
    std::uint8_t wheel_count = 0;
    std::uint8_t tracking_count = 0;
    std::uint8_t imu_count = 0;
    std::uint8_t distance_count = 0;

    std::array<DriveMotor, kMaxDriveMotors> motors{};
    std::array<DriveWheel, kMaxDriveWheels> wheels{};
    std::array<TrackingWheel, kMaxTrackingWheels> tracking{};
    std::array<Imu, kMaxImus> imus{};
    std::array<DistanceSensor, kMaxDistanceSensors> distances{};

    MotorSettings motor_settings{};
    SmoothingSettings smoothing{};
    Parameters parameters{};
};

} // namespace fire
