#pragma once
// The plant that fire_sim simulates: a planar rigid body on any number of slipping wheels, turned by two shaft groups
// (docs/contract/model.md). Ported from amr_sim's plant, without its rollers and pitch.
//
// Single owner, synchronous, deterministic. Nothing allocates or throws.
#include "fire/math.hpp"
#include "fire/motor.hpp"
#include "fire/robot_config.hpp"

#include <array>
#include <cstdint>
#include <span>

namespace fire {

struct Vec2 {
    double x = 0, y = 0;
};

struct Pose {
    double x = 0, y = 0, yaw = 0;
};

// World-frame force through the body origin, plus a yaw moment about it.
struct Wrench {
    double fx = 0, fy = 0, mz = 0;
};

struct MotorInput {
    enum class Mode : std::uint8_t { Voltage, Coast, Brake };
    Mode mode = Mode::Coast;
    double voltage = 0; // Forward-positive
    double temperature = 25;
    double current_limit = 2.5; // Set by the team's code; temperature derating comes on top
};

struct PlantState {
    Pose pose;                           // World frame; yaw is not wrapped
    double vx = 0, vy = 0, w = 0;        // Body frame, at the origin
    double ax = 0, ay = 0;               // Acceleration of the origin along the body axes, as an IMU there feels it
    double yaw_accel = 0;                // rad/s^2
    std::array<double, kGroups> angle{}; // Shaft groups, rad
    std::array<double, kGroups> speed{}; // rad/s
};

struct PlantOutput {
    std::array<double, kMaxDriveMotors> motor_current{}; // A, forward-positive
    std::array<double, kMaxDriveMotors> motor_torque{};  // N m at the motor's output shaft, forward-positive
    std::array<double, kMaxDriveWheels> wheel_slip{};    // Longitudinal slip ratio
    std::array<double, kMaxDriveWheels> wheel_load{};    // N
    double battery_voltage = 0;
    double battery_current = 0;
    std::uint64_t refinements = 0; // Substep splits so far, a cost diagnostic
    bool diverged = false;         // A substep stayed non-finite at full refinement; the robot holds still until reset
};

struct PlantSettings {
    double substep = 1.25e-4; // s, upper bound
    int max_refinement = 6;   // Times a substep may halve itself in stiff transients
};

class Plant {
  public:
    // Check the config with validate() first.
    explicit Plant(const RobotConfig &config, const PlantSettings &settings = {});

    void reset(const Pose &pose);
    void setState(const PlantState &state); // Keeps the delayed commands

    // No-load battery voltage, V. Falls as the battery drains.
    void setBatteryVoltage(double open_circuit);

    // One tick of dt seconds, one input per drive motor. Keep dt the same from tick to tick: the motor delay is counted
    // in ticks.
    void step(std::span<const MotorInput> motors, const Wrench &external, double dt);

    // World-frame impulse, N s, at a world point.
    void applyImpulse(Vec2 point, Vec2 impulse);

    // Each side's dry shaft friction, N m, in place of friction_torque_left and _right until set again. For tests whose
    // friction changes with load or time.
    void setShaftFriction(const std::array<double, kGroups> &torque) {
        friction_ = torque;
    }

    const PlantState &state() const {
        return state_;
    }
    const PlantOutput &output() const {
        return output_;
    }

    double kineticEnergy() const;

  private:
    static constexpr std::size_t kHistory = 128; // Ticks of motor delay
    using Inputs = std::array<MotorInput, kMaxDriveMotors>;

    // A motor's command during one tick, mixing the two commands its delay straddles
    struct Drive {
        MotorConstants<double> constants;
        std::array<MotorInput, 2> input;
        double limit = 0;
        double mix = 0; // Share of input[1], the older one
    };

    template <class T> struct Forces;
    template <class T> Vector<T, 5> accel(const Vector<T, 5> &u, Forces<T> *out) const;
    template <class T> T current(const Drive &drive, const T &speed) const;

    void prepareDrives(std::span<const MotorInput> motors, double dt);
    void substep(double h, int depth);
    void updateLoads();
    void updateOutput();

    RobotConfig config_;
    PlantSettings settings_;
    Matrix<double, 3, 3> mass_inverse_;
    Matrix<double, 3, 3> load_inverse_; // Wheel load plane from weight and moments
    std::array<double, kGroups> friction_{}, viscous_{}, radius_scale_{};

    PlantState state_;
    PlantOutput output_;
    std::array<double, kMaxDriveWheels> load_{};
    double com_ax_ = 0, com_ay_ = 0; // Filtered
    double open_circuit_ = 0;        // From the config
    double supply_ = 0;
    Wrench external_;

    std::array<Drive, kMaxDriveMotors> drives_{};
    std::array<Inputs, kHistory> history_{};
    std::size_t newest_ = 0;
};

} // namespace fire
