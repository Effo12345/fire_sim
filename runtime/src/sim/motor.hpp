#pragma once
// One smart motor as its firmware presents it: command modes, brake modes, unit scaling, heating and telemetry.
//
// Everything here is in the motor's own direction. Port signs from code are applied in the PROS layer, and the sign
// from the robot description is applied where the motor meets the drivetrain.
#include "fire/plant.hpp"

#include <cstdint>

namespace fire_sim {

// VEX doesn't publish its controller gains or thermal data, so all of these are priors chosen to behave sensibly
struct MotorTuning {
    // Firmware loop period, s. VEX states 10 ms
    double period = 0.010;

    // Velocity loop on rotor speed, with feedforward to the rated speed
    double velocity_kp = 0.02; // V per rad/s
    double velocity_ki = 0.10; // V per rad

    // Position loop, giving a rotor speed per rad of rotor error
    double position_kp = 10; // 1/s

    // Heating from winding loss into one thermal mass
    double heat_capacity = 80;    // J/K
    double cooling = 0.13;        // W/K, about a 10 minute time constant
    double ambient = 25;          // C
    double start = 25;            // C, when the program starts
    double over_temperature = 55; // C, where the first derating step starts

    // First-order lag of a motor that drives nothing, s
    double free_lag = 0.05;
    double free_coast_lag = 0.40;
};

enum class BrakeMode : std::uint8_t { Coast, Brake, Hold };
enum class EncoderUnits : std::uint8_t { Degrees, Rotations, Counts };

class Motor {
  public:
    Motor(float cartridge, bool cartridge_known, const MotorTuning &tuning, const fire::RobotConfig &robot);

    //=== Commands ===//
    void setVoltage(std::int32_t millivolts);
    void setVelocity(std::int32_t rpm);
    void updateProfileVelocity(std::int32_t rpm); // Changes the speed of a running position move
    void setAbsoluteTarget(double position, std::int32_t rpm);
    void setRelativeTarget(double distance, std::int32_t rpm);
    void setZero(double position); // Makes the current position read this, in encoder units
    void tare();
    void setGearset(int gearset); // motor_gearset_e_t

    BrakeMode brake_mode = BrakeMode::Coast;
    EncoderUnits units = EncoderUnits::Degrees;
    bool reversed = false;
    std::int32_t current_limit = 2500; // mA
    std::int32_t voltage_limit = 0;    // As given by code, 0 for none

    //=== Telemetry, as of the last firmware update ===//
    double position() const;
    std::int32_t rawPosition() const;
    std::uint32_t timestamp() const {
        return timestamp_;
    }
    double velocity() const; // rpm
    std::int32_t voltage() const;
    std::int32_t current() const; // mA
    double torque() const;        // N m
    double power() const;         // W
    double efficiency() const;    // %
    double temperature() const;
    bool overTemperature() const;
    bool overCurrent() const;
    int gearset() const {
        return gearset_;
    }
    double targetPosition() const {
        return target_position_;
    }
    std::int32_t targetVelocity() const {
        return target_velocity_;
    }
    bool moving() const;

    //=== Simulation ===//
    float cartridge() const {
        return cartridge_;
    }

    // What the firmware asks of the windings this tick
    fire::MotorInput control(double dt);

    // Output shaft motion and load after the physics step
    void sense(double angle, double speed, double current, double torque, double dt);

    // Motion of a motor that isn't on the drivetrain
    void spinFree(const fire::MotorInput &input, double dt);

    // Publishes new telemetry, once per firmware period
    void publish(std::uint32_t tick);

  private:
    enum class Mode : std::uint8_t { Voltage, Velocity, Position };

    struct Reading {
        double angle = 0; // Rotor, rad
        double speed = 0; // Rotor, rad/s
        double current = 0, torque = 0, temperature = 25, voltage = 0;
    };

    double codeRatio() const;        // Rotor turns per output turn, as the code believes
    double unitsPerRotorRad() const; // Encoder units
    double rotorSpeed(double rpm) const;
    double direction() const {
        return reversed ? -1 : 1;
    }
    fire::MotorInput stop(double dt);
    double velocityLoop(double target, double dt);

    float cartridge_;
    bool cartridge_known_;
    const MotorTuning &tuning_;
    double rated_speed_; // Rotor, rad/s
    double resistance_, torque_constant_, back_emf_constant_;

    Mode mode_ = Mode::Voltage;
    std::int32_t target_voltage_ = 0; // mV
    std::int32_t target_velocity_ = 0;
    double target_position_ = 0; // Encoder units
    int gearset_ = 1;            // Green: what an unconfigured motor reports, confirmed by the user
    double zero_ = 0;            // Rotor angle where position reads 0

    bool holding_ = false;
    double hold_angle_ = 0;
    double integral_ = 0;
    double loop_voltage_ = 0;
    double since_loop_ = 1e9;

    Reading now_, published_;
    std::uint32_t timestamp_ = 0;
};

} // namespace fire_sim
