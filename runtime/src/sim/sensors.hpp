#pragma once
// Sensors that measure the robot's motion, as their firmware presents them. Values reach the code when published, once
// per 10 ms, so reading faster returns the same number.
#include "fire/plant.hpp"

#include <cstdint>

namespace fire_sim {

// A rotation sensor or three-wire encoder. Angles are in the sensor's own direction, before the code's reversal
class Encoder {
  public:
    void turn(double angle, double speed) { // rad turned this tick, rad/s now
        angle_ += angle;
        speed_ = speed;
    }
    void publish() {
        published_angle_ = angle_;
        published_speed_ = speed_;
    }

    double position() const { // rad
        return direction() * (published_angle_ - zero_);
    }
    double speed() const { // rad/s
        return direction() * published_speed_;
    }
    double shaftAngle() const; // rad, 0 to 2 pi, unaffected by setPosition

    void setPosition(double position) {
        zero_ = published_angle_ - direction() * position;
    }

    bool reversed = false; // By the code

  private:
    double direction() const {
        return reversed ? -1 : 1;
    }

    double angle_ = 0, speed_ = 0;
    double published_angle_ = 0, published_speed_ = 0;
    double zero_ = 0;
};

// An inertial sensor mounted flat. Degrees, clockwise-positive, as PROS reports them
class Inertial {
  public:
    Inertial(double x, double y, double scale) : x_(x), y_(y), scale_(scale) {}

    void calibrate(std::uint64_t now);
    bool calibrating() const {
        return now_ < ready_;
    }

    void sense(const fire::PlantState &state, double turned); // turned: rad counterclockwise this tick
    void publish(std::uint64_t now);

    double rotation() const {
        return turned_ - rotation_zero_;
    }
    double heading() const; // 0 up to 360
    double yaw() const;     // -180 to 180

    void setRotation(double degrees) {
        rotation_zero_ = turned_ - degrees;
    }
    void setHeading(double degrees) {
        heading_zero_ = turned_ - degrees;
    }
    void setYaw(double degrees) {
        yaw_zero_ = turned_ - degrees;
    }

    double rate() const { // deg/s
        return rate_;
    }
    double forwardAccel() const { // g
        return forward_;
    }
    double leftAccel() const { // g
        return left_;
    }

  private:
    double x_, y_, scale_;
    std::uint64_t now_ = 0, ready_ = 0; // ms

    double sensed_turned_ = 0, sensed_rate_ = 0, sensed_forward_ = 0, sensed_left_ = 0;
    double turned_ = 0, rate_ = 0, forward_ = 0, left_ = 0;
    double rotation_zero_ = 0, heading_zero_ = 0, yaw_zero_ = 0;
};

} // namespace fire_sim
