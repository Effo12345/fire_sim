#pragma once
// Sensors that measure the robot's motion, as their firmware presents them. Values reach the code when published, once
// per 10 ms, so reading faster returns the same number.
#include "fire/config.hpp"
#include "fire/plant.hpp"
#include "fire/world.hpp"

#include <cstdint>
#include <random>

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

// A laser distance sensor. It measures on its own schedule and holds the last reading in between
class DistanceSensor {
  public:
    static constexpr std::int32_t kNothing = 9999;

    DistanceSensor(const fire::DistanceSensor &mount, const fire::config::Sim &sim);

    void sense(const fire::World &world, const fire::Pose &pose, double time);

    bool ready() const {
        return ready_;
    }
    std::int32_t distance() const { // mm
        return distance_;
    }
    std::int32_t confidence() const { // 0 to 63
        return confidence_;
    }
    std::int32_t size() const { // 0 to 400, or -1 for nothing
        return size_;
    }
    double velocity() const { // m/s, negative while the gap closes
        return velocity_;
    }

  private:
    double normal(); // About standard normal, the same on every platform

    fire::DistanceSensor mount_;
    fire::config::DistanceModel model_;
    bool ideal_, sees_walls_;
    std::mt19937_64 random_;
    double fixed_ = 0; // This run's lasting error, in standard deviations

    bool ready_ = false;
    double next_ = 0;  // s
    double last_ = -1; // m, true distance at the last measurement
    std::int32_t distance_ = kNothing, confidence_ = 0, size_ = -1;
    double velocity_ = 0;
};

} // namespace fire_sim
