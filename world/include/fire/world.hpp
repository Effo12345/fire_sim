#pragma once
// What surrounds the robot: solid shapes it can hit and distance sensors can see. SI units, world frame.
#include <fire/plant.hpp>

#include <optional>
#include <vector>

namespace fire {

// Convex, with corners counterclockwise
struct Obstacle {
    std::vector<Vec2> corners;
};

// Four walls around a size_x by size_y floor centered on the origin
std::vector<Obstacle> perimeter(double size_x, double size_y);

// All assumed: nobody measured a robot against a field wall
struct ContactSettings {
    double friction = 0.3;         // Robot against wall
    double correction = 0.1;       // Share of the overlap removed per tick
    double allowed_overlap = 1e-4; // m, left alone so that a resting contact doesn't flicker
    double max_correction = 0.5;   // m/s
    int iterations = 10;
};

struct Hit {
    double distance = 0;
    double incidence = 0; // rad between the ray and the surface normal, 0 straight on
};

class World {
  public:
    World() = default; // An endless floor
    explicit World(std::vector<Obstacle> obstacles, const ContactSettings &settings = {});

    // Pushes the robot's footprint out of everything it touches. Call after each plant step
    void collide(Plant &plant, const RobotConfig &robot, double dt) const;

    // Nearest surface along a direction, or nothing within `range`
    std::optional<Hit> cast(Vec2 from, double direction, double range) const;

    const std::vector<Obstacle> &obstacles() const {
        return obstacles_;
    }

  private:
    std::vector<Obstacle> obstacles_;
    ContactSettings settings_;
};

} // namespace fire
