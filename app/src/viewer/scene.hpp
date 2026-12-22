#pragma once
// Draws the field and the robot, and lets the user move the robot. A 3D view would be another Scene.
#include "session.hpp"

#include <fire/config.hpp>

#include <memory>
#include <optional>

namespace fire_sim::app {

struct SceneInput {
    const fire::RobotConfig &robot;
    const fire::config::Sim &sim;
    const Session &session;
    bool show_true = true; // Toggled next to the pose readout
    bool show_code = true;
};

class Scene {
  public:
    virtual ~Scene() = default;

    // Fills the rest of the current ImGui window. Returns where the user is holding the robot, if they are
    virtual std::optional<link::Pose> draw(const SceneInput &input) = 0;
};

// The field from above
std::unique_ptr<Scene> flatScene();

} // namespace fire_sim::app
