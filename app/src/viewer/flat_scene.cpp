#include "viewer/scene.hpp"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <vector>

namespace fire_sim::app {
namespace {
constexpr ImU32 kFloor = IM_COL32(58, 61, 66, 255), kSeam = IM_COL32(72, 76, 82, 255);
constexpr ImU32 kAxis = IM_COL32(96, 101, 109, 255), kWall = IM_COL32(150, 156, 165, 255);
constexpr ImU32 kBody = IM_COL32(70, 130, 200, 150), kTrue = IM_COL32(110, 175, 245, 255);
constexpr ImU32 kCode = IM_COL32(245, 165, 70, 255), kWheel = IM_COL32(25, 27, 30, 255);
constexpr ImU32 kBeam = IM_COL32(235, 90, 90, 200), kNoBeam = IM_COL32(235, 90, 90, 50);

constexpr double kTile = 0.6;       // m, about. Six to a field's side
constexpr double kWallDrawn = 0.04; // m
constexpr double kWheelWidth = 0.025;
constexpr double kRange = 2.0; // m, the distance sensor's

class FlatScene : public Scene {
  public:
    std::optional<link::Pose> draw(const SceneInput &input) override {
        const bool has_code = input.session.now.has_code_pose;
        toggle("True pose", kTrue, show_true_, true);
        ImGui::SameLine();
        toggle("Code's pose", kCode, show_code_, has_code);
        if (!has_code) {
            ImGui::SetItemTooltip("fire_sim::reportPose() shows your code's pose");
        }

        corner_ = ImGui::GetCursorScreenPos();
        size_ = ImGui::GetContentRegionAvail();
        size_.y -= ImGui::GetTextLineHeightWithSpacing(); // For the help
        if (size_.x < 50 || size_.y < 50) {
            return std::nullopt;
        }

        ImGui::InvisibleButton("scene", size_, ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight);
        const std::optional<link::Pose> held = steer(input);
        list_ = ImGui::GetWindowDrawList();
        list_->PushClipRect(corner_, {corner_.x + size_.x, corner_.y + size_.y}, true);

        drawFloor(input.sim);
        if (show_true_) {
            drawTrail(input.session.trail, kTrue);
        }
        if (show_code_ && has_code) {
            drawTrail(input.session.code_trail, kCode);
        }
        if (show_true_) {
            drawBeams(input);
            drawRobot(input.robot, held ? *held : input.session.now.pose);
        }
        if (show_code_ && has_code) {
            drawGhost(input.robot, input.session.now.code_pose);
        }
        list_->PopClipRect();
        ImGui::TextDisabled("Drag the robot to move it, with Shift to turn it. Scroll to zoom, right-drag to pan");

        return held;
    }

  private:
    static void toggle(const char *name, ImU32 color, bool &shown, bool enabled) {
        ImGui::BeginDisabled(!enabled);
        ImGui::PushStyleColor(ImGuiCol_CheckMark, color);
        ImGui::Checkbox(name, &shown);
        ImGui::PopStyleColor();
        ImGui::EndDisabled();
    }

    //=== Camera and mouse ===//
    double scale() const { // Pixels per m
        return fit_ * zoom_;
    }
    ImVec2 screen(double x, double y) const {
        return {float(corner_.x + size_.x / 2 + (x - x_) * scale()), float(corner_.y + size_.y / 2 - (y - y_) * scale())};
    }
    link::Pose world(ImVec2 p) const {
        return {x_ + (p.x - corner_.x - size_.x / 2) / scale(), y_ - (p.y - corner_.y - size_.y / 2) / scale(), 0};
    }

    std::optional<link::Pose> steer(const SceneInput &input) {
        const ImGuiIO &io = ImGui::GetIO();
        const fire::config::Sim &sim = input.sim;
        const link::Pose &robot = input.session.now.pose;
        const double shown_x = sim.walls ? sim.size_x + 0.2 : 4, shown_y = sim.walls ? sim.size_y + 0.2 : 4;
        fit_ = std::min(size_.x / shown_x, size_.y / shown_y);

        // An endless floor has no middle, so the view follows the robot
        if (!sim.walls && !holding_) {
            x_ = robot.x + pan_x_;
            y_ = robot.y + pan_y_;
        } else if (sim.walls) {
            x_ = pan_x_;
            y_ = pan_y_;
        }

        if (ImGui::IsItemHovered() && io.MouseWheel != 0) {
            const link::Pose before = world(io.MousePos);
            zoom_ = std::clamp(zoom_ * std::pow(1.15, io.MouseWheel), 0.3, 20.0);
            const link::Pose after = world(io.MousePos);
            pan_x_ += before.x - after.x;
            pan_y_ += before.y - after.y;
        }

        if (ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Right, 0)) {
            pan_x_ -= io.MouseDelta.x / scale();
            pan_y_ += io.MouseDelta.y / scale();
        }

        const link::Pose mouse = world(io.MousePos);
        if (ImGui::IsItemActivated() && ImGui::IsMouseDown(ImGuiMouseButton_Left) && onRobot(input.robot, robot, mouse)) {
            holding_ = true;
            pose_ = robot;
            grip_x_ = robot.x - mouse.x;
            grip_y_ = robot.y - mouse.y;
        }

        if (!holding_) {
            return std::nullopt;
        }

        if (!ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
            holding_ = false;
            return std::nullopt;
        }

        if (io.KeyShift) {
            if (std::hypot(mouse.x - pose_.x, mouse.y - pose_.y) > 0.05) {
                pose_.yaw = std::atan2(mouse.y - pose_.y, mouse.x - pose_.x);
            }
            grip_x_ = pose_.x - mouse.x;
            grip_y_ = pose_.y - mouse.y;
        } else {
            pose_.x = mouse.x + grip_x_;
            pose_.y = mouse.y + grip_y_;
        }

        if (sim.walls) {
            pose_.x = std::clamp(pose_.x, -sim.size_x / 2, sim.size_x / 2);
            pose_.y = std::clamp(pose_.y, -sim.size_y / 2, sim.size_y / 2);
        }

        return pose_;
    }

    static bool onRobot(const fire::RobotConfig &robot, const link::Pose &pose, const link::Pose &mouse) {
        const double dx = mouse.x - pose.x, dy = mouse.y - pose.y, c = std::cos(pose.yaw), s = std::sin(pose.yaw);

        return std::abs(c * dx + s * dy - robot.center_x) < robot.length / 2 &&
               std::abs(c * dy - s * dx - robot.center_y) < robot.width / 2;
    }

    //=== Drawing ===//
    void drawFloor(const fire::config::Sim &sim) {
        const ImVec2 end{corner_.x + size_.x, corner_.y + size_.y};

        if (!sim.walls) {
            list_->AddRectFilled(corner_, end, kFloor);
            const link::Pose low = world({corner_.x, end.y}), high = world({end.x, corner_.y});
            for (double x = std::floor(low.x / kTile) * kTile; x < high.x; x += kTile) {
                list_->AddLine(screen(x, low.y), screen(x, high.y), std::abs(x) < 1e-6 ? kAxis : kSeam);
            }
            for (double y = std::floor(low.y / kTile) * kTile; y < high.y; y += kTile) {
                list_->AddLine(screen(low.x, y), screen(high.x, y), std::abs(y) < 1e-6 ? kAxis : kSeam);
            }
            return;
        }

        const double x = sim.size_x / 2, y = sim.size_y / 2;
        list_->AddRectFilled(screen(-x - kWallDrawn, y + kWallDrawn), screen(x + kWallDrawn, -y - kWallDrawn), kWall);
        list_->AddRectFilled(screen(-x, y), screen(x, -y), kFloor);

        const int across = std::max(1, int(std::lround(sim.size_x / kTile)));
        const int along = std::max(1, int(std::lround(sim.size_y / kTile)));
        for (int i = 1; i < across; ++i) {
            const double at = -x + sim.size_x * i / across;
            list_->AddLine(screen(at, -y), screen(at, y), 2 * i == across ? kAxis : kSeam);
        }
        for (int i = 1; i < along; ++i) {
            const double at = -y + sim.size_y * i / along;
            list_->AddLine(screen(-x, at), screen(x, at), 2 * i == along ? kAxis : kSeam);
        }
    }

    void drawTrail(const std::deque<link::Pose> &trail, ImU32 color) {
        points_.clear();
        for (const link::Pose &pose : trail) {
            points_.push_back(screen(pose.x, pose.y));
        }

        list_->AddPolyline(points_.data(), int(points_.size()), (color & 0x00ffffff) | 0x90000000, 0, 2);
    }

    ImVec2 onBody(const link::Pose &pose, double x, double y) const {
        const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);

        return screen(pose.x + c * x - s * y, pose.y + s * x + c * y);
    }

    void drawBox(const link::Pose &pose, double x, double y, double length, double width, ImU32 color, bool filled) {
        const double l = length / 2, w = width / 2;
        const ImVec2 corners[] = {onBody(pose, x - l, y - w), onBody(pose, x + l, y - w), onBody(pose, x + l, y + w),
                                  onBody(pose, x - l, y + w)};
        if (filled) {
            list_->AddConvexPolyFilled(corners, 4, color);
        } else {
            list_->AddPolyline(corners, 4, color, ImDrawFlags_Closed, 2);
        }
    }

    void drawRobot(const fire::RobotConfig &robot, const link::Pose &pose) {
        drawBox(pose, robot.center_x, robot.center_y, robot.length, robot.width, kBody, true);
        for (std::size_t i = 0; i < robot.wheel_count; ++i) {
            const fire::DriveWheel &wheel = robot.wheels[i];
            drawBox(pose, wheel.x, wheel.y, 2 * wheel.radius, kWheelWidth, kWheel, true);
        }
        drawBox(pose, robot.center_x, robot.center_y, robot.length, robot.width, kTrue, false);

        // An arrow from the origin to the front
        const double front = robot.center_x + robot.length / 2, head = robot.length / 8;
        list_->AddLine(onBody(pose, 0, 0), onBody(pose, front - head, 0), kTrue, 2);
        list_->AddTriangleFilled(onBody(pose, front, 0), onBody(pose, front - head, head / 2),
                                 onBody(pose, front - head, -head / 2), kTrue);
        list_->AddCircleFilled(onBody(pose, 0, 0), 3, kTrue);
    }

    // Where the code thinks the robot is
    void drawGhost(const fire::RobotConfig &robot, const link::Pose &pose) {
        drawBox(pose, robot.center_x, robot.center_y, robot.length, robot.width, kCode, false);
        list_->AddLine(onBody(pose, 0, 0), onBody(pose, robot.center_x + robot.length / 2, 0), kCode, 2);
        list_->AddCircleFilled(onBody(pose, 0, 0), 3, kCode);
    }

    void drawBeams(const SceneInput &input) {
        for (std::size_t i = 0; i < input.robot.distance_count; ++i) {
            const fire::DistanceSensor &sensor = input.robot.distances[i];
            const std::int32_t mm = input.session.now.distance[sensor.port];
            if (mm < 0) {
                continue;
            }

            const bool hit = mm <= kRange * 1000 * 1.2;
            const double length = hit ? mm / 1000.0 : kRange;
            const ImVec2 from = onBody(input.session.now.pose, sensor.x, sensor.y);
            const ImVec2 to = onBody(input.session.now.pose, sensor.x + length * std::cos(sensor.heading),
                                     sensor.y + length * std::sin(sensor.heading));
            list_->AddLine(from, to, hit ? kBeam : kNoBeam, 2);
            if (hit) {
                list_->AddCircleFilled(to, 4, kBeam);
            }
        }
    }

    ImDrawList *list_ = nullptr;
    ImVec2 corner_, size_;
    std::vector<ImVec2> points_;

    double x_ = 0, y_ = 0, pan_x_ = 0, pan_y_ = 0; // m, in the middle of the view
    double fit_ = 100, zoom_ = 1;

    bool show_true_ = true, show_code_ = true;
    bool holding_ = false;
    link::Pose pose_;
    double grip_x_ = 0, grip_y_ = 0;
};
} // namespace

std::unique_ptr<Scene> flatScene() {
    return std::make_unique<FlatScene>();
}

} // namespace fire_sim::app
