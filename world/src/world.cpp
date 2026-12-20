#include <fire/world.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <span>
#include <utility>

namespace fire {
namespace {
constexpr double kWallThickness = 0.5; // m, thick enough that nothing passes through in one tick

Vec2 operator+(Vec2 a, Vec2 b) {
    return {a.x + b.x, a.y + b.y};
}
Vec2 operator-(Vec2 a, Vec2 b) {
    return {a.x - b.x, a.y - b.y};
}
Vec2 operator*(double k, Vec2 a) {
    return {k * a.x, k * a.y};
}
double dot(Vec2 a, Vec2 b) {
    return a.x * b.x + a.y * b.y;
}
double cross(Vec2 a, Vec2 b) {
    return a.x * b.y - a.y * b.x;
}

// Outward, for counterclockwise corners
Vec2 normalOf(Vec2 a, Vec2 b) {
    const Vec2 edge = b - a;
    const double length = std::hypot(edge.x, edge.y);

    return {edge.y / length, -edge.x / length};
}

struct Contact {
    Vec2 point, normal; // Normal points at the robot
    double overlap = 0;
    double pushed = 0, rubbed = 0; // Impulses so far, N s
};

struct Separation {
    double gap = -std::numeric_limits<double>::infinity(); // Negative when overlapping
    Vec2 normal;
};

// The face of `shape` that `other` is farthest outside of
Separation separation(std::span<const Vec2> shape, std::span<const Vec2> other) {
    Separation best;

    for (std::size_t i = 0; i < shape.size(); ++i) {
        const Vec2 a = shape[i], normal = normalOf(a, shape[(i + 1) % shape.size()]);
        double gap = std::numeric_limits<double>::infinity();
        for (const Vec2 corner : other) {
            gap = std::min(gap, dot(corner - a, normal));
        }

        if (gap > best.gap) {
            best = {gap, normal};
        }
    }

    return best;
}

// Corners of `points` inside `shape`
void addCorners(std::span<const Vec2> points, std::span<const Vec2> shape, Vec2 normal, double overlap,
                std::vector<Contact> &out) {
    for (const Vec2 point : points) {
        bool inside = true;
        double depth = 0;

        for (std::size_t i = 0; i < shape.size(); ++i) {
            const Vec2 face = normalOf(shape[i], shape[(i + 1) % shape.size()]);
            const double outside = dot(point - shape[i], face);
            inside = inside && outside <= 0;
            if (std::abs(dot(face, normal)) > 0.999) {
                depth = std::max(depth, dot(face, normal) > 0 ? -outside : 0);
            }
        }

        if (inside) {
            out.push_back({point, normal, depth > 0 ? std::min(depth, overlap) : overlap});
        }
    }
}

std::array<Vec2, 4> footprint(const Pose &pose, const RobotConfig &robot) {
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    const double front = robot.center_x + robot.length / 2, back = robot.center_x - robot.length / 2;
    const double left = robot.center_y + robot.width / 2, right = robot.center_y - robot.width / 2;
    const auto corner = [&](double x, double y) { return Vec2{pose.x + c * x - s * y, pose.y + s * x + c * y}; };

    return {corner(back, right), corner(front, right), corner(front, left), corner(back, left)};
}

Vec2 velocityAt(const PlantState &state, Vec2 point) {
    const double c = std::cos(state.pose.yaw), s = std::sin(state.pose.yaw);
    const Vec2 arm = point - Vec2{state.pose.x, state.pose.y};

    return {c * state.vx - s * state.vy - state.w * arm.y, s * state.vx + c * state.vy + state.w * arm.x};
}
} // namespace

std::vector<Obstacle> perimeter(double size_x, double size_y) {
    const double x = size_x / 2, y = size_y / 2;
    const auto box = [](double x0, double y0, double x1, double y1) {
        return Obstacle{{{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}}};
    };

    const double far_x = x + kWallThickness, far_y = y + kWallThickness;

    return {box(x, -far_y, far_x, far_y), box(-far_x, -far_y, -x, far_y), box(-far_x, y, far_x, far_y),
            box(-far_x, -far_y, far_x, -y)};
}

World::World(std::vector<Obstacle> obstacles, const ContactSettings &settings)
    : obstacles_(std::move(obstacles)), settings_(settings) {}

void World::collide(Plant &plant, const RobotConfig &robot, double dt) const {
    const Pose pose = plant.state().pose;
    const std::array<Vec2, 4> body = footprint(pose, robot);
    std::vector<Contact> contacts;

    for (const Obstacle &obstacle : obstacles_) {
        const Separation theirs = separation(obstacle.corners, body);
        if (theirs.gap > 0) {
            continue;
        }

        const Separation ours = separation(body, obstacle.corners);
        if (ours.gap > 0) {
            continue;
        }

        // The shallower way out. Prefer the obstacle's face, so that a flat contact doesn't alternate
        const bool use_theirs = theirs.gap >= ours.gap - 1e-6;
        const Vec2 normal = use_theirs ? theirs.normal : -1 * ours.normal;
        const double overlap = -(use_theirs ? theirs.gap : ours.gap);
        addCorners(body, obstacle.corners, normal, overlap, contacts);
        addCorners(obstacle.corners, body, normal, overlap, contacts);
    }

    if (contacts.empty()) {
        return;
    }

    const Parameters &p = robot.parameters;
    const double c = std::cos(pose.yaw), s = std::sin(pose.yaw);
    const Vec2 center{pose.x + c * p.com_x.value - s * p.com_y.value, pose.y + s * p.com_x.value + c * p.com_y.value};

    // Velocity gained along `axis` per unit of impulse along it
    const auto softness = [&](const Contact &contact, Vec2 axis) {
        const double arm = cross(contact.point - center, axis);

        return 1 / double(p.mass.value) + arm * arm / p.yaw_inertia.value;
    };

    for (int i = 0; i < settings_.iterations; ++i) {
        for (Contact &contact : contacts) {
            const double excess = std::max(0.0, contact.overlap - settings_.allowed_overlap);
            const double escape = std::min(settings_.max_correction, settings_.correction * excess / dt);
            const double closing = dot(velocityAt(plant.state(), contact.point), contact.normal);
            const double pushed =
                std::max(0.0, contact.pushed + (escape - closing) / softness(contact, contact.normal));
            plant.applyImpulse(contact.point, (pushed - contact.pushed) * contact.normal);
            contact.pushed = pushed;

            const Vec2 along{-contact.normal.y, contact.normal.x};
            const double sliding = dot(velocityAt(plant.state(), contact.point), along);
            const double most = settings_.friction * contact.pushed;
            const double rubbed = std::clamp(contact.rubbed - sliding / softness(contact, along), -most, most);
            plant.applyImpulse(contact.point, (rubbed - contact.rubbed) * along);
            contact.rubbed = rubbed;
        }
    }
}

std::optional<Hit> World::cast(Vec2 from, double direction, double range) const {
    const Vec2 ray{std::cos(direction), std::sin(direction)};
    std::optional<Hit> nearest;

    for (const Obstacle &obstacle : obstacles_) {
        // A robot pressed against a wall sinks in slightly, and a sensor on its edge with it
        const Vec2 start[] = {from};
        const Separation depth = separation(obstacle.corners, start);
        if (depth.gap <= 0) {
            const double facing = -dot(ray, depth.normal);
            if (facing > 1e-9) {
                return Hit{0, std::acos(std::min(1.0, facing))};
            }
            continue;
        }

        for (std::size_t i = 0; i < obstacle.corners.size(); ++i) {
            const Vec2 a = obstacle.corners[i], edge = obstacle.corners[(i + 1) % obstacle.corners.size()] - a;
            const double across = cross(ray, edge);
            const double facing = -dot(ray, normalOf(a, a + edge));
            if (facing <= 1e-9) {
                continue;
            }

            const double distance = cross(a - from, edge) / across;
            const double share = cross(a - from, ray) / across;
            if (distance >= 0 && distance <= range && share >= 0 && share <= 1 &&
                (!nearest || distance < nearest->distance)) {
                nearest = Hit{distance, std::acos(std::min(1.0, facing))};
            }
        }
    }

    return nearest;
}

} // namespace fire
