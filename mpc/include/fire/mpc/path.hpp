#pragma once
// Paths a team gives the controller, and the track it follows: the path sampled by arc length, with heading,
// curvature and the fastest speed the robot's limits allow (docs/mpc.md, "Calling interface").
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace fire::mpc {

inline constexpr std::size_t kMaxWaypoints = 64;
inline constexpr std::size_t kTrackSamples = 512;

// Waypoints in meters, world frame, joined by a smooth curve through every one. A dense list from a path tool
// works the same way.
template <class T> class Path {
  public:
    Path &add(T x, T y) {
        if (count_ < kMaxWaypoints) {
            points_[count_++] = {x, y};
        }

        return *this;
    }

    // Heading at either end, rad. Without one, the curve leaves and arrives along its first and last legs
    Path &startHeading(T yaw) {
        start_heading_ = yaw;
        has_start_ = true;

        return *this;
    }
    Path &endHeading(T yaw) {
        end_heading_ = yaw;
        has_end_ = true;

        return *this;
    }

    T max_speed = T(0);   // m/s. 0 means the robot's own limit
    bool reverse = false; // Drive it backward

    struct Point {
        T x{}, y{};
    };

    std::size_t size() const {
        return count_;
    }
    const Point &operator[](std::size_t i) const {
        return points_[i];
    }

    bool hasStartHeading() const {
        return has_start_;
    }
    bool hasEndHeading() const {
        return has_end_;
    }
    T startHeading() const {
        return start_heading_;
    }
    T endHeading() const {
        return end_heading_;
    }

  private:
    std::array<Point, kMaxWaypoints> points_{};
    std::size_t count_ = 0;
    T start_heading_{}, end_heading_{};
    bool has_start_ = false, has_end_ = false;
};

// Limits for the speed profile
template <class T> struct ProfileLimits {
    T speed{};         // m/s
    T accel{};         // m/s^2, speeding up and braking
    T lateral_accel{}; // m/s^2 in curves
    T start_speed{};   // m/s at the first sample
};

template <class T> struct TrackSample {
    T x{}, y{};
    T heading{};   // rad, unwrapped along the track, the direction of travel
    T curvature{}; // 1/m, positive to the left
    T speed{};     // m/s, the profile, never negative
};

template <class T> struct TrackPoint {
    T x{}, y{}, heading{}, curvature{}, speed{};
};

// The path sampled at even arc length
template <class T> class Track {
  public:
    // Fewer than 2 waypoints, or zero length, gives an empty track
    void build(const Path<T> &path, T min_spacing);
    void profile(const ProfileLimits<T> &limits);

    bool empty() const {
        return count_ < 2;
    }
    T length() const {
        return spacing_ * T(count_ - 1);
    }

    // Interpolated, clamped to the ends
    TrackPoint<T> at(T s) const;

    // Arc length of the closest point, searching `reach` meters either side of `hint`
    T project(T x, T y, T hint, T reach) const;

  private:
    std::array<TrackSample<T>, kTrackSamples> samples_{};
    std::size_t count_ = 0;
    T spacing_{};
};

//============================= Implementation =============================//

namespace detail {

// A cubic Bezier segment and its derivatives at u in [0, 1]
template <class T> struct Cubic {
    std::array<T, 4> x{}, y{};

    void at(T u, T &px, T &py, T &dx, T &dy, T &ddx, T &ddy) const {
        const T v = T(1) - u;
        const auto eval = [&](const std::array<T, 4> &p, T &pos, T &d1, T &d2) {
            pos = v * v * v * p[0] + T(3) * v * v * u * p[1] + T(3) * v * u * u * p[2] + u * u * u * p[3];
            d1 = T(3) * (v * v * (p[1] - p[0]) + T(2) * v * u * (p[2] - p[1]) + u * u * (p[3] - p[2]));
            d2 = T(6) * (v * (p[2] - T(2) * p[1] + p[0]) + u * (p[3] - T(2) * p[2] + p[1]));
        };
        eval(x, px, dx, ddx);
        eval(y, py, dy, ddy);
    }
};

} // namespace detail

// Catmull-Rom tangents at inner points, written as Bezier segments
template <class T> void Track<T>::build(const Path<T> &path, T min_spacing) {
    using std::atan2, std::cos, std::hypot, std::sin;
    constexpr int kSteps = 64; // Per segment, for arc length

    count_ = 0;
    const std::size_t n = path.size();
    if (n < 2) {
        return;
    }

    const auto tangent = [&](std::size_t i, T &tx, T &ty) {
        const auto &a = path[i == 0 ? 0 : i - 1];
        const auto &b = path[i + 1 < n ? i + 1 : n - 1];
        const T scale = (i == 0 || i + 1 == n) ? T(1) : T(0.5);
        tx = scale * (b.x - a.x);
        ty = scale * (b.y - a.y);

        // A given heading keeps the leg's length
        const bool start = i == 0 && path.hasStartHeading(), end = i + 1 == n && path.hasEndHeading();
        if (start || end) {
            const T yaw = start ? path.startHeading() : path.endHeading();
            const T length = hypot(tx, ty) * (path.reverse ? T(-1) : T(1));
            tx = length * cos(yaw);
            ty = length * sin(yaw);
        }
    };

    std::array<detail::Cubic<T>, kMaxWaypoints> cubic{};
    T total = T(0);
    for (std::size_t i = 0; i + 1 < n; ++i) {
        T t0x, t0y, t1x, t1y;
        tangent(i, t0x, t0y);
        tangent(i + 1, t1x, t1y);

        auto &c = cubic[i];
        c.x = {path[i].x, path[i].x + t0x / T(3), path[i + 1].x - t1x / T(3), path[i + 1].x};
        c.y = {path[i].y, path[i].y + t0y / T(3), path[i + 1].y - t1y / T(3), path[i + 1].y};

        T px, py, dx, dy, ddx, ddy;
        c.at(T(0), px, py, dx, dy, ddx, ddy);
        T last_x = px, last_y = py;
        for (int k = 1; k <= kSteps; ++k) {
            c.at(T(k) / T(kSteps), px, py, dx, dy, ddx, ddy);
            total += hypot(px - last_x, py - last_y);
            last_x = px;
            last_y = py;
        }
    }
    if (!(total > T(0))) {
        return;
    }

    // Even spacing that ends exactly at the end, which is written on its own so rounding can't drop it
    const T pieces = std::min(T(kTrackSamples - 1), std::max(T(1), std::ceil(total / min_spacing)));
    const std::size_t samples = static_cast<std::size_t>(pieces) + 1;
    spacing_ = total / pieces;

    // Walk again, writing a sample at every multiple of the spacing
    T walked = T(0), next = T(0), heading_offset = T(0), last_heading = T(0);
    bool first = true;
    const auto emit = [&](const detail::Cubic<T> &c, T u) {
        T px, py, dx, dy, ddx, ddy;
        c.at(u, px, py, dx, dy, ddx, ddy);

        const T speed = std::max(hypot(dx, dy), T(1e-9));
        T heading = atan2(dy, dx);
        if (!first) {
            // Keep it continuous
            const T pi = T(3.14159265358979);
            while (heading + heading_offset - last_heading > pi) {
                heading_offset -= T(2) * pi;
            }
            while (heading + heading_offset - last_heading < -pi) {
                heading_offset += T(2) * pi;
            }
        }
        heading += heading_offset;
        last_heading = heading;
        first = false;

        auto &s = samples_[count_++];
        s.x = px;
        s.y = py;
        s.heading = heading;
        s.curvature = (dx * ddy - dy * ddx) / (speed * speed * speed);
    };

    for (std::size_t i = 0; i + 1 < n && count_ + 1 < samples; ++i) {
        const auto &c = cubic[i];
        T px, py, dx, dy, ddx, ddy;
        c.at(T(0), px, py, dx, dy, ddx, ddy);
        T last_x = px, last_y = py;

        for (int k = 1; k <= kSteps && count_ + 1 < samples; ++k) {
            const T u0 = T(k - 1) / T(kSteps), u1 = T(k) / T(kSteps);
            c.at(u1, px, py, dx, dy, ddx, ddy);
            const T piece = hypot(px - last_x, py - last_y);

            while (next <= walked + piece && count_ + 1 < samples) {
                const T share = piece > T(0) ? (next - walked) / piece : T(0);
                emit(c, u0 + share * (u1 - u0));
                next += spacing_;
            }

            walked += piece;
            last_x = px;
            last_y = py;
        }
    }
    emit(cubic[n - 2], T(1));

    // Driving backward, the robot faces against the direction of travel. Headings given in the path are the robot's
    if (path.reverse) {
        for (std::size_t i = 0; i < count_; ++i) {
            samples_[i].heading += T(3.14159265358979);
        }
    }

    for (std::size_t i = 0; i < count_; ++i) {
        samples_[i].speed = path.max_speed > T(0) ? path.max_speed : T(1e9);
    }
}

// Fastest speed at each sample: capped by curvature, then by acceleration forward from the start and braking back from
// a stop at the end
template <class T> void Track<T>::profile(const ProfileLimits<T> &limits) {
    using std::abs, std::sqrt;

    if (empty()) {
        return;
    }

    for (std::size_t i = 0; i < count_; ++i) {
        auto &s = samples_[i];
        const T bend = limits.lateral_accel / std::max(abs(s.curvature), T(1e-6));
        s.speed = std::min({s.speed, limits.speed, sqrt(bend)});
    }

    samples_[0].speed = std::min(samples_[0].speed, std::max(limits.start_speed, T(0)));
    for (std::size_t i = 1; i < count_; ++i) {
        const T reach = sqrt(samples_[i - 1].speed * samples_[i - 1].speed + T(2) * limits.accel * spacing_);
        samples_[i].speed = std::min(samples_[i].speed, reach);
    }

    samples_[count_ - 1].speed = T(0);
    for (std::size_t i = count_ - 1; i-- > 0;) {
        const T reach = sqrt(samples_[i + 1].speed * samples_[i + 1].speed + T(2) * limits.accel * spacing_);
        samples_[i].speed = std::min(samples_[i].speed, reach);
    }
}

template <class T> TrackPoint<T> Track<T>::at(T s) const {
    const T place = std::min(std::max(s / spacing_, T(0)), T(count_ - 1));
    const std::size_t i = std::min(static_cast<std::size_t>(place), count_ - 2);
    const T f = place - T(i);
    const auto &a = samples_[i];
    const auto &b = samples_[i + 1];

    const auto mix = [&](T p, T q) { return p + f * (q - p); };
    return {mix(a.x, b.x), mix(a.y, b.y), mix(a.heading, b.heading), mix(a.curvature, b.curvature),
            mix(a.speed, b.speed)};
}

template <class T> T Track<T>::project(T x, T y, T hint, T reach) const {
    const T from = std::max(T(0), (hint - reach) / spacing_);
    const T to = std::min(T(count_ - 1), (hint + reach) / spacing_);
    std::size_t lo = static_cast<std::size_t>(from), hi = static_cast<std::size_t>(to);
    hi = std::min(std::max(hi, lo + 1), count_ - 1);

    // Closest point on each piece between samples
    T best = T(1e30), best_s = hint;
    for (std::size_t i = lo; i < hi; ++i) {
        const auto &a = samples_[i];
        const auto &b = samples_[i + 1];
        const T ex = b.x - a.x, ey = b.y - a.y;
        const T length2 = ex * ex + ey * ey;
        const T f = length2 > T(0) ? std::min(std::max(((x - a.x) * ex + (y - a.y) * ey) / length2, T(0)), T(1)) : T(0);

        const T dx = a.x + f * ex - x, dy = a.y + f * ey - y;
        const T d2 = dx * dx + dy * dy;
        if (d2 < best) {
            best = d2;
            best_s = (T(i) + f) * spacing_;
        }
    }

    return best_s;
}

} // namespace fire::mpc
