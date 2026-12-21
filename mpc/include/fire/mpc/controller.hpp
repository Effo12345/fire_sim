#pragma once
// The MPC (docs/mpc.md): real-time iteration on the prediction model, one QP per cycle, delay rolled forward.
//
//   fire::mpc::Controller<float> mpc(robot);   // Global or static: it is too large for a task's stack
//   mpc.follow(path);                          // or mpc.moveTo({x, y, yaw})
//   while (!mpc.done()) {
//       const auto command = mpc.update(estimate, now);
//       ...drive each side with command.left and command.right volts
//   }
//
// No allocation, exceptions, virtual calls or I/O after construction.
#include "fire/mpc/path.hpp"
#include "fire/mpc/qp.hpp"
#include "fire/prediction.hpp"
#include "fire/robot_config.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace fire::mpc {

// Cost weights. Every default is a starting point for tuning in fire_sim, not measured on a robot
template <class T> struct Weights {
    T cross_track = T(1600);    // 1/m^2, off the path sideways
    T along_track = T(20);      // 1/m^2, ahead of or behind the reference point
    T heading = T(2);           // 1/rad^2. Light: a sliding robot must face off the path to follow it
    T drift = T(20);            // s^2/m^2, on the rate of sideways error, v_ref (yaw - yaw_ref) + vy
    T heading_slow = T(40);     // 1/rad^2 more at a standstill, fading out by slow_speed: nothing slides there
    T slow_speed = T(0.3);      // m/s
    T speed = T(10);            // s^2/m^2
    T turn_rate = T(1);         // s^2/rad^2
    T voltage_change = T(0.1);  // 1/V^2, from the last command at the first stage, then from the last plan
    T voltage = T(1e-4);        // 1/V^2
    T terminal = T(20);         // Multiplies the pose and speed terms at the last stage
};

// Soft constraint penalties: per unit of violation, and its quadratic part. Starting points for tuning
template <class T> struct Penalties {
    T voltage = T(10), voltage_quadratic = T(1); // Per V outside the current and traction window
    T speed = T(50), speed_quadratic = T(10);    // Per m/s over the wheel speed limit
    T lateral = T(5), lateral_quadratic = T(1);  // Per m/s^2 over the lateral acceleration limit
};

template <class T> struct Settings {
    T period = T(0.02); // s, one control cycle and one stage

    // m/s, the controller's own model's slip_speed (SmoothingSettings), 0 keeps the robot's. The robot's 0.005 makes
    // sideways friction so steep at a standstill that its Jacobian flips sign and grows tenfold per step there, which
    // wrecks the QP. The plant and the fit keep theirs
    T slip_speed = T(0.05);
    QpSettings<T> qp = {.max_iterations = 15, .tolerance = T(1e-4)};
    int startup_iterations = 1; // QP solves on the first cycle of a new plan

    Weights<T> path{};
    Weights<T> hold{.cross_track = T(200), .along_track = T(400), .heading = T(40), .drift = T(20), .speed = T(20)};
    Penalties<T> penalties{};

    // Speed profile
    T limit_share = T(0.85);  // Share of the model's speed and traction limits the profile plans for
    T lateral_share = T(0.35); // Share of its lateral limit. Lower, since scrub from turning uses grip too
    T max_accel = T(0);      // m/s^2. 0 takes it from the model at a standstill
    T spacing = T(0.01);     // m, least spacing of track samples
    T search = T(0.5);       // m either side of the last progress to look for the robot on the track

    T hold_distance = T(0.03);  // m before the end where following turns into holding the end pose
    T replan_distance = T(0.2); // m between the estimate and the plan that starts a fresh plan

    // moveTo
    T near = T(0.05);      // m. Closer targets are held at once
    T turn_first = T(1.2); // rad off the bearing to the target beyond which the robot turns in place first
    T turned = T(0.1);     // rad from the bearing where turning in place ends
    T retry_distance = T(0.25); // m backed up straight before trying again, when the robot settles off the pose
                                // sideways, which holding can't fix
    int max_retries = 2;

    // done()
    T done_position = T(0.02); // m
    T done_heading = T(0.035); // rad
    T done_speed = T(0.03);    // m/s
    T done_turn_rate = T(0.1); // rad/s
};

template <class T> struct Estimate {
    PredictionState<T> state;
    T time{}; // s, when its readings were taken
};

template <class T> struct Command {
    T left{}, right{}; // V
};

enum class Mode : std::uint8_t { Idle, Follow, Turn, Hold, PendingPose };

template <class T> struct Diagnostics {
    Mode mode = Mode::Idle;
    QpResult<T> qp{};
    int solves = 0;
    bool fresh = false;    // This cycle started a new plan
    bool fallback = false; // The QP failed and the shifted old plan was used
    int retries = 0;       // Times moveTo backed up to try again
    T progress{};          // m along the track
    T cross_track{};       // m, positive left of the path
    T heading_error{};     // rad
    PredictionState<T> start{}; // The estimate rolled forward to when this command acts
};

template <class T, std::size_t N = 20> class Controller {
  public:
    static constexpr std::size_t kStates = 6; // x, y, yaw, v, w, vy
    static constexpr std::size_t kInputs = 2;
    static constexpr std::size_t kRows = 10; // Soft rows per stage, see build()

    using Plan = QpSolution<T, N, kStates, kInputs, kRows>;

    explicit Controller(const RobotConfig &config, const Settings<T> &settings = {});

    void follow(const Path<T> &path);
    void moveTo(T x, T y, T yaw);
    void stop();

    // Call once per period. `time` is now, in the same clock as the estimate's
    Command<T> update(const Estimate<T> &estimate, T time);

    bool done() const {
        return done_;
    }
    const Diagnostics<T> &diagnostics() const {
        return diagnostics_;
    }
    const Plan &plan() const {
        return plan_;
    }
    const Settings<T> &settings() const {
        return settings_;
    }
    const ProfileLimits<T> &profileLimits() const {
        return profile_limits_;
    }

  private:
    struct Reference {
        T x{}, y{}, yaw{}, v{}, w{};
    };

    struct Issued {
        T time{}, left{}, right{};
    };

    PredictionState<T> rollForward(const Estimate<T> &estimate, T time) const;
    void references(const PredictionState<T> &start);
    void build(const PredictionState<T> &start);
    void setCost(std::size_t k, const Reference &ref, const Weights<T> &w, bool last, const Vector<T, kInputs> &from);
    void startPose(const PredictionState<T> &start);
    void startFollow(const Path<T> &path);
    void retry(const PredictionState<T> &now);
    void checkDone(const PredictionState<T> &now);

    PredictionModel<T> model_;
    Settings<T> settings_;
    T delay_{}, max_voltage_{};
    std::array<T, kGroups> side_y_{}; // m, the model's effective track line of each side
    ProfileLimits<T> profile_limits_{};
    T turn_rate_{}, turn_accel_{};

    Mode mode_ = Mode::Idle;
    Track<T> track_;
    bool reverse_ = false, profiled_ = false;
    T progress_{};
    Reference target_{}; // The pose being held, or turned toward
    Reference goal_{};   // moveTo's pose
    bool pose_goal_ = false, backing_ = false;
    int retries_ = 0;

    Qp<T, N, kStates, kInputs, kRows> qp_{};
    QpSolver<T, N, kStates, kInputs, kRows> solver_{};
    Plan plan_{};
    std::array<Vector<T, kInputs>, N> guess_{};
    std::array<Reference, N + 1> refs_{};
    bool fresh_ = true;

    static constexpr std::size_t kHistory = 16;
    std::array<Issued, kHistory> history_{};
    std::size_t issued_ = 0;

    bool done_ = false;
    Diagnostics<T> diagnostics_{};
};

//============================= Implementation =============================//

namespace detail {

template <class T> constexpr T kPi = T(3.14159265358979323846);

template <class T> T wrap(T angle) {
    using std::round;
    return angle - T(2) * kPi<T> * round(angle / (T(2) * kPi<T>));
}

// A soft row that nobody needs
template <class T> constexpr T kFarRow = T(1e6);

// Step for differences of limits(): small against speeds, large against float rounding
template <class T> constexpr T kLimitStep = T(1e-3);

} // namespace detail

namespace detail {

inline RobotConfig controlConfig(RobotConfig config, double slip_speed) {
    if (slip_speed > 0) {
        config.smoothing.slip_speed = float(slip_speed);
    }

    return config;
}

} // namespace detail

template <class T, std::size_t N>
Controller<T, N>::Controller(const RobotConfig &config, const Settings<T> &settings)
    : model_(detail::controlConfig(config, double(settings.slip_speed))), settings_(settings) {
    delay_ = T(config.parameters.motor_delay.value);
    max_voltage_ = T(config.motor_settings.max_voltage);

    // Each side's track line, as the model weights it: limits() at a standstill falls by back-EMF times wheel speed,
    // so its slopes in v and w give -y. Standing still keeps load transfer and supply out of it
    const PredictionState<T> still{};
    PredictionState<T> moving = still, turning = still;
    moving.v = detail::kLimitStep<T>;
    turning.w = detail::kLimitStep<T>;
    const auto base = model_.limits(still);
    const auto dv = model_.limits(moving);
    const auto dw = model_.limits(turning);
    for (std::size_t g = 0; g < kGroups; ++g) {
        const T slope_v = dv.side[g].voltage_max - base.side[g].voltage_max;
        const T slope_w = dw.side[g].voltage_max - base.side[g].voltage_max;
        side_y_[g] = slope_v != T(0) ? -slope_w / slope_v : T(0);
    }

    // Profile limits from the model, at the share the settings allow
    const T share = settings_.limit_share;
    const T speed = std::min(base.side[0].speed, base.side[1].speed);
    T accel = settings_.max_accel;
    if (!(accel > T(0))) {
        const auto pull = model_.sides(still, max_voltage_, max_voltage_);
        const T drive = pull[0].force + pull[1].force;
        const T grip = base.side[0].force + base.side[1].force;
        accel = std::min(drive, grip) / T(config.parameters.mass.value);
    }

    profile_limits_.speed = share * speed;
    profile_limits_.accel = share * accel;
    profile_limits_.lateral_accel = settings_.lateral_share * base.lateral_accel;

    // Turning in place: each side at the profile's speed and acceleration around its track line
    const T half_track = std::max(T(0.5) * (std::abs(side_y_[0]) + std::abs(side_y_[1])), T(0.05));
    turn_rate_ = profile_limits_.speed / half_track;
    turn_accel_ = profile_limits_.accel / half_track;

    // Hard bounds never change
    for (std::size_t k = 0; k < N; ++k) {
        for (std::size_t j = 0; j < kInputs; ++j) {
            qp_.stage[k].lower[j] = -max_voltage_;
            qp_.stage[k].upper[j] = max_voltage_;
        }
    }
}

template <class T, std::size_t N> void Controller<T, N>::follow(const Path<T> &path) {
    pose_goal_ = false;
    backing_ = false;
    startFollow(path);
}

template <class T, std::size_t N> void Controller<T, N>::startFollow(const Path<T> &path) {
    track_.build(path, settings_.spacing);
    reverse_ = path.reverse;
    profiled_ = false;
    progress_ = T(0);
    mode_ = track_.empty() ? Mode::Idle : Mode::Follow;
    done_ = false;
    fresh_ = true;
}

template <class T, std::size_t N> void Controller<T, N>::moveTo(T x, T y, T yaw) {
    target_ = {x, y, yaw, T(0), T(0)};
    goal_ = target_;
    pose_goal_ = true;
    backing_ = false;
    retries_ = 0;
    mode_ = Mode::PendingPose;
    done_ = false;
    fresh_ = true;
}

template <class T, std::size_t N> void Controller<T, N>::stop() {
    mode_ = Mode::Idle;
    done_ = true;
}

// From the estimate's time to when the next command takes effect, under the commands already issued
template <class T, std::size_t N>
PredictionState<T> Controller<T, N>::rollForward(const Estimate<T> &estimate, T time) const {
    constexpr T kSlop = T(1e-6);
    const T end = time + delay_;
    const T longest = settings_.period; // The model is checked for steps up to about this long

    auto s = estimate.state;
    T t = estimate.time;
    while (t < end - kSlop) {
        // Acting at t: the latest command issued by t - delay. Nothing before the first one
        T left = T(0), right = T(0), latest = -T(1e30), change = end;
        for (std::size_t i = 0; i < std::min(issued_, kHistory); ++i) {
            const auto &c = history_[i];
            const T acts = c.time + delay_;
            if (acts <= t + kSlop && c.time > latest) {
                latest = c.time;
                left = c.left;
                right = c.right;
            } else if (acts > t + kSlop) {
                change = std::min(change, acts);
            }
        }

        const T until = std::min({end, change, t + longest});
        s = model_.step(s, left, right, until - t);
        t = until;
    }

    return s;
}

template <class T, std::size_t N> void Controller<T, N>::startPose(const PredictionState<T> &start) {
    using std::atan2, std::hypot;

    const T dx = target_.x - start.x, dy = target_.y - start.y;
    const T distance = hypot(dx, dy);
    if (distance < settings_.near) {
        mode_ = Mode::Hold;
        return;
    }

    const T bearing = atan2(dy, dx);
    if (std::abs(detail::wrap(bearing - start.yaw)) > settings_.turn_first) {
        mode_ = Mode::Turn;
        return;
    }

    Path<T> path;
    path.add(start.x, start.y).add(target_.x, target_.y).startHeading(start.yaw).endHeading(target_.yaw);
    track_.build(path, settings_.spacing);
    reverse_ = false;
    profiled_ = false;
    progress_ = T(0);
    mode_ = track_.empty() ? Mode::Hold : Mode::Follow;
}

template <class T, std::size_t N> void Controller<T, N>::references(const PredictionState<T> &start) {
    using std::abs, std::atan2, std::cos, std::sin, std::sqrt;

    const T dt = settings_.period;
    const T direction = reverse_ ? T(-1) : T(1);

    if (mode_ == Mode::Follow) {
        if (!profiled_) {
            auto limits = profile_limits_;
            limits.start_speed = std::max(direction * start.v, T(0));
            track_.profile(limits);
            profiled_ = true;
        }

        progress_ = track_.project(start.x, start.y, progress_, settings_.search);
        if (progress_ >= track_.length() - settings_.hold_distance) {
            const auto end = track_.at(track_.length());
            target_ = {end.x, end.y, end.heading, T(0), T(0)};
            mode_ = Mode::Hold;
        }
    }

    if (mode_ == Mode::Follow) {
        // The reference runs at the profile's speed, so a robot that stalls is asked to move on. The profile starts
        // at the robot's speed when the path does
        const auto here = track_.at(progress_);
        T s = progress_;
        T speed = here.speed;
        const T offset = T(2) * detail::kPi<T> * std::round((start.yaw - here.heading) / (T(2) * detail::kPi<T>));

        for (std::size_t k = 0; k <= N; ++k) {
            const auto p = track_.at(s);
            refs_[k] = {p.x, p.y, p.heading + offset, direction * speed, p.curvature * speed};

            // The profile is read where this step would end, since it is zero at a standing start
            const T faster = speed + profile_limits_.accel * dt;
            const T next = std::min(faster, track_.at(s + T(0.5) * (speed + faster) * dt).speed);
            s += T(0.5) * (speed + next) * dt;
            speed = next;
        }

        const T c = cos(refs_[0].yaw), sn = sin(refs_[0].yaw);
        diagnostics_.cross_track = direction * (-sn * (start.x - here.x) + c * (start.y - here.y));
        diagnostics_.heading_error = start.yaw - refs_[0].yaw;
        diagnostics_.progress = progress_;
        return;
    }

    // Turn in place toward the target, or hold a pose: the position stays put
    const T px = mode_ == Mode::Turn ? start.x : target_.x;
    const T py = mode_ == Mode::Turn ? start.y : target_.y;
    const T aim = mode_ == Mode::Turn ? atan2(target_.y - start.y, target_.x - start.x) : target_.yaw;
    const T goal = start.yaw + detail::wrap(aim - start.yaw);

    if (mode_ == Mode::Turn && abs(goal - start.yaw) < settings_.turned) {
        startPose(start);
        fresh_ = true;
        references(start);
        return;
    }

    T yaw = start.yaw, rate = mode_ == Mode::Turn ? start.w : T(0);
    for (std::size_t k = 0; k <= N; ++k) {
        refs_[k] = {px, py, mode_ == Mode::Turn ? yaw : goal, T(0), mode_ == Mode::Turn ? rate : T(0)};

        const T left = goal - yaw;
        const T sign = left >= T(0) ? T(1) : T(-1);
        const T allowed = std::min({turn_rate_, abs(rate) + turn_accel_ * dt, sqrt(T(2) * turn_accel_ * abs(left))});
        const T next = sign * allowed;
        yaw += T(0.5) * (rate + next) * dt;
        if ((goal - yaw) * sign < T(0)) {
            yaw = goal;
        }
        rate = next;
    }

    diagnostics_.cross_track = T(0);
    diagnostics_.heading_error = start.yaw - goal;
}

// Stage cost around a reference: position in the reference's own frame, so off-track and behind weigh differently
template <class T, std::size_t N>
void Controller<T, N>::setCost(std::size_t k, const Reference &ref, const Weights<T> &w, bool last,
                               const Vector<T, kInputs> &from) {
    using std::cos, std::sin;

    auto &st = qp_.stage[k];
    st.Q = {};
    st.S = {};
    st.R = {};
    st.q = {};
    st.r = {};

    const T scale = last ? w.terminal : T(1);
    const T c = cos(ref.yaw), s = sin(ref.yaw);
    const T along = scale * w.along_track, cross = scale * w.cross_track;
    st.Q(0, 0) = along * c * c + cross * s * s;
    st.Q(0, 1) = st.Q(1, 0) = (along - cross) * c * s;
    st.Q(1, 1) = along * s * s + cross * c * c;
    const T slow = std::max(T(0), T(1) - std::abs(ref.v) / w.slow_speed);
    st.Q(2, 2) = scale * (w.heading + slow * w.heading_slow);
    st.Q(3, 3) = scale * w.speed;
    st.Q(4, 4) = scale * w.turn_rate;

    // Sideways drift, linearized at the reference speed: m'x with m on yaw and vy
    const T drift = scale * w.drift;
    st.Q(2, 2) += drift * ref.v * ref.v;
    st.Q(2, 5) = st.Q(5, 2) = drift * ref.v;
    st.Q(5, 5) = drift;

    const std::array<T, 6> target{ref.x, ref.y, ref.yaw, ref.v, ref.w, T(0)};
    for (std::size_t i = 0; i < 6; ++i) {
        for (std::size_t j = 0; j < 6; ++j) {
            st.q[i] -= st.Q(i, j) * target[j];
        }
    }

    // (u - from)' W (u - from): the command acting before stage 0, else the last plan. Tying each stage to the one
    // before it would need two more states, which cost about half the QP
    if (!last) {
        for (std::size_t j = 0; j < kInputs; ++j) {
            st.R(j, j) = w.voltage_change + w.voltage;
            st.r[j] = -w.voltage_change * from[j];
        }
    }
}

// Linearizes along the guess from the start, and writes every stage of the QP
template <class T, std::size_t N> void Controller<T, N>::build(const PredictionState<T> &start) {
    const T dt = settings_.period;
    const auto &weights = mode_ == Mode::Follow ? settings_.path : settings_.hold;
    const auto &pen = settings_.penalties;

    const auto before = issued_ > 0 ? history_[(issued_ - 1) % kHistory] : Issued{};
    const auto toVector = [](const PredictionState<T> &s) {
        return Vector<T, kStates>{s.x, s.y, s.yaw, s.v, s.w, s.vy};
    };

    qp_.initial = toVector(start);
    PredictionState<T> s = start;
    Jacobians<T> j;

    for (std::size_t k = 0; k <= N; ++k) {
        auto &st = qp_.stage[k];
        const bool last = k == N;
        const Vector<T, kInputs> from =
            k == 0 ? Vector<T, kInputs>{before.left, before.right} : plan_.u[std::min(k, N - 1)];
        setCost(k, refs_[k], weights, last, from);

        // Soft rows: 0-3 the voltage window of each side, 4-7 wheel speed, 8-9 lateral acceleration
        st.C = {};
        st.D = {};
        const auto at = model_.limits(s);
        PredictionState<T> sv = s, sw = s;
        sv.v += detail::kLimitStep<T>;
        sw.w += detail::kLimitStep<T>;
        const auto lv = model_.limits(sv);
        const auto lw = model_.limits(sw);
        const T inverse_step = T(1) / detail::kLimitStep<T>;

        for (std::size_t g = 0; g < kGroups; ++g) {
            const auto &lim = at.side[g];
            const std::size_t row = 2 * g;

            if (last) {
                st.d[row] = st.d[row + 1] = detail::kFarRow<T>;
            } else {
                // u - (top + a_v (v - v0) + a_w (w - w0)) <= 0, and the same for the bottom, reversed
                const T top_v = (lv.side[g].voltage_max - lim.voltage_max) * inverse_step;
                const T top_w = (lw.side[g].voltage_max - lim.voltage_max) * inverse_step;
                st.D(row, g) = T(1);
                st.C(row, 3) = -top_v;
                st.C(row, 4) = -top_w;
                st.d[row] = lim.voltage_max - top_v * s.v - top_w * s.w;

                const T bottom_v = (lv.side[g].voltage_min - lim.voltage_min) * inverse_step;
                const T bottom_w = (lw.side[g].voltage_min - lim.voltage_min) * inverse_step;
                st.D(row + 1, g) = T(-1);
                st.C(row + 1, 3) = bottom_v;
                st.C(row + 1, 4) = bottom_w;
                st.d[row + 1] = -lim.voltage_min + bottom_v * s.v + bottom_w * s.w;
            }
            st.l1[row] = st.l1[row + 1] = pen.voltage;
            st.l2[row] = st.l2[row + 1] = pen.voltage_quadratic;

            // +-(v - y w) <= speed
            const std::size_t fast = 4 + 2 * g;
            for (std::size_t r = 0; r < 2; ++r) {
                const T sign = r == 0 ? T(1) : T(-1);
                st.C(fast + r, 3) = sign;
                st.C(fast + r, 4) = -sign * side_y_[g];
                st.d[fast + r] = lim.speed;
                st.l1[fast + r] = pen.speed;
                st.l2[fast + r] = pen.speed_quadratic;
            }
        }

        // +-(w0 v + v0 w - v0 w0) <= lateral limit
        for (std::size_t r = 0; r < 2; ++r) {
            const T sign = r == 0 ? T(1) : T(-1);
            st.C(8 + r, 3) = sign * s.w;
            st.C(8 + r, 4) = sign * s.v;
            st.d[8 + r] = at.lateral_accel + sign * s.v * s.w;
            st.l1[8 + r] = pen.lateral;
            st.l2[8 + r] = pen.lateral_quadratic;
        }

        if (last) {
            break;
        }

        // Dynamics, affine about the guess
        const T left = plan_.u[k][0], right = plan_.u[k][1];
        model_.linearize(s, left, right, dt, j);

        st.A = {};
        st.B = {};
        for (std::size_t r = 0; r < 6; ++r) {
            for (std::size_t c = 0; c < 6; ++c) {
                st.A(r, c) = j.state(r, c);
            }
            st.B(r, 0) = j.input(r, 0);
            st.B(r, 1) = j.input(r, 1);
        }

        const auto here = toVector(s);
        const auto next = toVector(j.next);
        for (std::size_t r = 0; r < kStates; ++r) {
            T affine = next[r] - st.B(r, 0) * left - st.B(r, 1) * right;
            for (std::size_t c = 0; c < kStates; ++c) {
                affine -= st.A(r, c) * here[c];
            }
            st.c[r] = affine;
        }

        s = j.next;
    }
}

template <class T, std::size_t N> void Controller<T, N>::checkDone(const PredictionState<T> &now) {
    using std::abs, std::hypot;

    done_ = mode_ == Mode::Idle ||
            (mode_ == Mode::Hold && !backing_ &&
             hypot(now.x - target_.x, now.y - target_.y) < settings_.done_position &&
             abs(detail::wrap(now.yaw - target_.yaw)) < settings_.done_heading &&
             abs(now.v) < settings_.done_speed && abs(now.w) < settings_.done_turn_rate);
}

template <class T, std::size_t N> Command<T> Controller<T, N>::update(const Estimate<T> &estimate, T time) {
    using std::hypot;

    const auto start = rollForward(estimate, time);
    diagnostics_.start = start;
    diagnostics_.fresh = false;
    diagnostics_.fallback = false;
    diagnostics_.solves = 0;

    if (mode_ == Mode::PendingPose) {
        startPose(start);
    }

    Command<T> command{};
    if (mode_ != Mode::Idle) {
        // Start fresh when the robot has left the old plan, else shift it by one stage
        if (!fresh_ && hypot(start.x - plan_.x[1][0], start.y - plan_.x[1][1]) > settings_.replan_distance) {
            fresh_ = true;
        }

        for (std::size_t k = 0; k < N; ++k) {
            guess_[k] = fresh_ ? Vector<T, kInputs>{} : plan_.u[std::min(k + 1, N - 1)];
        }

        references(start);
        diagnostics_.fresh = fresh_;

        const int solves = fresh_ ? settings_.startup_iterations : 1;
        for (int i = 0; i < solves; ++i) {
            for (std::size_t k = 0; k < N; ++k) {
                plan_.u[k] = guess_[k];
            }
            build(start);

            diagnostics_.qp = solver_.solve(qp_, plan_, settings_.qp);
            ++diagnostics_.solves;
            if (diagnostics_.qp.status == QpStatus::Failed) {
                break;
            }

            for (std::size_t k = 0; k < N; ++k) {
                guess_[k] = plan_.u[k];
            }
        }

        // On failure, the guess is the old plan shifted, which is still a sensible command
        if (diagnostics_.qp.status == QpStatus::Failed) {
            for (std::size_t k = 0; k < N; ++k) {
                plan_.u[k] = guess_[k];
            }
            diagnostics_.fallback = true;
            fresh_ = true;
        } else {
            fresh_ = false;
        }

        command = {plan_.u[0][0], plan_.u[0][1]};
    }

    history_[issued_ % kHistory] = {time, command.left, command.right};
    ++issued_;

    diagnostics_.mode = mode_;
    checkDone(estimate.state);
    retry(estimate.state);
    diagnostics_.retries = retries_;

    return command;
}

// Settled off moveTo's pose: back up straight, then approach again. Done only once settled on the goal itself
template <class T, std::size_t N> void Controller<T, N>::retry(const PredictionState<T> &now) {
    using std::abs, std::cos, std::hypot, std::sin;

    const bool settled = abs(now.v) < settings_.done_speed && abs(now.w) < settings_.done_turn_rate;
    if (!pose_goal_ || mode_ != Mode::Hold || !settled) {
        return;
    }

    if (backing_) {
        backing_ = false;
        target_ = goal_;
        mode_ = Mode::PendingPose;
        fresh_ = true;
        done_ = false;
        return;
    }

    const bool off = hypot(now.x - goal_.x, now.y - goal_.y) >= settings_.done_position;
    if (done_ || !off || retries_ >= settings_.max_retries) {
        return;
    }

    Path<T> back;
    back.add(now.x, now.y)
        .add(now.x - settings_.retry_distance * cos(now.yaw), now.y - settings_.retry_distance * sin(now.yaw));
    back.reverse = true;
    startFollow(back);
    backing_ = true;
    ++retries_;
    done_ = false;
}

} // namespace fire::mpc
