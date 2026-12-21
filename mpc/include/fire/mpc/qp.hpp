#pragma once
// A fixed-size QP over a horizon of N stages (docs/mpc.md), solved by a primal-dual interior point method with a
// Riccati factorization per iteration, so the cost grows with N.
//
//   minimize   sum_k  1/2 x'Q x + u'S x + 1/2 u'R u + q'x + r'u  +  l1'sigma + 1/2 sigma' diag(l2) sigma
//   subject to x[k+1] = A x + B u + c,  x[0] given
//              lower <= u <= upper                    hard
//              C x + D u - sigma <= d,  sigma >= 0    soft
//
// Stage N has only Q, q, C, d and the penalties. Every iterate keeps the dynamics and all inequalities satisfied, so
// a solve cut short at the iteration limit still returns a plan that respects the input bounds.
//
// No allocation, exceptions, virtual calls or I/O.
#include "fire/math.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace fire::mpc {

template <class T, std::size_t NX, std::size_t NU, std::size_t NC> struct QpStage {
    Matrix<T, NX, NX> Q;
    Matrix<T, NU, NX> S;
    Matrix<T, NU, NU> R;
    Vector<T, NX> q{};
    Vector<T, NU> r{};

    Matrix<T, NX, NX> A;
    Matrix<T, NX, NU> B;
    Vector<T, NX> c{};

    Vector<T, NU> lower{}, upper{};

    // Soft rows. A row nobody needs gets a large d
    Matrix<T, NC, NX> C;
    Matrix<T, NC, NU> D;
    Vector<T, NC> d{};
    Vector<T, NC> l1{}, l2{}; // Penalty per unit of violation, and its quadratic part (positive)
};

template <class T, std::size_t N, std::size_t NX, std::size_t NU, std::size_t NC> struct Qp {
    std::array<QpStage<T, NX, NU, NC>, N + 1> stage{};
    Vector<T, NX> initial{};
};

// The plan. Its inputs are the starting guess on entry
template <class T, std::size_t N, std::size_t NX, std::size_t NU, std::size_t NC> struct QpSolution {
    std::array<Vector<T, NX>, N + 1> x{};
    std::array<Vector<T, NU>, N> u{};
    std::array<Vector<T, NC>, N + 1> slack{};
};

template <class T> struct QpSettings {
    int max_iterations = 20;
    T tolerance = T(1e-6);       // On the mean complementarity, and on residuals relative to the gradient's size
    T initial_barrier = T(1e-1); // Starting complementarity of each row
    T initial_slack = T(1);      // How far a soft row starts inside its slack
    T margin = T(1e-3);          // Share of the input range a starting guess keeps from its bounds
    T step_fraction = T(0.995);  // Share of the way to a bound a step may go
};

enum class QpStatus : std::uint8_t { Converged, IterationLimit, Failed };

template <class T> struct QpResult {
    QpStatus status = QpStatus::Failed;
    int iterations = 0;
    T barrier{};  // Mean complementarity at the end
    T residual{}; // Largest stationarity residual at the end, relative
};

template <class T, std::size_t N, std::size_t NX, std::size_t NU, std::size_t NC> class QpSolver {
  public:
    using Problem = Qp<T, N, NX, NU, NC>;
    using Solution = QpSolution<T, N, NX, NU, NC>;

    // On Failed the solution holds the last good iterate.
    QpResult<T> solve(const Problem &qp, Solution &plan, const QpSettings<T> &settings = {});

  private:
    static constexpr std::size_t kBox = 2 * NU;
    static constexpr std::size_t kRows = (N * kBox + (N + 1) * 2 * NC);

    // Slack t and multiplier l of every inequality: upper bounds then lower, soft rows, slack bounds
    struct Rows {
        Vector<T, kBox> box_t{}, box_l{};
        Vector<T, NC> soft_t{}, soft_l{};
        Vector<T, NC> bound_t{}, bound_l{};
    };

    struct Step {
        std::array<Vector<T, NX>, N + 1> x{};
        std::array<Vector<T, NU>, N> u{};
        std::array<Vector<T, NC>, N + 1> slack{};
        std::array<Rows, N + 1> rows{};
        std::array<Vector<T, NX>, N + 1> pi{};
    };

    T softRow(const QpStage<T, NX, NU, NC> &st, std::size_t k, std::size_t i, const Solution &plan) const;
    void start(const Problem &qp, Solution &plan, const QpSettings<T> &settings);
    T stationarity(const Problem &qp, const Solution &plan) const;
    bool factor(const Problem &qp);
    void direction(const Problem &qp, const Solution &plan, const Step *affine, T target, Step &out);
    void longest(const Step &step, T fraction, T &primal, T &dual) const;
    T barrier() const;

    std::array<Rows, N + 1> rows_{};
    std::array<Vector<T, NX>, N + 1> pi_{};

    // Riccati factors: cost to go, feedback, and the Cholesky factor of the input block
    std::array<Matrix<T, NX, NX>, N + 1> P_{};
    std::array<Matrix<T, NU, NX>, N> K_{};
    std::array<Matrix<T, NU, NU>, N> L_{};

    Step affine_{}, step_{};
};

//============================= Implementation =============================//

namespace detail {

// Lower Cholesky factor in place. False if not positive definite
template <class T, std::size_t M> bool cholesky(Matrix<T, M, M> &a) {
    using std::sqrt;

    for (std::size_t j = 0; j < M; ++j) {
        T diagonal = a(j, j);
        for (std::size_t k = 0; k < j; ++k) {
            diagonal -= a(j, k) * a(j, k);
        }
        if (!(diagonal > T(0))) {
            return false;
        }

        a(j, j) = sqrt(diagonal);
        for (std::size_t i = j + 1; i < M; ++i) {
            T sum = a(i, j);
            for (std::size_t k = 0; k < j; ++k) {
                sum -= a(i, k) * a(j, k);
            }
            a(i, j) = sum / a(j, j);
        }
        for (std::size_t i = 0; i < j; ++i) {
            a(i, j) = T(0);
        }
    }

    return true;
}

// Solves L L' x = b in place
template <class T, std::size_t M> void cholSolve(const Matrix<T, M, M> &l, Vector<T, M> &b) {
    for (std::size_t i = 0; i < M; ++i) {
        for (std::size_t k = 0; k < i; ++k) {
            b[i] -= l(i, k) * b[k];
        }
        b[i] /= l(i, i);
    }

    for (std::size_t i = M; i-- > 0;) {
        for (std::size_t k = i + 1; k < M; ++k) {
            b[i] -= l(k, i) * b[k];
        }
        b[i] /= l(i, i);
    }
}

template <class T, std::size_t R, std::size_t C>
Vector<T, R> times(const Matrix<T, R, C> &m, const Vector<T, C> &v) {
    Vector<T, R> out{};
    for (std::size_t i = 0; i < R; ++i) {
        for (std::size_t j = 0; j < C; ++j) {
            out[i] += m(i, j) * v[j];
        }
    }

    return out;
}

// m' v
template <class T, std::size_t R, std::size_t C>
Vector<T, C> timesT(const Matrix<T, R, C> &m, const Vector<T, R> &v) {
    Vector<T, C> out{};
    for (std::size_t i = 0; i < R; ++i) {
        for (std::size_t j = 0; j < C; ++j) {
            out[j] += m(i, j) * v[i];
        }
    }

    return out;
}

template <class T> bool finite(const T &x) {
    using std::isfinite;
    return isfinite(x);
}

} // namespace detail

template <class T, std::size_t N, std::size_t NX, std::size_t NU, std::size_t NC>
T QpSolver<T, N, NX, NU, NC>::softRow(const QpStage<T, NX, NU, NC> &st, std::size_t k, std::size_t i,
                                      const Solution &plan) const {
    T g = -st.d[i];
    for (std::size_t j = 0; j < NX; ++j) {
        g += st.C(i, j) * plan.x[k][j];
    }
    if (k < N) {
        for (std::size_t j = 0; j < NU; ++j) {
            g += st.D(i, j) * plan.u[k][j];
        }
    }

    return g;
}

// Pulls the guess inside its bounds, rolls the dynamics out from it, and starts every inequality strictly inside
template <class T, std::size_t N, std::size_t NX, std::size_t NU, std::size_t NC>
void QpSolver<T, N, NX, NU, NC>::start(const Problem &qp, Solution &plan, const QpSettings<T> &settings) {
    plan.x[0] = qp.initial;
    for (std::size_t k = 0; k <= N; ++k) {
        const auto &st = qp.stage[k];
        auto &rows = rows_[k];

        if (k < N) {
            for (std::size_t j = 0; j < NU; ++j) {
                const T keep = settings.margin * (st.upper[j] - st.lower[j]);
                plan.u[k][j] = std::min(std::max(plan.u[k][j], st.lower[j] + keep), st.upper[j] - keep);

                rows.box_t[j] = st.upper[j] - plan.u[k][j];
                rows.box_t[NU + j] = plan.u[k][j] - st.lower[j];
            }

            const auto ax = detail::times(st.A, plan.x[k]);
            const auto bu = detail::times(st.B, plan.u[k]);
            for (std::size_t i = 0; i < NX; ++i) {
                plan.x[k + 1][i] = ax[i] + bu[i] + st.c[i];
            }
        }

        for (std::size_t i = 0; i < NC; ++i) {
            const T g = softRow(st, k, i, plan);
            plan.slack[k][i] = std::max(g, T(0)) + settings.initial_slack;
            rows.soft_t[i] = plan.slack[k][i] - g;
            rows.bound_t[i] = plan.slack[k][i];
        }

        for (std::size_t j = 0; j < kBox; ++j) {
            rows.box_l[j] = settings.initial_barrier / rows.box_t[j];
        }
        for (std::size_t i = 0; i < NC; ++i) {
            rows.soft_l[i] = settings.initial_barrier / rows.soft_t[i];
            rows.bound_l[i] = settings.initial_barrier / rows.bound_t[i];
        }

        pi_[k] = {};
    }
}

template <class T, std::size_t N, std::size_t NX, std::size_t NU, std::size_t NC>
T QpSolver<T, N, NX, NU, NC>::barrier() const {
    T sum = T(0);
    for (std::size_t k = 0; k <= N; ++k) {
        const auto &rows = rows_[k];
        if (k < N) {
            for (std::size_t j = 0; j < kBox; ++j) {
                sum += rows.box_t[j] * rows.box_l[j];
            }
        }
        for (std::size_t i = 0; i < NC; ++i) {
            sum += rows.soft_t[i] * rows.soft_l[i] + rows.bound_t[i] * rows.bound_l[i];
        }
    }

    return sum / T(kRows);
}

// Largest gradient of the Lagrangian, over the largest term in it (at least 1), since rounding grows with the terms.
// Rows and dynamics stay satisfied, so this and the barrier decide convergence
template <class T, std::size_t N, std::size_t NX, std::size_t NU, std::size_t NC>
T QpSolver<T, N, NX, NU, NC>::stationarity(const Problem &qp, const Solution &plan) const {
    using std::abs;

    T worst = T(0), scale = T(1);
    for (std::size_t k = 0; k <= N; ++k) {
        const auto &st = qp.stage[k];
        const auto &rows = rows_[k];

        auto gx = detail::times(st.Q, plan.x[k]);
        const auto cl = detail::timesT(st.C, rows.soft_l);
        for (std::size_t i = 0; i < NX; ++i) {
            scale = std::max({scale, abs(gx[i]), abs(cl[i]), abs(pi_[k][i])});
            gx[i] += st.q[i] + cl[i] - pi_[k][i];
        }

        if (k < N) {
            const auto su = detail::timesT(st.S, plan.u[k]);
            const auto ap = detail::timesT(st.A, pi_[k + 1]);
            for (std::size_t i = 0; i < NX; ++i) {
                gx[i] += su[i] + ap[i];
            }

            auto gu = detail::times(st.R, plan.u[k]);
            const auto sx = detail::times(st.S, plan.x[k]);
            const auto dl = detail::timesT(st.D, rows.soft_l);
            const auto bp = detail::timesT(st.B, pi_[k + 1]);
            for (std::size_t j = 0; j < NU; ++j) {
                scale = std::max({scale, abs(gu[j]), abs(sx[j]), abs(bp[j]), abs(dl[j])});
                gu[j] += sx[j] + st.r[j] + dl[j] + bp[j] + rows.box_l[j] - rows.box_l[NU + j];
                worst = std::max(worst, abs(gu[j]));
            }
        }

        // x[0] is fixed, so its gradient is free
        if (k > 0) {
            for (std::size_t i = 0; i < NX; ++i) {
                worst = std::max(worst, abs(gx[i]));
            }
        }

        for (std::size_t i = 0; i < NC; ++i) {
            const T gs = st.l1[i] + st.l2[i] * plan.slack[k][i] - rows.soft_l[i] - rows.bound_l[i];
            worst = std::max(worst, abs(gs));
        }
    }

    return worst / scale;
}

// Riccati recursion on the Hessian with the barrier's weights folded in. Same for predictor and corrector
template <class T, std::size_t N, std::size_t NX, std::size_t NU, std::size_t NC>
bool QpSolver<T, N, NX, NU, NC>::factor(const Problem &qp) {
    // Stage N: Q plus the soft rows, whose slack is eliminated row by row
    const auto addSoft = [&](const QpStage<T, NX, NU, NC> &st, const Rows &rows, std::size_t k, Matrix<T, NX, NX> &q,
                             Matrix<T, NU, NX> &s, Matrix<T, NU, NU> &r) {
        for (std::size_t i = 0; i < NC; ++i) {
            const T ws = rows.soft_l[i] / rows.soft_t[i];
            const T wb = rows.bound_l[i] / rows.bound_t[i];
            const T weight = ws * (st.l2[i] + wb) / (st.l2[i] + ws + wb);

            // Rows are mostly zeros, so skip those
            for (std::size_t a = 0; a < NX; ++a) {
                const T ca = weight * st.C(i, a);
                if (ca == T(0)) {
                    continue;
                }
                for (std::size_t b = 0; b < NX; ++b) {
                    q(a, b) += ca * st.C(i, b);
                }
            }
            if (k < N) {
                for (std::size_t a = 0; a < NU; ++a) {
                    const T da = weight * st.D(i, a);
                    if (da == T(0)) {
                        continue;
                    }
                    for (std::size_t b = 0; b < NX; ++b) {
                        s(a, b) += da * st.C(i, b);
                    }
                    for (std::size_t b = 0; b < NU; ++b) {
                        r(a, b) += da * st.D(i, b);
                    }
                }
            }
        }
    };

    Matrix<T, NU, NX> unused_s;
    Matrix<T, NU, NU> unused_r;
    P_[N] = qp.stage[N].Q;
    addSoft(qp.stage[N], rows_[N], N, P_[N], unused_s, unused_r);

    for (std::size_t k = N; k-- > 0;) {
        const auto &st = qp.stage[k];
        const auto &P = P_[k + 1];

        Matrix<T, NX, NX> q = st.Q;
        Matrix<T, NU, NX> s = st.S;
        Matrix<T, NU, NU> r = st.R;
        addSoft(st, rows_[k], k, q, s, r);
        for (std::size_t j = 0; j < NU; ++j) {
            r(j, j) += rows_[k].box_l[j] / rows_[k].box_t[j] + rows_[k].box_l[NU + j] / rows_[k].box_t[NU + j];
        }

        // Dynamics are sparse too: skip zero entries of A and B
        Matrix<T, NX, NX> pa;
        Matrix<T, NX, NU> pb;
        for (std::size_t m = 0; m < NX; ++m) {
            for (std::size_t j = 0; j < NX; ++j) {
                const T a = st.A(m, j);
                if (a == T(0)) {
                    continue;
                }
                for (std::size_t i = 0; i < NX; ++i) {
                    pa(i, j) += P(i, m) * a;
                }
            }
            for (std::size_t j = 0; j < NU; ++j) {
                const T b = st.B(m, j);
                if (b == T(0)) {
                    continue;
                }
                for (std::size_t i = 0; i < NX; ++i) {
                    pb(i, j) += P(i, m) * b;
                }
            }
        }

        for (std::size_t m = 0; m < NX; ++m) {
            for (std::size_t a = 0; a < NX; ++a) {
                const T am = st.A(m, a);
                if (am == T(0)) {
                    continue;
                }
                for (std::size_t b = 0; b < NX; ++b) {
                    q(a, b) += am * pa(m, b);
                }
            }
            for (std::size_t a = 0; a < NU; ++a) {
                const T bm = st.B(m, a);
                if (bm == T(0)) {
                    continue;
                }
                for (std::size_t b = 0; b < NX; ++b) {
                    s(a, b) += bm * pa(m, b);
                }
                for (std::size_t b = 0; b < NU; ++b) {
                    r(a, b) += bm * pb(m, b);
                }
            }
        }

        if (!detail::cholesky(r)) {
            return false;
        }
        L_[k] = r;

        // K = -R^-1 S, column by column
        for (std::size_t b = 0; b < NX; ++b) {
            Vector<T, NU> column;
            for (std::size_t a = 0; a < NU; ++a) {
                column[a] = -s(a, b);
            }
            detail::cholSolve(r, column);
            for (std::size_t a = 0; a < NU; ++a) {
                K_[k](a, b) = column[a];
            }
        }

        // P = Q + S' K, kept symmetric
        auto &next = P_[k];
        for (std::size_t a = 0; a < NX; ++a) {
            for (std::size_t b = a; b < NX; ++b) {
                T sum = q(a, b);
                for (std::size_t m = 0; m < NU; ++m) {
                    sum += s(m, a) * K_[k](m, b);
                }
                next(a, b) = sum;
                next(b, a) = sum;
            }
        }
    }

    return true;
}

// Newton direction for a complementarity target. With `affine` given, adds Mehrotra's second-order correction
template <class T, std::size_t N, std::size_t NX, std::size_t NU, std::size_t NC>
void QpSolver<T, N, NX, NU, NC>::direction(const Problem &qp, const Solution &plan, const Step *affine, T target,
                                           Step &out) {
    // rho = (W r_g - r_c) / ... per row, with r_g = 0 for iterates that stay feasible. r_c = t l (+ dt dl) - target
    const auto rho = [&](T t, T l, T dt_dl) { return -(t * l + dt_dl - target) / t; };

    std::array<Vector<T, NX>, N + 1> gx;
    std::array<Vector<T, NU>, N> gu;
    std::array<Vector<T, NC>, N + 1> soft_rho, bound_rho, slack_grad;
    std::array<Vector<T, kBox>, N> box_rho;

    // Gradient of the barrier problem at the plan, slacks eliminated
    for (std::size_t k = 0; k <= N; ++k) {
        const auto &st = qp.stage[k];
        const auto &rows = rows_[k];
        const Rows *a = affine != nullptr ? &affine->rows[k] : nullptr;

        gx[k] = detail::times(st.Q, plan.x[k]);
        for (std::size_t i = 0; i < NX; ++i) {
            gx[k][i] += st.q[i];
        }

        if (k < N) {
            const auto su = detail::timesT(st.S, plan.u[k]);
            for (std::size_t i = 0; i < NX; ++i) {
                gx[k][i] += su[i];
            }

            gu[k] = detail::times(st.R, plan.u[k]);
            const auto sx = detail::times(st.S, plan.x[k]);
            for (std::size_t j = 0; j < NU; ++j) {
                gu[k][j] += sx[j] + st.r[j];
            }

            for (std::size_t j = 0; j < kBox; ++j) {
                const T dd = a != nullptr ? a->box_t[j] * a->box_l[j] : T(0);
                box_rho[k][j] = rho(rows.box_t[j], rows.box_l[j], dd);
            }
            for (std::size_t j = 0; j < NU; ++j) {
                gu[k][j] += (rows.box_l[j] + box_rho[k][j]) - (rows.box_l[NU + j] + box_rho[k][NU + j]);
            }
        }

        for (std::size_t i = 0; i < NC; ++i) {
            const T ds = a != nullptr ? a->soft_t[i] * a->soft_l[i] : T(0);
            const T db = a != nullptr ? a->bound_t[i] * a->bound_l[i] : T(0);
            soft_rho[k][i] = rho(rows.soft_t[i], rows.soft_l[i], ds);
            bound_rho[k][i] = rho(rows.bound_t[i], rows.bound_l[i], db);

            const T ws = rows.soft_l[i] / rows.soft_t[i];
            const T wb = rows.bound_l[i] / rows.bound_t[i];
            const T gs = st.l1[i] + st.l2[i] * plan.slack[k][i] - (rows.soft_l[i] + soft_rho[k][i]) -
                         (rows.bound_l[i] + bound_rho[k][i]);
            slack_grad[k][i] = gs;

            const T weight = rows.soft_l[i] + soft_rho[k][i] + ws * gs / (st.l2[i] + ws + wb);
            for (std::size_t j = 0; j < NX; ++j) {
                gx[k][j] += weight * st.C(i, j);
            }
            if (k < N) {
                for (std::size_t j = 0; j < NU; ++j) {
                    gu[k][j] += weight * st.D(i, j);
                }
            }
        }
    }

    // Backward: p is the cost to go's gradient. Dynamics are satisfied, so their residual is zero
    std::array<Vector<T, NX>, N + 1> p;
    std::array<Vector<T, NU>, N> feed;
    p[N] = gx[N];
    for (std::size_t k = N; k-- > 0;) {
        const auto &st = qp.stage[k];

        auto re = gu[k];
        const auto bp = detail::timesT(st.B, p[k + 1]);
        for (std::size_t j = 0; j < NU; ++j) {
            re[j] += bp[j];
        }

        feed[k] = re;
        detail::cholSolve(L_[k], feed[k]);
        for (std::size_t j = 0; j < NU; ++j) {
            feed[k][j] = -feed[k][j];
        }

        p[k] = gx[k];
        const auto ap = detail::timesT(st.A, p[k + 1]);
        const auto kr = detail::timesT(K_[k], re);
        for (std::size_t i = 0; i < NX; ++i) {
            p[k][i] += ap[i] + kr[i];
        }
    }

    // Forward: the step, the new dynamics multipliers, then each row's slack and multiplier
    out.x[0] = {};
    for (std::size_t k = 0; k <= N; ++k) {
        const auto &st = qp.stage[k];
        const auto &rows = rows_[k];
        auto &step = out.rows[k];

        const auto px = detail::times(P_[k], out.x[k]);
        for (std::size_t i = 0; i < NX; ++i) {
            out.pi[k][i] = px[i] + p[k][i];
        }

        if (k < N) {
            out.u[k] = detail::times(K_[k], out.x[k]);
            for (std::size_t j = 0; j < NU; ++j) {
                out.u[k][j] += feed[k][j];
            }

            const auto ax = detail::times(st.A, out.x[k]);
            const auto bu = detail::times(st.B, out.u[k]);
            for (std::size_t i = 0; i < NX; ++i) {
                out.x[k + 1][i] = ax[i] + bu[i];
            }

            for (std::size_t j = 0; j < NU; ++j) {
                const T w_up = rows.box_l[j] / rows.box_t[j];
                const T w_down = rows.box_l[NU + j] / rows.box_t[NU + j];
                step.box_t[j] = -out.u[k][j];
                step.box_l[j] = box_rho[k][j] + w_up * out.u[k][j];
                step.box_t[NU + j] = out.u[k][j];
                step.box_l[NU + j] = box_rho[k][NU + j] - w_down * out.u[k][j];
            }
        }

        for (std::size_t i = 0; i < NC; ++i) {
            T along = T(0);
            for (std::size_t j = 0; j < NX; ++j) {
                along += st.C(i, j) * out.x[k][j];
            }
            if (k < N) {
                for (std::size_t j = 0; j < NU; ++j) {
                    along += st.D(i, j) * out.u[k][j];
                }
            }

            const T ws = rows.soft_l[i] / rows.soft_t[i];
            const T wb = rows.bound_l[i] / rows.bound_t[i];
            const T ds = (-slack_grad[k][i] + ws * along) / (st.l2[i] + ws + wb);
            out.slack[k][i] = ds;

            step.soft_t[i] = ds - along;
            step.soft_l[i] = soft_rho[k][i] + ws * (along - ds);
            step.bound_t[i] = ds;
            step.bound_l[i] = bound_rho[k][i] - wb * ds;
        }
    }
}

// Longest steps, as shares of the full one, that keep slacks and multipliers positive
template <class T, std::size_t N, std::size_t NX, std::size_t NU, std::size_t NC>
void QpSolver<T, N, NX, NU, NC>::longest(const Step &step, T fraction, T &primal, T &dual) const {
    primal = T(1);
    dual = T(1);

    const auto limit = [&](T value, T change, T &alpha) {
        if (change < T(0)) {
            alpha = std::min(alpha, -fraction * value / change);
        }
    };

    for (std::size_t k = 0; k <= N; ++k) {
        const auto &rows = rows_[k];
        const auto &d = step.rows[k];
        if (k < N) {
            for (std::size_t j = 0; j < kBox; ++j) {
                limit(rows.box_t[j], d.box_t[j], primal);
                limit(rows.box_l[j], d.box_l[j], dual);
            }
        }
        for (std::size_t i = 0; i < NC; ++i) {
            limit(rows.soft_t[i], d.soft_t[i], primal);
            limit(rows.bound_t[i], d.bound_t[i], primal);
            limit(rows.soft_l[i], d.soft_l[i], dual);
            limit(rows.bound_l[i], d.bound_l[i], dual);
        }
    }
}

template <class T, std::size_t N, std::size_t NX, std::size_t NU, std::size_t NC>
QpResult<T> QpSolver<T, N, NX, NU, NC>::solve(const Problem &qp, Solution &plan, const QpSettings<T> &settings) {
    QpResult<T> result;
    start(qp, plan, settings);

    for (int iteration = 0;; ++iteration) {
        result.iterations = iteration;
        result.barrier = barrier();
        result.residual = stationarity(qp, plan);
        if (!detail::finite(result.barrier) || !detail::finite(result.residual)) {
            result.status = QpStatus::Failed;
            return result;
        }

        if (result.barrier <= settings.tolerance && result.residual <= settings.tolerance) {
            result.status = QpStatus::Converged;
            return result;
        }
        if (iteration >= settings.max_iterations) {
            result.status = QpStatus::IterationLimit;
            return result;
        }

        if (!factor(qp)) {
            result.status = QpStatus::Failed;
            return result;
        }

        // Predictor, then the corrector aimed at a share of the barrier the predictor could reach
        direction(qp, plan, nullptr, T(0), affine_);
        T primal, dual;
        longest(affine_, T(1), primal, dual);

        T reached = T(0);
        for (std::size_t k = 0; k <= N; ++k) {
            const auto &rows = rows_[k];
            const auto &d = affine_.rows[k];
            if (k < N) {
                for (std::size_t j = 0; j < kBox; ++j) {
                    reached += (rows.box_t[j] + primal * d.box_t[j]) * (rows.box_l[j] + dual * d.box_l[j]);
                }
            }
            for (std::size_t i = 0; i < NC; ++i) {
                reached += (rows.soft_t[i] + primal * d.soft_t[i]) * (rows.soft_l[i] + dual * d.soft_l[i]);
                reached += (rows.bound_t[i] + primal * d.bound_t[i]) * (rows.bound_l[i] + dual * d.bound_l[i]);
            }
        }
        reached /= T(kRows);

        // Aim no lower than a tenth of the tolerance, so the weights of active rows stay bounded
        const T ratio = reached / result.barrier;
        const T target = std::max(ratio * ratio * ratio * result.barrier, settings.tolerance / T(10));
        direction(qp, plan, &affine_, target, step_);
        longest(step_, settings.step_fraction, primal, dual);

        // Take the step only if it stays finite, so a failure leaves the last good iterate
        bool good = detail::finite(primal) && detail::finite(dual);
        for (std::size_t k = 0; good && k <= N; ++k) {
            for (std::size_t i = 0; i < NX; ++i) {
                good = good && detail::finite(step_.x[k][i]) && detail::finite(step_.pi[k][i]);
            }
        }
        if (!good) {
            result.status = QpStatus::Failed;
            return result;
        }

        for (std::size_t k = 0; k <= N; ++k) {
            auto &rows = rows_[k];
            const auto &d = step_.rows[k];

            for (std::size_t i = 0; i < NX; ++i) {
                plan.x[k][i] += primal * step_.x[k][i];
                pi_[k][i] += dual * (step_.pi[k][i] - pi_[k][i]);
            }
            if (k < N) {
                for (std::size_t j = 0; j < NU; ++j) {
                    plan.u[k][j] += primal * step_.u[k][j];
                }
                for (std::size_t j = 0; j < kBox; ++j) {
                    rows.box_t[j] += primal * d.box_t[j];
                    rows.box_l[j] += dual * d.box_l[j];
                }
            }
            for (std::size_t i = 0; i < NC; ++i) {
                plan.slack[k][i] += primal * step_.slack[k][i];
                rows.soft_t[i] += primal * d.soft_t[i];
                rows.bound_t[i] += primal * d.bound_t[i];
                rows.soft_l[i] += dual * d.soft_l[i];
                rows.bound_l[i] += dual * d.bound_l[i];
            }
        }
    }
}

} // namespace fire::mpc
