#include "fire/mpc/qp.hpp"

#include "brute_force.hpp"

#include <gtest/gtest.h>

#include <random>

namespace {

using fire::mpc::Qp;
using fire::mpc::QpSettings;
using fire::mpc::QpSolution;
using fire::mpc::QpSolver;
using fire::mpc::QpStatus;

constexpr double kFar = 1e6; // Soft row bound that never binds

QpSettings<double> tight() {
    QpSettings<double> s;
    s.max_iterations = 60;
    s.tolerance = 1e-10;

    return s;
}

// One input, no state that matters: minimize 1/2 (u - target)^2 inside the bounds
template <class T> T scalar(T target, T lower, T upper) {
    Qp<T, 1, 1, 1, 1> qp;
    auto &st = qp.stage[0];
    st.R(0, 0) = T(1);
    st.r[0] = -target;
    st.lower[0] = lower;
    st.upper[0] = upper;
    st.d[0] = T(kFar);
    st.l2[0] = T(1);
    qp.stage[1].d[0] = T(kFar);
    qp.stage[1].l2[0] = T(1);

    QpSolver<T, 1, 1, 1, 1> solver;
    QpSolution<T, 1, 1, 1, 1> plan;
    QpSettings<T> settings;
    settings.max_iterations = 60;
    settings.tolerance = T(sizeof(T) == 4 ? 1e-5 : 1e-10);
    const auto result = solver.solve(qp, plan, settings);
    EXPECT_EQ(result.status, QpStatus::Converged);

    return plan.u[0][0];
}

TEST(Qp, ScalarInsideAndOnBounds) {
    EXPECT_NEAR(scalar<double>(0.3, -1, 1), 0.3, 1e-8);
    EXPECT_NEAR(scalar<double>(5, -1, 1), 1, 1e-8);
    EXPECT_NEAR(scalar<double>(-5, -2, 1), -2, 1e-8);
    EXPECT_NEAR(scalar<float>(0.3f, -1, 1), 0.3f, 1e-4);
    EXPECT_NEAR(scalar<float>(5, -1, 1), 1, 1e-4);
}

// minimize 1/2 (u - 3)^2 with soft row u - s <= 1: an exact penalty holds u at 1, a quadratic one meets halfway
TEST(Qp, SoftRowPenalties) {
    const auto run = [](double l1, double l2) {
        Qp<double, 1, 1, 1, 1> qp;
        auto &st = qp.stage[0];
        st.R(0, 0) = 1;
        st.r[0] = -3;
        st.lower[0] = -10;
        st.upper[0] = 10;
        st.D(0, 0) = 1;
        st.d[0] = 1;
        st.l1[0] = l1;
        st.l2[0] = l2;
        qp.stage[1].d[0] = kFar;
        qp.stage[1].l2[0] = 1;

        QpSolver<double, 1, 1, 1, 1> solver;
        QpSolution<double, 1, 1, 1, 1> plan;
        EXPECT_EQ(solver.solve(qp, plan, tight()).status, QpStatus::Converged);

        return plan;
    };

    const auto exact = run(5, 1e-3);
    EXPECT_NEAR(exact.u[0][0], 1, 1e-6);
    EXPECT_NEAR(exact.slack[0][0], 0, 1e-6);

    // (u - 3) + (u - 1) = 0
    const auto quadratic = run(0, 1);
    EXPECT_NEAR(quadratic.u[0][0], 2, 1e-6);
    EXPECT_NEAR(quadratic.slack[0][0], 1, 1e-6);
}

// A random strictly convex problem with bounds and soft rows that bind
template <std::size_t N, std::size_t NX, std::size_t NU, std::size_t NC>
Qp<double, N, NX, NU, NC> randomQp(std::mt19937 &rng) {
    std::normal_distribution<double> normal(0, 1);
    std::uniform_real_distribution<double> uniform(0, 1);
    Qp<double, N, NX, NU, NC> qp;

    for (std::size_t k = 0; k <= N; ++k) {
        auto &st = qp.stage[k];

        // Stage Hessian M M' + 0.1 I, split into Q, S, R
        constexpr std::size_t kN = NX + NU;
        double m[kN][kN];
        for (auto &row : m) {
            for (auto &v : row) {
                v = 0.7 * normal(rng);
            }
        }
        double h[kN][kN] = {};
        for (std::size_t a = 0; a < kN; ++a) {
            for (std::size_t b = 0; b < kN; ++b) {
                for (std::size_t c = 0; c < kN; ++c) {
                    h[a][b] += m[a][c] * m[b][c];
                }
            }
            h[a][a] += 0.1;
        }
        for (std::size_t a = 0; a < NX; ++a) {
            for (std::size_t b = 0; b < NX; ++b) {
                st.Q(a, b) = h[a][b];
            }
            st.q[a] = 2 * normal(rng);
        }
        for (std::size_t a = 0; a < NU; ++a) {
            for (std::size_t b = 0; b < NX; ++b) {
                st.S(a, b) = k < N ? h[NX + a][b] : 0;
            }
            for (std::size_t b = 0; b < NU; ++b) {
                st.R(a, b) = h[NX + a][NX + b];
            }
            st.r[a] = 3 * normal(rng);
            st.lower[a] = -0.5 - uniform(rng);
            st.upper[a] = 0.5 + uniform(rng);
        }

        for (std::size_t a = 0; a < NX; ++a) {
            for (std::size_t b = 0; b < NX; ++b) {
                st.A(a, b) = (a == b ? 1 : 0) + 0.3 * normal(rng);
            }
            for (std::size_t b = 0; b < NU; ++b) {
                st.B(a, b) = normal(rng);
            }
            st.c[a] = 0.2 * normal(rng);
        }

        for (std::size_t i = 0; i < NC; ++i) {
            for (std::size_t b = 0; b < NX; ++b) {
                st.C(i, b) = normal(rng);
            }
            for (std::size_t b = 0; b < NU; ++b) {
                st.D(i, b) = normal(rng);
            }
            st.d[i] = 0.3 * normal(rng);
            st.l1[i] = 2 * uniform(rng);
            st.l2[i] = 0.1 + uniform(rng);
        }
    }

    for (auto &v : qp.initial) {
        v = normal(rng);
    }

    return qp;
}

template <std::size_t N, std::size_t NX, std::size_t NU, std::size_t NC> void againstBruteForce(int count, int seed) {
    std::mt19937 rng(seed);
    for (int trial = 0; trial < count; ++trial) {
        const auto qp = randomQp<N, NX, NU, NC>(rng);
        const auto d = fire::mpc::testing::densify(qp);
        const auto reference = fire::mpc::testing::bruteForce(d);
        ASSERT_FALSE(reference.z.empty()) << "trial " << trial;

        QpSolver<double, N, NX, NU, NC> solver;
        QpSolution<double, N, NX, NU, NC> plan;
        const auto result = solver.solve(qp, plan, tight());
        ASSERT_EQ(result.status, QpStatus::Converged) << "trial " << trial;

        std::vector<double> z;
        for (const auto &u : plan.u) {
            z.insert(z.end(), u.begin(), u.end());
        }
        for (std::size_t k = 1; k <= N; ++k) {
            z.insert(z.end(), plan.x[k].begin(), plan.x[k].end());
        }
        for (const auto &s : plan.slack) {
            z.insert(z.end(), s.begin(), s.end());
        }

        for (std::size_t i = 0; i < z.size(); ++i) {
            EXPECT_NEAR(z[i], reference.z[i], 1e-6) << "trial " << trial << " variable " << i;
        }
    }
}

TEST(Qp, MatchesBruteForceOneInput) {
    againstBruteForce<2, 2, 1, 1>(100, 1);
}

TEST(Qp, MatchesBruteForceTwoInputs) {
    againstBruteForce<2, 2, 2, 1>(20, 2);
}

TEST(Qp, MatchesBruteForceTwoRows) {
    againstBruteForce<1, 3, 2, 2>(30, 3);
}

// Cut short, the plan must still keep the dynamics and the hard bounds
TEST(Qp, IterationLimitStillFeasible) {
    std::mt19937 rng(4);
    for (int trial = 0; trial < 20; ++trial) {
        const auto qp = randomQp<6, 3, 2, 2>(rng);
        QpSolver<double, 6, 3, 2, 2> solver;
        QpSolution<double, 6, 3, 2, 2> plan;
        auto settings = tight();
        settings.max_iterations = 2;

        const auto result = solver.solve(qp, plan, settings);
        EXPECT_EQ(result.status, QpStatus::IterationLimit);

        for (std::size_t k = 0; k < 6; ++k) {
            const auto &st = qp.stage[k];
            for (std::size_t j = 0; j < 2; ++j) {
                EXPECT_GT(plan.u[k][j], st.lower[j]);
                EXPECT_LT(plan.u[k][j], st.upper[j]);
            }

            for (std::size_t i = 0; i < 3; ++i) {
                double next = st.c[i];
                for (std::size_t j = 0; j < 3; ++j) {
                    next += st.A(i, j) * plan.x[k][j];
                }
                for (std::size_t j = 0; j < 2; ++j) {
                    next += st.B(i, j) * plan.u[k][j];
                }
                EXPECT_NEAR(plan.x[k + 1][i], next, 1e-9);
            }
        }
    }
}

// Float follows double on a horizon the size of the controller's
TEST(Qp, FloatMatchesDouble) {
    std::mt19937 rng(5);
    for (int trial = 0; trial < 10; ++trial) {
        auto qp = randomQp<20, 8, 2, 4>(rng);
        for (auto &st : qp.stage) {
            // Stable dynamics, so float can keep up over 20 stages
            for (std::size_t a = 0; a < 8; ++a) {
                for (std::size_t b = 0; b < 8; ++b) {
                    st.A(a, b) = (a == b ? 0.9 : 0) + 0.02 * (st.A(a, b) - (a == b ? 1 : 0));
                }
            }
        }

        Qp<float, 20, 8, 2, 4> single;
        single.initial = {};
        for (std::size_t i = 0; i < 8; ++i) {
            single.initial[i] = float(qp.initial[i]);
        }
        for (std::size_t k = 0; k <= 20; ++k) {
            const auto &a = qp.stage[k];
            auto &b = single.stage[k];
            const auto copy = [](const auto &from, auto &to) {
                for (std::size_t i = 0; i < from.size(); ++i) {
                    to[i] = float(from[i]);
                }
            };
            copy(a.Q.data, b.Q.data);
            copy(a.S.data, b.S.data);
            copy(a.R.data, b.R.data);
            copy(a.q, b.q);
            copy(a.r, b.r);
            copy(a.A.data, b.A.data);
            copy(a.B.data, b.B.data);
            copy(a.c, b.c);
            copy(a.lower, b.lower);
            copy(a.upper, b.upper);
            copy(a.C.data, b.C.data);
            copy(a.D.data, b.D.data);
            copy(a.d, b.d);
            copy(a.l1, b.l1);
            copy(a.l2, b.l2);
        }

        // Same settings in both, so the difference is rounding alone
        QpSettings<float> settings;
        settings.max_iterations = 40;
        settings.tolerance = 1e-4f;
        QpSettings<double> wide;
        wide.max_iterations = settings.max_iterations;
        wide.tolerance = settings.tolerance;

        QpSolver<double, 20, 8, 2, 4> sd;
        QpSolution<double, 20, 8, 2, 4> pd;
        ASSERT_EQ(sd.solve(qp, pd, wide).status, QpStatus::Converged) << "trial " << trial;

        QpSolver<float, 20, 8, 2, 4> sf;
        QpSolution<float, 20, 8, 2, 4> pf;
        const auto result = sf.solve(single, pf, settings);
        EXPECT_EQ(result.status, QpStatus::Converged) << "trial " << trial;

        for (std::size_t k = 0; k < 20; ++k) {
            for (std::size_t j = 0; j < 2; ++j) {
                EXPECT_NEAR(pf.u[k][j], pd.u[k][j], 1e-3) << "trial " << trial << " stage " << k;
            }
        }
    }
}

} // namespace
