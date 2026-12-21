#pragma once
// Reference solver for the QP tests: writes the horizon out as one dense QP and tries every active set. Exponential,
// so only for a handful of rows.
#include "fire/mpc/qp.hpp"

#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <vector>

namespace fire::mpc::testing {

using Dense = std::vector<std::vector<double>>;

// Solves a x = b by Gaussian elimination with partial pivoting. Empty if singular
inline std::optional<std::vector<double>> solveDense(Dense a, std::vector<double> b) {
    const std::size_t n = b.size();
    for (std::size_t k = 0; k < n; ++k) {
        std::size_t pivot = k;
        for (std::size_t r = k + 1; r < n; ++r) {
            if (std::abs(a[r][k]) > std::abs(a[pivot][k])) {
                pivot = r;
            }
        }
        if (std::abs(a[pivot][k]) < 1e-12) {
            return std::nullopt;
        }

        std::swap(a[pivot], a[k]);
        std::swap(b[pivot], b[k]);
        for (std::size_t r = k + 1; r < n; ++r) {
            const double f = a[r][k] / a[k][k];
            for (std::size_t c = k; c < n; ++c) {
                a[r][c] -= f * a[k][c];
            }
            b[r] -= f * b[k];
        }
    }

    std::vector<double> x(n);
    for (std::size_t r = n; r-- > 0;) {
        double sum = b[r];
        for (std::size_t c = r + 1; c < n; ++c) {
            sum -= a[r][c] * x[c];
        }
        x[r] = sum / a[r][r];
    }

    return x;
}

struct DenseQp {
    Dense H, E, G;
    std::vector<double> h, e, g; // 1/2 z'H z + h'z, E z = e, G z <= g
};

struct DenseResult {
    std::vector<double> z;
    double cost = std::numeric_limits<double>::infinity();
};

// Variables: u[0..N-1], then x[1..N], then the slacks of stages 0..N
template <std::size_t N, std::size_t NX, std::size_t NU, std::size_t NC>
DenseQp densify(const Qp<double, N, NX, NU, NC> &qp) {
    const std::size_t nu = N * NU, nx = N * NX, ns = (N + 1) * NC, n = nu + nx + ns;
    const auto u = [&](std::size_t k, std::size_t j) { return k * NU + j; };
    const auto x = [&](std::size_t k, std::size_t i) { return nu + (k - 1) * NX + i; }; // k >= 1
    const auto s = [&](std::size_t k, std::size_t i) { return nu + nx + k * NC + i; };

    DenseQp d;
    d.H.assign(n, std::vector<double>(n, 0));
    d.h.assign(n, 0);

    const auto &x0 = qp.initial;
    for (std::size_t k = 0; k <= N; ++k) {
        const auto &st = qp.stage[k];

        // Cost: x[0] is a constant, so its terms move into the linear part of u
        for (std::size_t a = 0; a < NX; ++a) {
            for (std::size_t b = 0; b < NX; ++b) {
                if (k > 0) {
                    d.H[x(k, a)][x(k, b)] += st.Q(a, b);
                }
            }
            if (k > 0) {
                d.h[x(k, a)] += st.q[a];
            }
        }

        if (k < N) {
            for (std::size_t a = 0; a < NU; ++a) {
                for (std::size_t b = 0; b < NU; ++b) {
                    d.H[u(k, a)][u(k, b)] += st.R(a, b);
                }
                d.h[u(k, a)] += st.r[a];

                for (std::size_t b = 0; b < NX; ++b) {
                    if (k > 0) {
                        d.H[u(k, a)][x(k, b)] += st.S(a, b);
                        d.H[x(k, b)][u(k, a)] += st.S(a, b);
                    } else {
                        d.h[u(k, a)] += st.S(a, b) * x0[b];
                    }
                }
            }
        }

        for (std::size_t i = 0; i < NC; ++i) {
            d.H[s(k, i)][s(k, i)] += st.l2[i];
            d.h[s(k, i)] += st.l1[i];
        }
    }

    // Dynamics: x[k+1] - A x[k] - B u[k] = c
    for (std::size_t k = 0; k < N; ++k) {
        const auto &st = qp.stage[k];
        for (std::size_t i = 0; i < NX; ++i) {
            std::vector<double> row(n, 0);
            double rhs = st.c[i];
            row[x(k + 1, i)] = 1;
            for (std::size_t j = 0; j < NX; ++j) {
                if (k > 0) {
                    row[x(k, j)] -= st.A(i, j);
                } else {
                    rhs += st.A(i, j) * x0[j];
                }
            }
            for (std::size_t j = 0; j < NU; ++j) {
                row[u(k, j)] -= st.B(i, j);
            }
            d.E.push_back(row);
            d.e.push_back(rhs);
        }
    }

    // Input bounds, soft rows, slack bounds
    for (std::size_t k = 0; k <= N; ++k) {
        const auto &st = qp.stage[k];
        if (k < N) {
            for (std::size_t j = 0; j < NU; ++j) {
                std::vector<double> up(n, 0), down(n, 0);
                up[u(k, j)] = 1;
                down[u(k, j)] = -1;
                d.G.push_back(up);
                d.g.push_back(st.upper[j]);
                d.G.push_back(down);
                d.g.push_back(-st.lower[j]);
            }
        }

        for (std::size_t i = 0; i < NC; ++i) {
            std::vector<double> row(n, 0);
            double rhs = st.d[i];
            for (std::size_t j = 0; j < NX; ++j) {
                if (k > 0) {
                    row[x(k, j)] += st.C(i, j);
                } else {
                    rhs -= st.C(i, j) * x0[j];
                }
            }
            if (k < N) {
                for (std::size_t j = 0; j < NU; ++j) {
                    row[u(k, j)] += st.D(i, j);
                }
            }
            row[s(k, i)] = -1;
            d.G.push_back(row);
            d.g.push_back(rhs);

            std::vector<double> bound(n, 0);
            bound[s(k, i)] = -1;
            d.G.push_back(bound);
            d.g.push_back(0);
        }
    }

    return d;
}

// The KKT point over every active set. For a strictly convex QP it is the unique optimum
inline DenseResult bruteForce(const DenseQp &d) {
    const std::size_t n = d.h.size(), ne = d.e.size(), m = d.g.size();
    DenseResult best;

    for (std::size_t mask = 0; mask < (std::size_t(1) << m); ++mask) {
        std::vector<std::size_t> active;
        for (std::size_t i = 0; i < m; ++i) {
            if (mask & (std::size_t(1) << i)) {
                active.push_back(i);
            }
        }

        const std::size_t size = n + ne + active.size();
        Dense kkt(size, std::vector<double>(size, 0));
        std::vector<double> rhs(size, 0);
        for (std::size_t r = 0; r < n; ++r) {
            for (std::size_t c = 0; c < n; ++c) {
                kkt[r][c] = d.H[r][c];
            }
            rhs[r] = -d.h[r];
        }
        for (std::size_t i = 0; i < ne; ++i) {
            for (std::size_t c = 0; c < n; ++c) {
                kkt[n + i][c] = kkt[c][n + i] = d.E[i][c];
            }
            rhs[n + i] = d.e[i];
        }
        for (std::size_t i = 0; i < active.size(); ++i) {
            for (std::size_t c = 0; c < n; ++c) {
                kkt[n + ne + i][c] = kkt[c][n + ne + i] = d.G[active[i]][c];
            }
            rhs[n + ne + i] = d.g[active[i]];
        }

        const auto solution = solveDense(kkt, rhs);
        if (!solution) {
            continue;
        }

        const auto &z = *solution;
        bool ok = true;
        for (std::size_t i = 0; ok && i < active.size(); ++i) {
            ok = z[n + ne + i] >= -1e-9;
        }
        for (std::size_t i = 0; ok && i < m; ++i) {
            double row = 0;
            for (std::size_t c = 0; c < n; ++c) {
                row += d.G[i][c] * z[c];
            }
            ok = row <= d.g[i] + 1e-9;
        }
        if (!ok) {
            continue;
        }

        double cost = 0;
        for (std::size_t r = 0; r < n; ++r) {
            cost += d.h[r] * z[r];
            for (std::size_t c = 0; c < n; ++c) {
                cost += 0.5 * z[r] * d.H[r][c] * z[c];
            }
        }
        if (cost < best.cost) {
            best.cost = cost;
            best.z.assign(z.begin(), z.begin() + static_cast<std::ptrdiff_t>(n));
        }
    }

    return best;
}

} // namespace fire::mpc::testing
