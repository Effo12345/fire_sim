#pragma once
// Fixed-size linear algebra and dual numbers: the little that the model and the fit need, with no allocation and no
// third-party library to clash with a team's own.
#include <array>
#include <cmath>
#include <cstddef>
#include <type_traits>

namespace fire {

//================================ Matrices ================================//

template <class T, std::size_t R, std::size_t C> struct Matrix {
    std::array<T, R * C> data{};

    constexpr T &operator()(std::size_t r, std::size_t c) {
        return data[r * C + c];
    }
    constexpr const T &operator()(std::size_t r, std::size_t c) const {
        return data[r * C + c];
    }
};

template <class T, std::size_t N> using Vector = std::array<T, N>;

// LU factors of a small square matrix, with partial pivoting on the values.
template <class T, std::size_t N> class Lu {
  public:
    explicit Lu(const Matrix<T, N, N> &a) : lu_(a) {
        using std::abs;

        for (std::size_t i = 0; i < N; ++i) {
            row_[i] = i;
        }

        for (std::size_t k = 0; k < N; ++k) {
            std::size_t pivot = k;
            for (std::size_t r = k + 1; r < N; ++r) {
                if (abs(lu_(r, k)) > abs(lu_(pivot, k))) {
                    pivot = r;
                }
            }

            if (pivot != k) {
                std::swap(row_[pivot], row_[k]);
                for (std::size_t c = 0; c < N; ++c) {
                    std::swap(lu_(pivot, c), lu_(k, c));
                }
            }

            if (!(abs(lu_(k, k)) > T(0))) {
                singular_ = true;
                return;
            }

            inverse_[k] = T(1) / lu_(k, k);
            for (std::size_t r = k + 1; r < N; ++r) {
                lu_(r, k) = lu_(r, k) * inverse_[k];
                for (std::size_t c = k + 1; c < N; ++c) {
                    lu_(r, c) = lu_(r, c) - lu_(r, k) * lu_(k, c);
                }
            }
        }
    }

    bool singular() const {
        return singular_;
    }

    // B may carry derivatives that the matrix doesn't.
    template <class B> Vector<B, N> solve(const Vector<B, N> &b) const {
        Vector<B, N> x;
        for (std::size_t r = 0; r < N; ++r) {
            x[r] = b[row_[r]];
            for (std::size_t c = 0; c < r; ++c) {
                x[r] = x[r] - lu_(r, c) * x[c];
            }
        }

        for (std::size_t r = N; r-- > 0;) {
            for (std::size_t c = r + 1; c < N; ++c) {
                x[r] = x[r] - lu_(r, c) * x[c];
            }
            x[r] = x[r] * inverse_[r];
        }

        return x;
    }

  private:
    Matrix<T, N, N> lu_;
    Vector<T, N> inverse_{};
    std::array<std::size_t, N> row_{};
    bool singular_ = false;
};

//============================== Dual numbers ==============================//

// A value with its derivatives along N directions. Comparisons look at the value only.
template <class T, std::size_t N> struct Dual {
    T v{};
    std::array<T, N> d{};

    constexpr Dual() = default;
    constexpr Dual(const T &value) : v(value) {}

    template <class U>
        requires(std::is_arithmetic_v<U> && !std::is_same_v<U, T>)
    constexpr Dual(U value) : v(T(value)) {}

    static constexpr Dual variable(const T &value, std::size_t direction) {
        Dual x(value);
        x.d[direction] = T(1);

        return x;
    }

    friend constexpr bool operator<(const Dual &a, const Dual &b) {
        return a.v < b.v;
    }
    friend constexpr bool operator>(const Dual &a, const Dual &b) {
        return b.v < a.v;
    }

    friend constexpr Dual operator-(const Dual &a) {
        return map(a, -a.v, T(-1));
    }

    friend constexpr Dual operator+(const Dual &a, const Dual &b) {
        Dual r(a.v + b.v);
        for (std::size_t i = 0; i < N; ++i) {
            r.d[i] = a.d[i] + b.d[i];
        }

        return r;
    }

    friend constexpr Dual operator-(const Dual &a, const Dual &b) {
        Dual r(a.v - b.v);
        for (std::size_t i = 0; i < N; ++i) {
            r.d[i] = a.d[i] - b.d[i];
        }

        return r;
    }

    friend constexpr Dual operator*(const Dual &a, const Dual &b) {
        Dual r(a.v * b.v);
        for (std::size_t i = 0; i < N; ++i) {
            r.d[i] = a.d[i] * b.v + a.v * b.d[i];
        }

        return r;
    }

    friend constexpr Dual operator*(const T &a, const Dual &b) {
        return map(b, a * b.v, a);
    }

    friend constexpr Dual operator/(const T &a, const Dual &b) {
        const T inverse = T(1) / b.v;
        return map(b, a * inverse, -(a * inverse * inverse));
    }

    friend constexpr Dual operator/(const Dual &a, const Dual &b) {
        const T inverse = T(1) / b.v;
        Dual r(a.v * inverse);
        for (std::size_t i = 0; i < N; ++i) {
            r.d[i] = (a.d[i] - r.v * b.d[i]) * inverse;
        }

        return r;
    }

    // Plain numbers mix in exactly, so a Dual of Duals has no ambiguous products
    template <class U>
        requires(std::is_arithmetic_v<U> && !std::is_same_v<U, T>)
    friend constexpr Dual operator*(U a, const Dual &b) {
        return T(a) * b;
    }
    template <class U>
        requires(std::is_arithmetic_v<U> && !std::is_same_v<U, T>)
    friend constexpr Dual operator*(const Dual &a, U b) {
        return T(b) * a;
    }
    template <class U>
        requires(std::is_arithmetic_v<U> && !std::is_same_v<U, T>)
    friend constexpr Dual operator+(U a, const Dual &b) {
        return Dual(T(a)) + b;
    }
    template <class U>
        requires(std::is_arithmetic_v<U> && !std::is_same_v<U, T>)
    friend constexpr Dual operator+(const Dual &a, U b) {
        return a + Dual(T(b));
    }
    template <class U>
        requires(std::is_arithmetic_v<U> && !std::is_same_v<U, T>)
    friend constexpr Dual operator-(U a, const Dual &b) {
        return Dual(T(a)) - b;
    }
    template <class U>
        requires(std::is_arithmetic_v<U> && !std::is_same_v<U, T>)
    friend constexpr Dual operator-(const Dual &a, U b) {
        return a - Dual(T(b));
    }
    template <class U>
        requires(std::is_arithmetic_v<U> && !std::is_same_v<U, T>)
    friend constexpr Dual operator/(U a, const Dual &b) {
        return T(a) / b;
    }
    template <class U>
        requires(std::is_arithmetic_v<U> && !std::is_same_v<U, T>)
    friend constexpr Dual operator/(const Dual &a, U b) {
        return a / Dual(T(b));
    }

    constexpr Dual &operator+=(const Dual &b) {
        return *this = *this + b;
    }

    // f(a) with value `value` and derivative `slope`
    static constexpr Dual map(const Dual &a, const T &value, const T &slope) {
        Dual r(value);
        for (std::size_t i = 0; i < N; ++i) {
            r.d[i] = slope * a.d[i];
        }

        return r;
    }

    friend Dual sqrt(const Dual &a) {
        using std::sqrt;
        const T root = sqrt(a.v);

        return map(a, root, T(0.5) / root);
    }

    friend Dual tanh(const Dual &a) {
        using std::tanh;
        const T t = tanh(a.v);

        return map(a, t, T(1) - t * t);
    }

    friend Dual sin(const Dual &a) {
        using std::cos, std::sin;
        return map(a, sin(a.v), cos(a.v));
    }

    friend Dual cos(const Dual &a) {
        using std::cos, std::sin;
        return map(a, cos(a.v), -sin(a.v));
    }

    friend Dual abs(const Dual &a) {
        return a.v < T(0) ? -a : a;
    }
};

//============================ Smooth functions ============================//

// |x| rounded over a width of e
template <class T> T smoothAbs(const T &x, const T &e) {
    using std::sqrt;
    return sqrt(x * x + e * e);
}

// x limited to +-limit, with the corners rounded over a width of e. Odd, and within e of the hard clamp.
template <class T> T smoothClamp(const T &x, const T &limit, const T &e) {
    return T(0.5) * (smoothAbs(x + limit, e) - smoothAbs(x - limit, e));
}

} // namespace fire
