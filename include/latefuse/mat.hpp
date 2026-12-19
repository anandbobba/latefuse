// Small fixed-size matrices. No heap, no external library.
#pragma once
#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace latefuse {

template <int R, int C>
struct Mat {
  std::array<double, R * C> a{};

  double& operator()(int r, int c) { return a[r * C + c]; }
  double operator()(int r, int c) const { return a[r * C + c]; }
  double& operator[](int i) { return a[i]; }
  double operator[](int i) const { return a[i]; }

  static Mat identity() {
    static_assert(R == C);
    Mat m;
    for (int i = 0; i < R; ++i) m(i, i) = 1.0;
    return m;
  }

  Mat<C, R> t() const {
    Mat<C, R> m;
    for (int r = 0; r < R; ++r)
      for (int c = 0; c < C; ++c) m(c, r) = (*this)(r, c);
    return m;
  }
};

template <int N>
using Vec = Mat<N, 1>;

template <int R, int K, int C>
Mat<R, C> operator*(const Mat<R, K>& x, const Mat<K, C>& y) {
  Mat<R, C> m;
  for (int r = 0; r < R; ++r)
    for (int k = 0; k < K; ++k)
      for (int c = 0; c < C; ++c) m(r, c) += x(r, k) * y(k, c);
  return m;
}

template <int R, int C>
Mat<R, C> operator*(double s, Mat<R, C> m) {
  for (double& v : m.a) v *= s;
  return m;
}

template <int R, int C>
Mat<R, C> operator+(Mat<R, C> x, const Mat<R, C>& y) {
  for (int i = 0; i < R * C; ++i) x.a[i] += y.a[i];
  return x;
}

template <int R, int C>
Mat<R, C> operator-(Mat<R, C> x, const Mat<R, C>& y) {
  for (int i = 0; i < R * C; ++i) x.a[i] -= y.a[i];
  return x;
}

// Gauss-Jordan inverse with row swaps.
template <int N>
Mat<N, N> inverse(Mat<N, N> m) {
  auto inv = Mat<N, N>::identity();
  for (int col = 0; col < N; ++col) {
    int best = col;
    for (int r = col + 1; r < N; ++r)
      if (std::abs(m(r, col)) > std::abs(m(best, col))) best = r;
    if (std::abs(m(best, col)) < 1e-300) throw std::runtime_error("singular matrix");
    for (int c = 0; c < N; ++c) {
      std::swap(m(col, c), m(best, c));
      std::swap(inv(col, c), inv(best, c));
    }
    const double d = 1.0 / m(col, col);
    for (int c = 0; c < N; ++c) {
      m(col, c) *= d;
      inv(col, c) *= d;
    }
    for (int r = 0; r < N; ++r) {
      if (r == col) continue;
      const double f = m(r, col);
      for (int c = 0; c < N; ++c) {
        m(r, c) -= f * m(col, c);
        inv(r, c) -= f * inv(col, c);
      }
    }
  }
  return inv;
}

// Keeps an angle between -pi and +pi.
inline double wrap(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }

}  // namespace latefuse
