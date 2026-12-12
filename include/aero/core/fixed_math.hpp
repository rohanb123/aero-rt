// Fixed-size linear algebra and quaternions, templated on the lane type S.
// No heap, no Eigen. Matrices are row-major over entries; for S = Pack<W> each entry
// is itself W lane-contiguous doubles (SoA), see docs/DESIGN.md.
#pragma once

#include "aero/core/simd.hpp"

namespace aero {

template <class S, int R, int C>
struct Mat {
  static_assert(R >= 1 && C >= 1);
  static constexpr int rows = R;
  static constexpr int cols = C;
  S a[R * C];  // uninitialized by default; write `Mat m{}` for zeros (hot-path temporaries)

  constexpr S& operator()(int i, int j) noexcept { return a[i * C + j]; }
  constexpr const S& operator()(int i, int j) const noexcept { return a[i * C + j]; }
  // Vector-style access (column vectors).
  constexpr S& operator[](int i) noexcept { return a[i]; }
  constexpr const S& operator[](int i) const noexcept { return a[i]; }

  static constexpr Mat zero() noexcept { return Mat{}; }
  static constexpr Mat identity() noexcept {
    static_assert(R == C);
    Mat m{};
    for (int i = 0; i < R; ++i) m(i, i) = S(1.0);
    return m;
  }
};

template <class S, int N>
using Vec = Mat<S, N, 1>;
template <class S>
using Vec3 = Vec<S, 3>;
template <class S>
using Mat3 = Mat<S, 3, 3>;

template <class S>
constexpr Vec3<S> vec3(const S& x, const S& y, const S& z) noexcept {
  Vec3<S> v;
  v[0] = x;
  v[1] = y;
  v[2] = z;
  return v;
}

// ---- elementwise -------------------------------------------------------------
template <class S, int R, int C>
constexpr Mat<S, R, C> operator+(const Mat<S, R, C>& x, const Mat<S, R, C>& y) noexcept {
  Mat<S, R, C> r;
  for (int i = 0; i < R * C; ++i) r.a[i] = x.a[i] + y.a[i];
  return r;
}
template <class S, int R, int C>
constexpr Mat<S, R, C> operator-(const Mat<S, R, C>& x, const Mat<S, R, C>& y) noexcept {
  Mat<S, R, C> r;
  for (int i = 0; i < R * C; ++i) r.a[i] = x.a[i] - y.a[i];
  return r;
}
template <class S, int R, int C>
constexpr Mat<S, R, C> operator-(const Mat<S, R, C>& x) noexcept {
  Mat<S, R, C> r;
  for (int i = 0; i < R * C; ++i) r.a[i] = -x.a[i];
  return r;
}
template <class S, int R, int C>
constexpr Mat<S, R, C> scale(const Mat<S, R, C>& x, const S& k) noexcept {
  Mat<S, R, C> r;
  for (int i = 0; i < R * C; ++i) r.a[i] = x.a[i] * k;
  return r;
}
template <class S, int R, int C>
constexpr Mat<S, R, C> operator*(const Mat<S, R, C>& x, const S& k) noexcept {
  return scale(x, k);
}
template <class S, int R, int C>
constexpr Mat<S, R, C> operator*(const S& k, const Mat<S, R, C>& x) noexcept {
  return scale(x, k);
}
template <class S, int R, int C>
constexpr Mat<S, R, C>& operator+=(Mat<S, R, C>& x, const Mat<S, R, C>& y) noexcept {
  for (int i = 0; i < R * C; ++i) x.a[i] += y.a[i];
  return x;
}
template <class S, int R, int C>
constexpr Mat<S, R, C>& operator-=(Mat<S, R, C>& x, const Mat<S, R, C>& y) noexcept {
  for (int i = 0; i < R * C; ++i) x.a[i] -= y.a[i];
  return x;
}

// Matrix product in plain i, j, k order.
template <class S, int R, int K, int C>
constexpr Mat<S, R, C> operator*(const Mat<S, R, K>& x, const Mat<S, K, C>& y) noexcept {
  Mat<S, R, C> r;
  for (int i = 0; i < R; ++i)
    for (int j = 0; j < C; ++j) {
      S acc = x(i, 0) * y(0, j);
      for (int k = 1; k < K; ++k) acc = acc + x(i, k) * y(k, j);
      r(i, j) = acc;
    }
  return r;
}

template <class S, int R, int C>
constexpr Mat<S, C, R> transpose(const Mat<S, R, C>& x) noexcept {
  Mat<S, C, R> r;
  for (int i = 0; i < R; ++i)
    for (int j = 0; j < C; ++j) r(j, i) = x(i, j);
  return r;
}

template <class S, int N>
constexpr void symmetrize(Mat<S, N, N>& P) noexcept {
  for (int i = 0; i < N; ++i)
    for (int j = i + 1; j < N; ++j) {
      S m = S(0.5) * (P(i, j) + P(j, i));
      P(i, j) = m;
      P(j, i) = m;
    }
}

// ---- 3-vectors ---------------------------------------------------------------
template <class S>
constexpr S dot(const Vec3<S>& x, const Vec3<S>& y) noexcept {
  return x[0] * y[0] + x[1] * y[1] + x[2] * y[2];
}
template <class S, int N>
constexpr S dotn(const Vec<S, N>& x, const Vec<S, N>& y) noexcept {
  S acc = x[0] * y[0];
  for (int i = 1; i < N; ++i) acc = acc + x[i] * y[i];
  return acc;
}
template <class S>
constexpr Vec3<S> cross(const Vec3<S>& x, const Vec3<S>& y) noexcept {
  return vec3<S>(x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]);
}
template <class S>
inline S norm(const Vec3<S>& x) noexcept {
  return vsqrt(dot(x, x));
}
template <class S>
constexpr Mat3<S> skew(const Vec3<S>& w) noexcept {
  Mat3<S> m{};
  m(0, 1) = -w[2];
  m(0, 2) = w[1];
  m(1, 0) = w[2];
  m(1, 2) = -w[0];
  m(2, 0) = -w[1];
  m(2, 1) = w[0];
  return m;
}

// ---- Cholesky solve (fixed M; no general inverse) ------------------------------
// Solves A x = b for SPD A. `ok` is set false (per lane) on a non-positive pivot;
// in that case the result is finite garbage and must be discarded by the caller.
template <class S, int M, int C>
inline Mat<S, M, C> chol_solve(const Mat<S, M, M>& A, const Mat<S, M, C>& b, MaskOf<S>& ok) noexcept {
  Mat<S, M, M> L;
  ok = mask_all<S>(true);
  for (int j = 0; j < M; ++j) {
    S d = A(j, j);
    for (int k = 0; k < j; ++k) d = d - L(j, k) * L(j, k);
    const MaskOf<S> pos = d > S(0.0);
    ok = ok & pos;
    const S ljj = vsqrt(select(pos, d, S(1.0)));
    L(j, j) = ljj;
    for (int i = j + 1; i < M; ++i) {
      S s = A(i, j);
      for (int k = 0; k < j; ++k) s = s - L(i, k) * L(j, k);
      L(i, j) = s / ljj;
    }
  }
  Mat<S, M, C> x;
  for (int c = 0; c < C; ++c) {
    S y[M];
    for (int i = 0; i < M; ++i) {  // forward: L y = b
      S s = b(i, c);
      for (int k = 0; k < i; ++k) s = s - L(i, k) * y[k];
      y[i] = s / L(i, i);
    }
    for (int i = M - 1; i >= 0; --i) {  // backward: L^T x = y
      S s = y[i];
      for (int k = i + 1; k < M; ++k) s = s - L(k, i) * x(k, c);
      x(i, c) = s / L(i, i);
    }
  }
  return x;
}

// ---- quaternions (Hamilton, scalar first; q_nb rotates body -> NED) ------------
template <class S>
struct Quat {
  S w{}, x{}, y{}, z{};
  static constexpr Quat identity() noexcept { return Quat{S(1.0), S(0.0), S(0.0), S(0.0)}; }
};

template <class S>
constexpr Quat<S> operator*(const Quat<S>& a, const Quat<S>& b) noexcept {
  return Quat<S>{a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
                 a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                 a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                 a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
template <class S>
constexpr Quat<S> conj(const Quat<S>& q) noexcept {
  return Quat<S>{q.w, -q.x, -q.y, -q.z};
}
template <class S>
inline S qnorm(const Quat<S>& q) noexcept {
  return vsqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
}
template <class S>
inline Quat<S> normalize(const Quat<S>& q) noexcept {
  const S n = qnorm(q);
  return Quat<S>{q.w / n, q.x / n, q.y / n, q.z / n};
}
template <class S>
constexpr Quat<S> qadd_scaled(const Quat<S>& a, const Quat<S>& b, const S& k) noexcept {
  return Quat<S>{a.w + b.w * k, a.x + b.x * k, a.y + b.y * k, a.z + b.z * k};
}

// Direction cosine matrix R(q): v_ned = R * v_body.
template <class S>
constexpr Mat3<S> dcm(const Quat<S>& q) noexcept {
  const S ww = q.w * q.w, xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
  const S wx = q.w * q.x, wy = q.w * q.y, wz = q.w * q.z;
  const S xy = q.x * q.y, xz = q.x * q.z, yz = q.y * q.z;
  Mat3<S> R;
  R(0, 0) = ww + xx - yy - zz;
  R(0, 1) = S(2.0) * (xy - wz);
  R(0, 2) = S(2.0) * (xz + wy);
  R(1, 0) = S(2.0) * (xy + wz);
  R(1, 1) = ww - xx + yy - zz;
  R(1, 2) = S(2.0) * (yz - wx);
  R(2, 0) = S(2.0) * (xz - wy);
  R(2, 1) = S(2.0) * (yz + wx);
  R(2, 2) = ww - xx - yy + zz;
  return R;
}

// Exp map of a rotation vector: [cos(|a|/2), sin(|a|/2) a/|a|]; series below 1e-8.
template <class S>
inline Quat<S> qexp(const Vec3<S>& a) noexcept {
  const S th2 = dot(a, a);
  const MaskOf<S> small = th2 < S(1e-16);
  const S th = vsqrt(select(small, S(1.0), th2));
  const S half = S(0.5) * th;
  const S k_big = vsin(half) / th;
  const S k_small = S(0.5) - th2 / S(48.0);
  const S w_big = vcos(half);
  const S w_small = S(1.0) - th2 / S(8.0);
  const S k = select(small, k_small, k_big);
  return Quat<S>{select(small, w_small, w_big), a[0] * k, a[1] * k, a[2] * k};
}

// Log map (inverse of qexp) for a unit quaternion, shortest rotation.
template <class S>
inline Vec3<S> qlog(const Quat<S>& qin) noexcept {
  const MaskOf<S> neg = qin.w < S(0.0);
  const S sgn = select(neg, S(-1.0), S(1.0));
  const S w = qin.w * sgn;
  const Vec3<S> v = vec3<S>(qin.x * sgn, qin.y * sgn, qin.z * sgn);
  const S vn = norm(v);
  const MaskOf<S> small = vn < S(1e-8);
  const S ang = S(2.0) * vatan2(vn, w);
  const S k = select(small, S(2.0) / w, ang / select(small, S(1.0), vn));
  return vec3<S>(v[0] * k, v[1] * k, v[2] * k);
}

template <class S>
constexpr Vec3<S> rotate(const Quat<S>& q, const Vec3<S>& v) noexcept {
  return dcm(q) * v;
}

// ZYX Euler angles (roll phi, pitch theta, yaw psi) from q_nb.
template <class S>
struct Euler {
  S phi{}, theta{}, psi{};
};
template <class S>
inline Euler<S> euler(const Quat<S>& q) noexcept {
  Euler<S> e;
  e.phi = vatan2(S(2.0) * (q.w * q.x + q.y * q.z), S(1.0) - S(2.0) * (q.x * q.x + q.y * q.y));
  e.theta = vasin(clamp(S(2.0) * (q.w * q.y - q.z * q.x), S(-1.0), S(1.0)));
  e.psi = vatan2(S(2.0) * (q.w * q.z + q.x * q.y), S(1.0) - S(2.0) * (q.y * q.y + q.z * q.z));
  return e;
}
template <class S>
inline Quat<S> quat_from_euler(const S& phi, const S& theta, const S& psi) noexcept {
  const S cr = vcos(S(0.5) * phi), sr = vsin(S(0.5) * phi);
  const S cp = vcos(S(0.5) * theta), sp = vsin(S(0.5) * theta);
  const S cy = vcos(S(0.5) * psi), sy = vsin(S(0.5) * psi);
  return Quat<S>{cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
                 cr * cp * sy - sr * sp * cy};
}

}  // namespace aero

namespace aero {
// Per-lane selection of whole matrices and quaternions (terminated-lane freezing).
template <class S, int R, int C>
inline Mat<S, R, C> select_mat(const MaskOf<S>& m, const Mat<S, R, C>& a, const Mat<S, R, C>& b) noexcept {
  Mat<S, R, C> r;
  for (int i = 0; i < R * C; ++i) r.a[i] = select(m, a.a[i], b.a[i]);
  return r;
}
// dst = select(m, src, dst), in place.
template <class S, int R, int C>
inline void select_into(const MaskOf<S>& m, const Mat<S, R, C>& src, Mat<S, R, C>& dst) noexcept {
  for (int i = 0; i < R * C; ++i) dst.a[i] = select(m, src.a[i], dst.a[i]);
}
template <class S>
inline Quat<S> select_quat(const MaskOf<S>& m, const Quat<S>& a, const Quat<S>& b) noexcept {
  return Quat<S>{select(m, a.w, b.w), select(m, a.x, b.x), select(m, a.y, b.y), select(m, a.z, b.z)};
}
}  // namespace aero
