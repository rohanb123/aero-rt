#include <catch2/catch_test_macros.hpp>
#include <cmath>
#include <random>

#include "aero/core/fixed_math.hpp"

using namespace aero;

TEST_CASE("Mat multiply, transpose, add against hand-computed values", "[math]") {
  Mat<double, 2, 3> A{};
  Mat<double, 3, 2> B{};
  const double a[] = {1, 2, 3, 4, 5, 6};
  const double b[] = {7, 8, 9, 10, 11, 12};
  for (int i = 0; i < 6; ++i) {
    A.a[i] = a[i];
    B.a[i] = b[i];
  }
  const auto C = A * B;
  REQUIRE(C(0, 0) == 58);
  REQUIRE(C(0, 1) == 64);
  REQUIRE(C(1, 0) == 139);
  REQUIRE(C(1, 1) == 154);
  const auto At = transpose(A);
  REQUIRE(At(2, 1) == 6);
  REQUIRE(At(0, 1) == 4);
  const auto D = A + A;
  REQUIRE(D(1, 2) == 12);
  const auto I = Mat<double, 3, 3>::identity();
  const auto AI = A * I;
  for (int i = 0; i < 6; ++i) REQUIRE(AI.a[i] == A.a[i]);
}

TEST_CASE("Mat multiply matches a naive reference on random matrices", "[math]") {
  std::mt19937_64 rng(3);
  std::uniform_real_distribution<double> d(-1, 1);
  Mat<double, 17, 17> X, Y;
  for (auto& v : X.a) v = d(rng);
  for (auto& v : Y.a) v = d(rng);
  const auto Z = X * Y;
  for (int i = 0; i < 17; ++i)
    for (int j = 0; j < 17; ++j) {
      double s = X(i, 0) * Y(0, j);
      for (int k = 1; k < 17; ++k) s += X(i, k) * Y(k, j);
      REQUIRE(Z(i, j) == s);
    }
}

template <int M>
static void check_chol(std::mt19937_64& rng) {
  std::uniform_real_distribution<double> d(-1, 1);
  for (int rep = 0; rep < 50; ++rep) {
    Mat<double, M, M> G{};
    for (auto& v : G.a) v = d(rng);
    Mat<double, M, M> A = G * transpose(G);
    for (int i = 0; i < M; ++i) A(i, i) += 0.5;  // SPD
    Vec<double, M> b{};
    for (int i = 0; i < M; ++i) b[i] = d(rng);
    bool ok = false;
    const auto x = chol_solve(A, b, ok);
    REQUIRE(ok);
    const auto r = A * x - b;
    double rn = 0, bn = 0;
    for (int i = 0; i < M; ++i) {
      rn += r[i] * r[i];
      bn += b[i] * b[i];
    }
    REQUIRE(std::sqrt(rn) < 1e-12 * std::sqrt(bn));
  }
}

TEST_CASE("chol_solve<1,3,9> residual on random SPD matrices", "[math]") {
  std::mt19937_64 rng(11);
  check_chol<1>(rng);
  check_chol<3>(rng);
  check_chol<9>(rng);
}

TEST_CASE("chol_solve detects non-positive pivots per lane (mask, not UB)", "[math]") {
  Mat<Pack<4>, 3, 3> A = Mat<Pack<4>, 3, 3>::identity();
  A(1, 1).v[2] = -1.0;  // lane 2 not PD
  A(0, 0).v[3] = 0.0;   // lane 3 singular
  Vec<Pack<4>, 3> b{};
  b[0] = Pack<4>(1.0);
  b[1] = Pack<4>(2.0);
  b[2] = Pack<4>(3.0);
  Mask<4> ok;
  const auto x = chol_solve(A, b, ok);
  REQUIRE(ok.m[0]);
  REQUIRE(ok.m[1]);
  REQUIRE_FALSE(ok.m[2]);
  REQUIRE_FALSE(ok.m[3]);
  REQUIRE(x[1].v[0] == 2.0);
  for (int i = 0; i < 3; ++i)
    for (int l = 0; l < 4; ++l) REQUIRE(std::isfinite(x[i].v[l]));
}

TEST_CASE("cross, dot, skew consistency", "[math]") {
  const auto a = vec3<double>(1, 2, 3), b = vec3<double>(-4, 0.5, 2);
  const auto c = cross(a, b);
  const auto s = skew(a) * b;
  for (int i = 0; i < 3; ++i) REQUIRE(c[i] == s[i]);
  REQUIRE(std::fabs(dot(c, a)) < 1e-12);
}
