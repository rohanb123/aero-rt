// L0 naive baseline: what a reasonable first implementation looks like. AoS scenario
// objects on the heap, std::vector<std::vector<double>> matrices for the EKF covariance
// math (every product returns a new matrix), a mutex-guarded work queue and a
// mutex-guarded result vector. Same algorithms and loop order as the dense scalar engine,
// so per-scenario results are bit-identical to L1/L2.
#pragma once

#include <cstddef>
#include <vector>

#include "aero/mc/batch_engine.hpp"

namespace aero {

// Scenarios [first, first + n) with `threads` workers; results in index order.
std::vector<ScenarioResult> run_naive(const McSetup& s, std::size_t first, std::size_t n, int threads);

}  // namespace aero
