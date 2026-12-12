// aero_mc front end, shared with aero_bench and the tests.
#pragma once

#include <cstdint>
#include <string>

#include "aero/core/config.hpp"
#include "aero/mc/batch_engine.hpp"
#include "aero/mc/report.hpp"

namespace aero {

// Builds the Monte Carlo setup from a merged config (sim + scenario keys). Reads the
// bootstrap keys into `ro` when given. Throws on unknown keys.
McSetup make_mc_setup(const Config& cfg, std::uint64_t master_seed, ReportOptions* ro = nullptr);

// Any ladder level: 0 runs the naive engine (dense only), 1-6 run_mc().
McRun run_level(const McSetup& s, const McRunOptions& o, int threads, bool pin = false);

int mc_main(int argc, char** argv);

}  // namespace aero
