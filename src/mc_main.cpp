// aero_mc: Monte Carlo batch runner. See `aero_mc --help`.
#include <cstdio>
#include <exception>

#include "aero/mc/mc_cli.hpp"

int main(int argc, char** argv) {
  try {
    return aero::mc_main(argc, argv);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "aero_mc: %s\n", e.what());
    return 2;
  }
}
