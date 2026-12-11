#include <catch2/catch_test_macros.hpp>
#include <filesystem>
#include <fstream>
#include <set>
#include <string>

// Hot-path headers must not include <iostream>, <string> or <vector>. Setup-only headers
// are listed in tests/hot_path_allowlist.txt.
TEST_CASE("Hot-path headers do not include iostream, string or vector", "[alloc][headers]") {
  namespace fs = std::filesystem;
  const std::string root = AERO_SOURCE_DIR;
  std::set<std::string> allow;
  std::ifstream al(root + "/tests/hot_path_allowlist.txt");
  for (std::string line; std::getline(al, line);)
    if (!line.empty() && line[0] != '#') allow.insert(line);
  int checked = 0;
  for (const char* sub : {"/include/aero/core", "/include/aero/sim"}) {
    for (const auto& e : fs::directory_iterator(root + sub)) {
      const std::string rel = fs::relative(e.path(), root + "/include").generic_string();
      if (allow.count(rel)) continue;
      std::ifstream in(e.path());
      for (std::string line; std::getline(in, line);) {
        INFO(rel << ": " << line);
        REQUIRE(line.find("#include <iostream>") == std::string::npos);
        REQUIRE(line.find("#include <string>") == std::string::npos);
        REQUIRE(line.find("#include <vector>") == std::string::npos);
      }
      ++checked;
    }
  }
  REQUIRE(checked > 20);
}
