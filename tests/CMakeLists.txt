add_executable(aero_tests
  test_simd.cpp test_math.cpp test_quat.cpp test_rng.cpp test_crc_hash.cpp
  test_plant.cpp test_actuators.cpp)
target_link_libraries(aero_tests PRIVATE aero_core aero_platform Catch2::Catch2WithMain)
# Catch2 tags become CTest labels, so `ctest -LE slow` skips tests tagged [slow].
catch_discover_tests(aero_tests ADD_TAGS_AS_LABELS DISCOVERY_MODE PRE_TEST)
