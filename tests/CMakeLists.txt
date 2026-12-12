add_executable(aero_tests
  test_simd.cpp test_math.cpp test_quat.cpp test_rng.cpp test_crc_hash.cpp
  test_plant.cpp test_actuators.cpp
  test_wind.cpp test_sensors.cpp test_ekf.cpp test_controller.cpp test_closed_loop.cpp test_scenario.cpp
  test_ring.cpp test_lathist.cpp test_alloc.cpp test_log.cpp test_udp.cpp test_golden.cpp test_hot_headers.cpp test_mc.cpp)
# Tests always link the counting allocation hook (the zero-allocation gate needs it).
target_link_libraries(aero_tests PRIVATE aero_core aero_platform aero_mc_lib aero_session aero_alloc_hook
                                         Catch2::Catch2WithMain)
target_compile_definitions(aero_tests PRIVATE AERO_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
# Tests tagged [slow] get the CTest label "slow", so `ctest -LE slow` runs the quick suite.
# (Two discovery passes: ADD_TAGS_AS_LABELS does not attach labels in PRE_TEST mode.)
catch_discover_tests(aero_tests TEST_SPEC "~[slow]" DISCOVERY_MODE PRE_TEST TEST_LIST aero_quick_tests)
catch_discover_tests(aero_tests TEST_SPEC "[slow]" DISCOVERY_MODE PRE_TEST TEST_LIST aero_slow_tests
                     PROPERTIES LABELS slow)

# Python reader cross-check (skipped when python3 is absent).
add_test(NAME python_reader
         COMMAND sh ${CMAKE_CURRENT_SOURCE_DIR}/test_python_reader.sh $<TARGET_FILE:aero_rt>
                 ${PROJECT_SOURCE_DIR}/tools/aero_log.py ${CMAKE_CURRENT_BINARY_DIR})
set_tests_properties(python_reader PROPERTIES SKIP_RETURN_CODE 77 LABELS "python")

# Deliberately broken ring (relaxed publish) for a one-off ThreadSanitizer demonstration:
#   cmake --build --preset tsan --target broken_ring_tsan && ./build/tsan/tests/broken_ring_tsan
add_executable(broken_ring_tsan EXCLUDE_FROM_ALL broken_ring_tsan.cpp)
target_link_libraries(broken_ring_tsan PRIVATE aero_core)
target_compile_definitions(broken_ring_tsan PRIVATE AERO_BROKEN_RING_TEST=1)
