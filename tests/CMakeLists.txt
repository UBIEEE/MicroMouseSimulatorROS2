add_executable(mms-tests
    test-config.cpp
    test-maze.cpp
    test-simulator.cpp
)
target_link_libraries(mms-tests PRIVATE mms-core GTest::gtest_main)
target_compile_definitions(mms-tests PRIVATE MMS_EXAMPLE_CONFIG_PATH="${PROJECT_SOURCE_DIR}/config/example.yaml")
mms_set_warnings(mms-tests)

include(GoogleTest)
gtest_discover_tests(mms-tests)
