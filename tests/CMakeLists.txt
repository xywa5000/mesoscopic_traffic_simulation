find_package(GTest REQUIRED)
include(GoogleTest)

file(GLOB_RECURSE TEST_SOURCES CONFIGURE_DEPENDS
    "unit/*.cpp"
    "integration/*.cpp"
)

add_executable(meso_tests ${TEST_SOURCES})

target_link_libraries(meso_tests PRIVATE
    meso_engine
    GTest::gtest_main
)

target_compile_definitions(meso_tests PRIVATE
    MESO_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
)

gtest_discover_tests(meso_tests)
