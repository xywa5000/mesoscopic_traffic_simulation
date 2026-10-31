cmake_minimum_required(VERSION 3.20)
project(mesoscopic_traffic_simulation VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Compiler warnings
if(MSVC)
    add_compile_options(/W4 /permissive-)
else()
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Include directories
include_directories(${CMAKE_CURRENT_SOURCE_DIR}/src)

# Core simulation engine files
file(GLOB_RECURSE ENGINE_SOURCES 
    "src/core/*.cpp"
    "src/sim/*.cpp"
    "src/opt/*.cpp"
    "src/solvers/*.cpp"
)

# Simulation executable
add_executable(meso_sim
    src/main.cpp
    ${ENGINE_SOURCES}
)

target_include_directories(meso_sim PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

# Optional testing
option(BUILD_TESTS "Build unit and integration tests" OFF)
if(BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
