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

# External dependencies (Ubuntu system packages: nlohmann-json3-dev, libyaml-cpp-dev)
find_package(nlohmann_json REQUIRED)
find_package(yaml-cpp REQUIRED)

if(TARGET yaml-cpp::yaml-cpp)
    set(MESO_YAML_CPP_TARGET yaml-cpp::yaml-cpp)
else()
    set(MESO_YAML_CPP_TARGET yaml-cpp)
endif()

# Core simulation engine sources
file(GLOB_RECURSE ENGINE_SOURCES CONFIGURE_DEPENDS
    "src/core/*.cpp"
    "src/sim/*.cpp"
    "src/opt/*.cpp"
    "src/solvers/*.cpp"
)

add_library(meso_engine STATIC ${ENGINE_SOURCES})

target_include_directories(meso_engine PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src
)

target_link_libraries(meso_engine PUBLIC
    nlohmann_json::nlohmann_json
    ${MESO_YAML_CPP_TARGET}
)

# Simulation executable
add_executable(meso_sim
    src/main.cpp
)

target_link_libraries(meso_sim PRIVATE
    meso_engine
)

# Optional testing (libgtest-dev on Ubuntu)
option(BUILD_TESTS "Build unit and integration tests" OFF)
if(BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
