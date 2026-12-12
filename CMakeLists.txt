cmake_minimum_required(VERSION 3.18)
project(SandSlope LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "Build type" FORCE)
endif()

# Homebrew dependencies
find_package(OpenGL REQUIRED)
find_package(glfw3 REQUIRED)                  
find_package(glm REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(FREENECT REQUIRED IMPORTED_TARGET libfreenect)

# Silence Apple's OpenGL deprecation warnings
if(APPLE)
    add_compile_definitions(GL_SILENCE_DEPRECATION)
endif()

# Committed glad
add_library(glad STATIC external/glad/src/gl.c)
target_include_directories(glad PUBLIC external/glad/include)

add_executable(SandSlope
    src/main.cpp
    src/sensor/kinect.cpp
    src/sensor/terrain.cpp
    src/sensor/calibration.cpp
    src/analysis/terrain_grid.cpp
    src/analysis/grid_utils.cpp
    src/analysis/bases.cpp
    src/analysis/summits.cpp
    src/analysis/runs.cpp
    src/analysis/resort.cpp
    src/analysis/grid_file.cpp
    src/sim/skiers.cpp
    src/render/overlay.cpp
    src/render/skier_renderer.cpp
    src/render/sprite_sheet.cpp
    src/render/util.cpp)
target_include_directories(SandSlope PRIVATE src external/stb)
target_link_libraries(SandSlope PRIVATE
    OpenGL::GL glfw glm::glm glad PkgConfig::FREENECT)

# Absolute runtime paths, so the app runs from any working directory
target_compile_definitions(SandSlope PRIVATE
    SHADER_DIR="${CMAKE_SOURCE_DIR}/shaders/"
    PROJECT_DIR="${CMAKE_SOURCE_DIR}/")

# Standalone tests for the resort analysis on synthetic terrain. No GL, GLFW or Kinect: it only reads
# the grid constants from src/ headers (glm is header-only), so it runs without the sandbox.
add_executable(resort_test
    tests/resort_test.cpp
    tests/suites/terrain_tests.cpp
    tests/suites/grid_tests.cpp
    tests/suites/base_tests.cpp
    tests/suites/summit_tests.cpp
    tests/suites/run_tests.cpp
    tests/suites/skier_tests.cpp
    tests/support/test_support.cpp
    tests/support/synth_terrain.cpp
    tests/support/ascii_view.cpp
    src/analysis/grid_utils.cpp
    src/analysis/bases.cpp
    src/analysis/summits.cpp
    src/analysis/runs.cpp
    src/analysis/resort.cpp
    src/analysis/grid_file.cpp
    src/sim/skiers.cpp
    src/render/sprite_sheet.cpp)
target_include_directories(resort_test PRIVATE src tests external/stb)
target_link_libraries(resort_test PRIVATE glm::glm)
# The project root, so tests can read files from it (the skier images) from any working directory
target_compile_definitions(resort_test PRIVATE PROJECT_DIR="${CMAKE_SOURCE_DIR}/")

