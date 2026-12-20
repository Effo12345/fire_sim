cmake_minimum_required(VERSION 3.25)
project(fire_sim VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_SCAN_FOR_MODULES OFF)

# Built from source with Zig, since a packaged library uses another C++ runtime. Before our own warning flags
set(GOOGLETEST_DIR "${PROJECT_SOURCE_DIR}/.cache/googletest/googletest-1.18.0" CACHE PATH
  "GoogleTest source, from tools/fetch.py")
if(NOT EXISTS "${GOOGLETEST_DIR}/CMakeLists.txt")
  message(FATAL_ERROR "GoogleTest is missing. Run: python3 tools/fetch.py googletest .cache/googletest")
endif()

set(BUILD_GMOCK OFF)
set(INSTALL_GTEST OFF)
include(FetchContent)
FetchContent_Declare(GTest SOURCE_DIR "${GOOGLETEST_DIR}" SYSTEM OVERRIDE_FIND_PACKAGE)
FetchContent_MakeAvailable(GTest)

add_compile_options(-Wall -Wextra -Wpedantic -Werror)

# The value of FIRE_SIM in a team's code
math(EXPR FIRE_SIM_VERSION_NUMBER
  "${PROJECT_VERSION_MAJOR} * 10000 + ${PROJECT_VERSION_MINOR} * 100 + ${PROJECT_VERSION_PATCH}")

enable_testing()
set(FIRE_MODEL_TESTS ON)
set(FIRE_LOG_TESTS ON)
set(FIRE_SYSID_TESTS ON)
add_subdirectory(model)
add_subdirectory(log)
add_subdirectory(sysid)

set(TOMLPLUSPLUS_DIR "${PROJECT_SOURCE_DIR}/.cache/tomlplusplus/tomlplusplus-3.4.0" CACHE PATH
  "toml++ source, from tools/fetch.py")
add_library(fire_config STATIC config/src/header.cpp config/src/robot.cpp config/src/sim.cpp)
target_include_directories(fire_config PUBLIC config/include)
target_include_directories(fire_config SYSTEM PRIVATE "${TOMLPLUSPLUS_DIR}/include")
target_link_libraries(fire_config PUBLIC fire_model)

add_library(fire_world STATIC world/src/world.cpp)
target_include_directories(fire_world PUBLIC world/include)
target_link_libraries(fire_world PUBLIC fire_model)

add_library(fire_sim_app STATIC app/src/build.cpp app/src/check.cpp app/src/init.cpp app/src/process.cpp)
target_include_directories(fire_sim_app PUBLIC app/src)
target_link_libraries(fire_sim_app PUBLIC fire_config)
target_compile_definitions(fire_sim_app PRIVATE FIRE_SIM_VERSION_TEXT="${FIRE_SIM_VERSION_NUMBER}")

add_executable(fire_sim app/src/main.cpp)
target_link_libraries(fire_sim PRIVATE fire_sim_app)
target_compile_definitions(fire_sim PRIVATE FIRE_SIM_SOURCE_DIR="${PROJECT_SOURCE_DIR}"
  FIRE_SIM_TOML_DIR="${TOMLPLUSPLUS_DIR}")

add_subdirectory(tests)
