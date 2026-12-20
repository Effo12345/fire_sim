cmake_minimum_required(VERSION 3.24)
project(fire_sim VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_SCAN_FOR_MODULES OFF)
add_compile_options(-Wall -Wextra -Wpedantic -Werror)

# The value of FIRE_SIM in a team's code
math(EXPR FIRE_SIM_VERSION_NUMBER
  "${PROJECT_VERSION_MAJOR} * 10000 + ${PROJECT_VERSION_MINOR} * 100 + ${PROJECT_VERSION_PATCH}")

add_library(fire_sim_app STATIC app/src/build.cpp app/src/process.cpp)
target_include_directories(fire_sim_app PUBLIC app/src)
target_compile_definitions(fire_sim_app PRIVATE FIRE_SIM_VERSION_TEXT="${FIRE_SIM_VERSION_NUMBER}")

add_executable(fire_sim app/src/main.cpp)
target_link_libraries(fire_sim PRIVATE fire_sim_app)
target_compile_definitions(fire_sim PRIVATE FIRE_SIM_SOURCE_DIR="${PROJECT_SOURCE_DIR}")

enable_testing()
add_subdirectory(tests)
