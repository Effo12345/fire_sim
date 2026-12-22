cmake_minimum_required(VERSION 3.20)
project(fire_model LANGUAGES CXX)

# No I/O, threads, exceptions or dependencies: this also builds for the V5 brain
add_library(fire_model STATIC src/plant.cpp src/validate.cpp)
target_include_directories(fire_model PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_features(fire_model PUBLIC cxx_std_20)

# Fused multiply-adds round differently, and only some machines have them
target_compile_options(fire_model PUBLIC -ffp-contract=off PRIVATE -Wall -Wextra -Wpedantic -Werror)

option(FIRE_MODEL_TESTS "Build the model tests (needs GoogleTest)" ${PROJECT_IS_TOP_LEVEL})
if(FIRE_MODEL_TESTS)
  enable_testing()
  find_package(GTest REQUIRED)
  include(GoogleTest)

  add_executable(fire_model_tests tests/math_test.cpp tests/validate_test.cpp tests/plant_test.cpp
    tests/prediction_test.cpp tests/skid_test.cpp)
  target_link_libraries(fire_model_tests PRIVATE fire_model GTest::gtest_main)
  gtest_discover_tests(fire_model_tests)
endif()
